//! Transfer one adapter request and reply under a single elapsed time limit.

use std::io::{self, Read, Write};
use std::process::{Child, ChildStderr, ChildStdin, ChildStdout, Command, Stdio};
use std::thread;
use std::time::{Duration, Instant};

use super::{IntelligentPcbExchangeError as Error, SubprocessIntelligentPcbExchangeAdapter};

/// Preserve the diagnostic prefix historically returned on a crash.
const STDERR_BYTES: u64 = 65_537;

/// One clock covers setup after spawn, both transfer directions and process exit.
struct Deadline {
    /// Monotonic observation immediately after the child starts.
    start: Instant,
    /// Compare elapsed time to avoid overflowing an absolute instant.
    timeout: Duration,
}

impl Deadline {
    /// Refuse a completed exchange once its time allowance runs out.
    fn remaining(&self) -> Result<Duration, Error> {
        let remaining = self.timeout.saturating_sub(self.start.elapsed());
        if remaining.is_zero() {
            Err(Error::Timeout)
        } else {
            Ok(remaining)
        }
    }

    /// Sleep only while there is time left for another status check.
    fn pause(&self) -> Result<(), Error> {
        thread::sleep(self.remaining()?.min(Duration::from_millis(5)));
        Ok(())
    }
}

/// Report an OS or worker error through the existing process diagnostic.
fn process_error(error: impl Into<io::Error>) -> Error {
    Error::Process(error.into().to_string())
}

impl SubprocessIntelligentPcbExchangeAdapter {
    /// Start the configured program and return stdout only after a successful
    /// exchange. On failure try to stop and reap the direct child. On non-Unix
    /// systems a worker can still own a pipe after this call returns.
    pub(super) fn run(&self, request: Vec<u8>) -> Result<Vec<u8>, Error> {
        let mut child = Command::new(&self.program)
            .args(&self.arguments)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .map_err(process_error)?;
        let deadline = Deadline {
            start: Instant::now(),
            timeout: self.timeout,
        };
        let result = self.exchange(&mut child, request, &deadline);
        if result.is_err() {
            let _ = child.kill();
            let _ = child.wait();
        }
        result
    }

    /// Collect the bounded streams and exit status. An oversized reply outranks
    /// a crash, which in turn outranks the child's refusal to read its input.
    fn exchange(
        &self,
        child: &mut Child,
        request: Vec<u8>,
        deadline: &Deadline,
    ) -> Result<Vec<u8>, Error> {
        let (Some(stdin), Some(stdout), Some(stderr)) =
            (child.stdin.take(), child.stdout.take(), child.stderr.take())
        else {
            return Err(Error::Process("missing adapter pipe".into()));
        };
        let reply = transfer(
            stdin,
            stdout,
            stderr,
            request,
            self.maximum_response_bytes,
            deadline,
        )?;
        let status = loop {
            deadline.remaining()?;
            if let Some(status) = child.try_wait().map_err(process_error)? {
                break status;
            }
            deadline.pause()?;
        };
        if reply.stdout.len() as u64 > self.maximum_response_bytes {
            return Err(Error::ResponseLimit);
        }
        if !status.success() {
            return Err(Error::Crashed {
                status: status.code(),
                stderr: String::from_utf8_lossy(&reply.stderr).into_owned(),
            });
        }
        reply.written.map_err(process_error)?;
        Ok(reply.stdout)
    }
}

/// A request may be refused before a producer reports a more informative crash.
struct Reply {
    /// Completion of the request write, including a possible broken pipe.
    written: io::Result<()>,
    /// Response bytes including at most one byte beyond the configured cap.
    stdout: Vec<u8>,
    /// Diagnostic prefix retained for a nonzero exit.
    stderr: Vec<u8>,
}

/// Service each pipe once per round so even a continuously readable stream
/// cannot starve the request, the other stream or the timeout check. On any
/// return all three endpoints close, even if a descendant has inherited a peer.
#[cfg(unix)]
fn transfer(
    stdin: ChildStdin,
    stdout: ChildStdout,
    stderr: ChildStderr,
    request: Vec<u8>,
    maximum: u64,
    deadline: &Deadline,
) -> Result<Reply, Error> {
    use rustix::event::{PollFd, PollFlags, Timespec, poll};
    use rustix::fs::{OFlags, fcntl_getfl, fcntl_setfl};
    use std::os::fd::AsFd;

    for fd in [stdin.as_fd(), stdout.as_fd(), stderr.as_fd()] {
        let flags = fcntl_getfl(fd).map_err(process_error)?;
        fcntl_setfl(fd, flags | OFlags::NONBLOCK).map_err(process_error)?;
    }
    let (mut input, mut output, mut errors) = (Some(stdin), Some(stdout), Some(stderr));
    let mut pending = request.as_slice();
    let mut reply = Reply {
        written: Ok(()),
        stdout: Vec::new(),
        stderr: Vec::new(),
    };
    while input.is_some() || output.is_some() || errors.is_some() {
        deadline.remaining()?;
        if let Some(pipe) = input.as_mut() {
            match pipe.write(pending) {
                Ok(0) if !pending.is_empty() => {
                    reply.written = Err(io::ErrorKind::WriteZero.into())
                }
                Ok(n) => pending = &pending[n..],
                Err(e) if retry(&e) => (),
                Err(e) => reply.written = Err(e),
            }
            if pending.is_empty() || reply.written.is_err() {
                input = None;
            }
        }
        read_chunk(&mut output, &mut reply.stdout, maximum.saturating_add(1))?;
        read_chunk(&mut errors, &mut reply.stderr, STDERR_BYTES)?;

        // Pack just the open descriptors on the stack, once per chunk.
        let mut active = [
            input.as_ref().map(|p| PollFd::new(p, PollFlags::OUT)),
            output.as_ref().map(|p| PollFd::new(p, PollFlags::IN)),
            errors.as_ref().map(|p| PollFd::new(p, PollFlags::IN)),
        ]
        .into_iter()
        .flatten();
        let Some(first) = active.next() else { break };
        let mut pipes = [first.clone(), first.clone(), first];
        let mut count = 1;
        for fd in active {
            pipes[count] = fd;
            count += 1;
        }
        // Some systems convert poll timeouts to signed 32-bit milliseconds.
        let wait = deadline.remaining()?.min(Duration::from_secs(60));
        let timeout = Timespec::try_from(wait).expect("one minute fits in a timespec");
        match poll(&mut pipes[..count], Some(&timeout)) {
            Ok(_) | Err(rustix::io::Errno::INTR) => (),
            Err(e) => return Err(process_error(e)),
        }
    }
    Ok(reply)
}

/// Return to polling on interrupted or temporarily unavailable pipe I/O.
#[cfg(unix)]
fn retry(error: &io::Error) -> bool {
    matches!(
        error.kind(),
        io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
    )
}

/// Take one bounded chunk and close the reader at EOF or the prefix limit.
#[cfg(unix)]
fn read_chunk(pipe: &mut Option<impl Read>, bytes: &mut Vec<u8>, limit: u64) -> Result<(), Error> {
    let Some(reader) = pipe else { return Ok(()) };
    let mut buffer = [0; 8192];
    let count = (limit - bytes.len() as u64).min(buffer.len() as u64) as usize;
    match reader.read(&mut buffer[..count]) {
        Ok(0) => *pipe = None,
        Ok(n) => {
            bytes.extend_from_slice(&buffer[..n]);
            if bytes.len() as u64 == limit {
                *pipe = None;
            }
        }
        Err(e) if retry(&e) => (),
        Err(e) => return Err(process_error(e)),
    }
    Ok(())
}

/// On platforms without Unix polling, check the worker state before joining.
/// A descendant can keep a detached worker blocked after a timeout.
#[cfg(not(unix))]
fn transfer(
    mut stdin: ChildStdin,
    stdout: ChildStdout,
    stderr: ChildStderr,
    request: Vec<u8>,
    maximum: u64,
    deadline: &Deadline,
) -> Result<Reply, Error> {
    let writer = thread::Builder::new()
        .spawn(move || stdin.write_all(&request))
        .map_err(process_error)?;
    let output = thread::Builder::new()
        .spawn(move || read_prefix(stdout, maximum.saturating_add(1)))
        .map_err(process_error)?;
    let errors = thread::Builder::new()
        .spawn(move || read_prefix(stderr, STDERR_BYTES))
        .map_err(process_error)?;
    while !(writer.is_finished() && output.is_finished() && errors.is_finished()) {
        deadline.pause()?;
    }
    Ok(Reply {
        written: writer
            .join()
            .map_err(|_| Error::Process("stdin writer panicked".into()))?,
        stdout: output
            .join()
            .map_err(|_| Error::Process("stdout reader panicked".into()))??,
        stderr: errors
            .join()
            .map_err(|_| Error::Process("stderr reader panicked".into()))??,
    })
}

/// Retain at most the configured number of bytes, closing the pipe at the cap.
#[cfg(not(unix))]
fn read_prefix(reader: impl Read, limit: u64) -> Result<Vec<u8>, Error> {
    let mut bytes = Vec::new();
    reader
        .take(limit)
        .read_to_end(&mut bytes)
        .map_err(process_error)?;
    Ok(bytes)
}
