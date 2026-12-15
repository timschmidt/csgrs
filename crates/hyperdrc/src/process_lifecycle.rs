//! Ownership of converter children and their diagnostic pipes.
//!
//! The CLI runs one command at a time. Unix cleanup reaches members of
//! its current process group, including workers that ignore `SIGTERM`.
//! A worker that leaves the group is outside this contract. Neither
//! normal waiting nor pipe draining has a deadline.

use std::io::{self, Read};
use std::process::{Child, Output};
#[cfg(unix)]
use std::sync::OnceLock;
use std::sync::atomic::{AtomicI32, Ordering};

/// Most recently registered child ID, or zero when no group is registered.
/// Overlapping guards each own their child but do not form a signal registry.
static ACTIVE_CHILD_GROUP: AtomicI32 = AtomicI32::new(0);

/// Cache the first installation result, including the original OS error number.
#[cfg(unix)]
static HANDLERS: OnceLock<Result<(), i32>> = OnceLock::new();

/// Install process-wide interrupt, termination, hangup and quit handlers on Unix.
///
/// The CLI calls this before starting work. Embedders using [`crate::run`]
/// retain their own signal policy. Installation replaces existing handlers
/// and can fail partway through. Subsequent calls report that same error.
/// On other platforms this succeeds without installing handlers.
pub fn install_cli_termination_handler() -> io::Result<()> {
    #[cfg(unix)]
    if let Err(&code) = HANDLERS
        .get_or_init(|| {
            for signal in [libc::SIGINT, libc::SIGTERM, libc::SIGHUP, libc::SIGQUIT] {
                let handler = handle_termination_signal as *const () as libc::sighandler_t;
                // SAFETY: the handler uses only a lock-free atomic, kill and _exit.
                if unsafe { libc::signal(signal, handler) } == libc::SIG_ERR {
                    return Err(io::Error::last_os_error()
                        .raw_os_error()
                        .expect("last_os_error carries the OS error number"));
                }
            }
            Ok(())
        })
        .as_ref()
    {
        return Err(io::Error::from_raw_os_error(code));
    }
    Ok(())
}

/// Arrange a fresh Unix process group before the program starts.
/// On Linux also request `SIGTERM` for the direct child on parent-thread
/// death. Spawn in the configuring process. Spawn reports setup failures.
#[cfg(unix)]
pub fn configure_child_command(command: &mut std::process::Command) {
    use std::os::unix::process::CommandExt;

    command.process_group(0);
    #[cfg(target_os = "linux")]
    {
        let parent = std::process::id();
        // SAFETY: only async-signal-safe operations and the Linux death
        // signal setup run in the child between fork and exec.
        unsafe {
            command.pre_exec(move || {
                if libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGTERM) != 0 {
                    return Err(io::Error::last_os_error());
                }
                // Cover reparenting before prctl, even under a subreaper.
                if libc::getppid() as u32 != parent {
                    libc::_exit(128 + libc::SIGTERM);
                }
                Ok(())
            });
        }
    }
}

/// Leave the command unchanged. Only the direct child is owned on this platform.
#[cfg(not(unix))]
pub fn configure_child_command(_command: &mut std::process::Command) {}

/// Own one child until reaped. Dropping without a successful wait attempts
/// to stop the configured group on Unix and kill and reap the child everywhere.
/// A successful wait leaves any surviving workers to the external tool.
pub struct ChildProcessGuard {
    /// Direct child, including any pipes still attached to it.
    child: Child,
    /// Group ID established at spawn on Unix.
    active_group: i32,
    /// True after the direct child has been reaped and unregistered.
    disarmed: bool,
}

impl ChildProcessGuard {
    /// Register a child spawned after [`configure_child_command`].
    /// The CLI signal handler tracks only the latest registration.
    pub fn new(child: Child) -> Self {
        let active_group = child.id() as i32;
        ACTIVE_CHILD_GROUP.store(active_group, Ordering::SeqCst);
        Self {
            child,
            active_group,
            disarmed: false,
        }
    }

    /// Close child stdin and wait for its exit status. Arrange independent
    /// readers for piped output or use [`Self::wait_with_output`].
    pub fn wait(mut self) -> io::Result<std::process::ExitStatus> {
        let status = self.child.wait()?;
        self.disarm();
        Ok(status)
    }

    /// Close stdin, drain piped stdout and stderr concurrently and reap the child.
    /// Retains every byte. A writer inherited by a descendant can delay EOF.
    /// Reader creation, pipe I/O and wait errors trigger guard cleanup.
    pub fn wait_with_output(self) -> io::Result<Output> {
        self.wait_with_output_limit(u64::MAX)
    }

    /// Keep at most `limit` bytes per stream, draining the remainder so a
    /// verbose converter can still finish. This bounds retained payload,
    /// excluding I/O buffers, thread stacks, allocator overhead and elapsed time.
    pub(crate) fn wait_with_output_limit(mut self, limit: u64) -> io::Result<Output> {
        drop(self.child.stdin.take());
        let stdout = self.child.stdout.take();
        let stderr = self.child.stderr.take();
        let (stdout, stderr) = match (stdout, stderr) {
            (Some(out), Some(err)) => {
                let worker = std::thread::Builder::new().spawn(move || drain(err, limit))?;
                let stdout = drain(out, limit);
                let stderr = worker
                    .join()
                    .map_err(|_| io::Error::other("converter stderr reader panicked"))?;
                (stdout?, stderr?)
            }
            (Some(out), None) => (drain(out, limit)?, Vec::new()),
            (None, Some(err)) => (Vec::new(), drain(err, limit)?),
            (None, None) => (Vec::new(), Vec::new()),
        };
        Ok(Output {
            status: self.wait()?,
            stdout,
            stderr,
        })
    }

    /// Unregister only our own group, even if another guard arrived during wait.
    fn disarm(&mut self) {
        let _ = ACTIVE_CHILD_GROUP.compare_exchange(
            self.active_group,
            0,
            Ordering::SeqCst,
            Ordering::SeqCst,
        );
        self.disarmed = true;
    }
}

/// Read a prefix and consume any excess without growing the returned vector.
fn drain(mut pipe: impl Read, limit: u64) -> io::Result<Vec<u8>> {
    let mut bytes = Vec::new();
    pipe.by_ref().take(limit).read_to_end(&mut bytes)?;
    if bytes.len() as u64 == limit {
        io::copy(&mut pipe, &mut io::sink())?;
    }
    Ok(bytes)
}

impl Drop for ChildProcessGuard {
    /// Best-effort cancellation. Drop cannot report OS cleanup errors.
    fn drop(&mut self) {
        if !self.disarmed {
            terminate_active_child_group(self.active_group);
            let _ = self.child.kill();
            let _ = self.child.wait();
            self.disarm();
        }
    }
}

/// Stop the registered group and exit immediately with the shell signal status.
#[cfg(unix)]
extern "C" fn handle_termination_signal(signal: libc::c_int) {
    terminate_active_child_group(ACTIVE_CHILD_GROUP.load(Ordering::SeqCst));
    // SAFETY: no unwinding or process-level cleanup is safe in this handler.
    unsafe {
        libc::_exit(128 + signal);
    }
}

/// Cancel the dedicated converter group, even if a worker is stopped
/// or ignores catchable signals. Never broadcast to group zero or PID -1.
#[cfg(unix)]
fn terminate_active_child_group(group: i32) {
    if group > 1 {
        // SAFETY: a negative group ID targets only that process group.
        unsafe {
            libc::kill(-group, libc::SIGKILL);
        }
    }
}

/// Non-Unix guard cleanup uses `Child::kill` on the direct child.
#[cfg(not(unix))]
fn terminate_active_child_group(_group: i32) {}

/// Exercise real child ownership independently of the CLI's signal policy.
#[cfg(all(test, unix))]
mod tests {
    use std::process::Command;
    use std::thread;
    use std::time::Duration;

    use super::{ChildProcessGuard, configure_child_command};

    /// A dropped guard reaps its child and removes the dedicated process group.
    #[test]
    fn child_guard_drop_terminates_process_group() {
        let mut command = Command::new("sh");
        command.arg("-c").arg("sleep 30");
        configure_child_command(&mut command);
        let child = command.spawn().expect("sleep helper should spawn");
        let process_group = child.id() as i32;

        let guard = ChildProcessGuard::new(child);
        drop(guard);
        thread::sleep(Duration::from_millis(100));

        let still_running = unsafe { libc::kill(-process_group, 0) == 0 };
        assert!(
            !still_running,
            "dropping a CLI child guard should terminate the converter process group"
        );
    }

    /// An interrupt-resistant descendant must not outlive a cancelled conversion.
    #[test]
    fn child_guard_stops_workers_ignoring_term() {
        use std::io::{BufRead, BufReader, Read};
        let mut command = Command::new("sh");
        command
            .arg("-c")
            .arg("trap '' TERM; (echo ready; sleep 1; echo escaped) & wait")
            .stdout(std::process::Stdio::piped());
        configure_child_command(&mut command);
        let mut child = command.spawn().unwrap();
        let mut stream = BufReader::new(child.stdout.take().unwrap());
        let guard = ChildProcessGuard::new(child);
        let mut line = String::new();
        stream.read_line(&mut line).unwrap();
        assert_eq!(line, "ready\n");
        drop(guard);
        line.clear();
        stream.read_to_string(&mut line).unwrap();
        assert!(line.is_empty(), "{line}");
    }

    /// Public capture returns all bytes and closes stdin before waiting.
    /// Internal diagnostic capture limits each stream independently.
    #[test]
    fn child_guard_capture_preserves_status_and_pipe_prefixes() {
        use std::process::Stdio;
        for limit in [None, Some(0), Some(3), Some(65_536)] {
            let mut command = Command::new("sh");
            command
                .arg("-c")
                .arg("cat; printf diagnostic >&2; head -c 131072 /dev/zero; exit 23")
                .stdin(Stdio::piped())
                .stdout(Stdio::piped())
                .stderr(Stdio::piped());
            configure_child_command(&mut command);
            let guard = ChildProcessGuard::new(command.spawn().unwrap());
            let result = match limit {
                None => guard.wait_with_output(),
                Some(n) => guard.wait_with_output_limit(n),
            }
            .unwrap();
            assert_eq!(result.status.code(), Some(23));
            let n = limit.unwrap_or(131072) as usize;
            assert_eq!(result.stdout, vec![0; n]);
            assert_eq!(result.stderr, &b"diagnostic"[..n.min(10)]);
        }
    }
}
