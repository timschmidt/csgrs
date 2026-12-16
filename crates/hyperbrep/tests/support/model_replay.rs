//! Transfer selected model archives to identified libtest receivers.

use std::io::{Read, Write};
use std::process::{Command, Stdio};

/// Send the produced model to one fresh libtest receiver and require its fixture-specific confirmation.
/// An empty input variable selects stdin. A path still selects an external archive fixture.
pub(super) fn in_child(
    test: &str,
    input: &str,
    build: impl FnOnce() -> String,
    verify: impl FnOnce(&str),
) {
    if let Some(path) = std::env::var_os(input) {
        let document = if path.is_empty() {
            let mut text = String::new();
            std::io::stdin().read_to_string(&mut text).unwrap();
            text
        } else {
            std::fs::read_to_string(path).unwrap()
        };
        verify(&document);
        confirm(input);
        return;
    }
    send(test, input, "", &build());
}

/// Emit the receiver identity only after all archive checks have succeeded.
pub(super) fn confirm(input: &str) {
    println!("\nverified selected model {input}");
}

/// Pipe the archive to the named test with its stdin selector and reject a successful zero-test exit.
pub(super) fn send(test: &str, input: &str, selector: &str, document: &str) {
    let receipt = format!("verified selected model {input}");
    #[cfg(target_os = "linux")]
    let executable = "/proc/self/exe";
    #[cfg(not(target_os = "linux"))]
    let executable = std::env::current_exe().unwrap();
    let mut child = Command::new(executable)
        .args(["--exact", test, "--nocapture"])
        .env(input, selector)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let sent = child.stdin.take().unwrap().write_all(document.as_bytes());
    let output = child.wait_with_output().unwrap();
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        output.status.success(),
        "{stdout}{}",
        String::from_utf8_lossy(&output.stderr)
    );
    assert!(
        stdout.lines().any(|line| line == receipt),
        "missing {receipt}: {stdout}"
    );
    sent.unwrap();
}

/// Check the model in the producing process before transferring the same bytes to the child.
pub(super) fn in_both(
    test: &str,
    input: &str,
    build: impl FnOnce() -> String,
    verify: impl Fn(&str),
) {
    in_child(
        test,
        input,
        || {
            let document = build();
            verify(&document);
            document
        },
        &verify,
    );
}
