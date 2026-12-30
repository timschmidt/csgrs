//! Transfer selected model archives to identified libtest receivers.

use std::io::{Read, Write};
use std::process::{Command, Stdio};

/// Start each receiver's confirmation on a fresh line so libtest's
/// progress prefix cannot become part of the model identity.
const RECEIPT: &str = "verified selected model ";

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
    println!("\n{RECEIPT}{input}");
}

/// Pipe the archive to the named test with its stdin selector. Require
/// a successful child and exactly one model confirmation with the requested
/// identity. An unmatched filter, duplicate receipt or conflicting identity fails.
pub(super) fn send(test: &str, input: &str, selector: &str, document: &str) {
    let receipt = format!("{RECEIPT}{input}");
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
    let mut confirmations = stdout.lines().filter(|line| line.starts_with(RECEIPT));
    assert_eq!(
        confirmations.next(),
        Some(receipt.as_str()),
        "missing {receipt}: {stdout}"
    );
    assert!(
        confirmations.next().is_none(),
        "ambiguous {receipt}: {stdout}"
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
