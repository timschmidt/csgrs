//! Transfer selected model archives to identified libtest receivers.

use std::io::{Read, Write};
use std::process::{Command, Stdio};

#[path = "child_receipt.rs"]
mod child_receipt;

/// Send the produced model to one fresh libtest receiver and require its fixture-specific confirmation.
/// An empty input variable selects stdin. A path still selects an external archive fixture.
pub(super) fn in_child(
    test: &str,
    input: &str,
    build: impl FnOnce() -> String,
    verify: impl FnOnce(&str),
) {
    if !receive(input, verify) {
        send(test, input, "", &build());
    }
}

/// Return false in the producer. In a receiver, read stdin for an empty
/// selector or the named file otherwise, verify the bytes and confirm
/// this input. A test with several inputs must stop after handling one.
#[must_use]
pub(super) fn receive(input: &str, verify: impl FnOnce(&str)) -> bool {
    let Some(path) = std::env::var_os(input) else {
        return false;
    };
    let document = if path.is_empty() {
        let mut text = String::new();
        std::io::stdin().read_to_string(&mut text).unwrap();
        text
    } else {
        std::fs::read_to_string(path).unwrap()
    };
    verify(&document);
    confirm(input);
    true
}

/// Include the fixture key to distinguish archives handled by the same test.
fn identity(input: &str) -> String {
    format!("selected model {input}")
}

/// Emit the receiver identity only after all archive checks have succeeded.
pub(super) fn confirm(input: &str) {
    child_receipt::confirm(&identity(input));
}

/// Pipe the document to the named test and set its selector. Require
/// a successful child and exactly one model confirmation with the requested
/// identity. An unmatched filter, duplicate receipt or conflicting identity fails.
pub(super) fn send(test: &str, input: &str, selector: &str, document: &str) {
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
    child_receipt::require(child.wait_with_output().unwrap(), &identity(input));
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
