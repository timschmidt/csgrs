//! Transfers a text fixture to one fresh libtest process and verifies it ran the requested case.

use std::io::{Read, Write};
use std::process::Stdio;

#[path = "child.rs"]
mod child;

/// Names the one child test that should consume the document on standard input.
const CASE: &str = "HYPERCURVE_REPLAY_CHILD";

/// Bind the reserved confirmation line to the full libtest case name.
fn receipt(test: &str) -> String {
    format!("verified replay {test}")
}

/// Builds the document in the parent and checks its geometry in the child.
/// A missing test filter can yield a successful exit with zero tests. Require
/// a case-specific line emitted after all geometry assertions complete.
pub(super) fn in_fresh_process(
    test: &str,
    build: impl FnOnce() -> String,
    verify: impl FnOnce(&str),
) {
    if std::env::var(CASE).as_deref() == Ok(test) {
        let mut document = String::new();
        std::io::stdin().read_to_string(&mut document).unwrap();
        verify(&document);
        println!("\n{}", receipt(test));
        return;
    }

    verify_in_child(test, &build());
}

/// Sends one document to a new receiver for the named case. A fixture builder
/// can call this for additional documents that each require an independent process.
pub(super) fn verify_in_child(test: &str, document: &str) {
    let mut child = child::command(test)
        .env(CASE, test)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let sent = child.stdin.take().unwrap().write_all(document.as_bytes());
    child::require(child.wait_with_output().unwrap(), &receipt(test));
    sent.unwrap();
}
