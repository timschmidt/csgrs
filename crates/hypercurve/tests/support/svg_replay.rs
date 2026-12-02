//! Transfers a native SVG fixture to one fresh libtest process and verifies it ran the requested case.

use std::io::{Read, Write};
use std::process::{Command, Stdio};

/// Names the one child test that should consume the document on standard input.
const CASE: &str = "HYPERCURVE_SVG_REPLAY_CHILD";

/// Builds the document in the parent and checks its geometry in the child.
/// A missing test filter can yield a successful exit with zero tests. Require
/// a case-specific line emitted after all geometry assertions complete.
pub(super) fn in_fresh_process(
    test: &str,
    build: impl FnOnce() -> String,
    verify: impl FnOnce(&str),
) {
    let receipt = format!("verified SVG replay {test}");
    if std::env::var(CASE).as_deref() == Ok(test) {
        let mut document = String::new();
        std::io::stdin().read_to_string(&mut document).unwrap();
        verify(&document);
        println!("\n{receipt}");
        return;
    }

    verify_in_child(test, &build());
}

/// Sends one document to a new receiver for the named case. A fixture builder
/// can call this for additional documents that each require an independent process.
pub(super) fn verify_in_child(test: &str, document: &str) {
    let receipt = format!("verified SVG replay {test}");
    // Procfs names the running image even if a concurrent build replaces its directory entry.
    #[cfg(target_os = "linux")]
    let executable = "/proc/self/exe";
    #[cfg(not(target_os = "linux"))]
    let executable = std::env::current_exe().unwrap();
    let mut child = Command::new(executable)
        .args(["--exact", test, "--nocapture"])
        .env(CASE, test)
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
        "replay child failed: {stdout}{}",
        String::from_utf8_lossy(&output.stderr)
    );
    assert!(
        stdout.lines().any(|line| line == receipt),
        "missing child replay receipt for {test}: {stdout}"
    );
    sent.unwrap();
}
