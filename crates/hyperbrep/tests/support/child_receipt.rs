//! Completion evidence for a single libtest worker run with output capture disabled.

/// Reserve a separate line for the worker so libtest's progress prefix
/// cannot mask a confirmation, even when several tests run concurrently.
const PREFIX: &str = "verified ";

/// Identify the check only after all of its assertions have succeeded.
pub(super) fn confirm(identity: &str) {
    println!("\n{PREFIX}{identity}");
}

/// Require both success and one matching line. An unmatched exact filter
/// exits successfully, and a worker can still fail after printing its line.
pub(super) fn require(output: std::process::Output, identity: &str) {
    let receipt = format!("{PREFIX}{identity}");
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        output.status.success(),
        "worker {}: {stdout}{}",
        output.status,
        String::from_utf8_lossy(&output.stderr)
    );
    let mut confirmations = stdout.lines().filter(|line| line.starts_with(PREFIX));
    assert_eq!(
        confirmations.next(),
        Some(receipt.as_str()),
        "missing {receipt}: {stdout}"
    );
    assert!(
        confirmations.next().is_none(),
        "ambiguous {receipt}: {stdout}"
    );
}
