//! Launch one exact libtest receiver and check its completion independently of its exit code.

use std::process::{Command, Output};

/// Select the current test image even after a concurrent relink on Linux.
/// Use serial output so a receiver that forgets the newline before its
/// confirmation encounters the libtest progress prefix on every run.
pub(crate) fn command(test: &str) -> Command {
    #[cfg(target_os = "linux")]
    let executable = "/proc/self/exe";
    #[cfg(not(target_os = "linux"))]
    let executable = std::env::current_exe().unwrap();
    let mut command = Command::new(executable);
    command.args(["--exact", test, "--nocapture", "--test-threads=1"]);
    command
}

/// Return the complete output for further checks only after a successful
/// exit and exactly one matching confirmation. Reserve lines beginning
/// with `verified ` for the receiver. An unmatched filter exits successfully.
pub(super) fn require(output: Output, expected: &str) -> String {
    let stdout = String::from_utf8(output.stdout).unwrap();
    assert!(
        output.status.success(),
        "replay child failed: {stdout}{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let mut confirmations = stdout.lines().filter(|line| line.starts_with("verified "));
    assert_eq!(
        confirmations.next(),
        Some(expected),
        "missing child replay receipt for {expected}: {stdout}"
    );
    assert!(
        confirmations.next().is_none(),
        "ambiguous child replay receipt for {expected}: {stdout}"
    );
    stdout
}
