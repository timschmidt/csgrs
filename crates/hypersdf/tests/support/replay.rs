//! Run an authored recipe in a fresh copy of the integration test executable.

/// Pass the recipe argument through its case-specific environment key. The child
/// confirms completion after all checks return. An unmatched libtest filter can
/// exit successfully, so the parent also requires the child's confirmation line.
pub(crate) fn check(case: &str, key: &str, argument: &str, verify: impl FnOnce(&str)) {
    let receipt = format!("verified {key}");
    if let Ok(value) = std::env::var(key) {
        verify(&value);
        println!("\n{receipt}");
        return;
    }
    let child = std::process::Command::new(std::env::current_exe().unwrap())
        .args(["--exact", case, "--nocapture"])
        .env(key, argument)
        .output()
        .unwrap();
    let stdout = String::from_utf8(child.stdout).unwrap();
    assert!(
        child.status.success(),
        "{case} failed\n{stdout}{}",
        String::from_utf8_lossy(&child.stderr)
    );
    assert!(
        stdout.lines().any(|line| line == receipt),
        "missing replay confirmation for {case}\n{stdout}"
    );
}
