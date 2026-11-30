//! Run a fresh interval consumer and verify that it reached the end of its checks on the parent payload.

#[cfg(target_arch = "wasm32")]
/// WASI guests exercise the platform executable lookup directly.
use std::env::current_exe as path;

#[cfg(not(target_arch = "wasm32"))]
/// Resolve the configured native replay driver or fall back to the current test executable.
fn path() -> std::io::Result<std::path::PathBuf> {
    match option_env!("HYPERINTERVAL_REPLAY_DRIVER") {
        Some(driver) => Ok(driver.into()),
        None => std::env::current_exe(),
    }
}

/// Report the original single-line JSON payload after reconstruction and all downstream checks pass.
pub(super) fn confirm(case: &str, payload: &str) {
    println!("HYPERINTERVAL_REPLAYED {case} {payload}");
}

/// Recognize a receipt with or without the inline test label emitted by single-thread libtest.
pub(super) fn confirmed(stdout: &str, case: &str, payload: &str) -> bool {
    let prefix = format!("test {case} ... ");
    let receipt = format!("HYPERINTERVAL_REPLAYED {case} {payload}");
    stdout
        .lines()
        .any(|line| line.strip_prefix(&prefix).unwrap_or(line) == receipt)
}

/// Execute the named child with the parent's bytes. Both process success and a payload receipt
/// are required. Attribute unavailable OS process services to the calling replay test.
#[track_caller]
pub(super) fn run(case: &str, key: &str, payload: &str) {
    let output = std::process::Command::new(path().unwrap())
        .args(["--exact", case, "--nocapture"])
        .env(key, payload)
        .output()
        .unwrap();
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        output.status.success() && confirmed(&stdout, case, payload),
        "{case} child did not confirm the replay payload ({})\n{stdout}\n{}",
        output.status,
        String::from_utf8_lossy(&output.stderr)
    );
}
