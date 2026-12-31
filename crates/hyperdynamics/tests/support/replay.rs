//! Check the evidence emitted by one fresh native or WASI process.
use std::{ffi::OsStr, path::PathBuf, process::Command};

/// Match the exact child name and reject missing or repeated evidence.
#[path = "../../../hypersolve/tests/support/replay_record.rs"]
mod replay_record;

/// Rebuild one fixture in the current executable or the conformance
/// coordinator's WASI driver. Force one libtest thread so the native
/// test also exercises the prefixed output used by single-thread hosts.
/// Require a successful exit and exactly one marked line. Return the
/// complete record including its marker for the caller's payload checks.
pub fn record(case: &str, key: &str, input: impl AsRef<OsStr>, marker: &str) -> String {
    let binary = match option_env!("HYPERDYNAMICS_REPLAY_DRIVER") {
        Some(driver) => PathBuf::from(driver),
        None => std::env::current_exe().unwrap(),
    };
    let child = Command::new(binary)
        .args(["--exact", case, "--nocapture", "--test-threads=1"])
        .env(key, input)
        .output()
        .unwrap();
    assert!(
        child.status.success(),
        "{case} failed with {}\n{}\n{}",
        child.status,
        String::from_utf8_lossy(&child.stdout),
        String::from_utf8_lossy(&child.stderr)
    );
    let text = String::from_utf8(child.stdout).unwrap();
    replay_record::unique(&text, case, marker)
        .unwrap_or_else(|| panic!("expected one {marker:?} record from {case}\n{text}"))
        .to_owned()
}
