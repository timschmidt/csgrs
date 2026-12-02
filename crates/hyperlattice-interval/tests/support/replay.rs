//! Verify that the selected Cartesian replay test consumed each original payload.

#[path = "../../../hyperinterval/tests/support/replay_receipt.rs"]
mod receipt;

/// Identify both the environment key and its exact single-line JSON bytes after validation.
pub fn confirm(case: &str, key: &str, payload: &str) {
    receipt::confirm(case, &format!("{key}={payload}"));
}

/// Require child success and a matching receipt for every payload, including optional scalar families.
#[track_caller]
pub fn run(case: &str, payloads: &[(&str, String)]) {
    assert!(!payloads.is_empty(), "replay requires a source payload");
    let output = std::process::Command::new(std::env::current_exe().unwrap())
        .args(["--exact", case, "--nocapture"])
        .envs(payloads.iter().map(|(key, value)| (key, value)))
        .output()
        .unwrap();
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        output.status.success(),
        "{case} child failed ({})\n{stdout}\n{}",
        output.status,
        String::from_utf8_lossy(&output.stderr)
    );
    for (key, value) in payloads {
        assert!(
            receipt::confirmed(&stdout, case, &format!("{key}={value}")),
            "{case} child did not confirm its replay payloads: missing {key}\n{stdout}"
        );
    }
}
