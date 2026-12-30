//! Check deterministic replay against a local reconstruction and two independent children.
use super::{replay_binary, replay_record};

/// Require one complete line with the locally reconstructed result and work counts.
fn confirmed(stdout: &str, case: &str, marker: &str, expected: &str) -> bool {
    replay_record::unique(stdout, case, marker) == Some(expected)
}

/// Two children can agree even if both lost their evidence.
#[test]
fn matching_markers_without_the_expected_model_and_work_are_insufficient() {
    let matches = |text: &str| confirmed(text, "child", "MODEL ", "MODEL x work 4 7");
    assert!(matches("test child ... MODEL x work 4 7\nok"));
    for text in ["MODEL ", "MODEL x", "MODEL x work 4 6", "MODEL y work 4 7"] {
        assert!(!matches(text));
    }
}

/// Feed the same serialized inputs to both fresh processes. Require success
/// and byte-for-byte agreement with the parent's record after removing any
/// libtest prefix. These debug records are compared within one test run.
pub fn check(case: &str, key: &str, input: &str, marker: &str, expected: &str) {
    assert!(expected.starts_with(marker) && expected.len() > marker.len());
    for _ in 0..2 {
        let child = std::process::Command::new(replay_binary::path().unwrap())
            .args(["--exact", case, "--nocapture"])
            .env(key, input)
            .output()
            .unwrap();
        let stdout = std::str::from_utf8(&child.stdout).unwrap();
        assert!(
            child.status.success() && confirmed(stdout, case, marker, expected),
            "expected one successful replay of {case} with {expected}\n{stdout}\n{}",
            String::from_utf8_lossy(&child.stderr)
        );
    }
}
