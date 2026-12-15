//! Verify inclusion at the exact fiducial size limits through the KiCad reader and CLI.

use std::process::Command;

/// A unit square supplies one registration target. The other unnamed
/// pad counts only when both native spans meet the inclusive size and aspect limits.
/// The two near-ratio cases exchange axes to catch directional demotion.
#[test]
fn fiducial_count_uses_native_dimensions() {
    let directory = tempfile::tempdir().unwrap();
    let board = directory.path().join("registration.kicad_pcb");
    for (width, height, expected) in [
        ("0.5", "0.5", 0),
        ("2.5", "2.5", 0),
        ("2.50000000000000000001", "2.50000000000000000001", 1),
        (
            "0.4999999999999999999999999999",
            "0.4999999999999999999999999999",
            1,
        ),
        ("0.75", "1", 0),
        ("0.7499999999999999999999", "1", 1),
        ("1", "0.7499999999999999999999", 1),
        ("2.50000000000000000001", "2.5", 1),
    ] {
        std::fs::write(
            &board,
            format!(
                r#"(kicad_pcb
                (footprint fixture (at 0 0)
                    (pad "1" smd rect (at 0 0) (size {width} {height}) (layers "F.Cu"))
                    (pad "2" smd rect (at 3 0) (size 1 1) (layers "F.Cu"))))"#
            ),
        )
        .unwrap();
        let output = Command::new(env!("CARGO_BIN_EXE_hyperdrc"))
            .arg("--kicad-pcb")
            .arg(&board)
            .args([
                "--check",
                "fiducial-readiness",
                "--format",
                "json",
                "--allow-findings",
            ])
            .output()
            .unwrap();
        assert!(
            output.status.success(),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
        let report: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
        let hits = report["violations"].as_array().unwrap();
        assert_eq!(hits.len(), expected, "size {width} by {height}");
        if expected == 1 {
            assert_eq!(hits[0]["check"], "fiducial-readiness");
            assert_eq!(hits[0]["layers"], serde_json::json!(["F.Cu"]));
            assert_eq!(hits[0]["locations"], serde_json::json!([[3.0, 0.0]]));
        }
    }
}
