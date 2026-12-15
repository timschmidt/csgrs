//! Exercise exact power clearances through KiCad loading, CLI policy and JSON output.

use std::process::Command;

/// Distant front copper supports the pad and via only at the larger radius.
/// The back of the same via has no ground candidate at either radius.
#[test]
fn power_clearance_preserves_layer_scope_beyond_binary64() {
    let directory = tempfile::tempdir().unwrap();
    let path = directory.path().join("power.kicad_pcb");
    std::fs::write(
        &path,
        r#"(kicad_pcb (net 1 VIN) (net 2 GND)
        (footprint fixture (at 10 0)
            (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 VIN)))
        (segment (start 20 0) (end 23 0) (width 1) (layer "F.Cu") (net 1))
        (via (at 0 0) (size 1) (drill 0.4) (layers "F.Cu" "B.Cu") (net 1))
        (footprint fixture (at 30 0)
            (pad "2" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 2 GND))))"#,
    )
    .unwrap();
    for (radius, entry, count) in [("0.25", "failed", 3), ("1e400", "passed", 1)] {
        let output = Command::new(env!("CARGO_BIN_EXE_hyperdrc"))
            .arg("--kicad-pcb")
            .arg(&path)
            .args([
                "--min-width",
                "0.5",
                "--net-clearance",
                radius,
                "--check",
                "power-pad-entry-readiness",
                "--check",
                "power-via-return-readiness",
                "--allow-findings",
                "--format",
                "json",
            ])
            .output()
            .unwrap();
        assert!(
            output.status.success(),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
        let report: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
        let checks = report["coverage"]["checks"].as_array().unwrap();
        assert_eq!(checks.len(), 2);
        for (name, expected) in [
            ("power-pad-entry-readiness", entry),
            ("power-via-return-readiness", "failed"),
        ] {
            assert!(
                checks
                    .iter()
                    .any(|check| check["check"] == name && check["status"] == expected)
            );
        }
        let findings = report["violations"].as_array().unwrap();
        assert_eq!(findings.len(), count);
        assert_eq!(report["violation_count"], count);
        for (name, layer, x) in [
            ("power-via-return-readiness", "B.Cu", 0.),
            ("power-via-return-readiness", "F.Cu", 0.),
            ("power-pad-entry-readiness", "F.Cu", 10.),
        ]
        .into_iter()
        .take(count)
        {
            assert!(findings.iter().any(|finding| finding["check"] == name
                && finding["layers"] == serde_json::json!([layer])
                && finding["locations"] == serde_json::json!([[x, 0.0]])));
        }
    }
}
