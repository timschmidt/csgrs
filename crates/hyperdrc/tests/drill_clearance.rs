//! Check native drill keepouts through KiCad import, CLI rules and JSON reporting.

use std::process::Command;

/// A plated via of radius 0.5 shares its net with its own copper.
/// The unrelated unit pad starts at X = 1.5. At tangency, only finger
/// review reports contact. Extreme clearances can reach the entire pad
/// without projecting the radius. The two CLI rules use different inputs.
#[test]
fn drill_keepouts_preserve_contact_area_and_layer_scope() {
    let directory = tempfile::tempdir().unwrap();
    let board = directory.path().join("drill.kicad_pcb");
    std::fs::write(
        &board,
        r#"(kicad_pcb (net 1 SIGNAL) (net 2 GOLD)
    (via (at 0 0) (size 1) (drill 1) (layers "F.Cu" "B.Cu") (net 1))
    (footprint fixture (at 2 0)
        (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 2 GOLD))))"#,
    )
    .unwrap();
    let copper = "drill-to-copper-clearance";
    let finger = "gold-finger-drill-keepout-readiness";
    for (drill_clearance, clearance, overlap) in [
        ("1", "0.5", false),
        ("0.5", "1e400", false),
        ("1e400", "1e400", true),
    ] {
        let output = Command::new(env!("CARGO_BIN_EXE_hyperdrc"))
            .arg("--kicad-pcb")
            .arg(&board)
            .args([
                "--check",
                copper,
                "--check",
                finger,
                "--drill-clearance",
                drill_clearance,
                "--clearance",
                clearance,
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
        let checks = report["coverage"]["checks"].as_array().unwrap();
        assert_eq!(checks.len(), 2);
        assert_eq!(checks[0]["check"], copper);
        assert_eq!(
            checks[0]["status"],
            if overlap { "failed" } else { "passed" }
        );
        assert_eq!(checks[1]["check"], finger);
        assert_eq!(checks[1]["status"], "failed");
        let findings = report["violations"].as_array().unwrap();
        assert_eq!(findings.len(), 1 + usize::from(overlap));
        assert!(
            findings
                .iter()
                .all(|v| v["layers"] == serde_json::json!(["F.Cu"]))
        );
        if overlap {
            assert_eq!(findings[0]["check"], copper);
            assert_eq!(findings[0]["total_area"], 1.0);
            assert_eq!(findings[0]["locations"], serde_json::json!([[0.0, 0.0]]));
        }
        let contact = findings.last().unwrap();
        assert_eq!(contact["check"], finger);
        assert_eq!(
            contact["locations"],
            serde_json::json!([[0.0, 0.0], [2.0, 0.0]])
        );
    }
}
