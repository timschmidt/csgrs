//! Check native drill keepouts and copper boundary distances through KiCad import, CLI rules and JSON reporting.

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

/// A diameter-two non-plated hole surrounds a unit copper zone. The
/// JSON area, anchors and pass status must follow the intersection
/// through both KiCad import and the configured strict area threshold.
#[test]
fn plane_clearance_reports_only_zone_material() {
    let directory = tempfile::tempdir().unwrap();
    let board = directory.path().join("zone.kicad_pcb");
    std::fs::write(
        &board,
        r#"(kicad_pcb (net 1 GND)
    (footprint fixture (at 0 0)
        (pad "1" np_thru_hole circle (at 0 0) (size 2 2) (drill 2) (layers "*.Cu")))
    (zone (net 1) (layer "F.Cu")
        (polygon (pts (xy -0.5 -0.5) (xy 0.5 -0.5) (xy 0.5 0.5) (xy -0.5 0.5)))))"#,
    )
    .unwrap();
    let check = "plane-clearance-readiness";
    for (area, status, count) in [("0.99", "failed", 1), ("1", "passed", 0)] {
        let output = Command::new(env!("CARGO_BIN_EXE_hyperdrc"))
            .arg("--kicad-pcb")
            .arg(&board)
            .args([
                "--check",
                check,
                "--min-area",
                area,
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
        assert_eq!(checks.len(), 1);
        assert_eq!(checks[0]["check"], check);
        assert_eq!(checks[0]["status"], status);
        assert_eq!(checks[0]["finding_count"], count);
        let findings = report["violations"].as_array().unwrap();
        assert_eq!(findings.len(), count);
        if count == 1 {
            let hit = &findings[0];
            assert_eq!(hit["check"], check);
            assert_eq!(
                hit["layers"],
                serde_json::json!(["F.Cu", "KiCad NPTH drills"])
            );
            assert_eq!(hit["total_area"], 1.);
            assert_eq!(
                hit["locations"],
                serde_json::json!([[0., 0.], [-0.5, -0.5]])
            );
        }
    }
}

/// The signal pad is one unit from the return pad, the outline and
/// the drill center. Each decimal pair rounds to one binary64 value.
/// At equality only the missing-return rule accepts the contact.
#[test]
fn cli_keeps_sub_ulp_distance_limits() {
    let directory = tempfile::tempdir().unwrap();
    let board = directory.path().join("distances.kicad_pcb");
    std::fs::write(
        &board,
        r#"(kicad_pcb
    (net 1 "USB_GOLD") (net 2 "GND")
    (gr_rect (start 0 0) (end 8 8) (layer "Edge.Cuts"))
    (footprint fixture (at 0 0)
        (pad "1" smd rect (at 2 2) (size 2 2) (layers "F.Cu") (net 1))
        (pad "2" smd rect (at 2 5) (size 2 2) (layers "F.Cu") (net 2))
        (pad "3" np_thru_hole circle (at 2 4) (size 1 1) (drill 1) (layers "*.Cu"))))"#,
    )
    .unwrap();
    let proximity = "return-path-proximity-readiness";
    let connector = "connector-return-path-readiness";
    let finger = "gold-finger-drill-keepout-readiness";
    for (check, exact, below) in [
        (proximity, "0.5", "0.49999999999999999999"),
        (connector, "0.5", "0.49999999999999999999"),
        (finger, "0.25", "0.24999999999999999999"),
    ] {
        assert_eq!(exact.parse::<f64>().unwrap(), below.parse::<f64>().unwrap());
        for limit in [exact, below] {
            let (net, edge) = if check == proximity {
                (limit, "0.5")
            } else {
                ("0.25", limit)
            };
            let output = Command::new(env!("CARGO_BIN_EXE_hyperdrc"))
                .arg("--kicad-pcb")
                .arg(&board)
                .args([
                    "--check",
                    check,
                    "--kicad-copper-layer",
                    "F.Cu",
                    "--net-clearance",
                    net,
                    "--clearance",
                    edge,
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
            let warn = if check == proximity {
                limit == below
            } else {
                limit == exact
            };
            let checks = report["coverage"]["checks"].as_array().unwrap();
            assert_eq!(checks.len(), 1);
            assert_eq!(checks[0]["check"], check);
            assert_eq!(checks[0]["status"], if warn { "failed" } else { "passed" });
            assert_eq!(checks[0]["finding_count"], usize::from(warn));
            let rows = report["violations"].as_array().unwrap();
            assert_eq!(rows.len(), usize::from(warn), "{check} at {limit}");
            if warn {
                assert_eq!(rows[0]["check"], check);
                assert_eq!(
                    rows[0]["locations"],
                    if check == finger {
                        serde_json::json!([[2., 4.], [2., 2.]])
                    } else {
                        serde_json::json!([[2., 2.]])
                    }
                );
                assert_eq!(rows[0]["total_area"], 0.);
            }
        }
    }
}
