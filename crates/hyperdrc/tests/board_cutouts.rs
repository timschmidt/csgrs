//! Verify nested KiCad Edge.Cuts reviews through the application and JSON writer.

use serde_json::{Value, json};
use std::process::Command;

/// Use one square copper pad covering the inner windows, with zero margin.
fn review(edges: &str) -> Value {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("windows.kicad_pcb");
    std::fs::write(
        &path,
        format!(
            r#"(kicad_pcb
    {edges}
    (footprint fixture (at 0 0)
        (pad "1" smd rect (at 0 0) (size 10 10) (layers "F.Cu"))))"#
        ),
    )
    .unwrap();
    let output = Command::new(env!("CARGO_BIN_EXE_hyperdrc"))
        .arg("--kicad-pcb")
        .arg(path)
        .args([
            "--check",
            "board-outline-nesting-readiness",
            "--check",
            "board-outline-cutout-clearance",
            "--clearance",
            "0",
            "--min-area",
            "0",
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
    let report: Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(report["coverage"]["checks"].as_array().unwrap().len(), 2);
    report
}

/// Four concentric contours form two windows. Both the central island
/// and the innermost window are inside the first window's exterior.
#[test]
fn every_window_survives_the_report_boundary() {
    let report = review(
        r#"
    (gr_rect (start -6 -6) (end 6 6) (layer "Edge.Cuts"))
    (gr_rect (start -4 -4) (end 4 4) (layer "Edge.Cuts"))
    (gr_rect (start -2 -2) (end 2 2) (layer "Edge.Cuts"))
    (gr_rect (start -1 -1) (end 1 1) (layer "Edge.Cuts"))"#,
    );
    let checks = report["coverage"]["checks"].as_array().unwrap();
    assert_eq!(checks[0]["finding_count"], 1);
    assert_eq!(checks[1]["finding_count"], 2, "{report}");
    let hits = report["violations"].as_array().unwrap();
    assert_eq!(hits.len(), 3);
    assert_eq!(hits[0]["check"], "board-outline-nesting-readiness");
    assert_eq!(hits[0]["locations"], json!([[0., 0.], [0., 0.], [0., 0.]]));
    assert_eq!(hits[1]["island_index"], 1);
    assert_eq!(hits[2]["island_index"], 3);
    assert_ne!(hits[1]["evidence_id"], hits[2]["evidence_id"]);
    for (v, area, holes) in [(&hits[1], 48., 1), (&hits[2], 4., 0)] {
        assert_eq!(v["check"], "board-outline-cutout-clearance");
        assert_eq!(v["severity"], "warning");
        assert_eq!(v["total_area"], area);
        assert_eq!(
            v["polygons"][0]["holes"].as_array().map_or(0, Vec::len),
            holes
        );
    }
}

/// An outline open to the exterior cannot be inferred as a cutout
/// from a near-unit area ratio. Both selected checks must execute.
#[test]
fn protruding_contour_is_clear_of_both_nesting_checks() {
    let report = review(
        r#"
    (gr_rect (start -6 -6) (end 6 6) (layer "Edge.Cuts"))
    (gr_rect (start 2 -1) (end 6.000001 1) (layer "Edge.Cuts"))"#,
    );
    assert_eq!(report["violation_count"], 0, "{report}");
    for check in report["coverage"]["checks"].as_array().unwrap() {
        assert_eq!(check["status"], "passed");
    }
}
