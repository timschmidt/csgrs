//! Follow exact via coordinates through KiCad ingestion and Gerber paste review.

use std::process::Command;

/// Two ordinary drilled vias intersect separate paste flashes. A third
/// opening spans both flashes but its anchor cannot be displayed. Keep
/// the blocking receipt and the two reportable warnings in board order.
#[test]
fn paste_retains_a_via_beyond_display_range() {
    let dir = tempfile::tempdir().unwrap();
    let gerber = r#"%FSLAX46Y46*%
%MOMM*%
%ADD10R,2X1*%
D10*
X000000Y000000D03*
X3000000Y000000D03*
M02*
"#;
    for file in ["board.gtp", "board.gtl"] {
        std::fs::write(dir.path().join(file), gerber).unwrap();
    }
    std::fs::write(
        dir.path().join("via.kicad_pcb"),
        r#"(kicad_pcb (net 1 A) (net 2 B) (net 3 C)
(via (at 0 0) (size 0.8) (drill 0.4) (layers "F.Cu" "B.Cu") (net 1))
(via (at 1e400 0) (size 6e400) (drill 4e400) (layers "F.Cu" "B.Cu") (net 2))
(via (at 3 0) (size 0.8) (drill 0.4) (layers "F.Cu" "B.Cu") (net 3)))
"#,
    )
    .unwrap();
    let check = "paste-via-exposure-readiness";
    let output = Command::new(env!("CARGO_BIN_EXE_hyperdrc"))
        .current_dir(dir.path())
        .args([
            "board.gtp",
            "board.gtl",
            "--paste-pair",
            "0:1",
            "--kicad-pcb",
            "via.kicad_pcb",
            "--kicad-copper-layer",
            "F.Cu",
            "--check",
            check,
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
    let entry = &checks[0];
    assert_eq!(entry["check"], check);
    assert_eq!(entry["status"], "uncertain");
    assert_eq!(entry["finding_count"], 3);
    let hits = report["violations"].as_array().unwrap();
    assert_eq!(hits.len(), 3);
    for (i, x) in [(0, 0.), (2, 3.)] {
        assert_eq!(hits[i]["check"], check);
        assert_eq!(hits[i]["locations"], serde_json::json!([[x, 0.]]));
        assert_eq!(hits[i]["polygons"].as_array().unwrap().len(), 1);
    }
    for hit in hits {
        assert_eq!(hit["layers"], serde_json::json!(["board.gtp", "F.Cu"]));
    }
    assert_eq!(hits[1]["check"], "geometry-uncertainty");
    assert!(
        hits[1]["message"]
            .as_str()
            .unwrap()
            .contains("point-report-projection")
    );
    assert_eq!(entry["reason"], hits[1]["message"]);
}
