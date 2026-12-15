//! Exercise sharp outline recesses through the KiCad loader and CLI.

use serde_json::{Value, json};
use std::process::Command;

/// Only the V tip is reflex. Its rays have dot product 35 and
/// squared lengths 37, so the opening is below 60 degrees.
#[test]
fn kicad_reports_the_narrow_recess() {
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(
        dir.path().join("v.kicad_pcb"),
        r#"(kicad_pcb
        (gr_poly (pts (xy 0 0) (xy 8 0) (xy 8 8) (xy 5 8)
                     (xy 4 2) (xy 3 8) (xy 0 8)) (layer "Edge.Cuts")))"#,
    )
    .unwrap();
    let output = Command::new(env!("CARGO_BIN_EXE_hyperdrc"))
        .current_dir(dir.path())
        .args([
            "--kicad-pcb",
            "v.kicad_pcb",
            "--check",
            "board-outline-self-intersection-readiness",
            "--check",
            "board-outline-notch-readiness",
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
    let hits = report["violations"].as_array().unwrap();
    assert_eq!(hits.len(), 1, "{report}");
    assert_eq!(hits[0]["check"], "board-outline-notch-readiness");
    assert_eq!(hits[0]["severity"], "warning");
    assert_eq!(hits[0]["layers"], json!(["KiCad Edge.Cuts"]));
    assert_eq!(hits[0]["locations"], json!([[4., 2.]]));
    assert_eq!(report["coverage"]["checks"][0]["finding_count"], 0);
    assert_eq!(report["coverage"]["checks"][1]["finding_count"], 1);
}
