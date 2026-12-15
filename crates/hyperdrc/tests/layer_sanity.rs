//! Exercise the grouped layer sanity command through KiCad loading and JSON.

use serde_json::{Value, json};
use std::process::Command;

/// Two front flashes have the same fill as one back flash. The inner
/// layer holds a threshold-size feature and a larger narrow strip.
#[test]
fn source_profiles_and_whole_layers_use_different_area_gates() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("layer.kicad_pcb");
    std::fs::write(
        &path,
        r#"(kicad_pcb
 (footprint fixture (at 0 0)
  (pad "1" smd rect (at 0 0) (size 2 2) (layers "F.Cu"))
  (pad "2" smd rect (at 0 0) (size 2 2) (layers "F.Cu"))
  (pad "3" smd rect (at 0 0) (size 2 2) (layers "B.Cu"))
  (pad "4" smd rect (at 5 0) (size 1 0.25) (layers "In1.Cu"))
  (pad "5" smd rect (at 9 0) (size 3 0.125) (layers "In1.Cu"))))
"#,
    )
    .unwrap();
    let output = Command::new(env!("CARGO_BIN_EXE_hyperdrc"))
        .current_dir(dir.path())
        .args([
            "--kicad-pcb",
            "layer.kicad_pcb",
            "--check",
            "layer-sanity",
            "--min-area",
            "0.25",
            "--min-width",
            "0.5",
            "--max-layer-area",
            "4",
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
    assert_eq!(report["coverage"]["checks"][0]["finding_count"], 4);
    let hits = report["violations"].as_array().unwrap();
    assert_eq!(hits.len(), 4);
    for (row, message, location, area) in [
        (&hits[0], "duplicate polygon island", 0., 0.),
        (&hits[1], "reportable feature area", 5., 0.25),
        (&hits[2], "minimum bounding dimension", 9., 0.375),
        (&hits[3], "duplicate geometry", 0., 4.),
    ] {
        assert_eq!(row["check"], "layer-sanity");
        assert_eq!(row["severity"], "warning");
        assert!(row["message"].as_str().unwrap().contains(message));
        assert_eq!(row["total_area"], area);
        assert_eq!(row["locations"], json!([[location, 0.]]));
    }
    assert_eq!(
        hits[3]["layers"],
        json!(["layer.kicad_pcb:B.Cu", "layer.kicad_pcb:F.Cu"])
    );
}
