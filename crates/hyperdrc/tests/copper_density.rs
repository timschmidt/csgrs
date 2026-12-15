//! Compare repeated KiCad copper flashes through both shipped review commands.

use serde_json::{Value, json};
use std::process::Command;

/// Two identical back flashes occupy a quarter of the full front layer.
/// The local and global checks must both see a four-to-one ratio.
#[test]
fn repeated_flashes_use_the_same_fill_in_both_reviews() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("layer.kicad_pcb");
    std::fs::write(
        &path,
        r#"(kicad_pcb
 (footprint fixture (at 0 0)
  (pad "1" smd rect (at 0 0) (size 4 4) (layers "F.Cu"))
  (pad "2" smd rect (at 0 0) (size 1 4) (layers "B.Cu"))
  (pad "3" smd rect (at 0 0) (size 1 4) (layers "B.Cu"))))
"#,
    )
    .unwrap();
    let output = Command::new(env!("CARGO_BIN_EXE_hyperdrc"))
        .current_dir(dir.path())
        .args([
            "--kicad-pcb",
            "layer.kicad_pcb",
            "--check",
            "copper-balance",
            "--check",
            "local-copper-density-readiness",
            "--max-copper-imbalance-ratio",
            "3",
            "--min-width",
            "0.04",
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
    assert_eq!(hits.len(), 2, "{hits:?}");
    for (check, area, locations) in [
        ("copper-balance-readiness", 0., None),
        (
            "local-copper-density-readiness",
            16.,
            Some(json!([[0., 0.]])),
        ),
    ] {
        let hit = hits.iter().find(|row| row["check"] == check).unwrap();
        assert_eq!(
            hit["layers"],
            json!(["layer.kicad_pcb:B.Cu", "layer.kicad_pcb:F.Cu"])
        );
        assert_eq!(hit["severity"], "warning");
        assert_eq!(hit["total_area"], area);
        assert_eq!(hit.get("locations"), locations.as_ref());
        assert!(hit["message"].as_str().unwrap().contains("4.000"));
    }
}
