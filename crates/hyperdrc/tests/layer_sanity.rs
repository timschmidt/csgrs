//! Exercise the grouped layer sanity command through KiCad and Gerber loading and JSON.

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

/// An out-of-grid finding must fail before opening the requested artifact,
/// even when the CLI permits active findings. Retry on a representable board.
#[test]
fn gerber_range_failure_preserves_the_previous_file() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("markers.gbr");
    std::fs::write(&path, "previous").unwrap();
    let render = |x: &str| {
        std::fs::write(
            dir.path().join("review.kicad_pcb"),
            format!(
                r#"(kicad_pcb (footprint fixture (at 0 0)
                (pad "1" smd rect (at {x} 0.25) (size 1 0.25) (layers "F.Cu"))))"#
            ),
        )
        .unwrap();
        Command::new(env!("CARGO_BIN_EXE_hyperdrc"))
            .current_dir(dir.path())
            .args([
                "--kicad-pcb",
                "review.kicad_pcb",
                "--check",
                "layer-sanity",
                "--min-area",
                "0.25",
                "--min-width",
                "0.5",
                "--allow-findings",
                "--gerber-overlay",
                "markers.gbr",
            ])
            .output()
            .unwrap()
    };
    let rejected = render("10001");
    assert!(!rejected.status.success());
    assert!(String::from_utf8_lossy(&rejected.stderr).contains("Gerber 4.6 cannot represent"));
    assert_eq!(std::fs::read_to_string(&path).unwrap(), "previous");
    let retry = render("0.125");
    assert!(retry.status.success());
    let text = std::fs::read_to_string(&path).unwrap();
    assert!(text.contains("X125000Y250000D03*"));
    assert!(text.ends_with("M02*\n"));
}

/// Closing a triangular region requires no aperture. An ordinary stroke after
/// the same region still fails in the geometry loader before reporting.
#[test]
fn region_edges_do_not_emit_missing_aperture_warnings() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("triangle.gbr");
    let render = |extra: &str| {
        std::fs::write(&path,format!("%MOMM*%\n%FSLAX46Y46*%\nG01*\nG36*\nX0Y0D02*\nX1000000Y0D01*\nX1000000Y1000000D01*\nX0Y0D01*\nG37*\n{extra}M02*\n")).unwrap();
        Command::new(env!("CARGO_BIN_EXE_hyperdrc"))
            .current_dir(dir.path())
            .arg(&path)
            .args([
                "--check",
                "layer-sanity",
                "--format",
                "json",
                "--allow-findings",
            ])
            .output()
            .unwrap()
    };
    let triangle = render("");
    assert!(
        triangle.status.success(),
        "{}",
        String::from_utf8_lossy(&triangle.stderr)
    );
    let report: Value = serde_json::from_slice(&triangle.stdout).unwrap();
    assert_eq!(report["violation_count"], 0);
    assert!(report.get("diagnostics").is_none_or(|d| d == &json!([])));
    let stroke = render("X2000000Y0D01*\n");
    assert!(!stroke.status.success());
    assert!(
        String::from_utf8_lossy(&stroke.stderr)
            .contains("Gerber interpolation has no selected aperture")
    );
}
