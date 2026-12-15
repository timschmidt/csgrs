//! Exercise incomplete fence and connectivity evidence through KiCad import and CLI coverage.

use std::process::Command;

/// The second feed requires a marker beyond binary64 range. Both surrounding
/// unprotected feeds still need warnings. The board must remain uncertain
/// even though the first finding is an ordinary warning.
#[test]
fn missing_fences_survive_an_unreportable_neighbor() {
    let directory = tempfile::tempdir().unwrap();
    let board = directory.path().join("feeds.kicad_pcb");
    std::fs::write(
        &board,
        r#"(kicad_pcb (net 1 RF_A) (net 2 RF_B) (net 3 RF_C)
    (footprint fixture (at 0 0)
        (pad "1" smd rect (at 2 0) (size 1 1) (layers "F.Cu") (net 1 RF_A))
        (pad "2" smd rect (at 1e400 0) (size 1 1) (layers "F.Cu") (net 2 RF_B))
        (pad "3" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 3 RF_C))))"#,
    )
    .unwrap();
    let check = "rf-via-fence-readiness";
    let hits = incomplete(&board, check);
    for (i, net, x) in [(0, "RF_A", 2.0), (2, "RF_C", 0.0)] {
        assert!(hits[i]["message"].as_str().unwrap().contains(net));
        assert_eq!(hits[i]["check"], check);
        assert_eq!(hits[i]["layers"], serde_json::json!(["F.Cu"]));
        assert_eq!(hits[i]["locations"], serde_json::json!([[x, 0.0]]));
    }
    assert!(
        hits[1]["message"]
            .as_str()
            .unwrap()
            .contains("point-report-projection")
    );
}

/// A failed marker on B leaves two complete island warnings, in net order.
#[test]
fn islands_survive_an_unreportable_net() {
    let directory = tempfile::tempdir().unwrap();
    let board = directory.path().join("islands.kicad_pcb");
    std::fs::write(
        &board,
        r#"(kicad_pcb (net 1 A) (net 2 B) (net 3 C)
    (footprint fixture (at 0 0)
        (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 A))
        (pad "2" smd rect (at 5 0) (size 1 1) (layers "F.Cu") (net 1 A))
        (pad "3" smd rect (at 0 2) (size 1 1) (layers "F.Cu") (net 2 B))
        (pad "4" smd rect (at 1e400 2) (size 1 1) (layers "F.Cu") (net 2 B))
        (pad "5" smd rect (at 0 4) (size 1 1) (layers "F.Cu") (net 3 C))
        (pad "6" smd rect (at 5 4) (size 1 1) (layers "F.Cu") (net 3 C))))"#,
    )
    .unwrap();
    let check = "same-net-island-readiness";
    let hits = incomplete(&board, check);
    for (i, net, y) in [(0, "net A ", 0.0), (2, "net C ", 4.0)] {
        assert_eq!(hits[i]["check"], check);
        assert!(hits[i]["message"].as_str().unwrap().contains(net));
        assert_eq!(hits[i]["layers"], serde_json::json!(["F.Cu"]));
        assert_eq!(hits[i]["locations"], serde_json::json!([[0., y], [5., y]]));
    }
    assert!(
        hits[1]["message"]
            .as_str()
            .unwrap()
            .contains("copper-feature-location")
    );
}

/// Require an uncertain receipt attributed to the middle failure,
/// preserving all three findings through JSON serialization.
fn incomplete(board: &std::path::Path, check: &str) -> Vec<serde_json::Value> {
    let output = Command::new(env!("CARGO_BIN_EXE_hyperdrc"))
        .arg("--kicad-pcb")
        .arg(board)
        .args(["--check", check, "--format", "json", "--allow-findings"])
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
    assert_eq!(checks[0]["status"], "uncertain");
    assert_eq!(checks[0]["finding_count"], 3);
    let hits = report["violations"].as_array().unwrap();
    assert_eq!(hits.len(), 3);
    assert_eq!(hits[1]["check"], "geometry-uncertainty");
    assert_eq!(hits[1]["layers"], serde_json::json!([board]));
    assert_eq!(checks[0]["reason"], hits[1]["message"]);
    hits.clone()
}
