//! Exercise incomplete testpoint evidence through KiCad import and CLI coverage.

use std::process::Command;

/// RESET requires a marker beyond binary64 range. Both surrounding
/// missing nets still need warnings. The board must remain uncertain
/// even though the first finding is an ordinary warning. The SQLite
/// report must preserve the same coverage and all three occurrences.
#[test]
fn missing_nets_survive_an_unreportable_neighbor() {
    let directory = tempfile::tempdir().unwrap();
    let board = directory.path().join("probes.kicad_pcb");
    std::fs::write(
        &board,
        r#"(kicad_pcb (net 1 VCC) (net 2 RESET) (net 3 GND)
    (footprint fixture (at 0 0)
        (pad "1" smd rect (at 2 0) (size 1 1) (layers "F.Cu") (net 1 VCC))
        (pad "2" smd rect (at 1e400 0) (size 1 1) (layers "F.Cu") (net 2 RESET))
        (pad "3" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 3 GND))))"#,
    )
    .unwrap();
    let check = "testpoint-coverage-readiness";
    let database = directory.path().join("review.sqlite");
    let output = Command::new(env!("CARGO_BIN_EXE_hyperdrc"))
        .arg("--kicad-pcb")
        .arg(&board)
        .arg("--sqlite-report")
        .arg(&database)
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
    for (i, net, x) in [(0, "GND", 0.0), (2, "VCC", 2.0)] {
        assert_eq!(hits[i]["check"], check);
        assert_eq!(hits[i]["layers"], serde_json::json!([net]));
        assert_eq!(hits[i]["locations"], serde_json::json!([[x, 0.0]]));
    }
    assert_eq!(hits[1]["check"], "geometry-uncertainty");
    assert_eq!(hits[1]["layers"], serde_json::json!([board]));
    assert_eq!(checks[0]["reason"], hits[1]["message"]);
    assert!(
        hits[1]["message"]
            .as_str()
            .unwrap()
            .contains("point-report-projection")
    );

    let db = rusqlite::Connection::open(database).unwrap();
    let coverage: String = db
        .query_row("SELECT coverage_json FROM run_summary", [], |r| r.get(0))
        .unwrap();
    assert_eq!(
        serde_json::from_str::<serde_json::Value>(&coverage).unwrap(),
        report["coverage"]
    );
    let ids = db
        .prepare("SELECT evidence_id FROM findings ORDER BY rowid")
        .unwrap()
        .query_map([], |r| r.get::<_, String>(0))
        .unwrap()
        .collect::<Result<Vec<_>, _>>()
        .unwrap();
    assert_eq!(ids.len(), 3);
    for (id, hit) in ids.iter().zip(hits) {
        assert_eq!(id, &hit["evidence_id"]);
    }
}
