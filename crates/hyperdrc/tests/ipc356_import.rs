//! Exercise file units and board axes through the real CLI check plan.

use serde_json::{Value, json};
use std::process::{Command, Output};

/// The source board has a nonzero auxiliary origin and pads on both faces.
const BOARD: &str = include_str!("fixtures/ipc356/offset.kicad_pcb");
/// Unedited output of KiCad 9.0.2's `pcb export ipcd356` for BOARD.
const NETS: &str = include_str!("fixtures/ipc356/offset.d356");

/// Run the selected checks with distinct paths so each supplied document
/// retains its own unit declaration. Allow findings but retain process errors.
fn run(boards: &[&str], files: &[&str]) -> Output {
    let dir = tempfile::tempdir().unwrap();
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_hyperdrc"));
    for (flag, inputs, ext) in [
        ("--kicad-pcb", boards, "kicad_pcb"),
        ("--ipc356", files, "d356"),
    ] {
        for (i, text) in inputs.iter().enumerate() {
            let path = dir.path().join(format!("input{i}.{ext}"));
            std::fs::write(&path, text).unwrap();
            cmd.arg(flag).arg(path);
        }
    }
    cmd.args([
        "--check",
        "ipc356-coverage",
        "--check",
        "ipc356-drill-diameter",
        "--format",
        "json",
        "--allow-findings",
    ])
    .output()
    .unwrap()
}

/// Require both checks to execute on cleanly parsed input.
fn findings(boards: &[&str], files: &[&str]) -> Vec<Value> {
    let result = run(boards, files);
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    let report: Value = serde_json::from_slice(&result.stdout).unwrap();
    assert!(report.get("diagnostics").is_none(), "{report}");
    let checks = report["coverage"]["checks"].as_array().unwrap();
    assert_eq!(checks.len(), 2);
    for check in checks {
        assert!(
            matches!(check["status"].as_str(), Some("passed" | "failed")),
            "{report}"
        );
    }
    report["violations"].as_array().unwrap().clone()
}

/// Invert the export axes only on declared records. The deleted pad is
/// neither at the origin nor at its file coordinates.
#[test]
fn missing_pad_uses_board_axes_and_keeps_legacy_rows_in_place() {
    let loose = "327 /D99 D1 3 X0.0Y0.0\n";
    assert_eq!(findings(&[BOARD], &[loose, NETS]), Vec::<Value>::new());
    let cut = BOARD
        .lines()
        .filter(|line| !line.contains("(pad \"2\""))
        .collect::<Vec<_>>()
        .join("\n");
    let issues = findings(&[&cut], &[NETS, loose]);
    assert_eq!(issues.len(), 1, "{issues:?}");
    assert_eq!(issues[0]["check"], "ipc356-coverage");
    assert_eq!(issues[0]["locations"], json!([[2.54, -5.08]]));
    assert_eq!(issues[0]["layers"], json!(["X1Y2"]));
    assert!(issues[0]["message"].as_str().unwrap().contains("D1.2"));
}

/// The plated hole supplies the drill measurement, independent of pad size.
#[test]
fn mismatch_uses_the_drill_at_the_registered_center() {
    let issues = findings(&[BOARD], &[&NETS.replace("D0500P", "D0400P")]);
    assert_eq!(issues.len(), 1, "{issues:?}");
    assert_eq!(issues[0]["check"], "ipc356-drill-diameter");
    assert_eq!(issues[0]["locations"], json!([[25.4, 12.7], [25.4, 12.7]]));
    assert_eq!(issues[0]["layers"], json!(["GND"]));
}

/// No origin means zero. A second board must not inherit the first origin.
#[test]
fn each_board_uses_its_own_origin() {
    let second = BOARD.replace("(aux_axis_origin 2.54 5.08)", "");
    let issues = findings(&[BOARD, &second], &[NETS]);
    // The unnamed point lands on pad 2. Coverage checks proximity alone.
    assert_eq!(issues.len(), 4, "{issues:?}");
    for (issue, (net, x, y)) in issues.iter().zip([
        ("GND", 5.08, 5.08),
        ("GND", 22.86, 7.62),
        ("X1Y2", 0., -10.16),
        ("D99", -2.54, -5.08),
    ]) {
        assert_eq!(issue["check"], "ipc356-coverage");
        assert_eq!(issue["layers"], json!([net]));
        assert_eq!(issue["locations"], json!([[x, y]]));
    }
}

/// A bad auxiliary origin prevents publication only when the check needs it.
#[test]
fn malformed_or_ambiguous_origin_fails_before_annotation() {
    for origin in [
        "(aux_axis_origin bad 5.08)",
        "(aux_axis_origin 2.54 5.08 0)",
        "(aux_axis_origin 0 0)(aux_axis_origin 1 2)",
    ] {
        let board = BOARD.replace("(aux_axis_origin 2.54 5.08)", origin);
        let result = run(&[&board], &[NETS]);
        assert!(!result.status.success());
        assert!(String::from_utf8_lossy(&result.stderr).contains("aux_axis_origin"));
        assert!(result.stdout.is_empty());
        assert!(
            run(&[&board], &["317 /GND D1 1 X25.4Y12.7D1.27\n"])
                .status
                .success()
        );
    }
}

/// Refused units must not produce an apparently successful comparison
/// with zero failures. Each diagnostic names its original record.
#[test]
fn unsupported_scale_leaves_no_applicable_board_measurements() {
    let result = run(&[BOARD], &[&NETS.replace("CUST 0", "CUST 1")]);
    assert!(result.status.success());
    let report: Value = serde_json::from_slice(&result.stdout).unwrap();
    let issues = report["diagnostics"].as_array().unwrap();
    assert_eq!(issues.len(), 5);
    for (line, issue) in (4..=8).zip(issues) {
        assert_eq!(issue["line"], line);
        assert_eq!(issue["code"], "ipc356::unsupported-units");
    }
    assert_eq!(report["violation_count"], 0);
    let checks = report["coverage"]["checks"].as_array().unwrap();
    assert_eq!(checks.len(), 2);
    assert!(checks.iter().all(|c| c["status"] == "not_applicable"));
}

/// File labels that differ only by encoded whitespace must stay
/// distinct through the CLI, native overlap check and review companion.
#[test]
fn decoded_labels_reach_overlap_and_review() {
    let dir = tempfile::tempdir().unwrap();
    for file in ["board.gtl", "board.gbl"] {
        std::fs::write(
            dir.path().join(file),
            "%FSLAX46Y46*%\n%MOMM*%\n%ADD10R,1X1*%\nD10*\nX000000Y000000D03*\nM02*\n",
        )
        .unwrap();
    }
    std::fs::write(
        dir.path().join("names.ipc"),
        "327 /A X0Y0\n327 /HYPERHEX_2041 X0Y0\n",
    )
    .unwrap();
    let result = Command::new(env!("CARGO_BIN_EXE_hyperdrc"))
        .current_dir(dir.path())
        .args([
            "board.gtl",
            "board.gbl",
            "--pair",
            "0:1",
            "--check",
            "copper-overlap",
            "--ipc356",
            "names.ipc",
            "--ipc356-review-output",
            "review.txt",
            "--format",
            "json",
            "--allow-findings",
        ])
        .output()
        .unwrap();
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    let report: Value = serde_json::from_slice(&result.stdout).unwrap();
    assert_eq!(report["violation_count"], 1);
    let hit = &report["violations"][0];
    assert_eq!(hit["check"], "copper-overlap");
    assert_eq!(hit["severity"], "error");
    assert!(hit["message"].as_str().unwrap().contains("mixed IPC-D-356"));
    let review = std::fs::read_to_string(dir.path().join("review.txt")).unwrap();
    for token in [
        "C NET HYPERHEX_2041 POINTS=1 ",
        "C NET A POINTS=1 ",
        "C DIFF_SUMMARY ACTIVE_RELEVANT=1 ",
        "CHECK=copper-overlap",
    ] {
        assert!(review.contains(token), "{review}");
    }
}
