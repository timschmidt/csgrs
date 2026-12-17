//! Verify tester evidence through file discovery and report diagnostics.

use super::package_diagnostics as package;
use crate::io;
use crate::report::{Diagnostic, Severity};

/// Require a unique warning from the requested handoff reader.
fn warning<'a>(rows: &'a [Diagnostic], code: &str) -> &'a Diagnostic {
    let code = format!("manufacturing-handoff::{code}");
    let mut matches = rows.iter().filter(|row| row.code == code);
    let row = matches
        .next()
        .unwrap_or_else(|| panic!("{code} missing in {rows:?}"));
    assert!(matches.next().is_none(), "{rows:?}");
    assert_eq!(row.severity, Severity::Warning);
    row
}

/// Check whole key/value fields so that one cannot match ten.
fn fields(row: &Diagnostic, expected: &str) {
    for field in expected.split_whitespace() {
        assert!(
            row.message.split_whitespace().any(|f| f == field),
            "{field} absent from {row:?}"
        );
    }
}

/// A recognized fixture filename must reach the same reader that selected it.
#[test]
fn inspection_evidence_fixture() {
    let rows = package("fixture.csv", "fixture pin,net,status\n1,GND,OK\n");
    fields(
        warning(&rows, "test-inspection-table-summary"),
        "rows=1 probe-column=true net-column=true pass-results=1",
    );
}

/// A tester XML file with no exchange hint must not supply IPC-2581 evidence.
#[test]
fn inspection_evidence_xml() {
    let rows = package("AOI.xml", "<report><part/></report>");
    assert_eq!(rows.len(), 2, "{rows:?}");
    assert!(
        warning(&rows, "test-inspection-present")
            .message
            .contains("AOI handoff")
    );
    warning(&rows, "test-inspection-summary");
}

/// Explicit scan suffixes beat incidental artwork and exchange strings.
#[test]
fn inspection_evidence_scan_names() {
    for name in [
        "board.SVF",
        "copper_gencad.svf",
        "ipc356.svf",
        "ipc2581.svf",
    ] {
        let rows = package(name, "state reset;");
        fields(
            warning(&rows, "boundary-scan-summary"),
            "commands=1 state=1",
        );
    }
}

/// A device description is a boundary-scan input, even without a chain hint.
#[test]
fn inspection_evidence_description() {
    let rows = package("outline.BSDL", "entity chip is\nend chip;");
    assert_eq!(rows.len(), 2, "{rows:?}");
    assert!(
        warning(&rows, "test-inspection-present")
            .message
            .starts_with("boundary-scan")
    );
}

/// Explicit tester reports stay separate from artwork despite package keywords.
#[test]
fn inspection_evidence_report_names() {
    for name in [
        "copper_ict.tsv",
        "outline_bon.csv",
        "silkscreen_test-point.log",
    ] {
        let rows = package(name, "probe,result\nTP1,FAIL");
        fields(
            warning(&rows, "test-inspection-table-summary"),
            "rows=1 fail-results=1",
        );
    }
}

/// Abbreviations inside ordinary words cannot steal another package role.
#[test]
fn inspection_evidence_abbreviations() {
    let root = tempfile::tempdir().unwrap();
    for name in [
        "carbon_bom.csv",
        "prediction_cpl.csv",
        "bonding.txt",
        "conflict.log",
        "panel_ICT.txt",
        "job_BON.log",
    ] {
        std::fs::write(root.path().join(name), "").unwrap();
    }
    let sidecars = io::discover_package_sidecars(&[root.path().to_owned()]).unwrap();
    assert_eq!(sidecars.bom_files.len(), 1, "{sidecars:?}");
    assert_eq!(sidecars.centroid_files.len(), 1);
    assert_eq!(sidecars.manufacturing_handoff_files.len(), 2);
}

/// Neither comment syntax hides the next command or executes commented text.
#[test]
fn inspection_evidence_scan_comments() {
    let rows = package(
        "boundary-scan.svf",
        "! heading\r\nSTATE RESET; // ignore ; TRST OFF;\r\nsir 8 ! note ; SDR 1;\r\n TDI(01); // tail\nRUNTEST 2 TCK;",
    );
    fields(
        warning(&rows, "boundary-scan-summary"),
        "commands=3 sir=1 sdr=0 state=1 runtest=1 trst=0 tdi=1",
    );
}

/// A scan statement's terminator is not a table separator.
#[test]
fn inspection_evidence_scan_only() {
    let rows = package("jtag.svf", "SIR 8 TDI (00);\nRUNTEST 2 TCK;");
    warning(&rows, "boundary-scan-summary");
    assert_eq!(rows.len(), 3, "{rows:?}");
}

/// Count scan header and trailer commands, including multiple statements per line.
#[test]
fn inspection_evidence_scan_vocabulary() {
    let rows = package(
        "jtag.svf",
        "FREQUENCY 1E6 HZ; ENDIR IDLE; ENDDR IDLE;\nHIR 1 TDI(0); HDR 1 TDI (1) TDO (1) MASK (1); TIR 0; TDR 0;\nPIOMAP (TDI TDO); PIO (HL);",
    );
    fields(
        warning(&rows, "boundary-scan-summary"),
        "commands=9 sir=0 sdr=0 tdi=2 tdo=1 masks=1",
    );
}

/// Only explicit arguments on recognized scan commands contribute evidence.
#[test]
fn inspection_evidence_scan_fields() {
    let rows = package(
        "jtag.svf",
        "OTHER TDI TDO MASK; STATE RESET; SDR 8 NOTDI(00) XTDO(FF) UNMASKED; SIR 1 TDI(1) MASK(0) SMASK(1);",
    );
    fields(
        warning(&rows, "boundary-scan-summary"),
        "commands=3 tdi=1 tdo=0 masks=1",
    );
}

/// Count complete statements only and locate a pending command at its start.
#[test]
fn inspection_evidence_missing_terminator() {
    let rows = package("jtag.svf", "TRST OFF;\n\n SDR 8\n TDI(00) ! ;");
    fields(
        warning(&rows, "boundary-scan-summary"),
        "commands=1 trst=1 sdr=0 tdi=0",
    );
    assert_eq!(warning(&rows, "boundary-scan-unterminated").line, Some(3));
}

/// Do not silently invent outcomes inside bypasses, negations or comments.
#[test]
fn inspection_evidence_result_labels() {
    let rows = package(
        "flying_probe.csv",
        "probe,result\n1,BYPASS\n2,not passed\n3,no error\n4,reopened\n5,shortlist\n6,PASS\n7,ok\n8,Failed\n9,OPEN\n10,Short\n11,FAIL: OPEN\n12,PASSED\n",
    );
    fields(
        warning(&rows, "test-inspection-table-summary"),
        "rows=12 pass-results=3 fail-results=2 open-results=2 short-results=1 other-results=5",
    );
}

/// Preserve empty leading and trailing cells before selecting the result.
#[test]
fn inspection_evidence_tab_edges() {
    let rows = package(
        "AOI.tsv",
        "\tnet\toutcome\t\n\tGND\tPASS\tFAIL\n\tVDD\tSHORT\t\n",
    );
    fields(
        warning(&rows, "test-inspection-table-summary"),
        "rows=2 columns=4 pass-results=1 fail-results=0 short-results=1",
    );
}

/// A comma and doubled quotes in a quoted label cannot override semicolons.
#[test]
fn inspection_evidence_header_delimiter() {
    let rows = package(
        "testpoint.csv",
        "\"probe, \"\"id\"\"\";signal;result\nTP1;VCC;error",
    );
    fields(
        warning(&rows, "test-inspection-table-summary"),
        "columns=3 probe-column=true net-column=true fail-results=1",
    );
}

/// One quoted field spans physical lines, even a hash-prefixed continuation.
#[test]
fn inspection_evidence_logical_rows() {
    let rows = package(
        "ict.csv",
        "\u{feff}# preface\r\nprobe,notes,status\r\n1,\"line one,\r\n# line two\r\nline three\",PASS\r\n# end\r\n2,\"\"\"ok\"\"\",OPEN",
    );
    fields(
        warning(&rows, "test-inspection-table-summary"),
        "rows=2 columns=3 pass-results=1 open-results=1",
    );
}

/// A second possible result column makes a single tally ambiguous.
#[test]
fn inspection_evidence_ambiguous_result() {
    invalid("# note\nprobe,Status,Inspection result\n1,pass,fail", 2);
}

/// A shifted value cannot establish a result for a ragged row.
#[test]
fn inspection_evidence_width() {
    invalid("net,result\nVDD,OK\nGND,PASS,FAIL\n", 3);
    invalid("net,result\nVDD", 2);
}

/// Invalid quotes suppress counts and retain the physical start line.
#[test]
fn inspection_evidence_quotes() {
    invalid("net,result\nVDD,\"PASS\nGND,FAIL\n", 2);
    invalid("net,result\nVDD,P\"AS\"S\n", 2);
    invalid("net,result\nVDD,\"PASS\"extra\n", 2);
}

/// Require a visible reason without publishing a successful tally.
fn invalid(text: &str, line: usize) {
    let rows = package("ict.csv", text);
    assert_eq!(
        warning(&rows, "test-inspection-table-invalid").line,
        Some(line)
    );
    assert!(!rows.iter().any(|row| row.code.ends_with("table-summary")));
}

/// A tab before a hash starts a second cell, even with an empty first cell.
#[test]
fn inspection_evidence_hash_cell() {
    let rows = package("ict.tsv", "probe\tnet\tresult\n\t#PWR\tPASS\n");
    fields(
        warning(&rows, "test-inspection-table-summary"),
        "rows=1 pass-results=1",
    );
}

/// An unfinished quoted header can hide every delimiter.
#[test]
fn inspection_evidence_header_quotes() {
    invalid("# source\n\"net,result\nVDD,OK\n", 2);
}

/// Preserve numbered equipment hints without accepting internal word fragments.
#[test]
fn inspection_evidence_equipment_numbers() {
    for name in ["panel_ICT1.tsv", "AOI007.csv", "bon2.log"] {
        let rows = package(name, "net,result\nGND,ok");
        fields(
            warning(&rows, "test-inspection-table-summary"),
            "rows=1 pass-results=1",
        );
    }
}

/// A test-point list in explicit IPC-D-356 text remains a netlist.
#[test]
fn inspection_evidence_netlist_priority() {
    let root = tempfile::tempdir().unwrap();
    let path = root.path().join("fixture_testpoints_ipc356.txt");
    std::fs::write(&path, "999\n").unwrap();
    let sidecars = io::discover_package_sidecars(&[root.path().to_owned()]).unwrap();
    assert_eq!(sidecars.ipc356_files.len(), 1, "{sidecars:?}");
    assert_eq!(sidecars.ipc356_files[0].path, path);
    assert!(sidecars.manufacturing_handoff_files.is_empty());
}

/// A tabular state report for a scan chain is not an SVF program.
#[test]
fn inspection_evidence_state_column() {
    let rows = package("jtag.txt", "State;Probe;Result\nidle;1;pass\n");
    fields(
        warning(&rows, "test-inspection-table-summary"),
        "rows=1 pass-results=1",
    );
    assert!(
        !rows
            .iter()
            .any(|r| r.code.ends_with("boundary-scan-summary"))
    );
}
