//! Check JSON reports through the application dispatchers and file readers.

use super::{PackageInputs, package_inputs, parser_diagnostics};
use crate::conversion::ConversionOutput;
use crate::io;
use crate::report::{Diagnostic, Severity};
use std::path::PathBuf;

/// Supply the same expected report path as a KiCad conversion. Keep the
/// empty-directory warning separate from report diagnostics.
fn drc(text: Option<&str>) -> Vec<Diagnostic> {
    let root = tempfile::tempdir().unwrap();
    let path = root.path().join("kicad_drc.json");
    if let Some(text) = text {
        std::fs::write(&path, text).unwrap();
    }
    let output = ConversionOutput {
        source_dir: PathBuf::from("board.kicad_pcb"),
        gerber_dir: root.path().to_owned(),
        drc_report: Some(path.clone()),
        input_hash: "sample".into(),
        steps: vec![],
        version: None,
        output_manifest: vec![],
    };
    let mut rows = parser_diagnostics(&[], &[], &[], &[output], &PackageInputs::default());
    rows.retain(|row| row.code.starts_with("kicad-drc::"));
    assert!(
        rows.iter()
            .all(|row| row.source == path.display().to_string())
    );
    rows
}

/// Exercise ordinary package discovery independently of a live converter.
fn package(name: &str, text: &str) -> Vec<Diagnostic> {
    use clap::Parser;
    let root = tempfile::tempdir().unwrap();
    let path = root.path().join(name);
    std::fs::write(&path, text).unwrap();
    let sidecars = io::discover_package_sidecars(&[root.path().to_owned()]).unwrap();
    assert_eq!(
        sidecars.manufacturing_handoff_files.len(),
        1,
        "{sidecars:?}"
    );
    let inputs = package_inputs(&crate::cli::Cli::parse_from(["hyperdrc"]), sidecars);
    let rows = parser_diagnostics(&[], &[], &[], &[], &inputs);
    assert!(
        rows.iter()
            .all(|row| row.source == path.display().to_string()),
        "{rows:?}"
    );
    rows
}

/// Compare one warning or error with no hidden extra rows.
fn single(rows: &[Diagnostic], code: &str, severity: Severity) {
    assert_eq!(rows.len(), 1, "{rows:?}");
    assert_eq!(rows[0].code, code);
    assert_eq!(rows[0].severity, severity);
}

/// Reduced from KiCad's report for the offset fixture. Affected items
/// and ignored checks describe context, not additional violations.
#[test]
fn kicad_evidence_drc_sections() {
    let rows = drc(Some(
        r#"{
        "ignored_checks":[{"key":"holes","description":"Disabled check"}],
        "violations":[
          {"type":"via_dangling","severity":"warning","description":"Dangling",
           "items":[{"description":"Via [GND]","uuid":"abc"}]},
          {"type":"invalid_outline","severity":"error","description":"Outline","items":[{"description":"PCB"}]}],
        "unconnected_items":[
          {"type":"unconnected_items","severity":"error","description":"Missing connection",
           "items":[{"description":"Via [GND]"},{"description":"PTH pad 1"}]}],
        "schematic_parity":[{"type":"mismatch","severity":"warning","description":"Parity"}]
    }"#,
    ));
    assert_eq!(rows.len(), 4, "{rows:?}");
    for (kind, line, severity, detail) in [
        ("via-dangling", 4, Severity::Warning, "Via [GND]"),
        ("invalid-outline", 6, Severity::Error, "PCB"),
        ("unconnected-items", 8, Severity::Error, "PTH pad 1"),
        ("mismatch", 10, Severity::Warning, "Parity"),
    ] {
        let row = rows
            .iter()
            .find(|r| r.code == format!("kicad-drc::{kind}"))
            .unwrap();
        assert_eq!(row.severity, severity);
        assert_eq!(row.line, Some(line));
        assert!(row.message.contains(detail), "{row:?}");
    }
}

/// An explicit exclusion remains visible with the original severity and reason.
#[test]
fn kicad_evidence_drc_exclusion() {
    let rows = drc(Some(
        r#"{"violations":[{"type":"short","severity":"error","description":"Bridge","excluded":true,"comment":"Reviewed"}]}"#,
    ));
    single(&rows, "kicad-drc::short", Severity::Warning);
    for field in ["Bridge", "excluded", "error", "Reviewed"] {
        assert!(rows[0].message.contains(field), "{rows:?}");
    }
}

/// Legacy flat arrays keep their aliases. Unknown strings must not
/// downgrade an error just because they include a warning substring.
#[test]
fn kicad_evidence_drc_severity() {
    let rows = drc(Some(
        r#"[{"rule":"A B","severity":"not-a-warning","text":"first"},
        {"id":"C","level":" Warn ","title":"last"}]"#,
    ));
    assert_eq!(rows.len(), 2);
    assert_eq!(rows[0].code, "kicad-drc::a-b");
    assert_eq!(rows[0].severity, Severity::Error);
    assert_eq!(rows[1].severity, Severity::Warning);
    assert_eq!(rows[1].line, Some(2));
}

/// Malformed entries do not hide a good sibling or appear to be an empty array.
#[test]
fn kicad_evidence_drc_bad_entry() {
    let rows = drc(Some(
        r#"{"violations":[null,{"description":" "},{"description":"good","code":"gap"}]}"#,
    ));
    assert_eq!(
        rows.iter()
            .filter(|r| r.code == "kicad-drc::report-invalid-entry")
            .count(),
        2,
        "{rows:?}"
    );
    assert_eq!(
        rows.iter().filter(|r| r.code == "kicad-drc::gap").count(),
        1
    );
}

/// Missing, unrecognized and structurally invalid reports remain
/// distinguishable from a supported collection with no entries.
#[test]
fn kicad_evidence_drc_shape() {
    single(
        &drc(None),
        "kicad-drc::report-unreadable",
        Severity::Warning,
    );
    for text in [
        "null",
        "{}",
        r#"{"violations":{"description":"bad"}}"#,
        r#"{"metadata":{"description":"irrelevant"}}"#,
    ] {
        single(
            &drc(Some(text)),
            "kicad-drc::report-invalid-structure",
            Severity::Warning,
        );
    }
    assert!(
        drc(Some(
            r#"{"violations":[],"ignored_checks":[{"description":"Off"}]}"#
        ))
        .is_empty()
    );
}

/// Reject repeated decoded keys even in a nested rule. Syntax errors
/// carry the file-relative one-based line from the JSON reader.
#[test]
fn kicad_evidence_drc_json() {
    let rows = drc(Some(
        r#"{"violations":[{"description":"one","descr\u0069ption":"two"}]}"#,
    ));
    single(&rows, "kicad-drc::report-malformed-json", Severity::Warning);
    assert!(rows[0].message.contains("duplicate JSON key"));
    let rows = drc(Some("{\n\"violations\": [\n!] }"));
    single(&rows, "kicad-drc::report-malformed-json", Severity::Warning);
    assert_eq!(rows[0].line, Some(3));
}

/// The converter's canonical JSON filename also works in a later package review.
#[test]
fn kicad_evidence_drc_rediscovery() {
    let rows = package(
        "KICAD_DRC.JSON",
        r#"{"violations":[{"description":"d","type":"x","severity":"warning"}]}"#,
    );
    single(&rows, "kicad-drc::x", Severity::Warning);
}

/// Count only direct Boolean fields of zone entries under the zones key.
#[test]
fn kicad_evidence_zone_scope() {
    let rows = package(
        "statistics.json",
        r#"{
        "filled":true,"settings":{"filled":false},
        "zones":[{"filled":true,"nested":{"filled":false}},{"filled":false},{"filled":1}],
        "Layer_Count":2,"tracks":4,"Via-Count":1}"#,
    );
    assert_eq!(rows.len(), 2);
    assert!(
        rows[1].message.contains(
            "layer-values=1, track-values=1, via-values=1, zone-arrays=1, filled-zone-values=2"
        ),
        "{rows:?}"
    );
}

/// Inspect numeric tokens without rounding or limiting the exponent to f64.
/// Integer evidence counts fields, never the represented number of objects.
#[test]
fn kicad_evidence_statistics_numbers() {
    let rows = package(
        "statistics.json",
        r#"{"layers":18446744073709551616,"tracks":1e5000,"vias":-1,"size":1.0,"tag":"1"}"#,
    );
    assert_eq!(rows.len(), 2, "{rows:?}");
    assert!(rows[1].message.contains("numbers=4, strings=1"));
    assert!(
        rows[1]
            .message
            .contains("layer-values=1, track-values=0, via-values=0")
    );
}

/// Reject ambiguous statistics and preserve malformed document locations.
#[test]
fn kicad_evidence_statistics_json() {
    let rows = package(
        "statistics.json",
        r#"{"board":{"tracks":5,"trac\u006bs":6}}"#,
    );
    single(
        &rows,
        "manufacturing-handoff::kicad-statistics-invalid",
        Severity::Warning,
    );
    assert!(rows[0].message.contains("duplicate JSON key"));
    let rows = package("statistics.json", "{\n\"tracks\": !}");
    single(
        &rows,
        "manufacturing-handoff::kicad-statistics-invalid",
        Severity::Warning,
    );
    assert_eq!(rows[0].line, Some(2));
}

/// A scalar is JSON but cannot supply a statistics document.
#[test]
fn kicad_evidence_statistics_shape() {
    for text in ["null", "false", "42", r#""board""#] {
        single(
            &package("statistics.json", text),
            "manufacturing-handoff::kicad-statistics-invalid",
            Severity::Warning,
        );
    }
}

/// Board names exported with a statistics suffix can contain other
/// role hints. The report must reach the statistics reader.
#[test]
fn kicad_evidence_statistics_routing() {
    for name in [
        "copper_statistics.json",
        "carbon_statistics.json",
        "IPC356_STATISTICS.JSON",
        "ipc2581_statistics.json",
    ] {
        let rows = package(name, r#"{"layers":2}"#);
        assert_eq!(rows.len(), 2, "{rows:?}");
        assert_eq!(
            rows[1].code,
            "manufacturing-handoff::kicad-statistics-summary"
        );
    }
}

/// All JSON consumers must reject unpaired surrogates even in metadata
/// outside the projection. Paired surrogate escapes remain valid.
#[test]
fn kicad_evidence_unicode_reports() {
    let rows = package("statistics.json", r#"{"metadata":"\ud800"}"#);
    single(
        &rows,
        "manufacturing-handoff::kicad-statistics-invalid",
        Severity::Warning,
    );
    let rows = drc(Some(r#"{"violations":[],"other":"\udfff"}"#));
    single(&rows, "kicad-drc::report-malformed-json", Severity::Warning);
    let rows = drc(Some(r#"[{"description":"\ud83d\ude80"}]"#));
    assert_eq!(rows[0].message, "🚀");
}

/// Check the shared parser before a table or glTF projection can discard
/// an invalid escaped string. No number needs conversion for this check.
#[test]
fn kicad_evidence_unicode_projections() {
    let text = r#"{"meshes":[],"metadata":"\ud800","rows":[{"Ref":"R1"}]}"#;
    let rows = package("board.gltf", text);
    assert!(
        rows.iter()
            .any(|row| row.code == "manufacturing-handoff::gltf-invalid-json"),
        "{rows:?}"
    );
    assert!(super::load_json_table_text(text.as_bytes()).is_err());
    assert!(
        super::load_json_table_text(br#"{"metadata":"\ud83d\ude80","rows":[{"Ref":"R1"}]}"#)
            .is_ok()
    );
}

/// A path component that is a regular file is a lookup failure on Unix,
/// distinct from an absent destination.
#[test]
#[cfg(unix)]
fn kicad_evidence_output_metadata() {
    let root = tempfile::tempdir().unwrap();
    let file = root.path().join("not-a-directory");
    std::fs::write(&file, b"").unwrap();
    let mut output = ConversionOutput {
        source_dir: PathBuf::from("board"),
        gerber_dir: file.join("child"),
        drc_report: None,
        input_hash: "sample".into(),
        steps: vec![],
        version: None,
        output_manifest: vec![],
    };
    single(
        &super::converter_output_diagnostics(&output),
        "converter::output-dir-unreadable",
        Severity::Warning,
    );
    output.gerber_dir = root.path().join("missing");
    single(
        &super::converter_output_diagnostics(&output),
        "converter::output-dir-missing",
        Severity::Warning,
    );
}
