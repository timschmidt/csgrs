//! JSON Lines report sink for append-friendly CI and manufacturing analytics.
//!
//! The normal JSON report is best for humans and one-shot integrations. JSON
//! Lines keeps one self-contained object per line, which makes it easier to
//! append many board runs into a log, stream through command-line tools, or load
//! into data warehouses without holding a full corpus in memory.

use anyhow::Result;
use serde_json::{Value, json};

use crate::report::{Report, Violation};

/// Serialize the run header, inputs, diagnostics, active findings and waived
/// findings, in that order. Preserve order within each collection and end
/// every record with a newline. Builds the entire string in memory and
/// rejects nonfinite geometry before serialization. The header includes ordered
/// check coverage even when no findings were emitted.
pub fn report_to_jsonl(report: &Report) -> Result<String> {
    let parts = report.parts();
    report.validate_export_geometry()?;
    let mut lines = Vec::with_capacity(
        1 + parts.inputs.len()
            + parts.diagnostics.len()
            + parts.violations.len()
            + parts.waived_violations.len(),
    );
    lines.push(serde_json::to_string(&run_record(report))?);
    for input in &parts.inputs {
        lines.push(serde_json::to_string(&json!({
            "kind": "input",
            "input": input,
        }))?);
    }
    for diagnostic in &parts.diagnostics {
        lines.push(serde_json::to_string(&json!({
            "kind": "diagnostic",
            "diagnostic": diagnostic,
        }))?);
    }
    for violation in &parts.violations {
        lines.push(serde_json::to_string(&violation_record(violation, false))?);
    }
    for violation in &parts.waived_violations {
        lines.push(serde_json::to_string(&violation_record(violation, true))?);
    }

    Ok(format!("{}\n", lines.join("\n")))
}

/// Copy the report file list, check coverage and stored summary counts into the initial run row.
fn run_record(report: &Report) -> Value {
    let parts = report.parts();
    json!({
        "kind": "run",
        "files": parts.files,
        "coverage": parts.coverage,
        "violation_count": parts.violations.len(),
        "waived_count": parts.waived_violations.len(),
        "summary": report.summary(),
    })
}

/// Keep the display ID and evidence digest inside the complete finding.
/// Waiver state belongs to the occurrence and lives alongside the finding.
fn violation_record(violation: &Violation, waived: bool) -> Value {
    json!({
        "kind": "violation",
        "waived": waived,
        "violation": violation,
    })
}

#[cfg(test)]
/// Decode individual lines to verify the public record layout.
mod tests {
    use serde_json::Value;

    use crate::io::{IoAdapter, IoRole, SourceRecord};
    use crate::report::{Diagnostic, ReportParts, Severity, Violation};

    use super::report_to_jsonl;

    #[test]
    /// Check section order, native diagnostic line, waiver flags, finding identities and the active location through JSON decoding.
    fn jsonl_report_emits_run_input_and_violation_records() {
        let violations = vec![Violation::new(
            "board-edge-clearance",
            Severity::Error,
            vec!["top.gbr".to_string()],
            None,
            Vec::new(),
            vec![[4.0, 5.0]],
            Some("copper is too close to outline".to_string()),
        )];
        let waived = vec![Violation::new(
            "silkscreen-clearance",
            Severity::Warning,
            vec!["top.gbr".to_string()],
            None,
            Vec::new(),
            vec![[1.0, 2.0]],
            Some("accepted".to_string()),
        )];
        let report = ReportParts {
            files: vec!["top.gbr".to_string()],
            inputs: vec![SourceRecord::new(
                IoAdapter::DirectFile,
                IoRole::GerberLayer,
                "top.gbr",
                Option::<&str>::None,
            )],
            diagnostics: vec![Diagnostic {
                source: "top.gbr".to_string(),
                line: Some(7),
                severity: Severity::Warning,
                code: "parser::sample".to_string(),
                message: "sample parser warning".to_string(),
            }],
            waived_violations: waived,
            violations,
            ..Default::default()
        }
        .finish();

        let jsonl = report_to_jsonl(&report).unwrap();
        let records = jsonl
            .lines()
            .map(|line| serde_json::from_str::<Value>(line).unwrap())
            .collect::<Vec<_>>();

        assert_eq!(records.len(), 5);
        assert_eq!(records[0]["kind"], "run");
        assert_eq!(records[1]["kind"], "input");
        assert_eq!(records[2]["kind"], "diagnostic");
        assert_eq!(records[2]["diagnostic"]["line"], 7);
        assert_eq!(records[3]["kind"], "violation");
        assert_eq!(records[3]["waived"], false);
        assert!(records[3].get("geometry_hash").is_none());
        assert_eq!(
            records[3]["violation"]["id"],
            report.parts().violations[0].id()
        );
        assert_eq!(
            records[3]["violation"]["evidence_id"],
            report.parts().violations[0].evidence_id()
        );
        assert_eq!(records[3]["violation"]["locations"][0][0], 4.0);
        assert_eq!(records[4]["kind"], "violation");
        assert_eq!(records[4]["waived"], true);
        assert!(records[4].get("geometry_hash").is_none());
        assert_eq!(
            records[4]["violation"]["id"],
            report.parts().waived_violations[0].id()
        );
        assert_eq!(
            records[4]["violation"]["evidence_id"],
            report.parts().waived_violations[0].evidence_id()
        );
    }

    /// Keep coverage in the header and reject geometry that JSON would silently null.
    #[test]
    fn review_header_preserves_uncertainty() {
        let report = crate::report::review_fixture();
        let lines = report_to_jsonl(&report).unwrap();
        let header: Value = serde_json::from_str(lines.lines().next().unwrap()).unwrap();
        assert_eq!(header["coverage"]["checks"][2]["reason"], "missing stackup");
        let overflow = [f64::MAX; 2].map(|area| crate::report::ViolationPolygon {
            area,
            exterior: vec![],
            holes: vec![],
        });
        let mut parts = report.into_parts();
        parts.violations[0] =
            crate::report::review_fixture_finding("first", overflow.into(), vec![[2., 3.]]);
        let report = parts.finish();
        assert_eq!(report.parts().violations[0].total_area(), f64::INFINITY);
        assert!(report_to_jsonl(&report).is_err());
    }
}
