//! SARIF output adapter for CI and code review systems.
//!
//! SARIF v2.1.0 is an OASIS standard for static-analysis interchange. hyperdrc
//! findings are geometric rather than line-based, so the adapter keeps
//! URI-addressable artifacts and stores PCB coordinates in SARIF `properties`
//! instead of inventing source line numbers.

use std::collections::BTreeSet;

use serde_json::{Value, json};

use crate::report::{Report, ReviewError, Violation};

/// Schema locator advertised in the serialized log.
const SARIF_SCHEMA: &str = "https://json.schemastore.org/sarif-2.1.0.json";
/// SARIF log format version used by the adapter.
const SARIF_VERSION: &str = "2.1.0";

/// Build one SARIF run with active results in report order. Waived findings and
/// diagnostics contribute counts only. Execution success describes production of the
/// report. Inspect invocation coverage for uncertain or skipped checks.
///
/// Layer labels are copied verbatim into artifact locations. Callers needing
/// resolvable URIs must supply suitable labels. Coordinates are finite board
/// measurements in result properties. Reject nonfinite active geometry
/// before encoding. Paths and ring topology are caller responsibilities.
pub fn report_to_sarif(report: &Report) -> Result<Value, ReviewError> {
    let parts = report.parts();
    report.validate_active_geometry()?;
    Ok(json!({
        "$schema": SARIF_SCHEMA,
        "version": SARIF_VERSION,
        "runs": [{
            "tool": {
                "driver": {
                    "name": "hyperdrc",
                    "informationUri": "https://github.com/timschmidt/csgrs/tree/main/crates/hyperdrc",
                    "rules": rules(report),
                }
            },
            "invocations": [{
                "executionSuccessful": true,
                "properties": {
                    "violationCount": parts.violations.len(),
                    "waivedCount": parts.waived_violations.len(),
                    "diagnosticCount": parts.diagnostics.len(),
                    "coverage": parts.coverage,
                    "errorCount": report.summary().errors,
                    "warningCount": report.summary().warnings,
                }
            }],
            "artifacts": artifacts(report),
            "results": results(report),
        }]
    }))
}

/// Sort and deduplicate active and summarized check names. The fixed medium precision
/// tag is review metadata and conveys no geometric guarantee.
fn rules(report: &Report) -> Vec<Value> {
    let mut checks = report
        .parts()
        .violations
        .iter()
        .map(|violation| violation.check())
        .collect::<BTreeSet<_>>();
    checks.extend(
        report
            .summary()
            .checks
            .iter()
            .map(|summary| summary.check.as_str()),
    );

    checks
        .into_iter()
        .map(|check| {
            json!({
                "id": check,
                "name": check,
                "shortDescription": {
                    "text": format!("hyperdrc {check} finding")
                },
                "properties": {
                    "precision": "medium",
                    "tags": ["pcb", "drc", "dfm", "design-readiness"],
                }
            })
        })
        .collect()
}

/// List distinct nonempty file names, input paths and active layer labels in sorted
/// order.
fn artifacts(report: &Report) -> Vec<Value> {
    let mut uris = report
        .parts()
        .files
        .iter()
        .map(String::as_str)
        .collect::<BTreeSet<_>>();
    uris.extend(
        report
            .parts()
            .inputs
            .iter()
            .map(|input| input.path.as_str()),
    );
    for violation in &report.parts().violations {
        uris.extend(violation.layers().iter().map(String::as_str));
    }

    uris.into_iter()
        .filter(|uri| !uri.is_empty())
        .map(|uri| json!({ "location": { "uri": uri } }))
        .collect()
}

/// Emit one result for each active occurrence, retaining repeated IDs.
fn results(report: &Report) -> Vec<Value> {
    report.parts().violations.iter().map(result).collect()
}

/// Attach a primary artifact and all logical layers. Keep geometry and subjects in
/// properties. Use the display ID for the partial fingerprint and keep the
/// evidence digest separate. Neither key uniquely identifies an occurrence.
fn result(violation: &Violation) -> Value {
    json!({
        "ruleId": violation.check(),
        "level": violation.severity().label(),
        "message": {
            "text": violation_message(violation),
        },
        "locations": [{
            "physicalLocation": {
                "artifactLocation": {
                    "uri": primary_uri(violation),
                }
            },
            "logicalLocations": violation.layers().iter().map(|layer| {
                json!({
                    "name": layer,
                    "kind": "layer",
                })
            }).collect::<Vec<_>>(),
        }],
        "partialFingerprints": {
            "hyperdrcStableId": violation.id(),
        },
        "properties": {
            "hyperdrcId": violation.id(),
            "evidenceId": violation.evidence_id(),
            "subjects": violation.subjects(),
            "layers": violation.layers(),
            "islandIndex": violation.island_index(),
            "totalArea": violation.total_area(),
            "locations": violation.locations(),
            "polygons": violation.polygons(),
        }
    })
}

/// Prefer the supplied message, including an empty one, and otherwise join the check
/// and layers.
fn violation_message(violation: &Violation) -> String {
    violation.message().map(str::to_owned).unwrap_or_else(|| {
        format!(
            "{} on {}",
            violation.check(),
            violation.layers().join(" + ")
        )
    })
}

/// Use the first layer label as supplied or `hyperdrc` when there are no layers.
fn primary_uri(violation: &Violation) -> &str {
    violation
        .layers()
        .first()
        .map(String::as_str)
        .unwrap_or("hyperdrc")
}

/// Inspect the generated SARIF object for active results and execution metadata.
#[cfg(test)]
mod tests {
    use crate::io::{IoAdapter, IoRole, SourceRecord};
    use crate::report::{ReportParts, Severity, Violation};

    use super::report_to_sarif;

    /// Exercise physical and package findings, display and evidence identifiers and coordinate
    /// properties.
    #[test]
    fn sarif_report_contains_rules_results_and_geometry_properties() {
        let violations = vec![
            Violation::new(
                "minimum-copper-neck-width",
                Severity::Error,
                vec!["top.gbr".to_string()],
                Some(2),
                Vec::new(),
                vec![[1.2, 3.4]],
                Some("neck width is below rule".to_string()),
            ),
            Violation::new(
                "file-manifest-readiness",
                Severity::Warning,
                vec!["package:missing-bom".to_string()],
                None,
                Vec::new(),
                Vec::new(),
                None,
            ),
        ];
        let report = ReportParts {
            files: vec!["top.gbr".to_string()],
            inputs: vec![SourceRecord::new(
                IoAdapter::DirectFile,
                IoRole::GerberLayer,
                "top.gbr",
                Option::<&str>::None,
            )],
            waived_violations: vec![crate::report::review_fixture_finding(
                "waived",
                vec![],
                vec![],
            )],
            violations,
            ..Default::default()
        }
        .finish();

        let sarif = report_to_sarif(&report).unwrap();

        assert_eq!(sarif["version"], "2.1.0");
        assert_eq!(sarif["runs"][0]["tool"]["driver"]["name"], "hyperdrc");
        assert_eq!(sarif["runs"][0]["results"][0]["level"], "error");
        assert_eq!(
            sarif["runs"][0]["results"][0]["partialFingerprints"]["hyperdrcStableId"],
            report.parts().violations[0].id()
        );
        let result = &sarif["runs"][0]["results"][0];
        assert!(
            result["partialFingerprints"]
                .get("hyperdrcGeometryHash")
                .is_none()
        );
        assert!(result["properties"].get("geometryHash").is_none());
        assert_eq!(
            result["properties"]["hyperdrcId"],
            report.parts().violations[0].id()
        );
        assert_eq!(
            result["properties"]["evidenceId"],
            report.parts().violations[0].evidence_id()
        );
        assert_eq!(
            sarif["runs"][0]["results"][0]["properties"]["locations"][0][0],
            1.2
        );
        assert!(
            sarif["runs"][0]["tool"]["driver"]["rules"]
                .as_array()
                .unwrap()
                .iter()
                .any(|rule| rule["id"] == "file-manifest-readiness")
        );
    }

    /// Keep uncertainty independent of execution success and publish active evidence only.
    #[test]
    fn active_evidence_and_inconclusive_checks() {
        let report = crate::report::review_fixture();
        let sarif = report_to_sarif(&report).unwrap();
        let run = &sarif["runs"][0];
        assert_eq!(run["results"].as_array().unwrap().len(), 2);
        assert_eq!(
            run["invocations"][0]["properties"]["coverage"]["checks"][2]["reason"],
            "missing stackup"
        );
        assert_eq!(
            run["results"][0]["properties"]["evidenceId"],
            report.parts().violations[0].evidence_id()
        );
        assert_eq!(run["results"][0]["properties"]["subjects"][0]["id"], "N1");
    }
}
