//! Readiness of parsed round drill hits. Keep parser warnings and failed
//! STRICT decisions separate from heuristic release findings. Hole identity
//! uses native millimeters, never a display projection.

use super::measurements::try_sort_by;
use crate::excellon::{
    ExcellonIssueKind, ExcellonPlatingIntent, ExcellonReport, infer_excellon_plating_intent,
};
use crate::kicad::DrillFeature;
use crate::report::{Severity, Violation};
use crate::{PcbGeometryUncertainty, Scalar};
use std::cmp::Ordering;
use std::collections::BTreeMap;

/// Return a warning for each parser issue and for an empty hit list.
/// Inspect positive diameters for extreme values when at least four are
/// present. A required but undecided comparison adds geometry uncertainty.
/// This does not reconstruct routed geometry or validate file completeness.
pub fn excellon_readiness(report: &ExcellonReport) -> Vec<Violation> {
    let mut violations = Vec::new();
    let layer = format!("excellon:{}", report.source);

    for issue in &report.issues {
        violations.push(Violation::new(
            "excellon-readiness",
            excellon_issue_severity(&issue.kind),
            vec![layer.clone()],
            None,
            Vec::new(),
            Vec::new(),
            Some(issue.message()),
        ));
    }

    if report.drills.is_empty() {
        violations.push(Violation::new(
            "excellon-readiness",
            Severity::Warning,
            vec![layer],
            None,
            Vec::new(),
            Vec::new(),
            Some("no drill hits were parsed from this Excellon file".to_string()),
        ));
    }
    if report.drills.len() >= 4
        && let Some(Some(finding)) = crate::checks::geometry_result_for_check(
            crate::operations::evaluate("drill-diameter-outliers", Some(&report.source), || {
                drill_diameter_outliers(report)
            }),
            "excellon-readiness",
            &[&report.source],
            &mut violations,
        )
    {
        violations.push(finding);
    }

    log::trace!(
        "excellon readiness: source={} drills={} parser_issues={} violations={}",
        report.source,
        report.drills.len(),
        report.issues.len(),
        violations.len()
    );

    violations
}

/// Include single-file findings, compare declarations to the first
/// declared unit and inspect recovered hits across files. A duplicate
/// requires matching declared units and equal multisets of center,
/// diameter and plating. A plating conflict requires the same positive
/// hole in files with opposite filename intent. These statements apply
/// to parsed hits only, including partial files. Net labels are ignored.
///
/// An unresolved STRICT order produces a geometry uncertainty finding.
/// Independently comparable rational files are retried after a symbolic
/// comparison fails. Whole-batch sorting needs linear auxiliary storage
/// and O(n log n) comparisons for n hits, excluding scalar costs.
pub fn excellon_batch_readiness(reports: &[ExcellonReport]) -> Vec<Violation> {
    let mut violations = Vec::new();
    let mut expected_unit: Option<(String, crate::excellon::ExcellonUnits)> = None;
    let mut has_missing_unit_declaration = false;
    for report in reports {
        violations.extend(excellon_readiness(report));
        if report
            .issues
            .iter()
            .any(|issue| matches!(issue.kind, ExcellonIssueKind::MissingUnitDeclaration))
        {
            has_missing_unit_declaration = true;
        }

        if let Some(unit) = report.declared_unit {
            if let Some((source, expected)) = &expected_unit {
                if expected != &unit {
                    violations.push(Violation::new(
                        "excellon-readiness",
                        Severity::Warning,
                        vec!["excellon:unit-consistency".to_string()],
                        None,
                        Vec::new(),
                        Vec::new(),
                        Some(format!(
                            "mixed Excellon unit declarations detected: {} used {:?}, {} used {:?}",
                            source, expected, report.source, unit
                        )),
                    ));
                }
            } else {
                expected_unit = Some((report.source.clone(), unit));
            }
        }
    }

    if let Some((source, unit)) = expected_unit
        && has_missing_unit_declaration
    {
        violations.push(Violation::new(
            "excellon-readiness",
            Severity::Warning,
            vec!["excellon:unit-consistency".to_string()],
            None,
            Vec::new(),
            Vec::new(),
            Some(format!(
                "some Excellon files declare unit {unit:?} from {source} while others are missing unit declarations",
            )),
        ));
    }

    if reports.len() >= 2 {
        let inputs = reports.iter().collect::<Vec<_>>();
        let sources = inputs
            .iter()
            .map(|report| report.source.as_str())
            .collect::<Vec<_>>();
        if let Some(found) = crate::checks::geometry_result_for_check(
            compare_drill_files(&inputs),
            "excellon-readiness",
            &sources,
            &mut violations,
        ) {
            violations.extend(found);
        } else if hypersolve::work_budget::exhaustion().is_none() {
            let exact = inputs
                .into_iter()
                .filter(|report| {
                    report.drills.iter().all(|drill| {
                        drill
                            .location
                            .iter()
                            .chain([&drill.diameter])
                            .all(|v| v.exact_rational_ref().is_some())
                    })
                })
                .collect::<Vec<_>>();
            if exact.len() >= 2
                && exact.len() < reports.len()
                && let Some(found) = crate::checks::geometry_result_for_check(
                    compare_drill_files(&exact),
                    "excellon-readiness",
                    &sources,
                    &mut violations,
                )
            {
                violations.extend(found);
            }
        }
    }
    violations
}

/// Compare X, Y and then diameter under STRICT. Plating is independent
/// so conflicting files can refer to the same hole.
fn compare_holes(a: &DrillFeature, b: &DrillFeature) -> Option<Ordering> {
    for (left, right) in a.location.iter().zip(&b.location) {
        let order = crate::scalar::compare(left, right)?;
        if !order.is_eq() {
            return Some(order);
        }
    }
    crate::scalar::compare(&a.diameter, &b.diameter)
}

/// Rank equal hole runs once across the batch. Each report's sorted
/// (rank, plating) pairs form an exact multiset key including repetitions.
/// Do not publish a partial order if a predicate or shared budget fails.
fn compare_drill_files(
    reports: &[&ExcellonReport],
) -> Result<Vec<Violation>, PcbGeometryUncertainty> {
    crate::operations::evaluate("drill-signature", None, || {
        let mut hits = reports
            .iter()
            .enumerate()
            .flat_map(|(index, report)| report.drills.iter().map(move |hit| (index, hit)))
            .collect::<Vec<_>>();
        let unresolved = || {
            crate::operations::failure(
                "drill-signature",
                None,
                "hole ordering unavailable under STRICT",
            )
        };
        try_sort_by(&mut hits, |(_, a), (_, b)| {
            Some(compare_holes(a, b)?.then(a.plated.cmp(&b.plated)))
        })
        .ok_or_else(unresolved)?;
        let intents = reports
            .iter()
            .map(|r| infer_excellon_plating_intent(std::path::Path::new(&r.source)))
            .collect::<Vec<_>>();
        let mut signatures = vec![Vec::new(); reports.len()];
        let mut conflicts = Vec::new();
        let mut start = 0;
        while start < hits.len() {
            let drill = hits[start].1;
            let mut end = start + 1;
            while end < hits.len()
                && compare_holes(drill, hits[end].1)
                    .ok_or_else(unresolved)?
                    .is_eq()
            {
                end += 1;
            }
            let mut plated = false;
            let mut non_plated = false;
            for &(file, hit) in &hits[start..end] {
                signatures[file].push((start, hit.plated));
                match intents[file] {
                    Some(ExcellonPlatingIntent::Plated) => plated = true,
                    Some(ExcellonPlatingIntent::NonPlated) => non_plated = true,
                    None => {}
                }
            }
            if plated
                && non_plated
                && crate::scalar::try_compare(&drill.diameter, &Scalar::zero())?.is_gt()
            {
                let mut names = hits[start..end]
                    .iter()
                    .filter_map(|(file, _)| intents[*file].map(|_| reports[*file].source.as_str()))
                    .collect::<Vec<_>>();
                names.sort_unstable();
                names.dedup();
                conflicts.push(format!(
                    "({:#.6},{:#.6}) diameter {:#.6}: {}",
                    drill.location[0].diagnostic_decimal(-256),
                    drill.location[1].diagnostic_decimal(-256),
                    drill.diameter.diagnostic_decimal(-256),
                    names.join(", ")
                ));
            }
            start = end;
        }
        let mut grouped = BTreeMap::new();
        for (report, signature) in reports.iter().zip(signatures) {
            if report.has_units
                && let Some(unit) = report.declared_unit
                && !signature.is_empty()
            {
                grouped
                    .entry((
                        matches!(unit, crate::excellon::ExcellonUnits::Inch),
                        signature,
                    ))
                    .or_insert_with(Vec::new)
                    .push(report.source.as_str());
            }
        }
        log::trace!(
            "excellon batch readiness: reports={} drill_signatures={}",
            reports.len(),
            grouped.len()
        );
        let mut findings = Vec::new();
        for sources in grouped.values().filter(|names| names.len() > 1) {
            findings.push(Violation::new(
                "excellon-readiness",
                Severity::Warning,
                vec!["excellon:duplicate-drill-geometry".to_string()],
                None,
                Vec::new(),
                Vec::new(),
                Some(format!(
                    "Excellon files contain identical parsed drill geometry. Review duplicate drill exports: {}",
                    sources.join(", ")
                )),
            ));
        }
        if !conflicts.is_empty() {
            findings.push(Violation::new(
                "excellon-readiness",
                Severity::Warning,
                vec!["excellon:plating-split-conflict".to_string()],
                None,
                Vec::new(),
                Vec::new(),
                Some(format!(
                    "Excellon plated/non-plated drill files contain overlapping hole definitions. Review drill split: {}",
                    conflicts.join("; ")
                )),
            ));
        }
        Ok(findings)
    })
}

/// Review the upper median of positive hits, counting repetitions. Warn
/// below one eighth at ≤0.075 mm or above eight times at ≥6 mm. Keep
/// comparisons exact and format only the selected diagnostic values.
fn drill_diameter_outliers(
    report: &ExcellonReport,
) -> Result<Option<Violation>, PcbGeometryUncertainty> {
    let mut diameters = Vec::new();
    for drill in &report.drills {
        if crate::scalar::try_compare(&drill.diameter, &Scalar::zero())?.is_gt() {
            diameters.push(&drill.diameter);
        }
    }
    if diameters.len() < 4 {
        return Ok(None);
    }
    try_sort_by(&mut diameters, crate::scalar::compare).ok_or_else(|| {
        crate::operations::failure(
            "drill-diameter-outliers",
            Some(&report.source),
            "diameter order unavailable under STRICT",
        )
    })?;
    let median = diameters[diameters.len() / 2];
    let small = crate::scalar::scalar("0.075");
    let large = Scalar::from(6);
    let eight = Scalar::from(8);
    let mut outliers = Vec::new();
    let mut last = None;
    for diameter in diameters {
        let tiny = crate::scalar::try_compare(diameter, &small)?.is_le()
            && crate::scalar::try_compare(&(diameter * &eight), median)?.is_lt();
        let huge = crate::scalar::try_compare(diameter, &large)?.is_ge()
            && crate::scalar::try_compare(diameter, &(median * &eight))?.is_gt();
        if (tiny || huge)
            && last.map_or(Ok(true), |prior| {
                crate::scalar::try_compare(prior, diameter).map(|order| !order.is_eq())
            })?
        {
            outliers.push(format!("{:#.6}", diameter.diagnostic_decimal(-256)));
            last = Some(diameter);
        }
    }
    if outliers.is_empty() {
        return Ok(None);
    }
    Ok(Some(Violation::new(
        "excellon-readiness",
        Severity::Warning,
        vec!["excellon:diameter-outlier".to_string()],
        None,
        Vec::new(),
        Vec::new(),
        Some(format!(
            "Excellon file {} contains drill diameter outlier(s) relative to median {:#.6}: {}",
            report.source,
            median.diagnostic_decimal(-256),
            outliers.join(", ")
        )),
    )))
}

/// Classify every parser diagnostic as a warning. The file adapter
/// records incomplete drill coverage separately from finding severity.
pub fn excellon_issue_severity(kind: &ExcellonIssueKind) -> Severity {
    match kind {
        ExcellonIssueKind::MissingUnitDeclaration
        | ExcellonIssueKind::UnitConflict { .. }
        | ExcellonIssueKind::ZeroSuppressionDeclaration { .. }
        | ExcellonIssueKind::UnsupportedUnitDeclaration { .. }
        | ExcellonIssueKind::ToolRedefinition { .. }
        | ExcellonIssueKind::ToolDiameterNotPositive { .. }
        | ExcellonIssueKind::UnknownToolSelection { .. }
        | ExcellonIssueKind::DrillHitWithoutActiveTool
        | ExcellonIssueKind::DrillHitWithUnknownTool { .. }
        | ExcellonIssueKind::DrillHitWithoutDiameter { .. }
        | ExcellonIssueKind::InferredCoordinateFormat
        | ExcellonIssueKind::InvalidCoordinateFormat { .. }
        | ExcellonIssueKind::UnsupportedCommand { .. }
        | ExcellonIssueKind::InvalidToolDefinition { .. }
        | ExcellonIssueKind::InvalidCoordinate { .. }
        | ExcellonIssueKind::RoutedSlotCommand { .. } => Severity::Warning,
        ExcellonIssueKind::DuplicateToolDefinition { .. } => Severity::Warning,
    }
}

/// Check diagnostic translation, batch scope and exact drill identity.
#[cfg(test)]
mod tests {
    use super::{excellon_batch_readiness, excellon_readiness};
    use crate::Scalar;
    use crate::excellon::ExcellonUnits;
    use crate::excellon::{ExcellonIssue, ExcellonIssueKind, ExcellonReport};

    /// Build a declared file with repeated 0.6 mm holes at the origin.
    fn clean_report(source: &str, drills: usize, unit: ExcellonUnits) -> ExcellonReport {
        let drill_template = crate::kicad::DrillFeature {
            location: [
                crate::geometry::exact_real(0.0),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.6"),
            net: None,
            plated: false,
        };
        let drill_features = vec![drill_template; drills];

        ExcellonReport {
            source: source.to_string(),
            drills: drill_features,
            issues: Vec::new(),
            has_units: true,
            declared_unit: Some(unit),
            unit_summary: Default::default(),
            program: Default::default(),
            tool_table: Default::default(),
            routing: Default::default(),
            hits: Default::default(),
            drill_summary: Default::default(),
        }
    }

    /// Vary the missing-unit diagnostic independently of the declared-unit fields.
    fn no_unit_report(source: &str, drills: usize, include_missing_issue: bool) -> ExcellonReport {
        let drill_template = crate::kicad::DrillFeature {
            location: [
                crate::geometry::exact_real(0.0),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.6"),
            net: None,
            plated: false,
        };
        let drill_features = vec![drill_template; drills];
        let issues = if include_missing_issue {
            vec![ExcellonIssue {
                line: 1,
                kind: ExcellonIssueKind::MissingUnitDeclaration,
                detail: source.to_string(),
            }]
        } else {
            Vec::new()
        };

        ExcellonReport {
            source: source.to_string(),
            drills: drill_features,
            issues,
            has_units: false,
            declared_unit: None,
            unit_summary: Default::default(),
            program: Default::default(),
            tool_table: Default::default(),
            routing: Default::default(),
            hits: Default::default(),
            drill_summary: Default::default(),
        }
    }

    /// Put one issue on an empty drill file to inspect warning translation.
    fn report_with(kind: ExcellonIssueKind) -> ExcellonReport {
        ExcellonReport {
            source: "panel.drl".to_string(),
            drills: Vec::new(),
            issues: vec![ExcellonIssue {
                line: 1,
                kind,
                detail: "line 1".to_string(),
            }],
            has_units: true,
            declared_unit: Some(crate::excellon::ExcellonUnits::Metric),
            unit_summary: Default::default(),
            program: Default::default(),
            tool_table: Default::default(),
            routing: Default::default(),
            hits: Default::default(),
            drill_summary: Default::default(),
        }
    }

    /// Keep the unit warning ahead of the additional empty-file warning.
    #[test]
    fn missing_units_and_redefinition_issues_are_reported() {
        let report = report_with(ExcellonIssueKind::MissingUnitDeclaration);
        let violations = excellon_readiness(&report);

        assert_eq!(violations.len(), 2);
        assert_eq!(violations[0].check, "excellon-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("unit declaration"))
        );
    }

    /// Expose the declared zero mode in the finding text.
    #[test]
    fn zero_suppression_declarations_are_reported() {
        let report = report_with(ExcellonIssueKind::ZeroSuppressionDeclaration {
            mode: "TZ".to_string(),
        });
        let violations = excellon_readiness(&report);

        assert!(violations.iter().any(|violation| {
            violation
                .message
                .as_deref()
                .is_some_and(|message| message.contains("zero-suppression"))
        }));
    }

    /// Preserve the unsupported unit warning and its severity.
    #[test]
    fn unsupported_unit_declarations_are_reported() {
        let report = report_with(ExcellonIssueKind::UnsupportedUnitDeclaration {
            token: "MILS".to_string(),
        });
        let violations = excellon_readiness(&report);

        assert_eq!(violations[0].severity, crate::report::Severity::Warning);
        assert!(violations.iter().any(|violation| {
            violation
                .message
                .as_deref()
                .is_some_and(|message| message.contains("unsupported Excellon unit"))
        }));
    }

    /// Keep routing evidence visible without demanding round hits.
    #[test]
    fn routed_slot_commands_are_reported() {
        let report = report_with(ExcellonIssueKind::RoutedSlotCommand {
            command: "G85".to_string(),
        });
        let violations = excellon_readiness(&report);

        assert_eq!(violations[0].severity, crate::report::Severity::Warning);
        assert!(violations.iter().any(|violation| {
            violation
                .message
                .as_deref()
                .is_some_and(|message| message.contains("routing command"))
        }));
    }

    /// Warn on an empty declared program even without any parser diagnostics.
    #[test]
    fn no_drills_reports_an_empty_panel_warning() {
        let report = no_unit_report("empty.drl", 0, false);
        let mut report = report;
        report.has_units = true;
        report.declared_unit = Some(ExcellonUnits::Metric);
        let violations = excellon_readiness(&report);

        assert_eq!(violations.len(), 1);
        assert!(
            violations[0]
                .message
                .as_deref()
                .unwrap()
                .contains("no drill hits")
        );
    }

    /// Retain duplicate-tool evidence without suggesting that the parsed hit was absent.
    #[test]
    fn valid_hits_and_duplicate_tool_definition_skip_empty_hits_warning() {
        let report = ExcellonReport {
            source: "ok.drl".to_string(),
            drills: vec![crate::kicad::DrillFeature {
                location: [
                    crate::geometry::exact_real(0.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.6"),
                net: None,
                plated: false,
            }],
            issues: vec![ExcellonIssue {
                line: 3,
                kind: ExcellonIssueKind::DuplicateToolDefinition {
                    tool: "T01".to_string(),
                    diameter: "0.6".parse::<Scalar>().unwrap(),
                },
                detail: "T01".to_string(),
            }],
            has_units: true,
            declared_unit: Some(ExcellonUnits::Metric),
            unit_summary: Default::default(),
            program: Default::default(),
            tool_table: Default::default(),
            routing: Default::default(),
            hits: Default::default(),
            drill_summary: Default::default(),
        };

        let violations = excellon_readiness(&report);

        assert_eq!(violations.len(), 1);
    }

    /// Distinguish an extreme diameter from a plausible larger tooling hole.
    #[test]
    fn drill_diameter_outliers_are_reported_without_flagging_tooling_holes() {
        let drill = |diameter: &str| crate::kicad::DrillFeature {
            location: [crate::scalar::scalar(diameter), crate::Scalar::zero()],
            diameter: crate::scalar::scalar(diameter),
            net: None,
            plated: false,
        };
        let outlier_report = ExcellonReport {
            source: "mixed-table.drl".to_string(),
            drills: vec![
                drill("0.30"),
                drill("0.30"),
                drill("0.35"),
                drill("0.40"),
                drill("12.70"),
            ],
            issues: Vec::new(),
            has_units: true,
            declared_unit: Some(ExcellonUnits::Metric),
            unit_summary: Default::default(),
            program: Default::default(),
            tool_table: Default::default(),
            routing: Default::default(),
            hits: Default::default(),
            drill_summary: Default::default(),
        };
        let tooling_report = ExcellonReport {
            source: "tooling.drl".to_string(),
            drills: vec![
                drill("0.30"),
                drill("0.30"),
                drill("0.35"),
                drill("0.40"),
                drill("3.20"),
            ],
            issues: Vec::new(),
            has_units: true,
            declared_unit: Some(ExcellonUnits::Metric),
            unit_summary: Default::default(),
            program: Default::default(),
            tool_table: Default::default(),
            routing: Default::default(),
            hits: Default::default(),
            drill_summary: Default::default(),
        };

        let outlier_violations = excellon_readiness(&outlier_report);
        let tooling_violations = excellon_readiness(&tooling_report);

        assert!(outlier_violations.iter().any(|violation| {
            violation
                .layers
                .contains(&"excellon:diameter-outlier".to_string())
                && violation
                    .message
                    .as_deref()
                    .is_some_and(|message| message.contains("12.700000"))
        }));
        assert!(tooling_violations.is_empty(), "{tooling_violations:#?}");
    }

    /// Accept a single declared drill without a spurious outlier diagnosis.
    #[test]
    fn excellon_readiness_is_clean_for_declared_unit_reports_with_drills() {
        let report = clean_report("good.drl", 1, ExcellonUnits::Metric);
        let violations = excellon_readiness(&report);

        assert!(violations.is_empty());
    }

    /// Distinguish multisets with the same hole repeated different numbers of times.
    #[test]
    fn excellon_batch_readiness_allows_consistent_units_and_no_warnings() {
        let first = clean_report("first.drl", 1, ExcellonUnits::Metric);
        let second = clean_report("second.drl", 2, ExcellonUnits::Metric);

        assert!(excellon_batch_readiness(&[first, second]).is_empty());
    }

    /// Group only reports with matching hit multiplicities and diameters.
    #[test]
    fn excellon_batch_readiness_reports_duplicate_drill_geometry() {
        let first = clean_report("pth.drl", 2, ExcellonUnits::Metric);
        let duplicate = clean_report("pth-copy.drl", 2, ExcellonUnits::Metric);
        let mut npth = clean_report("npth.drl", 2, ExcellonUnits::Metric);
        npth.drills[0].diameter = crate::scalar::scalar("0.9");

        let violations = excellon_batch_readiness(&[first, duplicate, npth]);

        assert!(violations.iter().any(|violation| {
            violation
                .layers
                .contains(&"excellon:duplicate-drill-geometry".to_string())
                && violation
                    .message
                    .as_deref()
                    .is_some_and(|message| message.contains("pth.drl, pth-copy.drl"))
        }));
    }

    /// Identify coincident holes from both filename classes and report their diameter.
    #[test]
    fn excellon_batch_readiness_reports_plated_nonplated_split_conflicts() {
        let mut plated = clean_report("widget-PTH.drl", 2, ExcellonUnits::Metric);
        plated.drills[0].location = [crate::scalar::scalar("1"), crate::scalar::scalar("2")];
        plated.drills[0].diameter = crate::scalar::scalar("0.6");
        plated.drills[1].location = [crate::scalar::scalar("3"), crate::scalar::scalar("4")];
        plated.drills[1].diameter = crate::scalar::scalar("0.8");
        let mut non_plated = clean_report("widget-NPTH.drl", 2, ExcellonUnits::Metric);
        non_plated.drills[0].location = [crate::scalar::scalar("1"), crate::scalar::scalar("2")];
        non_plated.drills[0].diameter = crate::scalar::scalar("0.6");
        non_plated.drills[1].location = [crate::scalar::scalar("8"), crate::scalar::scalar("9")];
        non_plated.drills[1].diameter = crate::scalar::scalar("3.2");

        let violations = excellon_batch_readiness(&[plated, non_plated]);

        assert!(violations.iter().any(|violation| {
            violation
                .layers
                .contains(&"excellon:plating-split-conflict".to_string())
                && violation.message.as_deref().is_some_and(|message| {
                    message.contains("widget-PTH.drl")
                        && message.contains("widget-NPTH.drl")
                        && message.contains("diameter 0.600000")
                })
        }));
    }

    /// Keep per-file missing-unit warnings without inventing a reference unit.
    #[test]
    fn excellon_batch_readiness_has_no_unit_consistency_warning_when_all_units_missing() {
        let first = no_unit_report("first.drl", 1, true);
        let second = no_unit_report("second.drl", 1, true);
        let third = no_unit_report("third.drl", 1, true);

        let violations = excellon_batch_readiness(&[first, second, third]);

        assert_eq!(violations.len(), 3);
        assert!(!violations.iter().any(|violation| {
            violation
                .message
                .as_deref()
                .is_some_and(|message| message.contains("mixed Excellon unit declarations"))
        }));
        assert!(violations.iter().all(|violation| {
            violation
                .message
                .as_deref()
                .is_some_and(|message| message.contains("unit declaration"))
        }));
    }

    /// Keep a mixed-unit warning separate from same-unit duplicate checks.
    #[test]
    fn batch_readiness_flags_mixed_unit_declarations() {
        let drill = crate::kicad::DrillFeature {
            location: [
                crate::geometry::exact_real(0.0),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.6"),
            net: None,
            plated: false,
        };
        let metric = ExcellonReport {
            source: "metric.drl".to_string(),
            drills: vec![drill.clone()],
            issues: Vec::new(),
            has_units: true,
            declared_unit: Some(ExcellonUnits::Metric),
            unit_summary: Default::default(),
            program: Default::default(),
            tool_table: Default::default(),
            routing: Default::default(),
            hits: Default::default(),
            drill_summary: Default::default(),
        };
        let inch = ExcellonReport {
            source: "inch.drl".to_string(),
            drills: vec![drill],
            issues: Vec::new(),
            has_units: true,
            declared_unit: Some(ExcellonUnits::Inch),
            unit_summary: Default::default(),
            program: Default::default(),
            tool_table: Default::default(),
            routing: Default::default(),
            hits: Default::default(),
            drill_summary: Default::default(),
        };

        let violations = excellon_batch_readiness(&[metric, inch]);

        assert_eq!(violations.len(), 1);
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("mixed Excellon unit declarations"))
        );
    }

    /// Report a missing declaration alongside the reference file and scale.
    #[test]
    fn batch_readiness_warns_when_unit_declarations_are_inconsistent_across_files() {
        let drill = crate::kicad::DrillFeature {
            location: [
                crate::geometry::exact_real(0.0),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.6"),
            net: None,
            plated: false,
        };
        let metric = ExcellonReport {
            source: "metric.drl".to_string(),
            drills: vec![drill.clone()],
            issues: Vec::new(),
            has_units: true,
            declared_unit: Some(ExcellonUnits::Metric),
            unit_summary: Default::default(),
            program: Default::default(),
            tool_table: Default::default(),
            routing: Default::default(),
            hits: Default::default(),
            drill_summary: Default::default(),
        };
        let missing = ExcellonReport {
            source: "missing.drl".to_string(),
            drills: vec![drill],
            issues: vec![ExcellonIssue {
                line: 1,
                kind: ExcellonIssueKind::MissingUnitDeclaration,
                detail: "missing.drl".to_string(),
            }],
            has_units: false,
            declared_unit: None,
            unit_summary: Default::default(),
            program: Default::default(),
            tool_table: Default::default(),
            routing: Default::default(),
            hits: Default::default(),
            drill_summary: Default::default(),
        };

        let violations = excellon_batch_readiness(&[metric, missing]);

        assert!(
            violations
                .iter()
                .any(
                    |violation| violation.message.as_deref().is_some_and(|message| {
                        message.contains("while others are missing unit declarations")
                    })
                )
        );
    }

    /// Emit independent missing-unit evidence when neither report supplies a reference.
    #[test]
    fn batch_readiness_does_not_warn_about_mixed_missing_units_without_any_declared_reference() {
        let missing_a = ExcellonReport {
            source: "missing-a.drl".to_string(),
            drills: vec![crate::kicad::DrillFeature {
                location: [
                    crate::geometry::exact_real(0.0),
                    crate::geometry::exact_real(0.0),
                ],
                diameter: crate::scalar::scalar("0.6"),
                net: None,
                plated: false,
            }],
            issues: vec![ExcellonIssue {
                line: 1,
                kind: ExcellonIssueKind::MissingUnitDeclaration,
                detail: "missing-a.drl".to_string(),
            }],
            has_units: false,
            declared_unit: None,
            unit_summary: Default::default(),
            program: Default::default(),
            tool_table: Default::default(),
            routing: Default::default(),
            hits: Default::default(),
            drill_summary: Default::default(),
        };
        let missing_b = ExcellonReport {
            source: "missing-b.drl".to_string(),
            drills: vec![crate::kicad::DrillFeature {
                location: [
                    crate::geometry::exact_real(1.0),
                    crate::geometry::exact_real(1.0),
                ],
                diameter: crate::scalar::scalar("0.8"),
                net: None,
                plated: false,
            }],
            issues: vec![ExcellonIssue {
                line: 1,
                kind: ExcellonIssueKind::MissingUnitDeclaration,
                detail: "missing-b.drl".to_string(),
            }],
            has_units: false,
            declared_unit: None,
            unit_summary: Default::default(),
            program: Default::default(),
            tool_table: Default::default(),
            routing: Default::default(),
            hits: Default::default(),
            drill_summary: Default::default(),
        };

        let violations = excellon_batch_readiness(&[missing_a, missing_b]);

        assert_eq!(violations.len(), 2);
        assert!(
            violations.iter().any(|violation| violation
                .message
                .as_deref()
                .is_some_and(|message| { message.contains("unit declaration") })),
            "expected missing-unit warnings for each file"
        );
        assert!(violations.iter().all(|violation| {
            !violation
                .message
                .as_deref()
                .is_some_and(|message| message.contains("missing unit declarations"))
        }));
    }

    /// Nearby coordinates, saturated integer keys and close diameters
    /// must not count as the same hole in either batch comparison.
    #[test]
    fn only_exact_geometry_can_duplicate_or_conflict() {
        for (a, b) in [
            ("0", "0.0000001"),
            ("10000000000000", "20000000000000"),
            ("1e400", "2e400"),
            ("1", "1.00000000000000000001"),
        ] {
            for field in 0..3 {
                let mut first = clean_report("board-PTH.drl", 1, ExcellonUnits::Metric);
                let mut second = clean_report("board-NPTH.drl", 1, ExcellonUnits::Metric);
                for (drill, token) in [(&mut first.drills[0], a), (&mut second.drills[0], b)] {
                    if field == 2 {
                        drill.diameter = crate::scalar::scalar(token) + Scalar::one();
                    } else {
                        drill.location[field] = crate::scalar::scalar(token);
                    }
                }
                let findings = excellon_batch_readiness(&[first, second]);
                assert!(findings.is_empty(), "{a}, {b}, {field}: {findings:?}");
            }
        }
    }

    /// Exact duplicates outside the display range stay comparable in
    /// either order. Preserve repeated hits and accept symbolic diameters.
    #[test]
    fn duplicate_geometry_needs_no_display_projection() {
        let mut a = clean_report("a-PTH.drl", 2, ExcellonUnits::Metric);
        a.drills[0].location[0] = crate::scalar::scalar("1e400");
        a.drills[1].diameter = Scalar::from(2).sqrt().unwrap();
        let mut b = a.clone();
        b.source = "b-NPTH.drl".into();
        b.drills.reverse();
        let v = excellon_batch_readiness(&[a, b]);
        assert_eq!(v.len(), 2, "{v:?}");
        for label in [
            "excellon:duplicate-drill-geometry",
            "excellon:plating-split-conflict",
        ] {
            assert!(
                v.iter().any(|f| f.layers.iter().any(|l| l == label)),
                "{v:?}"
            );
        }
    }

    /// An undecided ordering cannot panic in median selection or become
    /// a clean check. A fresh rational report remains independently usable.
    #[test]
    fn undecided_diameter_order_is_reported() {
        let mut a = clean_report("unknown.drl", 4, ExcellonUnits::Metric);
        let s = Scalar::e().sin();
        let c = Scalar::e().cos();
        a.drills[1].diameter = &s * &s + &c * &c - crate::scalar::scalar("0.4");
        assert!(excellon_readiness(&a).is_empty());
        let unresolved = crate::test_support::terminal_zero(&s * &s + &c * &c - Scalar::one());
        a.drills[1].diameter = unresolved.clone() + crate::scalar::scalar("0.6");
        let findings = excellon_readiness(&a);
        assert!(
            findings.iter().any(|v| v.check == "geometry-uncertainty"),
            "{findings:?}"
        );

        a.drills[1].diameter = unresolved.clone();
        assert!(
            excellon_readiness(&a)
                .iter()
                .any(|v| v.check == "geometry-uncertainty")
        );
        a.drills[1].diameter = unresolved + crate::scalar::scalar("0.6");
        let files = [
            a,
            clean_report("left.drl", 1, ExcellonUnits::Metric),
            clean_report("right.drl", 1, ExcellonUnits::Metric),
        ];
        let batch = excellon_batch_readiness(&files);
        assert!(batch.iter().any(|v| {
            v.message
                .as_deref()
                .is_some_and(|text| text.contains("left.drl, right.drl"))
        }));
        assert!(batch.iter().any(|v| {
            v.check == "geometry-uncertainty"
                && v.message
                    .as_deref()
                    .is_some_and(|text| text.contains("drill-signature"))
        }));
    }

    /// A recorded work denial prevents the batch from asserting a
    /// duplicate. A later independent run can compare the same inputs.
    #[test]
    fn denied_signature_work_is_retryable() {
        use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
        let files = [
            clean_report("a.drl", 2, ExcellonUnits::Metric),
            clean_report("b.drl", 2, ExcellonUnits::Metric),
        ];
        let outcome = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
            let findings = excellon_batch_readiness(&files);
            assert!(!findings.is_empty());
            assert!(findings.iter().all(|v| v.check == "geometry-uncertainty"));
        });
        assert!(outcome.result.is_err());
        assert_eq!(
            excellon_batch_readiness(&files)[0].layers,
            ["excellon:duplicate-drill-geometry"]
        );
    }
}
