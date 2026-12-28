//! Shared readiness-check planning and explicit execution coverage.
//!
//! Both native library adapters and file-oriented command-line workflows use
//! this runner. On success the ordered coverage contains a record for every
//! selection, including repetitions. The adapter determines applicability.
//! Check findings separately from coverage. An executed check with findings
//! can have complete coverage, while an uncertain check can have no findings.

use serde::{Deserialize, Serialize};

use crate::{Check, Violation};

/// Schema version for check descriptors and execution records.
pub const CHECK_REGISTRY_VERSION: u32 = 1;

/// Version of shared check execution and geometry-uncertainty reporting semantics.
pub const CHECK_IMPLEMENTATION_VERSION: u32 = 26;

/// Opinionated default check plan used by both CLI and native callers.
pub fn default_checks() -> &'static [Check] {
    crate::cli::DEFAULT_CHECKS
}

/// Outcome supplied by a check adapter after attempting one registered check.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum CheckRunDisposition {
    /// The check had sufficient inputs and completed.
    Executed,
    /// The adapter found no applicable target in the supplied inputs.
    NotApplicable(
        /// Explain which target was absent. The selection still counts as complete.
        String,
    ),
    /// Relevant intent exists, but the available inputs cannot certify it.
    Uncertain(
        /// Describe the missing evidence or unresolved decision that blocks certification.
        String,
    ),
    /// Policy deliberately disabled an otherwise applicable check.
    Skipped(
        /// Identify the policy decision. A blank explanation blocks certification.
        String,
    ),
}

/// Deterministic policy, input, and tool metadata copied into each check record.
#[derive(Clone, Debug, Eq, PartialEq, Serialize)]
pub struct ReadinessContext {
    /// Canonical capability/rule-policy digest, when resolved.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub policy_digest: Option<String>,
    /// Sorted digests of normalized inputs consumed by the runner.
    pub normalized_input_digests: Vec<String>,
    /// Tool identity.
    pub tool: String,
    /// Tool release version.
    pub tool_version: String,
}

impl Default for ReadinessContext {
    /// Identify this crate version and leave policy and input identity unspecified.
    fn default() -> Self {
        Self {
            policy_digest: None,
            normalized_input_digests: Vec::new(),
            tool: "hyperdrc".into(),
            tool_version: env!("CARGO_PKG_VERSION").into(),
        }
    }
}

/// Stable execution state recorded in release evidence.
#[derive(Clone, Copy, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum CheckExecutionStatus {
    /// The check executed and emitted no findings.
    Passed,
    /// The check executed and emitted one or more findings.
    Failed,
    /// The adapter reported no applicable target in the selected inputs.
    NotApplicable,
    /// The adapter lacked evidence required to certify the check.
    Uncertain,
    /// Policy deliberately disabled the check.
    Skipped,
}

/// Coverage evidence for one registered check.
#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
pub struct CheckExecutionRecord {
    /// Stable kebab-case check identifier.
    pub check: String,
    /// Version of the check contract used for this run.
    pub check_version: u32,
    /// Explicit execution disposition.
    pub status: CheckExecutionStatus,
    /// Number of findings emitted during this check.
    pub finding_count: usize,
    /// Canonical capability/rule-policy digest used for this check.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub policy_digest: Option<String>,
    /// Sorted normalized input digests used for this check.
    pub normalized_input_digests: Vec<String>,
    /// Evaluating tool identity.
    pub tool: String,
    /// Evaluating tool version.
    pub tool_version: String,
    /// Optional wall-clock duration; omitted from deterministic release runs.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub elapsed_microseconds: Option<u64>,
    /// Adapter explanation or the first geometry refusal message.
    /// Executed checks normally omit this. An empty explanation can survive
    /// construction and blocks certification for a policy skip.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
}

/// Ordered coverage for one readiness run. The default represents an
/// empty plan in the current registry. It establishes no check results.
///
/// Deserialization reads the recorded claims. Before relying on them,
/// check the registry and implementation versions, selection order,
/// policy identity and finding counts against the expected run.
#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
pub struct CheckCoverage {
    /// Registry schema version used to plan the run.
    pub registry_version: u32,
    /// One record for every selected check, in execution order.
    pub checks: Vec<CheckExecutionRecord>,
}

impl Default for CheckCoverage {
    /// Use the same schema identity as an empty [`ReadinessRunner`] plan.
    fn default() -> Self {
        Self {
            registry_version: CHECK_REGISTRY_VERSION,
            checks: Vec::new(),
        }
    }
}

impl CheckCoverage {
    /// True if every record passed, failed or was inapplicable. An empty
    /// plan satisfies this condition. Findings still require separate review.
    pub fn is_complete(&self) -> bool {
        self.checks.iter().all(|record| {
            matches!(
                record.status,
                CheckExecutionStatus::Passed
                    | CheckExecutionStatus::Failed
                    | CheckExecutionStatus::NotApplicable
            )
        })
    }

    /// Count uncertain and skipped records, including explained policy skips.
    pub fn inconclusive_count(&self) -> usize {
        self.checks
            .iter()
            .filter(|record| {
                matches!(
                    record.status,
                    CheckExecutionStatus::Uncertain | CheckExecutionStatus::Skipped
                )
            })
            .count()
    }

    /// Number of outcomes that must block certification.
    ///
    /// Uncertainty is always blocking. A skipped check is blocking only when
    /// the adapter failed to explain the policy decision. Failed checks
    /// affect findings separately and do not contribute to this count.
    pub fn blocking_count(&self) -> usize {
        self.checks
            .iter()
            .filter(|record| {
                record.status == CheckExecutionStatus::Uncertain
                    || (record.status == CheckExecutionStatus::Skipped
                        && record
                            .reason
                            .as_deref()
                            .is_none_or(|reason| reason.trim().is_empty()))
            })
            .count()
    }
}

/// Append findings for one selection in a [`ReadinessRunner`] plan.
///
/// Use [`push`](Self::push) for a single diagnostic or [`extend`](Extend::extend)
/// for a batch. Both write directly to the caller's vector in arrival order.
/// The callback cannot inspect, replace or withdraw earlier findings.
pub struct FindingSink<'a> {
    /// Shared destination, including the caller's original findings.
    findings: &'a mut Vec<Violation>,
    /// First index attributed to this selection, even for repeated checks.
    start: usize,
}

impl FindingSink<'_> {
    /// Attribute one more finding to the current selection.
    pub fn push(&mut self, finding: Violation) {
        self.findings.push(finding);
    }

    /// Count this selection's diagnostics when deciding file applicability.
    pub(crate) fn finding_count(&self) -> usize {
        self.findings.len() - self.start
    }
}

impl Extend<Violation> for FindingSink<'_> {
    /// Append the entire batch in iteration order, retaining duplicates.
    fn extend<T: IntoIterator<Item = Violation>>(&mut self, findings: T) {
        self.findings.extend(findings);
    }
}

/// Deterministic plan over registered checks.
#[derive(Clone, Debug)]
pub struct ReadinessRunner {
    /// Ordered requests, retaining repeated check names.
    checks: Vec<Check>,
    /// Provenance copied into each coverage record at execution time.
    context: ReadinessContext,
}

impl ReadinessRunner {
    /// Plans the supplied checks in caller-provided deterministic order.
    pub fn new(checks: impl IntoIterator<Item = Check>) -> Self {
        Self {
            checks: checks.into_iter().collect(),
            context: ReadinessContext::default(),
        }
    }

    /// Replace the context after sorting and deduplicating the supplied
    /// input digests. The adapter owns digest computation and validation.
    pub fn with_context(mut self, mut context: ReadinessContext) -> Self {
        context.normalized_input_digests.sort();
        context.normalized_input_digests.dedup();
        self.context = context;
        self
    }

    /// Executes every planned check against one shared finding sink.
    ///
    /// Each callback receives a fresh [`FindingSink`]. Only its additions
    /// count toward this selection, even when `violations` was nonempty.
    /// For an executed check the new finding count determines pass or failure.
    /// A new `geometry-uncertainty` finding overrides any callback disposition.
    /// Its first message supplies the reason, with a fallback if absent.
    ///
    /// An adapter error stops the plan, returns the error without coverage and
    /// leaves all findings already appended in the sink. No rollback occurs.
    ///
    /// A later selection cannot erase the caller's existing evidence.
    ///
    /// ```compile_fail,E0599
    /// use hyperdrc::{Check, CheckRunDisposition, ReadinessRunner};
    /// let _ = ReadinessRunner::new([Check::CopperOverlap]).run(&mut vec![], |_, sink| {
    ///     sink.clear();
    ///     Ok::<_, ()>(CheckRunDisposition::Executed)
    /// });
    /// ```
    ///
    /// The callback cannot edit an earlier finding in place either.
    ///
    /// ```compile_fail,E0608
    /// use hyperdrc::{Check, CheckRunDisposition, ReadinessRunner};
    /// let _ = ReadinessRunner::new([Check::CopperOverlap; 2]).run(&mut vec![], |_, sink| {
    ///     sink[0].promote_to_error();
    ///     Ok::<_, ()>(CheckRunDisposition::Executed)
    /// });
    /// ```
    pub fn run<E>(
        &self,
        violations: &mut Vec<Violation>,
        mut execute: impl FnMut(Check, &mut FindingSink<'_>) -> Result<CheckRunDisposition, E>,
    ) -> Result<CheckCoverage, E> {
        let mut records = Vec::with_capacity(self.checks.len());
        for check in &self.checks {
            let mut sink = FindingSink {
                start: violations.len(),
                findings: violations,
            };
            let disposition = execute(*check, &mut sink)?;
            let added = &sink.findings[sink.start..];
            let finding_count = added.len();
            // Geometry gateways retain their typed failure as an attributed
            // finding. An adapter returning Executed must not flatten that
            // missing certificate into an ordinary failed/passed decision.
            let disposition = match added
                .iter()
                .find(|finding| finding.check() == "geometry-uncertainty")
            {
                Some(finding) => CheckRunDisposition::Uncertain(
                    finding.message().map(str::to_owned).unwrap_or_else(|| {
                        "selected check contains an uncertified geometry query".to_owned()
                    }),
                ),
                None => disposition,
            };
            let (status, reason) = match disposition {
                CheckRunDisposition::Executed if finding_count == 0 => {
                    (CheckExecutionStatus::Passed, None)
                }
                CheckRunDisposition::Executed => (CheckExecutionStatus::Failed, None),
                CheckRunDisposition::NotApplicable(reason) => {
                    (CheckExecutionStatus::NotApplicable, Some(reason))
                }
                CheckRunDisposition::Uncertain(reason) => {
                    (CheckExecutionStatus::Uncertain, Some(reason))
                }
                CheckRunDisposition::Skipped(reason) => {
                    (CheckExecutionStatus::Skipped, Some(reason))
                }
            };
            records.push(CheckExecutionRecord {
                check: check.slug(),
                check_version: CHECK_IMPLEMENTATION_VERSION,
                status,
                finding_count,
                policy_digest: self.context.policy_digest.clone(),
                normalized_input_digests: self.context.normalized_input_digests.clone(),
                tool: self.context.tool.clone(),
                tool_version: self.context.tool_version.clone(),
                elapsed_microseconds: None,
                reason,
            });
        }
        Ok(CheckCoverage {
            checks: records,
            ..CheckCoverage::default()
        })
    }
}

#[cfg(test)]
/// Check ordering, provenance and non-execution accounting without file I/O.
mod tests {
    use super::*;

    /// Default report construction and an executed empty plan must name
    /// the same registry in the model and both JSON run headers.
    #[test]
    fn empty_plan_preserves_registry_identity() {
        let coverage = ReadinessRunner::new([])
            .run(&mut vec![], |_, _| -> Result<_, ()> {
                panic!("empty plan executed a check")
            })
            .unwrap();
        assert_eq!(coverage.registry_version, CHECK_REGISTRY_VERSION);
        assert_eq!(CheckCoverage::default(), coverage);
        assert!(coverage.is_complete());
        assert_eq!(coverage.blocking_count(), 0);
        assert_eq!(coverage.inconclusive_count(), 0);

        let report = crate::ReportParts::default().finish();
        assert_eq!(report.parts().coverage, coverage);
        let expected =
            serde_json::json!({"registry_version": CHECK_REGISTRY_VERSION, "checks": []});
        let full = serde_json::to_value(&report).unwrap();
        let lines = crate::jsonl::report_to_jsonl(&report).unwrap();
        let header: serde_json::Value = serde_json::from_str(&lines).unwrap();
        assert_eq!(full["coverage"], expected);
        assert_eq!(header["coverage"], expected);
        assert_eq!(
            serde_json::from_value::<CheckCoverage>(expected).unwrap(),
            coverage
        );
    }

    /// An interrupted plan keeps the prefix and partial batch. Retrying
    /// attributes only fresh findings, even when the same check repeats.
    #[test]
    fn adapter_error_retains_partial_findings_and_stops_before_retry() {
        use crate::report::review_fixture_finding;
        let row = |message| review_fixture_finding(message, vec![], vec![]);
        let mut rows = vec![row("seed")];
        let runner = ReadinessRunner::new([Check::CopperOverlap; 3]);
        let mut calls = 0;
        let result = runner.run(&mut rows, |_, sink| {
            calls += 1;
            match calls {
                1 => {
                    sink.push(row("first"));
                    Ok(CheckRunDisposition::Executed)
                }
                2 => {
                    sink.extend([row("partial"), row("partial")]);
                    Err("interrupted")
                }
                _ => panic!("continued after an adapter error"),
            }
        });
        assert_eq!(result.unwrap_err(), "interrupted");
        assert_eq!(calls, 2);
        let coverage = runner
            .run(&mut rows, |_, sink| {
                calls += 1;
                if calls == 4 {
                    sink.push(row("retry"));
                    sink.extend([row("retry")]);
                }
                Ok::<_, ()>(CheckRunDisposition::Executed)
            })
            .unwrap();
        use CheckExecutionStatus::{Failed, Passed};
        assert_eq!(
            coverage
                .checks
                .iter()
                .map(|r| (r.status, r.finding_count))
                .collect::<Vec<_>>(),
            [(Passed, 0), (Failed, 2), (Passed, 0)]
        );
        assert_eq!(
            rows.iter()
                .map(|row| row.message().unwrap())
                .collect::<Vec<_>>(),
            ["seed", "first", "partial", "partial", "retry", "retry"]
        );
    }

    /// Attribute uncertainty to its originating selection and let the next check run.
    #[test]
    fn geometry_findings_preserve_uncertainty_without_poisoning_later_checks() {
        let runner =
            ReadinessRunner::new([Check::StackupReadiness, Check::TestpointCoverageReadiness]);
        let mut violations = Vec::new();
        let coverage = runner
            .run(&mut violations, |check, findings| {
                if check == Check::StackupReadiness {
                    assert!(
                        crate::checks::geometry_result_for_check::<()>(
                            Err(crate::operations::failure(
                                "boundary-distance",
                                Some("native curve fixture"),
                                "retained unsupported boundary"
                            )),
                            "stackup-readiness",
                            &["F.Cu"],
                            findings,
                        )
                        .is_none()
                    );
                }
                Ok::<_, ()>(CheckRunDisposition::Executed)
            })
            .unwrap();
        assert_eq!(coverage.checks[0].status, CheckExecutionStatus::Uncertain);
        assert_eq!(coverage.checks[0].finding_count, 1);
        assert!(
            coverage.checks[0]
                .reason
                .as_deref()
                .unwrap()
                .contains("native curve fixture")
        );
        assert_eq!(coverage.checks[1].status, CheckExecutionStatus::Passed);
        assert_eq!(coverage.checks[1].finding_count, 0);
        assert_eq!(violations[0].check(), "geometry-uncertainty");
        assert_eq!(violations[0].layers(), ["F.Cu"]);
    }

    /// An explained absent target counts as complete alongside a clean executed check.
    #[test]
    fn runner_records_every_selected_check_and_non_execution_reason() {
        let runner =
            ReadinessRunner::new([Check::StackupReadiness, Check::TestpointCoverageReadiness]);
        let mut violations = Vec::new();
        let coverage = runner
            .run(&mut violations, |check, _| {
                Ok::<_, ()>(match check {
                    Check::StackupReadiness => CheckRunDisposition::Executed,
                    _ => CheckRunDisposition::NotApplicable(
                        "design declares no testpoint intent".into(),
                    ),
                })
            })
            .unwrap();

        assert!(coverage.is_complete());
        assert_eq!(coverage.checks.len(), 2);
        assert_eq!(coverage.checks[0].status, CheckExecutionStatus::Passed);
        assert_eq!(
            coverage.checks[1].status,
            CheckExecutionStatus::NotApplicable
        );
        assert_eq!(
            coverage.checks[1].reason.as_deref(),
            Some("design declares no testpoint intent")
        );
    }

    /// Preserve repeated checks and distinguish uncertainty from explained policy omissions.
    #[test]
    fn blocking_coverage_is_independent_of_active_findings() {
        let context = ReadinessContext {
            policy_digest: Some("rules".into()),
            normalized_input_digests: vec!["b".into(), "a".into(), "b".into()],
            ..ReadinessContext::default()
        };
        let runner = ReadinessRunner::new([Check::CopperOverlap; 3]).with_context(context);
        let mut outcomes = [
            CheckRunDisposition::Uncertain("missing paired input".into()),
            CheckRunDisposition::Skipped("optional review".into()),
            CheckRunDisposition::Skipped("  ".into()),
        ]
        .into_iter();
        let mut findings = Vec::new();
        let coverage = runner
            .run(&mut findings, |_, _| Ok::<_, ()>(outcomes.next().unwrap()))
            .unwrap();
        assert!(findings.is_empty());
        assert!(!coverage.is_complete());
        assert_eq!(coverage.inconclusive_count(), 3);
        assert_eq!(coverage.blocking_count(), 2);
        let replay: CheckCoverage =
            serde_json::from_slice(&serde_json::to_vec(&coverage).unwrap()).unwrap();
        assert_eq!(replay, coverage);
        assert_eq!(replay.blocking_count(), 2);
        for record in &coverage.checks {
            assert_eq!(record.policy_digest.as_deref(), Some("rules"));
            assert_eq!(record.normalized_input_digests, ["a", "b"]);
            assert_eq!(record.check, "copper-overlap");
            assert_eq!(record.finding_count, 0);
        }
    }
}
