//! Exact failed-constraint and redundancy diagnostics.
//!
//! Attribute replay failures to their source rows and check affine equality
//! redundancy by comparing coefficient and augmented ranks after row removal.
//! Removal searches keep the candidate bindings fixed and rerun diagnostics
//! on copies of the problem with selected constraints deactivated. Search
//! cardinality and scalar precision impose no total work or memory bound.
//!
//! Counts describe the original replay. Queries inspect current diagnostic
//! statuses or clearing probes and can take linear time in the retained data.
//! They cannot authenticate edited receipts or recover omitted constraints.
//! Repeat the analysis and search after changing the model or bindings.

use crate::analysis::ProblemAnalysis;
use crate::certification::{
    CandidateCertificationConfig, CandidateCertificationReport, CertifiedCandidateRow,
    CertifiedCandidateStatus, certify_candidate_with_config,
};
use crate::eval::EvaluationContext;
use crate::model::ConstraintKind;
use crate::rank::{ExactAffineRankReport, ExactAffineRankStatus, analyze_exact_affine_rank};

/// Per-source-row diagnostic status for failed-constraint reporting.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum FailedConstraintStatus {
    /// A structurally constant active row was proved impossible.
    ///
    /// For equality-like rows this means a nonzero constant residual. For
    /// inequalities this means a constant signed residual that violates the
    /// normalized inequality. It is a model contradiction, not merely a bad
    /// candidate.
    CertifiedContradiction,
    /// The current candidate was proved to violate this row, but the row is
    /// not structurally constant.
    CertifiedCandidateViolation,
    /// The row is exactly rank-redundant in the active affine equality system.
    RankRedundant,
    /// The row only carries lossy proposal evidence; exact replay has not been
    /// performed for it.
    DidNotConvergeOnly,
    /// Residual evaluation failed or the supplied ball radius was invalid.
    DomainFailure,
    /// Replay has an undecided sign or a ball decision with approximate certainty.
    BoundedUnknown,
}

impl FailedConstraintStatus {
    /// Returns whether this row blocks accepting the current candidate.
    pub const fn blocks_candidate_acceptance(&self) -> bool {
        matches!(
            self,
            Self::CertifiedContradiction
                | Self::CertifiedCandidateViolation
                | Self::DidNotConvergeOnly
                | Self::DomainFailure
                | Self::BoundedUnknown
        )
    }
}

/// One source-row diagnostic emitted for a failed or redundant constraint.
#[derive(Clone, Debug, PartialEq)]
pub struct FailedConstraintRow {
    /// Source constraint index in the original problem.
    pub constraint_index: usize,
    /// Constraint name copied for diagnostics.
    pub name: String,
    /// Constraint kind used during residual normalization.
    pub kind: ConstraintKind,
    /// Diagnostic status.
    pub status: FailedConstraintStatus,
    /// Candidate-certification row that justified this diagnostic, when the
    /// diagnostic came from exact or proposal-only replay.
    pub certification: Option<CertifiedCandidateRow>,
    /// Exact affine rank after removing this row, when redundancy was checked.
    pub rank_without_row: Option<ExactAffineRankReport>,
}

/// Failed-constraint diagnostics with counts from the original replay.
///
/// Queries summarize the retained diagnostic statuses. They do not recheck the
/// attached candidate or rank proofs. An empty list alone cannot prove acceptance.
#[derive(Clone, Debug, PartialEq)]
pub struct FailedConstraintReport {
    /// Rows that are failed, unresolved, proposal-only, or rank-redundant.
    pub rows: Vec<FailedConstraintRow>,
    /// Candidate certification consumed by the diagnostic pass.
    pub certification: CandidateCertificationReport,
    /// Exact affine rank of the original analysis problem.
    pub affine_rank: ExactAffineRankReport,
    /// Number of rows that block accepting the current candidate.
    pub blocking_rows: usize,
    /// Number of structurally certified contradictions.
    pub certified_contradictions: usize,
    /// Number of nonconstant candidate violations.
    pub certified_candidate_violations: usize,
    /// Number of exact rank-redundant rows.
    pub rank_redundant_rows: usize,
    /// Number of rows with lossy/proposal-only evidence.
    pub did_not_converge_only_rows: usize,
    /// Number of rows with domain failures.
    pub domain_failure_rows: usize,
    /// Number of rows left bounded-unknown.
    pub bounded_unknown_rows: usize,
}

/// Result of deactivating one blocking row during failed-constraint search.
///
/// Deactivation preserves the candidate bindings. Clearing all blocking rows
/// can include deactivating the last active row.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum FailedConstraintRemovalStatus {
    /// Removing this single row clears every blocking diagnostic row.
    ClearsAllBlockingRows,
    /// Blocking rows remain after this row is removed.
    StillBlocking {
        /// Number of blocking rows in the reduced problem.
        blocking_rows: usize,
    },
}

/// One single-row failed-constraint removal probe.
#[derive(Clone, Debug, PartialEq)]
pub struct FailedConstraintRemovalProbe {
    /// Source constraint index deactivated for this probe.
    pub constraint_index: usize,
    /// Constraint name copied for diagnostics.
    pub name: String,
    /// Original diagnostic status that made this row blocking.
    pub original_status: FailedConstraintStatus,
    /// Result after deactivating only this row.
    pub removal_status: FailedConstraintRemovalStatus,
}

/// Deterministic single-row removal-search report.
#[derive(Clone, Debug, PartialEq)]
pub struct FailedConstraintRemovalSearchReport {
    /// Original exact failed-constraint diagnostics.
    pub original: FailedConstraintReport,
    /// One probe per original blocking row.
    pub probes: Vec<FailedConstraintRemovalProbe>,
    /// Number of probes whose single removal clears all blocking rows.
    pub clearing_single_removals: usize,
}

/// One two-row failed-constraint removal probe.
#[derive(Clone, Debug, PartialEq)]
pub struct FailedConstraintPairRemovalProbe {
    /// First source constraint index deactivated for this probe.
    pub first_constraint_index: usize,
    /// Second source constraint index deactivated for this probe.
    pub second_constraint_index: usize,
    /// First constraint name copied for diagnostics.
    pub first_name: String,
    /// Second constraint name copied for diagnostics.
    pub second_name: String,
    /// Result after deactivating this pair.
    pub removal_status: FailedConstraintRemovalStatus,
}

/// Deterministic two-row removal-search report.
#[derive(Clone, Debug, PartialEq)]
pub struct FailedConstraintPairRemovalSearchReport {
    /// Original exact failed-constraint diagnostics.
    pub original: FailedConstraintReport,
    /// One probe per pair of original blocking rows.
    pub probes: Vec<FailedConstraintPairRemovalProbe>,
    /// Number of pairs whose removal clears all blocking rows.
    pub clearing_pair_removals: usize,
}

/// One bounded set-removal probe for failed-constraint diagnostics.
#[derive(Clone, Debug, PartialEq)]
pub struct FailedConstraintSetRemovalProbe {
    /// Source constraint indices deactivated for this probe, in strictly increasing order.
    pub constraint_indices: Vec<usize>,
    /// Constraint names copied for diagnostics in the same order as
    /// [`Self::constraint_indices`].
    pub names: Vec<String>,
    /// Result after deactivating this set.
    pub removal_status: FailedConstraintRemovalStatus,
}

impl FailedConstraintSetRemovalProbe {
    /// Require a clearing outcome and a nonempty set in the source order used by the search.
    /// This checks the stored selection shape without replaying it against the problem.
    fn is_clearing_set(&self) -> bool {
        self.removal_status == FailedConstraintRemovalStatus::ClearsAllBlockingRows
            && !self.constraint_indices.is_empty()
            && self
                .constraint_indices
                .windows(2)
                .all(|pair| pair[0] < pair[1])
    }
}

/// Deterministic bounded-cardinality removal-search report.
///
/// This is a bounded exact replay search, not a full proof of global minimal
/// unsatisfiable cores. It gives callers a report-bearing way to ask whether
/// removing any blocking set up to `max_cardinality` clears the current
/// candidate. Every probe reruns exact failed-constraint diagnostics, following
/// the exact-geometric-computation model, rather than trusting numerical failed-solve labels.
#[derive(Clone, Debug, PartialEq)]
pub struct FailedConstraintSetRemovalSearchReport {
    /// Original exact failed-constraint diagnostics.
    pub original: FailedConstraintReport,
    /// Maximum set cardinality requested by the caller.
    pub max_cardinality: usize,
    /// One probe per blocking-row combination up to `max_cardinality`.
    pub probes: Vec<FailedConstraintSetRemovalProbe>,
    /// Number of probed sets whose removal clears all blocking rows.
    pub clearing_removals: usize,
}

/// Deterministic bounded minimal clearing-set report.
///
/// This report is a bounded exact replay minimizer for failed-constraint
/// displays. It searches blocking-row combinations by increasing cardinality
/// and stops after the first cardinality with at least one clearing set. That
/// makes the result minimal within `max_cardinality`, without claiming an
/// unbounded global unsatisfiable core. Every probe reruns exact diagnostics,
/// following the exact-geometric-computation model, so the minimizer never trusts proposal labels.
#[derive(Clone, Debug, PartialEq)]
pub struct FailedConstraintMinimalRemovalSearchReport {
    /// Original exact failed-constraint diagnostics.
    pub original: FailedConstraintReport,
    /// Maximum set cardinality requested by the caller.
    pub max_cardinality: usize,
    /// Minimal clearing cardinality found within the bound, if any.
    pub minimal_cardinality: Option<usize>,
    /// Probes at the minimal cardinality when a clearing set is found, or all
    /// probed cardinalities up to the exhausted bound when none is found.
    pub probes: Vec<FailedConstraintSetRemovalProbe>,
    /// Number of minimal-cardinality probes whose removal clears all blocking rows.
    pub clearing_removals: usize,
}

impl FailedConstraintReport {
    /// Check for a current blocking status, independently of the original count.
    pub fn has_blocking_rows(&self) -> bool {
        self.rows
            .iter()
            .any(|row| row.status.blocks_candidate_acceptance())
    }

    /// Require nonempty, exclusively rank-redundant diagnostics and consistent category counts.
    pub fn only_rank_redundancy(&self) -> bool {
        !self.rows.is_empty()
            && self.blocking_rows == 0
            && self.certified_contradictions == 0
            && self.certified_candidate_violations == 0
            && self.rank_redundant_rows == self.rows.len()
            && self.did_not_converge_only_rows == 0
            && self.domain_failure_rows == 0
            && self.bounded_unknown_rows == 0
            && self
                .rows
                .iter()
                .all(|row| row.status == FailedConstraintStatus::RankRedundant)
    }
}

impl FailedConstraintRemovalSearchReport {
    /// Check for a retained probe that cleared all blockers, even if it removed the last row.
    pub fn has_single_removal_resolution(&self) -> bool {
        self.probes.iter().any(|probe| {
            probe.removal_status == FailedConstraintRemovalStatus::ClearsAllBlockingRows
        })
    }
}

impl FailedConstraintPairRemovalSearchReport {
    /// Check for a retained clearing probe with two distinct source indices.
    pub fn has_pair_removal_resolution(&self) -> bool {
        self.probes.iter().any(|probe| {
            probe.first_constraint_index != probe.second_constraint_index
                && probe.removal_status == FailedConstraintRemovalStatus::ClearsAllBlockingRows
        })
    }
}

impl FailedConstraintSetRemovalSearchReport {
    /// Check for a retained clearing set in increasing source order within the current bound.
    pub fn has_removal_resolution(&self) -> bool {
        self.probes.iter().any(|probe| {
            probe.constraint_indices.len() <= self.max_cardinality && probe.is_clearing_set()
        })
    }
}

impl FailedConstraintMinimalRemovalSearchReport {
    /// Require a retained clearing set in increasing source order at the recorded minimum
    /// within the current bound. Smaller failed trials are discarded on success, so the
    /// retained probes alone cannot independently establish minimality.
    pub fn has_minimal_removal_resolution(&self) -> bool {
        self.minimal_cardinality.is_some_and(|size| {
            size <= self.max_cardinality
                && self
                    .probes
                    .iter()
                    .any(|probe| probe.constraint_indices.len() == size && probe.is_clearing_set())
        })
    }
}

/// Certify a candidate and emit exact failed-constraint diagnostics.
pub fn diagnose_failed_constraints(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
) -> FailedConstraintReport {
    diagnose_failed_constraints_with_config(
        analysis,
        context,
        CandidateCertificationConfig::default(),
        CandidateCertificationConfig::default().min_precision,
    )
}

/// Probe each blocking row by deactivating it and rerunning exact diagnostics.
///
/// This is deliberately a first-order failed-constraint search, not a full
/// minimal unsat-core extractor. It gives UI and API callers a certified,
/// deterministic candidate list for "try removing this one constraint" while
/// bounded multi-row minimization is handled by
/// [`search_failed_constraint_minimal_removals`].
pub fn search_failed_constraint_single_removals(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
) -> FailedConstraintRemovalSearchReport {
    search_failed_constraint_single_removals_with_config(
        analysis,
        context,
        CandidateCertificationConfig::default(),
        CandidateCertificationConfig::default().min_precision,
    )
}

/// Probe every pair of blocking rows by deactivating both rows.
///
/// This is the first bounded multi-row search layer. It is useful when no
/// single removal clears the candidate but a pair does. It remains deliberately
/// finite and report-bearing rather than a general minimal unsat-core
/// extractor; each pair is replayed through exact diagnostics following the exact-geometric-computation model.
pub fn search_failed_constraint_pair_removals(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
) -> FailedConstraintPairRemovalSearchReport {
    search_failed_constraint_pair_removals_with_config(
        analysis,
        context,
        CandidateCertificationConfig::default(),
        CandidateCertificationConfig::default().min_precision,
    )
}

/// Probe all blocking-row sets up to `max_cardinality`.
///
/// This generalizes the single and pair helpers while keeping the search
/// explicitly bounded. `max_cardinality == 0` returns the original diagnostic
/// report with no probes.
pub fn search_failed_constraint_set_removals(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    max_cardinality: usize,
) -> FailedConstraintSetRemovalSearchReport {
    search_failed_constraint_set_removals_with_config(
        analysis,
        context,
        max_cardinality,
        CandidateCertificationConfig::default(),
        CandidateCertificationConfig::default().min_precision,
    )
}

/// Search for minimal clearing blocking-row sets up to `max_cardinality`.
///
/// The search is bounded and cardinality-ordered. If no clearing set exists
/// within the bound, the report contains every probe up to that bound and
/// [`FailedConstraintMinimalRemovalSearchReport::minimal_cardinality`] is
/// `None`. If a clearing set exists, only probes at the first clearing
/// cardinality are retained in the final report.
pub fn search_failed_constraint_minimal_removals(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    max_cardinality: usize,
) -> FailedConstraintMinimalRemovalSearchReport {
    search_failed_constraint_minimal_removals_with_config(
        analysis,
        context,
        max_cardinality,
        CandidateCertificationConfig::default(),
        CandidateCertificationConfig::default().min_precision,
    )
}

/// Search for minimal clearing blocking-row sets with explicit certification
/// and rank policies.
pub fn search_failed_constraint_minimal_removals_with_config(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    max_cardinality: usize,
    certification_config: CandidateCertificationConfig,
    rank_min_precision: i32,
) -> FailedConstraintMinimalRemovalSearchReport {
    let original = diagnose_failed_constraints_with_config(
        analysis,
        context,
        certification_config,
        rank_min_precision,
    );
    let blocking = original
        .rows
        .iter()
        .filter(|row| row.status.blocks_candidate_acceptance())
        .collect::<Vec<_>>();
    let capped_cardinality = max_cardinality.min(blocking.len());
    let mut exhausted_probes = Vec::new();
    for size in 1..=capped_cardinality {
        let mut selected = Vec::with_capacity(size);
        let mut cardinality_probes = Vec::new();
        let mut clearing_removals = 0;
        collect_failed_constraint_set_removal_probes(
            analysis,
            context,
            &blocking,
            size,
            0,
            &mut selected,
            certification_config,
            rank_min_precision,
            &mut cardinality_probes,
            &mut clearing_removals,
        );
        if clearing_removals > 0 {
            return FailedConstraintMinimalRemovalSearchReport {
                original,
                max_cardinality,
                minimal_cardinality: Some(size),
                probes: cardinality_probes,
                clearing_removals,
            };
        }
        exhausted_probes.extend(cardinality_probes);
    }
    FailedConstraintMinimalRemovalSearchReport {
        original,
        max_cardinality,
        minimal_cardinality: None,
        probes: exhausted_probes,
        clearing_removals: 0,
    }
}

/// Probe bounded blocking-row sets with explicit certification and rank
/// policies.
pub fn search_failed_constraint_set_removals_with_config(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    max_cardinality: usize,
    certification_config: CandidateCertificationConfig,
    rank_min_precision: i32,
) -> FailedConstraintSetRemovalSearchReport {
    let original = diagnose_failed_constraints_with_config(
        analysis,
        context,
        certification_config,
        rank_min_precision,
    );
    let blocking = original
        .rows
        .iter()
        .filter(|row| row.status.blocks_candidate_acceptance())
        .collect::<Vec<_>>();
    let capped_cardinality = max_cardinality.min(blocking.len());
    let mut probes = Vec::new();
    let mut clearing_removals = 0;
    for size in 1..=capped_cardinality {
        let mut selected = Vec::with_capacity(size);
        collect_failed_constraint_set_removal_probes(
            analysis,
            context,
            &blocking,
            size,
            0,
            &mut selected,
            certification_config,
            rank_min_precision,
            &mut probes,
            &mut clearing_removals,
        );
    }
    FailedConstraintSetRemovalSearchReport {
        original,
        max_cardinality,
        probes,
        clearing_removals,
    }
}

/// Probe every blocking-row pair with explicit certification and rank policies.
pub fn search_failed_constraint_pair_removals_with_config(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    certification_config: CandidateCertificationConfig,
    rank_min_precision: i32,
) -> FailedConstraintPairRemovalSearchReport {
    let original = diagnose_failed_constraints_with_config(
        analysis,
        context,
        certification_config,
        rank_min_precision,
    );
    let blocking = original
        .rows
        .iter()
        .filter(|row| row.status.blocks_candidate_acceptance())
        .collect::<Vec<_>>();
    let mut probes = Vec::new();
    let mut clearing_pair_removals = 0;
    for first in 0..blocking.len() {
        for second in (first + 1)..blocking.len() {
            let first_row = blocking[first];
            let second_row = blocking[second];
            let mut reduced = analysis.problem().clone();
            if let Some(constraint) = reduced.constraints.get_mut(first_row.constraint_index) {
                constraint.active = false;
            }
            if let Some(constraint) = reduced.constraints.get_mut(second_row.constraint_index) {
                constraint.active = false;
            }
            let reduced_analysis = reduced.analyze();
            let reduced_report = diagnose_failed_constraints_with_config(
                &reduced_analysis,
                context,
                certification_config,
                rank_min_precision,
            );
            let removal_status = if reduced_report.blocking_rows == 0 {
                clearing_pair_removals += 1;
                FailedConstraintRemovalStatus::ClearsAllBlockingRows
            } else {
                FailedConstraintRemovalStatus::StillBlocking {
                    blocking_rows: reduced_report.blocking_rows,
                }
            };
            probes.push(FailedConstraintPairRemovalProbe {
                first_constraint_index: first_row.constraint_index,
                second_constraint_index: second_row.constraint_index,
                first_name: first_row.name.clone(),
                second_name: second_row.name.clone(),
                removal_status,
            });
        }
    }
    FailedConstraintPairRemovalSearchReport {
        original,
        probes,
        clearing_pair_removals,
    }
}

/// Probe each blocking row with explicit certification and rank policies.
pub fn search_failed_constraint_single_removals_with_config(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    certification_config: CandidateCertificationConfig,
    rank_min_precision: i32,
) -> FailedConstraintRemovalSearchReport {
    let original = diagnose_failed_constraints_with_config(
        analysis,
        context,
        certification_config,
        rank_min_precision,
    );
    let mut probes = Vec::new();
    let mut clearing_single_removals = 0;
    for row in original
        .rows
        .iter()
        .filter(|row| row.status.blocks_candidate_acceptance())
    {
        let mut reduced = analysis.problem().clone();
        if let Some(constraint) = reduced.constraints.get_mut(row.constraint_index) {
            constraint.active = false;
        }
        let reduced_analysis = reduced.analyze();
        let reduced_report = diagnose_failed_constraints_with_config(
            &reduced_analysis,
            context,
            certification_config,
            rank_min_precision,
        );
        let removal_status = if reduced_report.blocking_rows == 0 {
            clearing_single_removals += 1;
            FailedConstraintRemovalStatus::ClearsAllBlockingRows
        } else {
            FailedConstraintRemovalStatus::StillBlocking {
                blocking_rows: reduced_report.blocking_rows,
            }
        };
        probes.push(FailedConstraintRemovalProbe {
            constraint_index: row.constraint_index,
            name: row.name.clone(),
            original_status: row.status.clone(),
            removal_status,
        });
    }
    FailedConstraintRemovalSearchReport {
        original,
        probes,
        clearing_single_removals,
    }
}

/// Enumerate increasing indices into the blocking list. At each complete selection,
/// clone the problem, deactivate the selected source rows and replay the same bindings.
#[allow(clippy::too_many_arguments)]
fn collect_failed_constraint_set_removal_probes(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    blocking: &[&FailedConstraintRow],
    target_size: usize,
    start: usize,
    selected: &mut Vec<usize>,
    certification_config: CandidateCertificationConfig,
    rank_min_precision: i32,
    probes: &mut Vec<FailedConstraintSetRemovalProbe>,
    clearing_removals: &mut usize,
) {
    if selected.len() == target_size {
        let selected_rows = selected
            .iter()
            .map(|index| blocking[*index])
            .collect::<Vec<_>>();
        let mut reduced = analysis.problem().clone();
        for row in &selected_rows {
            if let Some(constraint) = reduced.constraints.get_mut(row.constraint_index) {
                constraint.active = false;
            }
        }
        let reduced_analysis = reduced.analyze();
        let reduced_report = diagnose_failed_constraints_with_config(
            &reduced_analysis,
            context,
            certification_config,
            rank_min_precision,
        );
        let removal_status = if reduced_report.blocking_rows == 0 {
            *clearing_removals += 1;
            FailedConstraintRemovalStatus::ClearsAllBlockingRows
        } else {
            FailedConstraintRemovalStatus::StillBlocking {
                blocking_rows: reduced_report.blocking_rows,
            }
        };
        probes.push(FailedConstraintSetRemovalProbe {
            constraint_indices: selected_rows
                .iter()
                .map(|row| row.constraint_index)
                .collect(),
            names: selected_rows.iter().map(|row| row.name.clone()).collect(),
            removal_status,
        });
        return;
    }

    let remaining_slots = target_size - selected.len();
    let last_start = blocking.len().saturating_sub(remaining_slots);
    for index in start..=last_start {
        selected.push(index);
        collect_failed_constraint_set_removal_probes(
            analysis,
            context,
            blocking,
            target_size,
            index + 1,
            selected,
            certification_config,
            rank_min_precision,
            probes,
            clearing_removals,
        );
        selected.pop();
    }
}

/// Certify a candidate and emit exact failed-constraint diagnostics with an
/// explicit residual-sign and affine-rank policy.
pub fn diagnose_failed_constraints_with_config(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    certification_config: CandidateCertificationConfig,
    rank_min_precision: i32,
) -> FailedConstraintReport {
    let certification = certify_candidate_with_config(analysis, context, certification_config);
    diagnose_failed_constraints_from_certification(analysis, certification, rank_min_precision)
}

/// Emit failed-constraint diagnostics from an already-built certification
/// report.
///
/// Supply the report from the same problem revision and active constraints.
/// This function consumes the supplied receipts and looks up the corresponding
/// source facts by constraint index. It does not re-evaluate the candidate.
/// A proved zero on an affine equality or soft row permits a removal rank
/// check, including a certified ball zero. Proposal-only and unresolved receipts
/// retain their own diagnostic status.
pub fn diagnose_failed_constraints_from_certification(
    analysis: &ProblemAnalysis<'_>,
    certification: CandidateCertificationReport,
    rank_min_precision: i32,
) -> FailedConstraintReport {
    let affine_rank = analyze_exact_affine_rank(analysis, rank_min_precision);
    let mut rows = Vec::new();

    for certification_row in &certification.rows {
        if let Some(status) = failure_status(analysis, certification_row) {
            rows.push(FailedConstraintRow {
                constraint_index: certification_row.constraint_index,
                name: certification_row.name.clone(),
                kind: certification_row.kind,
                status,
                certification: Some(certification_row.clone()),
                rank_without_row: None,
            });
        }
    }

    if matches!(
        affine_rank.status,
        ExactAffineRankStatus::Certified | ExactAffineRankStatus::Inconsistent
    ) {
        for certification_row in &certification.rows {
            if rows
                .iter()
                .any(|row| row.constraint_index == certification_row.constraint_index)
            {
                continue;
            }
            if !matches!(
                certification_row.kind,
                ConstraintKind::Equality | ConstraintKind::Soft
            ) || !certification_row.status.is_certified_satisfied()
            {
                continue;
            }
            let Some(rank_without_row) = rank_without_source_row(
                analysis,
                certification_row.constraint_index,
                rank_min_precision,
            ) else {
                continue;
            };
            if rank_without_row.status == affine_rank.status
                && rank_without_row.coefficient_rank == affine_rank.coefficient_rank
                && rank_without_row.augmented_rank == affine_rank.augmented_rank
            {
                rows.push(FailedConstraintRow {
                    constraint_index: certification_row.constraint_index,
                    name: certification_row.name.clone(),
                    kind: certification_row.kind,
                    status: FailedConstraintStatus::RankRedundant,
                    certification: Some(certification_row.clone()),
                    rank_without_row: Some(rank_without_row),
                });
            }
        }
    }

    rows.sort_by_key(|row| row.constraint_index);
    build_report(rows, certification, affine_rank)
}

/// Interpret one supplied receipt. Only a proved violation of a source row with
/// structurally constant degree establishes a contradiction for every candidate.
fn failure_status(
    analysis: &ProblemAnalysis<'_>,
    row: &CertifiedCandidateRow,
) -> Option<FailedConstraintStatus> {
    match &row.status {
        status if status.is_certified_violation() => {
            if analysis
                .constraints()
                .get(row.constraint_index)
                .is_some_and(|facts| facts.is_constant_row())
            {
                Some(FailedConstraintStatus::CertifiedContradiction)
            } else {
                Some(FailedConstraintStatus::CertifiedCandidateViolation)
            }
        }
        CertifiedCandidateStatus::LossyAdapterOnly { .. } => {
            Some(FailedConstraintStatus::DidNotConvergeOnly)
        }
        status if status.is_unknown() => Some(FailedConstraintStatus::BoundedUnknown),
        CertifiedCandidateStatus::DomainFailure { .. }
        | CertifiedCandidateStatus::InvalidBallRadius => {
            Some(FailedConstraintStatus::DomainFailure)
        }
        _ => None,
    }
}

/// Reanalyze a copy with one active affine equality or soft row disabled.
fn rank_without_source_row(
    analysis: &ProblemAnalysis<'_>,
    constraint_index: usize,
    min_precision: i32,
) -> Option<ExactAffineRankReport> {
    let constraint = analysis.problem().constraints.get(constraint_index)?;
    if !constraint.active
        || !matches!(
            constraint.kind,
            ConstraintKind::Equality | ConstraintKind::Soft
        )
        || analysis.affine_residuals().get(constraint_index)?.is_none()
    {
        return None;
    }
    let mut reduced = analysis.problem().clone();
    reduced.constraints[constraint_index].active = false;
    let reduced_analysis = reduced.analyze();
    Some(analyze_exact_affine_rank(&reduced_analysis, min_precision))
}

/// Retain replay and rank evidence and count blocking, redundant and failed rows by cause.
fn build_report(
    rows: Vec<FailedConstraintRow>,
    certification: CandidateCertificationReport,
    affine_rank: ExactAffineRankReport,
) -> FailedConstraintReport {
    let blocking_rows = rows
        .iter()
        .filter(|row| row.status.blocks_candidate_acceptance())
        .count();
    let certified_contradictions = rows
        .iter()
        .filter(|row| row.status == FailedConstraintStatus::CertifiedContradiction)
        .count();
    let certified_candidate_violations = rows
        .iter()
        .filter(|row| row.status == FailedConstraintStatus::CertifiedCandidateViolation)
        .count();
    let rank_redundant_rows = rows
        .iter()
        .filter(|row| row.status == FailedConstraintStatus::RankRedundant)
        .count();
    let did_not_converge_only_rows = rows
        .iter()
        .filter(|row| row.status == FailedConstraintStatus::DidNotConvergeOnly)
        .count();
    let domain_failure_rows = rows
        .iter()
        .filter(|row| row.status == FailedConstraintStatus::DomainFailure)
        .count();
    let bounded_unknown_rows = rows
        .iter()
        .filter(|row| row.status == FailedConstraintStatus::BoundedUnknown)
        .count();

    FailedConstraintReport {
        rows,
        certification,
        affine_rank,
        blocking_rows,
        certified_contradictions,
        certified_candidate_violations,
        rank_redundant_rows,
        did_not_converge_only_rows,
        domain_failure_rows,
        bounded_unknown_rows,
    }
}
