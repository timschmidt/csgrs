//! Replay independent candidate bindings in input order, retaining per-row evidence.
//! The scheduling API separately materializes ordered chunks of active source indices.

use crate::analysis::ProblemAnalysis;
use crate::certification::{
    CandidateCertificationConfig, CandidateCertificationReport, certify_candidate_with_config,
};
use crate::eval::EvaluationContext;

/// Error returned while building a deterministic batch predicate schedule.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BatchPredicateScheduleError {
    /// Work items must contain at least one active source row.
    ZeroRowsPerWorkItem,
    /// The item count overflowed or storage for the complete schedule could not be reserved.
    CapacityUnavailable,
}

/// Configuration for deterministic candidate-row work scheduling.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct BatchPredicateScheduleConfig {
    /// Maximum active source rows placed into one work item.
    pub max_rows_per_work_item: usize,
}

impl Default for BatchPredicateScheduleConfig {
    /// Place each active source row in its own work item.
    fn default() -> Self {
        Self {
            max_rows_per_work_item: 1,
        }
    }
}

/// One deterministic candidate-row work item.
///
/// Identifies an ordered slice of source constraints for one candidate. Each work
/// item owns its indices, so the schedule can outlive the borrowed analysis.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct BatchPredicateWorkItem {
    /// Stable work-item ordinal.
    pub work_index: usize,
    /// Candidate context index from caller input order.
    pub candidate_index: usize,
    /// Source constraint indices included in this work item.
    pub source_constraints: Vec<usize>,
}

/// Deterministic schedule for batched candidate predicate replay.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct BatchPredicateScheduleReport {
    /// Number of candidate contexts scheduled.
    pub candidate_count: usize,
    /// Number of active source rows per candidate.
    pub active_row_count: usize,
    /// Maximum active source rows requested per work item.
    pub max_rows_per_work_item: usize,
    /// Stable work items in execution/report order.
    pub work_items: Vec<BatchPredicateWorkItem>,
}

impl BatchPredicateScheduleReport {
    /// Number of work items in the deterministic schedule.
    pub fn work_item_count(&self) -> usize {
        self.work_items.len()
    }
}

/// Batch-level status for one candidate replay.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BatchCandidateStatus {
    /// At least one active row was present and all were certified satisfied.
    Certified,
    /// A certified violation was found and no row failed replay.
    Rejected,
    /// Replay has no active rows, or unresolved evidence remains
    /// without a violation or evaluation error.
    Unknown,
    /// At least one row failed during exact residual evaluation. Inspect
    /// the nested certification for the cause and any separate violations.
    ReplayFailure,
}

/// Deterministic replay result for one candidate in a batch.
#[derive(Clone, Debug, PartialEq)]
pub struct BatchCandidateReplay {
    /// Candidate ordinal from the caller-supplied input order.
    pub candidate_index: usize,
    /// Exact replay report for this candidate.
    pub certification: CandidateCertificationReport,
    /// Candidate-level status derived from the row report.
    pub status: BatchCandidateStatus,
    /// First source constraint index that did not certify satisfied.
    pub first_failed_constraint: Option<usize>,
    /// Source constraints with certified violations.
    pub violated_constraints: Vec<usize>,
    /// Source constraints left explicitly uncertain.
    pub unknown_constraints: Vec<usize>,
    /// Source constraints that failed exact residual evaluation.
    pub replay_failure_constraints: Vec<usize>,
}

/// Deterministic batch certification report.
#[derive(Clone, Debug, PartialEq)]
pub struct BatchCandidateCertificationReport {
    /// Per-candidate reports in input order.
    pub candidates: Vec<BatchCandidateReplay>,
    /// Number of candidate contexts examined.
    pub candidate_count: usize,
    /// Number of candidates certified as exact solutions.
    pub certified_candidates: usize,
    /// Number rejected by certified violations without evaluation failures.
    pub rejected_candidates: usize,
    /// Number with an empty or unresolved replay and no violation or failure.
    pub unknown_candidates: usize,
    /// Number of candidates with exact evaluation failures.
    pub replay_failure_candidates: usize,
}

impl BatchCandidateCertificationReport {
    /// Look for a retained certified candidate with proof in every
    /// active row and no conflicting diagnostics. Batch counts describe
    /// the original replay and cannot replace a removed witness.
    pub fn has_certified_candidate(&self) -> bool {
        self.candidates.iter().any(|candidate| {
            candidate.status == BatchCandidateStatus::Certified
                && candidate.first_failed_constraint.is_none()
                && candidate.violated_constraints.is_empty()
                && candidate.unknown_constraints.is_empty()
                && candidate.replay_failure_constraints.is_empty()
                && candidate.certification.all_satisfied()
        })
    }
}

/// Certify candidate contexts in deterministic input order with the default
/// replay policy.
pub fn certify_candidate_batch(
    analysis: &ProblemAnalysis<'_>,
    candidates: &[EvaluationContext],
) -> BatchCandidateCertificationReport {
    certify_candidate_batch_with_config(
        analysis,
        candidates,
        CandidateCertificationConfig::default(),
    )
}

/// Certify candidate contexts in deterministic input order with an explicit
/// replay policy.
///
/// This is intentionally a report-oriented facade over
/// [`crate::certify_candidate_with_config`]. Future parallel implementations
/// can split the same independent candidate work, but they must preserve this
/// stable output order and the failed-row probes.
pub fn certify_candidate_batch_with_config(
    analysis: &ProblemAnalysis<'_>,
    candidates: &[EvaluationContext],
    config: CandidateCertificationConfig,
) -> BatchCandidateCertificationReport {
    let candidates = candidates
        .iter()
        .enumerate()
        .map(|(candidate_index, context)| {
            let certification = certify_candidate_with_config(analysis, context, config);
            replay_from_certification(candidate_index, certification)
        })
        .collect::<Vec<_>>();

    let certified_candidates = candidates
        .iter()
        .filter(|candidate| candidate.status == BatchCandidateStatus::Certified)
        .count();
    let rejected_candidates = candidates
        .iter()
        .filter(|candidate| candidate.status == BatchCandidateStatus::Rejected)
        .count();
    let unknown_candidates = candidates
        .iter()
        .filter(|candidate| candidate.status == BatchCandidateStatus::Unknown)
        .count();
    let replay_failure_candidates = candidates
        .iter()
        .filter(|candidate| candidate.status == BatchCandidateStatus::ReplayFailure)
        .count();

    BatchCandidateCertificationReport {
        candidate_count: candidates.len(),
        candidates,
        certified_candidates,
        rejected_candidates,
        unknown_candidates,
        replay_failure_candidates,
    }
}

/// Build a deterministic candidate/row work schedule for exact replay.
///
/// Emit chunks in candidate order and active source order. A zero chunk size is always
/// invalid. With zero candidates or zero active rows, the report has no work items.
/// Each nonempty schedule stores a copy of every active index per candidate. Count
/// overflow and failed storage reservations return an error before publishing a schedule.
pub fn schedule_candidate_batch_predicates(
    analysis: &ProblemAnalysis<'_>,
    candidate_count: usize,
    config: BatchPredicateScheduleConfig,
) -> Result<BatchPredicateScheduleReport, BatchPredicateScheduleError> {
    if config.max_rows_per_work_item == 0 {
        return Err(BatchPredicateScheduleError::ZeroRowsPerWorkItem);
    }

    let active_row_count = analysis.facts().active_constraint_count;
    let mut report = BatchPredicateScheduleReport {
        candidate_count,
        active_row_count,
        max_rows_per_work_item: config.max_rows_per_work_item,
        work_items: Vec::new(),
    };
    if active_row_count == 0 || candidate_count == 0 {
        return Ok(report);
    }
    let unavailable = BatchPredicateScheduleError::CapacityUnavailable;
    let item_count = active_row_count
        .div_ceil(config.max_rows_per_work_item)
        .checked_mul(candidate_count)
        .ok_or(unavailable)?;
    report
        .work_items
        .try_reserve_exact(item_count)
        .map_err(|_| unavailable)?;

    let mut active_rows = Vec::new();
    active_rows
        .try_reserve_exact(active_row_count)
        .map_err(|_| unavailable)?;
    active_rows.extend(
        analysis
            .constraints()
            .iter()
            .enumerate()
            .filter_map(|(source_constraint, facts)| facts.active.then_some(source_constraint)),
    );
    for candidate_index in 0..candidate_count {
        for chunk in active_rows.chunks(config.max_rows_per_work_item) {
            let mut source_constraints = Vec::new();
            source_constraints
                .try_reserve_exact(chunk.len())
                .map_err(|_| unavailable)?;
            source_constraints.extend_from_slice(chunk);
            report.work_items.push(BatchPredicateWorkItem {
                work_index: report.work_items.len(),
                candidate_index,
                source_constraints,
            });
        }
    }
    Ok(report)
}

/// Retain each failure’s source index and classify the candidate in replay failure,
/// violation, unresolved, then certified order. An empty replay is unresolved.
fn replay_from_certification(
    candidate_index: usize,
    certification: CandidateCertificationReport,
) -> BatchCandidateReplay {
    let violated_constraints = certification
        .rows
        .iter()
        .filter(|row| row.status.is_certified_violation())
        .map(|row| row.constraint_index)
        .collect::<Vec<_>>();
    let unknown_constraints = certification
        .rows
        .iter()
        .filter(|row| row.status.is_unknown())
        .map(|row| row.constraint_index)
        .collect::<Vec<_>>();
    let replay_failure_constraints = certification
        .rows
        .iter()
        .filter(|row| row.status.is_replay_failure())
        .map(|row| row.constraint_index)
        .collect::<Vec<_>>();

    let first_failed_constraint = certification
        .rows
        .iter()
        .find(|row| !row.status.is_certified_satisfied())
        .map(|row| row.constraint_index);
    let status = if !replay_failure_constraints.is_empty() {
        BatchCandidateStatus::ReplayFailure
    } else if !violated_constraints.is_empty() {
        BatchCandidateStatus::Rejected
    } else if !unknown_constraints.is_empty() {
        BatchCandidateStatus::Unknown
    } else if certification.all_satisfied() {
        BatchCandidateStatus::Certified
    } else {
        BatchCandidateStatus::Unknown
    };

    BatchCandidateReplay {
        candidate_index,
        certification,
        status,
        first_failed_constraint,
        violated_constraints,
        unknown_constraints,
        replay_failure_constraints,
    }
}

/// Deterministic ordering, empty domains, invalid capacities, and generated schedule coverage.
#[cfg(test)]
mod tests {
    use proptest::prelude::*;

    use super::*;
    use crate::{Constraint, Expr, Problem, SymbolId};
    use hyperreal::Real;

    /// Mark the middle row in each three-row group inactive, preserving source-index gaps.
    fn problem_with_rows(row_count: usize) -> Problem {
        let x = Expr::symbol(SymbolId(0), "x");
        let mut problem = Problem::default();
        problem.add_variable("x", Real::zero());
        for row in 0..row_count {
            let mut constraint = Constraint::equality(format!("row {row}"), x.clone());
            constraint.active = row % 3 != 1;
            problem.add_constraint(constraint);
        }
        problem
    }

    /// Check candidate-major chunks that skip inactive rows and retain a final short chunk.
    #[test]
    fn predicate_schedule_chunks_active_rows_deterministically() {
        let problem = problem_with_rows(5);
        let analysis = problem.analyze();
        let schedule = schedule_candidate_batch_predicates(
            &analysis,
            2,
            BatchPredicateScheduleConfig {
                max_rows_per_work_item: 2,
            },
        )
        .unwrap();

        assert_eq!(schedule.candidate_count, 2);
        assert_eq!(schedule.active_row_count, 3);
        assert_eq!(schedule.work_item_count(), 4);
        assert_eq!(schedule.work_items[0].candidate_index, 0);
        assert_eq!(schedule.work_items[0].source_constraints, vec![0, 2]);
        assert_eq!(schedule.work_items[1].source_constraints, vec![3]);
        assert_eq!(schedule.work_items[2].candidate_index, 1);
        assert_eq!(schedule.work_items[2].source_constraints, vec![0, 2]);
    }

    /// Even a maximal candidate count has no work when every source constraint is inactive.
    #[test]
    fn empty_active_set_needs_no_candidate_iteration() {
        let mut problem = problem_with_rows(3);
        for row in &mut problem.constraints {
            row.active = false;
        }
        let report = schedule_candidate_batch_predicates(
            &problem.analyze(),
            usize::MAX,
            BatchPredicateScheduleConfig::default(),
        )
        .unwrap();
        assert!(report.work_items.is_empty());
        assert_eq!(report.candidate_count, usize::MAX);
        assert_eq!(report.active_row_count, 0);
    }

    /// One active row overflows vector capacity, and several also overflow the item count.
    /// Both requests fail before any work is published and a smaller retry still succeeds.
    #[test]
    fn unrepresentable_schedules_return_a_capacity_error() {
        for source_count in [1, 3] {
            let problem = problem_with_rows(source_count);
            let analysis = problem.analyze();
            let config = BatchPredicateScheduleConfig::default();
            assert_eq!(
                schedule_candidate_batch_predicates(&analysis, usize::MAX, config),
                Err(BatchPredicateScheduleError::CapacityUnavailable)
            );
            let retry = schedule_candidate_batch_predicates(&analysis, 1, config).unwrap();
            assert_eq!(
                retry.work_items.len(),
                analysis.facts().active_constraint_count
            );
        }
    }

    /// A chunk size of zero has no valid partition and returns a typed configuration error.
    #[test]
    fn predicate_schedule_rejects_zero_sized_chunks() {
        let problem = problem_with_rows(1);
        let analysis = problem.analyze();

        assert_eq!(
            schedule_candidate_batch_predicates(
                &analysis,
                1,
                BatchPredicateScheduleConfig {
                    max_rows_per_work_item: 0,
                },
            )
            .unwrap_err(),
            BatchPredicateScheduleError::ZeroRowsPerWorkItem
        );
    }

    proptest! {
        /// Every active source index appears once per candidate in source order.
        #[test]
        fn generated_predicate_schedules_cover_every_active_row_per_candidate(
            row_count in 0_usize..32,
            candidate_count in 0_usize..16,
            chunk in 1_usize..8,
        ) {
            let problem = problem_with_rows(row_count);
            let analysis = problem.analyze();
            let schedule = schedule_candidate_batch_predicates(
                &analysis,
                candidate_count,
                BatchPredicateScheduleConfig { max_rows_per_work_item: chunk },
            ).unwrap();
            let active_rows = analysis
                .constraints()
                .iter()
                .enumerate()
                .filter_map(|(source_constraint, facts)| facts.active.then_some(source_constraint))
                .collect::<Vec<_>>();

            prop_assert_eq!(schedule.active_row_count, active_rows.len());
            prop_assert_eq!(schedule.candidate_count, candidate_count);
            for candidate_index in 0..candidate_count {
                let scheduled_rows = schedule
                    .work_items
                    .iter()
                    .filter(|item| item.candidate_index == candidate_index)
                    .flat_map(|item| item.source_constraints.iter().copied())
                    .collect::<Vec<_>>();
                prop_assert_eq!(scheduled_rows, active_rows.as_slice());
            }
            let work_indices_are_stable = schedule
                .work_items
                .iter()
                .enumerate()
                .all(|(index, item)| item.work_index == index);
            prop_assert!(work_indices_are_stable);
        }
    }
}
