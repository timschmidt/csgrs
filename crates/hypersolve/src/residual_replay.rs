//! Replay a proposed solution against a rectangular linear system by evaluating `A*x − b`.
//!
//! Dense replay retains each sign decision's certainty under the caller's policy.
//! Sparse replay combines duplicate entries and requires strict sign decisions.
//! Both return residuals in equation order. With zero equations, every candidate
//! of the declared width satisfies the system. Replay establishes feasibility
//! only. See [`crate::bareiss`] for solving square linear systems.
//!
//! Assembly and replay check table reservations and poll the active solver work
//! scope. These checks do not bound individual scalar operations, their internal
//! allocations or total work. The sign refinement floor is a first attempt.

use crate::integer_interpolation::reserved_row;
use std::collections::{HashMap, TryReserveError};

use hyperlimit::{Certainty as PredicateCertainty, PredicateOutcome, PredicatePolicy, Sign};
use hyperreal::{CertifiedRealSign, Real, RealSign};

/// Error returned by dense residual replay.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum DenseResidualReplayError {
    /// The residual vector or the corresponding sign receipts could not be reserved.
    StorageUnavailable,
    /// The active work scope denied completion of the replay.
    WorkDenied(
        /// First recorded denial, including its original kind and quantities.
        crate::work_budget::BudgetExceeded,
    ),
    /// Matrix, right-hand side, or candidate dimensions do not match.
    DimensionMismatch,
    /// A residual sign could not be certified within the requested bound.
    UnknownResidual,
}

/// Error returned by sparse residual replay.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SparseResidualReplayError {
    /// Assembly or replay could not reserve its index, rows or report storage.
    StorageUnavailable,
    /// A work limit or cancellation stopped assembly or replay.
    WorkDenied(
        /// First denial recorded in the active solver scope.
        crate::work_budget::BudgetExceeded,
    ),
    /// Matrix shape, right-hand side, or candidate dimensions do not match.
    DimensionMismatch,
    /// A sparse term addressed a row or column outside the declared shape.
    TermOutOfBounds {
        /// Offending term row.
        row: usize,
        /// Offending term column.
        column: usize,
    },
    /// A residual sign remained unknown after bounded refinement and the
    /// strict exact predicate cascade.
    UnknownResidual,
}

impl From<TryReserveError> for SparseResidualReplayError {
    /// A refused table cannot be treated as a missing coefficient or an empty report.
    fn from(_: TryReserveError) -> Self {
        Self::StorageUnavailable
    }
}

/// Poll the active work scope without charging a refinement or promotion.
fn check_sparse_work() -> Result<(), SparseResidualReplayError> {
    crate::work_budget::check_work().map_err(SparseResidualReplayError::WorkDenied)
}

/// Policy-qualified sign of one exact dense residual.
#[derive(Clone, Debug, PartialEq)]
pub struct DenseResidualReplayRow {
    /// Row index in the source dense system.
    pub row_index: usize,
    /// Sign selected for this residual under the replay policy.
    pub sign: RealSign,
    /// Evidence strength for the residual sign decision.
    pub certainty: PredicateCertainty,
}

/// One exact sparse coefficient in a linear residual system.
///
/// Terms encode `A[row, column] += coefficient`. Repeated `(row, column)`
/// entries are valid and are accumulated exactly during replay, which matches
/// sparse assembly workflows such as MNA stamping while preserving the exact
/// construction/proof split at the final residual sign decision.
#[derive(Clone, Debug, PartialEq)]
pub struct SparseResidualTerm {
    /// Row receiving this coefficient.
    pub row: usize,
    /// Candidate coordinate multiplied by this coefficient.
    pub column: usize,
    /// Exact coefficient value.
    pub coefficient: Real,
}

/// Exact replay evidence for one sparse residual row.
#[derive(Clone, Debug, PartialEq)]
pub struct SparseResidualReplayRow {
    /// Row index in the source sparse system.
    pub row_index: usize,
    /// Exact residual value `A[row] * x - b[row]`.
    pub residual: Real,
    /// Certified residual sign.
    pub sign: RealSign,
}

/// Exact residual replay report for a dense linear system.
#[derive(Clone, Debug, PartialEq)]
pub struct DenseResidualReplayReport {
    /// Residual vector `A*x - b`.
    pub residuals: Vec<Real>,
    /// Sign and certainty of each residual in row order.
    pub rows: Vec<DenseResidualReplayRow>,
    /// True when every sign was classified as zero. Inspect `certainty` to determine
    /// whether any zero decision consumed the approximate terminal.
    pub accepted: bool,
    /// Weakest residual-sign evidence consumed by the replay.
    pub certainty: PredicateCertainty,
}

/// Exact residual replay report for a sparse linear system.
#[derive(Clone, Debug, PartialEq)]
pub struct SparseResidualReplayReport {
    /// Residual vector `A*x - b`.
    pub residuals: Vec<Real>,
    /// Per-row certified residual signs.
    pub rows: Vec<SparseResidualReplayRow>,
    /// True when every residual was certified zero.
    pub accepted: bool,
}

/// Assembled sparse linear residual system for repeated exact replay.
///
/// Reuse the same rectangular matrix and right-hand side across candidates.
/// A successful assembly establishes the shape and coefficient sums only.
/// Each replay still requires strict signs of all residuals.
#[derive(Clone, Debug, PartialEq)]
pub struct SparseLinearSystem {
    /// Declared equation count, including rows to which no term was stamped.
    row_count: usize,
    /// Required candidate length, including columns absent from every row.
    column_count: usize,
    /// Distinct columns in increasing order within each row. A canceled stamp remains a zero entry.
    row_terms: Vec<Vec<(usize, Real)>>,
    /// Owned right-hand side in equation order, subtracted after the matrix product.
    rhs: Vec<Real>,
}

impl SparseLinearSystem {
    /// Assemble a sparse linear system from exact terms.
    ///
    /// The RHS must have one entry per row. Accumulate duplicate coordinates in
    /// input order, retaining canceled entries, then sort each row by column.
    /// Storage scales with rows and distinct stamped coordinates, even if the
    /// declared column count is large. Work denial or a failed table reservation
    /// discards the entire assembly. Scalar payloads can allocate separately.
    pub fn from_terms(
        row_count: usize,
        column_count: usize,
        terms: &[SparseResidualTerm],
        rhs: &[Real],
    ) -> Result<Self, SparseResidualReplayError> {
        if rhs.len() != row_count {
            return Err(SparseResidualReplayError::DimensionMismatch);
        }

        check_sparse_work()?;
        let mut row_terms = reserved_row::<Vec<(usize, Real)>>(row_count)?;
        row_terms.resize_with(row_count, Vec::new);
        // Only indices live in the temporary map. Never iterate it to decide
        // the order of scalar operations or of the published coefficients.
        let mut slots = HashMap::new();
        /// Bound the per-stamp scan while keeping narrow rows out of the index.
        const DIRECT_COLUMNS: usize = 8;
        for term in terms {
            check_sparse_work()?;
            if term.row >= row_count || term.column >= column_count {
                return Err(SparseResidualReplayError::TermOutOfBounds {
                    row: term.row,
                    column: term.column,
                });
            }
            let row = &mut row_terms[term.row];
            // Search short rows directly. For wider rows the index
            // covers only the suffix, keeping the scan bounded.
            let prefix = row.len().min(DIRECT_COLUMNS);
            let slot = if let Some(index) = row[..prefix]
                .iter()
                .position(|&(column, _)| column == term.column)
            {
                index
            } else {
                let next = row.len();
                let index = if next < DIRECT_COLUMNS {
                    next
                } else {
                    slots.try_reserve(1)?;
                    *slots.entry((term.row, term.column)).or_insert(next)
                };
                if index == next {
                    row.try_reserve(1)?;
                    row.push((term.column, Real::zero()));
                }
                index
            };
            let entry = &mut row[slot].1;
            *entry = entry.clone() + term.coefficient.clone();
        }
        drop(slots);
        for row in &mut row_terms {
            check_sparse_work()?;
            row.sort_unstable_by_key(|&(column, _)| column);
        }
        let rhs = crate::root_isolation::copy_row(rhs)?;
        check_sparse_work()?;
        Ok(Self {
            row_count,
            column_count,
            row_terms,
            rhs,
        })
    }

    /// Number of residual rows in the sparse system.
    pub const fn row_count(&self) -> usize {
        self.row_count
    }

    /// Number of candidate coordinates consumed by the sparse system.
    pub const fn column_count(&self) -> usize {
        self.column_count
    }

    /// Exact right-hand side vector retained with the system.
    pub fn rhs(&self) -> &[Real] {
        &self.rhs
    }

    /// Row-wise exact sparse terms after duplicate accumulation.
    pub fn row_terms(&self) -> &[Vec<(usize, Real)>] {
        &self.row_terms
    }

    /// Require exactly one value per declared column. Replay in equation order
    /// with strict signs, including for an empty system. An undecided sign,
    /// denied work or refused report storage prevents publication.
    pub fn replay_candidate(
        &self,
        candidate: &[Real],
        min_precision: i32,
    ) -> Result<SparseResidualReplayReport, SparseResidualReplayError> {
        replay_assembled_sparse_rows(
            self.row_count,
            self.column_count,
            &self.row_terms,
            &self.rhs,
            candidate,
            min_precision,
        )
    }

    /// Replay candidates in deterministic input order.
    ///
    /// A shape or sign failure, denied work or refused storage discards all
    /// earlier reports. With work admitted, an empty list yields zero accepted
    /// and zero rejected candidates. The batch retains all row receipts and
    /// nonzero row indices for each candidate.
    pub fn replay_batch(
        &self,
        candidates: &[Vec<Real>],
        min_precision: i32,
    ) -> Result<SparseResidualBatchReport, SparseResidualReplayError> {
        check_sparse_work()?;
        let mut replays = reserved_row(candidates.len())?;
        let mut accepted_candidates = 0;
        for (candidate_index, candidate) in candidates.iter().enumerate() {
            let replay = self.replay_candidate(candidate, min_precision)?;
            accepted_candidates += usize::from(replay.accepted);
            replays.push(sparse_batch_replay_from_report(candidate_index, replay)?);
        }
        let rejected_candidates = replays.len() - accepted_candidates;
        check_sparse_work()?;
        Ok(SparseResidualBatchReport {
            candidate_count: replays.len(),
            candidates: replays,
            accepted_candidates,
            rejected_candidates,
        })
    }
}

/// Batch-level status for one sparse replay candidate.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SparseResidualBatchStatus {
    /// Every sparse residual row was certified zero.
    Accepted,
    /// At least one sparse residual row was certified nonzero.
    Rejected,
}

/// Deterministic replay report for one sparse candidate vector.
#[derive(Clone, Debug, PartialEq)]
pub struct SparseResidualBatchReplay {
    /// Candidate ordinal from the caller-supplied input order.
    pub candidate_index: usize,
    /// Exact sparse residual replay for this candidate.
    pub replay: SparseResidualReplayReport,
    /// Candidate-level status derived from the row signs.
    pub status: SparseResidualBatchStatus,
    /// First row that was certified nonzero, if any.
    pub first_nonzero_row: Option<usize>,
    /// All rows certified nonzero.
    pub nonzero_rows: Vec<usize>,
}

/// Deterministic batch report for a sparse linear system.
#[derive(Clone, Debug, PartialEq)]
pub struct SparseResidualBatchReport {
    /// Per-candidate reports in input order.
    pub candidates: Vec<SparseResidualBatchReplay>,
    /// Number of candidate vectors examined.
    pub candidate_count: usize,
    /// Number of candidates certified as exact sparse solutions.
    pub accepted_candidates: usize,
    /// Number of candidates rejected by certified nonzero residual rows.
    pub rejected_candidates: usize,
}

impl SparseResidualBatchReport {
    /// Returns true when at least one candidate satisfies every sparse row.
    pub fn has_accepted_candidate(&self) -> bool {
        self.accepted_candidates > 0
    }
}

/// Replays a candidate solution through dense exact residuals.
///
/// The function validates matrix/vector dimensions, computes every residual
/// exactly as a `Real`, and first asks `Real::certified_sign_until` to prove
/// each sign within the caller's fast refinement bound. If that bound is
/// exhausted, the selected predicate policy owns the terminal decision.
/// A nonzero sign rejects the candidate. A shape error or undecided sign ends the
/// call without a report. The refinement bound limits the first sign probe only.
/// The residual values remain exact if the selected policy consumes an approximation.
/// For a valid shape, an active work denial or cancellation takes precedence over
/// a residual report, including when there are no equations. Refusal of either
/// report vector gives [`DenseResidualReplayError::StorageUnavailable`]. This
/// covers vector slots only. Scalar operations may allocate separately.
pub fn replay_dense_linear_residuals(
    matrix: &[Vec<Real>],
    rhs: &[Real],
    candidate: &[Real],
    min_precision: i32,
    policy: PredicatePolicy,
) -> Result<DenseResidualReplayReport, DenseResidualReplayError> {
    if matrix.len() != rhs.len() || matrix.iter().any(|row| row.len() != candidate.len()) {
        return Err(DenseResidualReplayError::DimensionMismatch);
    }

    let poll = || crate::work_budget::check_work().map_err(DenseResidualReplayError::WorkDenied);
    poll()?;
    let mut residuals =
        reserved_row(matrix.len()).map_err(|_| DenseResidualReplayError::StorageUnavailable)?;
    for (row, rhs) in matrix.iter().zip(rhs) {
        poll()?;
        let mut sum = Real::zero();
        for (coefficient, value) in row.iter().zip(candidate) {
            sum += coefficient * value;
        }
        residuals.push(sum - rhs);
    }

    let mut accepted = true;
    let mut certainty = PredicateCertainty::Exact;
    let mut rows =
        reserved_row(residuals.len()).map_err(|_| DenseResidualReplayError::StorageUnavailable)?;
    for (row_index, residual) in residuals.iter().enumerate() {
        let decision = dense_residual_sign(residual, min_precision, policy);
        poll()?;
        let (sign, row_certainty) = decision?;
        certainty = weaker_certainty(certainty, row_certainty);
        match sign {
            RealSign::Zero => {}
            RealSign::Negative | RealSign::Positive => accepted = false,
        }
        rows.push(DenseResidualReplayRow {
            row_index,
            sign,
            certainty: row_certainty,
        });
    }

    poll()?;
    Ok(DenseResidualReplayReport {
        residuals,
        rows,
        accepted,
        certainty,
    })
}

/// Use bounded certified refinement first, then preserve the policy classifier's sign and certainty.
fn dense_residual_sign(
    residual: &Real,
    min_precision: i32,
    policy: PredicatePolicy,
) -> Result<(RealSign, PredicateCertainty), DenseResidualReplayError> {
    if let CertifiedRealSign::Known { sign, .. } = residual.certified_sign_until(min_precision) {
        return Ok((sign, PredicateCertainty::Exact));
    }

    match hyperlimit::classify_real_sign(residual, policy) {
        PredicateOutcome::Decided {
            value, certainty, ..
        } => Ok((real_sign(value), certainty)),
        PredicateOutcome::Unknown { .. } => Err(DenseResidualReplayError::UnknownResidual),
    }
}

/// Translate the predicate sign into the scalar sign stored beside the policy receipt.
const fn real_sign(sign: Sign) -> RealSign {
    match sign {
        Sign::Negative => RealSign::Negative,
        Sign::Zero => RealSign::Zero,
        Sign::Positive => RealSign::Positive,
    }
}

/// Keep the weakest consumed evidence across decisions, with approximation weaker than filtering.
pub(crate) const fn weaker_certainty(
    left: PredicateCertainty,
    right: PredicateCertainty,
) -> PredicateCertainty {
    match (left, right) {
        (PredicateCertainty::Approximate, _) | (_, PredicateCertainty::Approximate) => {
            PredicateCertainty::Approximate
        }
        (PredicateCertainty::Filtered, _) | (_, PredicateCertainty::Filtered) => {
            PredicateCertainty::Filtered
        }
        (PredicateCertainty::Exact, PredicateCertainty::Exact) => PredicateCertainty::Exact,
    }
}

/// Replays a candidate solution through sparse exact residuals.
///
/// Assemble with [`SparseLinearSystem::from_terms`] and check the candidate
/// width before any sign decision. For each entry of `A*x-b`, first try
/// `Real::certified_sign_until`, then the strict predicate cascade. A proved
/// nonzero residual rejects the candidate. An unresolved sign, denied work
/// or unavailable table returns an error without a partial report.
pub fn replay_sparse_linear_residuals(
    row_count: usize,
    column_count: usize,
    terms: &[SparseResidualTerm],
    rhs: &[Real],
    candidate: &[Real],
    min_precision: i32,
) -> Result<SparseResidualReplayReport, SparseResidualReplayError> {
    SparseLinearSystem::from_terms(row_count, column_count, terms, rhs)?
        .replay_candidate(candidate, min_precision)
}

/// Replay a sparse linear system for a batch of candidate vectors.
///
/// This assembles the sparse system once, then replays every candidate in
/// stable input order. Callers that already retain a [`SparseLinearSystem`]
/// can call [`SparseLinearSystem::replay_batch`] directly.
pub fn replay_sparse_linear_residual_batch(
    row_count: usize,
    column_count: usize,
    terms: &[SparseResidualTerm],
    rhs: &[Real],
    candidates: &[Vec<Real>],
    min_precision: i32,
) -> Result<SparseResidualBatchReport, SparseResidualReplayError> {
    SparseLinearSystem::from_terms(row_count, column_count, terms, rhs)?
        .replay_batch(candidates, min_precision)
}

/// Compute a rectangular matrix product from assembled row entries, subtract the RHS,
/// then classify signs strictly in row order. Shape and column errors precede sign
/// classification. Empty rows contribute the negative of their RHS.
pub(crate) fn replay_assembled_sparse_rows(
    row_count: usize,
    column_count: usize,
    row_terms: &[Vec<(usize, Real)>],
    rhs: &[Real],
    candidate: &[Real],
    min_precision: i32,
) -> Result<SparseResidualReplayReport, SparseResidualReplayError> {
    if row_terms.len() != row_count || rhs.len() != row_count || candidate.len() != column_count {
        return Err(SparseResidualReplayError::DimensionMismatch);
    }

    check_sparse_work()?;
    let mut residuals = crate::bivariate_arithmetic::zero_power_row(row_count)?;
    for (row_index, terms) in row_terms.iter().enumerate() {
        for (column, coefficient) in terms {
            check_sparse_work()?;
            if *column >= column_count {
                return Err(SparseResidualReplayError::TermOutOfBounds {
                    row: row_index,
                    column: *column,
                });
            }
            residuals[row_index] =
                residuals[row_index].clone() + (coefficient * &candidate[*column]);
        }
    }
    for (residual, rhs) in residuals.iter_mut().zip(rhs) {
        check_sparse_work()?;
        *residual = residual.clone() - rhs;
    }

    let mut accepted = true;
    let mut rows = reserved_row(residuals.len())?;
    check_sparse_work()?;
    for (row_index, residual) in residuals.iter().enumerate() {
        let decision = strict_sparse_residual_sign(residual, min_precision);
        check_sparse_work()?;
        let sign = decision?;
        match sign {
            RealSign::Zero => {}
            RealSign::Negative | RealSign::Positive => accepted = false,
        }
        rows.push(SparseResidualReplayRow {
            row_index,
            residual: residual.clone(),
            sign,
        });
    }

    check_sparse_work()?;
    Ok(SparseResidualReplayReport {
        residuals,
        rows,
        accepted,
    })
}

/// Require a strict sign for sparse feasibility, including after the initial refinement limit.
fn strict_sparse_residual_sign(
    residual: &Real,
    min_precision: i32,
) -> Result<RealSign, SparseResidualReplayError> {
    crate::policy_division::strict_sign_after_refinement(residual, min_precision)
        .ok_or(SparseResidualReplayError::UnknownResidual)
}

/// Attach the input ordinal and record all nonzero row indices in replay order.
fn sparse_batch_replay_from_report(
    candidate_index: usize,
    replay: SparseResidualReplayReport,
) -> Result<SparseResidualBatchReplay, SparseResidualReplayError> {
    let mut nonzero_rows = Vec::new();
    if !replay.accepted {
        for row in &replay.rows {
            if row.sign != RealSign::Zero {
                nonzero_rows.try_reserve(1)?;
                nonzero_rows.push(row.row_index);
            }
        }
    }
    let first_nonzero_row = nonzero_rows.first().copied();
    let status = if replay.accepted {
        SparseResidualBatchStatus::Accepted
    } else {
        SparseResidualBatchStatus::Rejected
    };

    Ok(SparseResidualBatchReplay {
        candidate_index,
        replay,
        status,
        first_nonzero_row,
        nonzero_rows,
    })
}

/// Exact solutions, rejected vectors, policy transitions and sparse batch ordering.
#[cfg(test)]
mod tests {
    use proptest::prelude::*;

    use super::*;

    /// Embed a signed integer coefficient, RHS or candidate entry exactly.
    fn real(value: i64) -> Real {
        Real::from(value)
    }

    /// Rectangular equations can constrain only part of the candidate. Empty equation lists
    /// accept every well-shaped candidate and an empty row still checks its RHS.
    #[test]
    fn replay_preserves_rectangular_and_zero_row_systems() {
        let candidate = [real(3), real(7)];
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let stamp = SparseResidualTerm {
                row: 0,
                column: 0,
                coefficient: real(2),
            };
            for (matrix, terms, rhs, expected, accepted) in [
                (vec![], vec![], vec![], vec![], true),
                (
                    vec![vec![real(2), real(0)]],
                    vec![stamp],
                    vec![real(6)],
                    vec![real(0)],
                    true,
                ),
                (
                    vec![vec![real(0), real(0)]],
                    vec![],
                    vec![real(5)],
                    vec![real(-5)],
                    false,
                ),
            ] {
                let dense =
                    replay_dense_linear_residuals(&matrix, &rhs, &candidate, -64, policy).unwrap();
                let sparse = replay_sparse_linear_residuals(
                    matrix.len(),
                    candidate.len(),
                    &terms,
                    &rhs,
                    &candidate,
                    -64,
                )
                .unwrap();
                assert_eq!(dense.residuals, expected);
                assert_eq!(sparse.residuals, expected);
                assert_eq!(dense.certainty, PredicateCertainty::Exact);
                assert_eq!(dense.accepted, accepted);
                assert_eq!(sparse.accepted, dense.accepted);
            }
        }
    }

    /// Check both zero rows of a coupled integer system against its known solution.
    #[test]
    fn dense_replay_accepts_exact_solution_and_reports_zero_rows() {
        let report = replay_dense_linear_residuals(
            &[vec![real(2), real(1)], vec![real(1), real(-1)]],
            &[real(5), real(1)],
            &[real(2), real(1)],
            -64,
            PredicatePolicy::STRICT,
        )
        .unwrap();

        assert!(report.accepted);
        assert_eq!(report.residuals, vec![Real::zero(), Real::zero()]);
        assert_eq!(report.rows.len(), 2);
        assert!(report.rows.iter().all(|row| row.sign == RealSign::Zero));
    }

    /// Require the rejected report to retain the exact residual −1 and its negative sign.
    #[test]
    fn dense_replay_rejects_nonzero_residual_without_hiding_sign() {
        let report = replay_dense_linear_residuals(
            &[vec![real(3)]],
            &[real(7)],
            &[real(2)],
            -64,
            PredicatePolicy::STRICT,
        )
        .unwrap();

        assert!(!report.accepted);
        assert_eq!(report.residuals, vec![real(-1)]);
        assert_eq!(report.rows[0].sign, RealSign::Negative);
    }

    /// Reject either a short candidate or a mismatched RHS before certifying rows.
    #[test]
    fn dense_replay_rejects_bad_shapes_antagonistically() {
        assert_eq!(
            replay_dense_linear_residuals(
                &[vec![real(1), real(2)]],
                &[real(1)],
                &[real(1)],
                -64,
                PredicatePolicy::STRICT,
            )
            .unwrap_err(),
            DenseResidualReplayError::DimensionMismatch
        );
        assert_eq!(
            replay_dense_linear_residuals(
                &[vec![real(1)]],
                &[real(1), real(2)],
                &[real(1)],
                -64,
                PredicatePolicy::STRICT,
            )
            .unwrap_err(),
            DenseResidualReplayError::DimensionMismatch
        );
    }

    /// Replay the symbolic two-by-two system across policy changes while retaining exact row evidence.
    #[test]
    fn dense_replay_certifies_symbolic_solution_under_both_policies() {
        for first_policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let e = Real::e();
            let pi = Real::pi();
            let determinant = &e * &e - &pi * &pi;
            let matrix = [vec![e.clone(), pi.clone()], vec![pi.clone(), e.clone()]];
            let rhs = [real(1), real(2)];
            let candidate = [
                ((e.clone() - real(2) * &pi) / determinant.clone()).unwrap(),
                ((real(2) * &e - pi) / determinant).unwrap(),
            ];
            // Distribution gives numerators determinant and 2*determinant.
            // e < 3 < pi proves the denominator is nonzero. This original
            // fixture now has a scalar proof; neither policy consumes the
            // approximate terminal. Exercise both cold and reused evidence.
            for policy in [
                first_policy,
                PredicatePolicy::APPROXIMATE_512,
                PredicatePolicy::STRICT,
            ] {
                let report =
                    replay_dense_linear_residuals(&matrix, &rhs, &candidate, -128, policy).unwrap();
                assert!(report.accepted);
                assert_eq!(report.certainty, PredicateCertainty::Exact);
                assert_eq!(report.rows.len(), 2);
                for row in &report.rows {
                    assert_eq!(row.sign, RealSign::Zero);
                    assert_eq!(row.certainty, PredicateCertainty::Exact);
                }
            }
        }
    }

    /// Move a terminal zero between two rows and check both per-row and aggregate certainty.
    #[test]
    fn dense_replay_obeys_terminal_equality_policy_and_retains_certainty() {
        for terminal_row in 0..2 {
            let matrix = [vec![real(1), real(0)], vec![real(0), real(1)]];
            let rhs = [real(0), real(0)];
            let mut candidate = [real(0), real(0)];
            // The fixture checks the Pythagorean identity exactly, then
            // supplies a different zero from the sine addition formula.
            candidate[terminal_row] = crate::test_support::terminal_zero();
            for policy in [
                PredicatePolicy::STRICT,
                PredicatePolicy::APPROXIMATE_512,
                PredicatePolicy::STRICT,
            ] {
                let result = replay_dense_linear_residuals(&matrix, &rhs, &candidate, -128, policy);
                if policy == PredicatePolicy::STRICT {
                    // Approximate reuse must not supply a strict certificate.
                    assert_eq!(
                        result.unwrap_err(),
                        DenseResidualReplayError::UnknownResidual
                    );
                } else {
                    let report = result.unwrap();
                    assert!(report.accepted);
                    assert_eq!(report.certainty, PredicateCertainty::Approximate);
                    assert_eq!(report.rows.len(), 2);
                    for (index, row) in report.rows.iter().enumerate() {
                        assert_eq!(row.sign, RealSign::Zero);
                        assert_eq!(
                            row.certainty,
                            if index == terminal_row {
                                PredicateCertainty::Approximate
                            } else {
                                PredicateCertainty::Exact
                            }
                        );
                    }
                }
            }
        }
    }

    /// Sum duplicate stamps before checking both KCL-style equations at their integer solution.
    #[test]
    fn sparse_replay_accepts_exact_solution_and_duplicate_terms() {
        let report = replay_sparse_linear_residuals(
            2,
            2,
            &[
                SparseResidualTerm {
                    row: 0,
                    column: 0,
                    coefficient: real(1),
                },
                SparseResidualTerm {
                    row: 0,
                    column: 0,
                    coefficient: real(1),
                },
                SparseResidualTerm {
                    row: 0,
                    column: 1,
                    coefficient: real(1),
                },
                SparseResidualTerm {
                    row: 1,
                    column: 0,
                    coefficient: real(1),
                },
                SparseResidualTerm {
                    row: 1,
                    column: 1,
                    coefficient: real(-1),
                },
            ],
            &[real(5), real(1)],
            &[real(2), real(1)],
            -64,
        )
        .unwrap();

        assert!(report.accepted);
        assert_eq!(report.residuals, vec![Real::zero(), Real::zero()]);
        assert_eq!(report.rows.len(), 2);
        assert!(report.rows.iter().all(|row| row.sign == RealSign::Zero));
    }

    /// Preserve the sparse residual −1 and the sign that rejects the candidate.
    #[test]
    fn sparse_replay_rejects_nonzero_residual_without_hiding_sign() {
        let report = replay_sparse_linear_residuals(
            1,
            1,
            &[SparseResidualTerm {
                row: 0,
                column: 0,
                coefficient: real(3),
            }],
            &[real(7)],
            &[real(2)],
            -64,
        )
        .unwrap();

        assert!(!report.accepted);
        assert_eq!(report.residuals, vec![real(-1)]);
        assert_eq!(report.rows[0].sign, RealSign::Negative);
    }

    /// Distinguish a provable tiny cancellation from a zero requiring a forbidden approximate decision.
    #[test]
    fn sparse_replay_uses_strict_exact_zero_fallback_without_guessing() {
        let expected = crate::test_support::exact_normal_positive();
        let tiny = Real::from(2).powi_i64(-3000).unwrap();

        let report = replay_sparse_linear_residuals(
            1,
            1,
            &[SparseResidualTerm {
                row: 0,
                column: 0,
                coefficient: tiny,
            }],
            &[expected],
            &[Real::one()],
            -64,
        )
        .unwrap();
        assert!(report.accepted);
        assert_eq!(report.rows[0].sign, RealSign::Zero);

        assert_eq!(
            replay_sparse_linear_residuals(
                1,
                1,
                &[SparseResidualTerm {
                    row: 0,
                    column: 0,
                    coefficient: crate::test_support::terminal_zero(),
                }],
                &[Real::zero()],
                &[Real::one()],
                -64,
            )
            .unwrap_err(),
            SparseResidualReplayError::UnknownResidual
        );
    }

    /// Check RHS and candidate widths and preserve the offending out-of-bounds sparse coordinates.
    #[test]
    fn sparse_replay_rejects_bad_shapes_antagonistically() {
        assert_eq!(
            replay_sparse_linear_residuals(1, 2, &[], &[real(1)], &[real(1)], -64).unwrap_err(),
            SparseResidualReplayError::DimensionMismatch
        );
        assert_eq!(
            replay_sparse_linear_residuals(1, 1, &[], &[real(1), real(2)], &[real(1)], -64)
                .unwrap_err(),
            SparseResidualReplayError::DimensionMismatch
        );
        assert_eq!(
            replay_sparse_linear_residuals(
                1,
                1,
                &[SparseResidualTerm {
                    row: 1,
                    column: 0,
                    coefficient: real(1),
                }],
                &[real(0)],
                &[real(0)],
                -64,
            )
            .unwrap_err(),
            SparseResidualReplayError::TermOutOfBounds { row: 1, column: 0 }
        );
        assert_eq!(
            replay_sparse_linear_residuals(
                1,
                1,
                &[SparseResidualTerm {
                    row: 0,
                    column: 1,
                    coefficient: real(1),
                }],
                &[real(0)],
                &[real(0)],
                -64,
            )
            .unwrap_err(),
            SparseResidualReplayError::TermOutOfBounds { row: 0, column: 1 }
        );
    }

    /// Check duplicate assembly and identify rejected candidates and failing rows in input order.
    #[test]
    fn sparse_batch_replay_preserves_order_and_failed_row_probes() {
        let system = SparseLinearSystem::from_terms(
            2,
            2,
            &[
                SparseResidualTerm {
                    row: 0,
                    column: 0,
                    coefficient: real(1),
                },
                SparseResidualTerm {
                    row: 0,
                    column: 0,
                    coefficient: real(1),
                },
                SparseResidualTerm {
                    row: 0,
                    column: 1,
                    coefficient: real(1),
                },
                SparseResidualTerm {
                    row: 1,
                    column: 0,
                    coefficient: real(1),
                },
                SparseResidualTerm {
                    row: 1,
                    column: 1,
                    coefficient: real(-1),
                },
            ],
            &[real(5), real(1)],
        )
        .unwrap();

        assert_eq!(system.row_count(), 2);
        assert_eq!(system.column_count(), 2);
        assert_eq!(system.row_terms()[0].len(), 2);
        assert_eq!(system.row_terms()[0][0], (0, real(2)));
        assert_eq!(system.rhs(), &[real(5), real(1)]);

        let report = system
            .replay_batch(
                &[
                    vec![real(2), real(1)],
                    vec![real(1), real(1)],
                    vec![real(3), real(0)],
                ],
                -64,
            )
            .unwrap();

        assert_eq!(report.candidate_count, 3);
        assert_eq!(report.accepted_candidates, 1);
        assert_eq!(report.rejected_candidates, 2);
        assert!(report.has_accepted_candidate());
        assert_eq!(report.candidates[0].candidate_index, 0);
        assert_eq!(
            report.candidates[0].status,
            SparseResidualBatchStatus::Accepted
        );
        assert_eq!(report.candidates[1].candidate_index, 1);
        assert_eq!(report.candidates[1].first_nonzero_row, Some(0));
        assert_eq!(report.candidates[1].nonzero_rows, vec![0, 1]);
        assert_eq!(report.candidates[2].candidate_index, 2);
        assert_eq!(
            report.candidates[2].status,
            SparseResidualBatchStatus::Rejected
        );
    }

    /// Reject a bad candidate in a batch and a mismatched RHS at assembly.
    #[test]
    fn sparse_batch_rejects_bad_candidate_shapes() {
        let system = SparseLinearSystem::from_terms(1, 2, &[], &[real(0)]).unwrap();

        assert_eq!(
            system
                .replay_batch(&[vec![real(0)], vec![real(0), real(0)]], -64)
                .unwrap_err(),
            SparseResidualReplayError::DimensionMismatch
        );
        assert_eq!(
            SparseLinearSystem::from_terms(1, 1, &[], &[real(0), real(1)]).unwrap_err(),
            SparseResidualReplayError::DimensionMismatch
        );
    }

    proptest! {
        /// Generate strictly positive diagonal coefficients and integer solutions for dense replay.
        #[test]
        fn generated_diagonal_systems_replay_exactly(
            a in 1_i16..=32,
            b in 1_i16..=32,
            x in -64_i16..=64,
            y in -64_i16..=64,
        ) {
            let a = i64::from(a);
            let b = i64::from(b);
            let x = i64::from(x);
            let y = i64::from(y);
            let report = replay_dense_linear_residuals(
                &[vec![real(a), Real::zero()], vec![Real::zero(), real(b)]],
                &[real(a * x), real(b * y)],
                &[real(x), real(y)],
                -64,
                PredicatePolicy::STRICT,
            ).unwrap();

            prop_assert!(report.accepted);
            prop_assert_eq!(report.rows.len(), 2);
            prop_assert!(report.rows.iter().all(|row| row.sign == RealSign::Zero));
        }

        /// Build two sparse diagonal stamps from a known solution and require certified zero signs.
        #[test]
        fn generated_sparse_diagonal_systems_replay_exactly(
            a in 1_i16..=32,
            b in 1_i16..=32,
            x in -64_i16..=64,
            y in -64_i16..=64,
        ) {
            let a = i64::from(a);
            let b = i64::from(b);
            let x = i64::from(x);
            let y = i64::from(y);
            let report = replay_sparse_linear_residuals(
                2,
                2,
                &[
                    SparseResidualTerm { row: 0, column: 0, coefficient: real(a) },
                    SparseResidualTerm { row: 1, column: 1, coefficient: real(b) },
                ],
                &[real(a * x), real(b * y)],
                &[real(x), real(y)],
                -64,
            ).unwrap();

            prop_assert!(report.accepted);
            prop_assert_eq!(report.rows.len(), 2);
            prop_assert!(report.rows.iter().all(|row| row.sign == RealSign::Zero));
        }

        /// Perturb both coordinates independently and accept the second candidate exactly when both perturbations vanish.
        #[test]
        fn generated_sparse_batches_preserve_candidate_status(
            a in 1_i16..=32,
            b in 1_i16..=32,
            x in -64_i16..=64,
            y in -64_i16..=64,
            dx in -3_i16..=3,
            dy in -3_i16..=3,
        ) {
            let a = i64::from(a);
            let b = i64::from(b);
            let x = i64::from(x);
            let y = i64::from(y);
            let dx = i64::from(dx);
            let dy = i64::from(dy);
            let system = SparseLinearSystem::from_terms(
                2,
                2,
                &[
                    SparseResidualTerm { row: 0, column: 0, coefficient: real(a) },
                    SparseResidualTerm { row: 1, column: 1, coefficient: real(b) },
                ],
                &[real(a * x), real(b * y)],
            ).unwrap();
            let report = system.replay_batch(
                &[
                    vec![real(x), real(y)],
                    vec![real(x + dx), real(y + dy)],
                ],
                -64,
            ).unwrap();

            prop_assert_eq!(report.candidate_count, 2);
            prop_assert_eq!(report.candidates[0].status, SparseResidualBatchStatus::Accepted);
            let second_accepted = dx == 0 && dy == 0;
            prop_assert_eq!(
                report.candidates[1].status == SparseResidualBatchStatus::Accepted,
                second_accepted
            );
            prop_assert_eq!(report.accepted_candidates, if second_accepted { 2 } else { 1 });
        }
    }
}
