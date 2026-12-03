//! Fraction-free exact dense linear algebra.
//!
//! This module is a small exact counterpart to the primitive-float linear
//! adapter in [`crate::linalg`]. It uses the Bareiss fraction-free elimination
//! recurrence to keep intermediate values exact while delaying normalization:
//! `a'ij = (pivot * aij - aik * akj) / previous_pivot`. This remains in the
//! exact object layer: numerical solvers may propose, but exact arithmetic and
//! certified sign decisions own the proof boundary.

use std::collections::{BTreeMap, BTreeSet};

use hyperlimit::{Certainty as PredicateCertainty, PredicateOutcome, PredicatePolicy, Sign};
use hyperreal::{CertifiedRealSign, Rational, Real, RealSign};
use num::{BigInt, One, Zero};

use crate::integer_interpolation::{
    integer_polynomial_exact_quotient, integer_polynomial_product, primitive_integer_polynomial,
};
use crate::residual_replay::{
    DenseResidualReplayReport, SparseResidualReplayError, SparseResidualReplayReport,
    SparseResidualTerm, replay_assembled_sparse_rows, replay_dense_linear_residuals,
    replay_sparse_linear_residuals, weaker_certainty,
};
use crate::sparse_pattern::{
    SparsePatternEntryStatus, SparsePatternError, SymbolicSparseFactorizationReport,
    analyze_sparse_bareiss_elimination_pattern,
};

/// Failure mode for exact Bareiss-style dense linear algebra.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum BareissError {
    /// The matrix was not square, or the right-hand side shape did not match.
    DimensionMismatch,
    /// A pivot sign could not be certified within the requested bound.
    UndecidedPivot {
        /// Elimination column, or the final column of a determinant whose sign was unresolved.
        pivot: usize,
    },
    /// The matrix determinant is certified zero.
    Singular {
        /// Column with no nonzero pivot, or the final column when the determinant check proves singularity.
        pivot: usize,
    },
    /// Exact division in the fraction-free recurrence was unsupported.
    UnsupportedDivision {
        /// Pivot column whose exact division failed.
        pivot: usize,
    },
    /// The determinant was nonzero, but a Cramer numerator was not divisible in
    /// the current exact `Real` package.
    UnsupportedSolutionDivision {
        /// Solution column whose numerator division failed.
        column: usize,
    },
    /// Exact residual replay of the solved candidate could not decide a row.
    UnknownResidual,
}

/// Failure mode for exact sparse-input Bareiss solving.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SparseBareissError {
    /// The declared sparse matrix was not square or did not match the right
    /// hand side.
    DimensionMismatch,
    /// A sparse term addressed a row or column outside the declared shape.
    TermOutOfBounds {
        /// Offending term row.
        row: usize,
        /// Offending term column.
        column: usize,
    },
    /// The materialized exact dense Bareiss solve failed.
    DenseSolve(BareissError),
    /// Symbolic sparse pattern analysis failed.
    Pattern(SparsePatternError),
    /// The sparse exact solve requires a fully certified symbolic pattern.
    UncertifiedPattern,
    /// Exact division in sparse fraction-free elimination was unsupported.
    UnsupportedDivision {
        /// Pivot column whose exact division failed.
        pivot: usize,
    },
    /// The sparse factorization was certified singular.
    Singular {
        /// Pivot column where no nonzero pivot remained.
        pivot: usize,
    },
    /// A sparse pivot sign could not be certified.
    UndecidedPivot {
        /// Pivot column where sign certification failed.
        pivot: usize,
    },
    /// Exact sparse back substitution could not divide by a certified pivot.
    UnsupportedSolutionDivision {
        /// Solution row whose exact division failed.
        row: usize,
    },
    /// Exact sparse residual replay of the solved candidate failed.
    SparseReplay(SparseResidualReplayError),
}

/// One certified pivot selected during Bareiss elimination.
#[derive(Clone, Debug, PartialEq)]
pub struct BareissPivot {
    /// Pivot column.
    pub pivot: usize,
    /// Source row swapped into the pivot position.
    pub row: usize,
    /// Exact pivot value before the Bareiss update.
    pub value: Real,
}

/// Exact determinant construction selected after shape validation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BareissDeterminantMethod {
    /// Fraction-free Bareiss elimination completed with certified pivots.
    FractionFree,
    /// A pivot-free Faddeev-LeVerrier construction handled an unresolved pivot
    /// or unsupported fraction-free intermediate.
    PivotFreeFaddeevLeverrier,
}

/// Exact determinant report produced by fraction-free Bareiss elimination.
#[derive(Clone, Debug, PartialEq)]
pub struct BareissDeterminantReport {
    /// Exact determinant of the input matrix.
    pub determinant: Real,
    /// Number of row swaps applied during elimination.
    pub swaps: usize,
    /// Certified pivots used before the final determinant value.
    pub pivots: Vec<BareissPivot>,
    /// Exact construction used to produce the determinant expression.
    pub method: BareissDeterminantMethod,
}

/// Exact dense linear solve report built from Bareiss determinants.
#[derive(Clone, Debug, PartialEq)]
pub struct BareissSolveReport {
    /// Exact solution vector.
    pub solution: Vec<Real>,
    /// Determinant report for the coefficient matrix.
    pub determinant: BareissDeterminantReport,
    /// Numerators from Cramer's rule, one per solution coordinate.
    pub numerators: Vec<Real>,
    /// Exact replay of `A*x-b` for the returned solution.
    pub residual_replay: DenseResidualReplayReport,
    /// Weakest predicate evidence consumed by determinant and residual decisions.
    pub certainty: PredicateCertainty,
}

/// Exact dense linear solve report for several right-hand sides sharing one matrix.
#[derive(Clone, Debug, PartialEq)]
pub struct BareissMultiRhsSolveReport {
    /// Exact solution vector for each right-hand side, in input order.
    pub solutions: Vec<Vec<Real>>,
    /// Shared determinant report for the coefficient matrix.
    pub determinant: BareissDeterminantReport,
    /// Cramer numerators for each solution vector, in input order.
    pub numerators: Vec<Vec<Real>>,
    /// Independent exact `A*x-b` replay for each solution vector.
    pub residual_replays: Vec<DenseResidualReplayReport>,
    /// Weakest predicate evidence consumed by all determinant and residual decisions.
    pub certainty: PredicateCertainty,
}

/// Exact sparse-input linear solve report.
///
/// This is the first production solve surface for sparse caller input. It does
/// not claim to be a pattern-preserving sparse LU: the sparse terms are
/// validated and accumulated exactly into a dense matrix, solved through
/// Bareiss fraction-free determinants, then replayed against the original
/// sparse terms. The report keeps that materialization visible so callers can
/// audit the proof boundary instead of mistaking this for a hidden numeric
/// sparse adapter.
#[derive(Clone, Debug, PartialEq)]
pub struct SparseBareissSolveReport {
    /// Declared row count.
    pub row_count: usize,
    /// Declared column count.
    pub column_count: usize,
    /// Exact materialized dense matrix after accumulating duplicate sparse
    /// terms.
    pub dense_matrix: Vec<Vec<Real>>,
    /// Exact dense Bareiss solve report.
    pub dense_solve: BareissSolveReport,
    /// Exact replay against the original sparse representation.
    pub sparse_residual_replay: SparseResidualReplayReport,
}

/// Exact sparse Bareiss solve report that preserves row sparsity.
///
/// Unlike [`SparseBareissSolveReport`], this report is not the dense
/// materialization path. It performs Bareiss fraction-free elimination directly
/// on sparse row maps, records introduced fill, solves the resulting sparse
/// triangular system exactly, and replays the solution against the original
/// sparse terms. The symbolic pattern audit is retained so callers can inspect
/// the structural schedule that bounded the numeric updates. This follows the
/// sparse elimination pattern model while keeping the numerical
/// recurrence in Bareiss's exact fraction-free form and the exact proof
/// boundary.
#[derive(Clone, Debug, PartialEq)]
pub struct SparsePatternPreservingBareissSolveReport {
    /// Declared row count.
    pub row_count: usize,
    /// Declared column count.
    pub column_count: usize,
    /// Symbolic sparse factorization audit used before numeric elimination.
    pub symbolic_pattern: SymbolicSparseFactorizationReport,
    /// Certified numeric pivots chosen by sparse Bareiss elimination.
    pub pivots: Vec<BareissPivot>,
    /// Unique numeric fill entries introduced during elimination.
    pub fill_in_positions: Vec<(usize, usize)>,
    /// Final sparse upper-triangular rows after fraction-free elimination.
    pub upper_rows: Vec<Vec<SparseResidualTerm>>,
    /// Exact solution vector.
    pub solution: Vec<Real>,
    /// Exact replay against the exactly accumulated original sparse terms.
    pub sparse_residual_replay: SparseResidualReplayReport,
}

/// Exact sparse Bareiss solve report using a deterministic minimum-degree
/// symmetric row/column permutation.
///
/// The permutation changes only the elimination schedule. The returned
/// solution is restored to source-column order and replayed against the
/// original sparse system, so ordering remains outside the proof boundary.
#[derive(Clone, Debug, PartialEq)]
pub struct SparseMinimumDegreeBareissSolveReport {
    /// Certified symbolic pattern of the source matrix.
    pub source_symbolic_pattern: SymbolicSparseFactorizationReport,
    /// Permuted index to source index mapping.
    pub permuted_to_source: Vec<usize>,
    /// Source index to permuted index mapping.
    pub source_to_permuted: Vec<usize>,
    /// Exact sparse solve report for the permuted system.
    pub permuted_solve: SparsePatternPreservingBareissSolveReport,
    /// Exact solution restored to source-column order.
    pub solution: Vec<Real>,
    /// Exact residual replay against the source-order terms and right-hand
    /// side.
    pub source_residual_replay: SparseResidualReplayReport,
}

fn bareiss_quotient(numerator: Real, previous_pivot: &Real) -> Option<Real> {
    if let (Some(numerator), Some(previous_pivot)) = (
        numerator.exact_rational_ref(),
        previous_pivot.exact_rational_ref(),
    ) && let Some(quotient) = numerator.checked_exact_integer_quotient(previous_pivot)
    {
        return Some(Real::from(quotient));
    }
    match numerator.clone() / previous_pivot.clone() {
        Ok(quotient) => Some(quotient),
        Err(_) => previous_pivot
            .inverse_ref_assuming_nonzero()
            .ok()
            .map(|inverse| numerator * inverse),
    }
}

fn bareiss_update(
    pivot: &Real,
    value: &Real,
    eliminand: &Real,
    pivot_value: &Real,
    previous_pivot: &Real,
) -> Option<Real> {
    if let (Some(pivot), Some(value), Some(eliminand), Some(pivot_value), Some(previous_pivot)) = (
        pivot.exact_rational_ref(),
        value.exact_rational_ref(),
        eliminand.exact_rational_ref(),
        pivot_value.exact_rational_ref(),
        previous_pivot.exact_rational_ref(),
    ) && let Some(quotient) = pivot.checked_exact_integer_cross_difference_quotient(
        value,
        eliminand,
        pivot_value,
        previous_pivot,
    ) {
        return Some(Real::from(quotient));
    }
    let numerator = pivot.clone() * value.clone() - eliminand.clone() * pivot_value.clone();
    bareiss_quotient(numerator, previous_pivot)
}

/// Clears rational denominators once per row. The positive row scales are
/// retained separately so integer Bareiss updates can use exact division
/// without normalizing a rational fraction at every matrix entry.
fn integer_scaled_rational_matrix(matrix: &[Vec<Real>]) -> Option<(Vec<Vec<Real>>, Vec<Real>)> {
    if matrix.len() < 3 {
        return None;
    }
    let mut has_fraction = false;
    for value in matrix.iter().flatten() {
        has_fraction |= !value.exact_rational_ref()?.is_integer();
    }
    if !has_fraction {
        return None;
    }
    let mut work = Vec::with_capacity(matrix.len());
    let mut scales = Vec::with_capacity(matrix.len());
    for row in matrix {
        let integers = primitive_integer_polynomial(row)?;
        let scale = if let Some(index) = integers.iter().position(|value| {
            !value
                .exact_rational_ref()
                .expect("primitive integer entry")
                .is_zero()
        }) {
            (&row[index] / &integers[index]).ok()?
        } else {
            Real::one()
        };
        work.push(integers);
        scales.push(scale);
    }
    Some((work, scales))
}

/// Ring operations used by the one pivot-free determinant recurrence.
/// Integer reciprocals are exact central scalars; no pivot division is used.
pub(crate) trait DeterminantArithmetic<V> {
    type Error;
    fn constant(&mut self, value: &Real) -> Result<V, Self::Error>;
    fn add(&mut self, first: &V, second: &V) -> Result<V, Self::Error>;
    fn multiply(&mut self, first: &V, second: &V) -> Result<V, Self::Error>;
    fn scale(&mut self, value: &V, scale: &Real) -> Result<V, Self::Error>;
    fn negate(&mut self, value: V) -> Result<V, Self::Error>;
    fn add_assign(&mut self, value: &mut V, increment: &V) -> Result<(), Self::Error> {
        *value = self.add(value, increment)?;
        Ok(())
    }
}

pub(crate) fn pivot_free_determinant_with<V: Clone, A: DeterminantArithmetic<V>>(
    matrix: &[Vec<V>],
    arithmetic: &mut A,
) -> Result<V, A::Error> {
    let n = matrix.len();
    debug_assert!(matrix.iter().all(|row| row.len() == n));
    if n == 0 {
        return arithmetic.constant(&Real::one());
    }
    // Faddeev-LeVerrier constructs the characteristic coefficients without a
    // data-dependent division. Its only scale is the exact rational -1/k.
    let zero = arithmetic.constant(&Real::zero())?;
    let mut coefficient_matrix = vec![vec![zero.clone(); n]; n];
    for (index, row) in coefficient_matrix.iter_mut().enumerate() {
        row[index] = arithmetic.constant(&Real::one())?;
    }
    for step in 1..=n {
        let mut product = vec![vec![arithmetic.constant(&Real::zero())?; n]; n];
        for (row_index, row) in product.iter_mut().enumerate() {
            for (column, value) in row.iter_mut().enumerate() {
                let mut sum = arithmetic.constant(&Real::zero())?;
                for inner in 0..n {
                    let term = arithmetic.multiply(
                        &matrix[row_index][inner],
                        &coefficient_matrix[inner][column],
                    )?;
                    sum = arithmetic.add(&sum, &term)?;
                }
                *value = sum;
            }
        }
        let mut trace = arithmetic.constant(&Real::zero())?;
        for (index, row) in product.iter().enumerate() {
            trace = arithmetic.add(&trace, &row[index])?;
        }
        let denominator = u64::try_from(step).expect("an allocated matrix dimension fits u64");
        let scale = Real::from(
            Rational::fraction(-1, denominator).expect("Faddeev-LeVerrier step is nonzero"),
        );
        let coefficient = arithmetic.scale(&trace, &scale)?;
        // The scalar recurrence consumed these operands before updating the
        // diagonal. Release their shared storage at that same boundary.
        drop(trace);
        drop(scale);
        if step == n {
            return if n.is_multiple_of(2) {
                Ok(coefficient)
            } else {
                arithmetic.negate(coefficient)
            };
        }
        for (index, row) in product.iter_mut().enumerate() {
            arithmetic.add_assign(&mut row[index], &coefficient)?;
        }
        coefficient_matrix = product;
    }
    unreachable!("a nonempty determinant construction executes at least one step")
}

struct RealDeterminantArithmetic;
impl DeterminantArithmetic<Real> for RealDeterminantArithmetic {
    type Error = std::convert::Infallible;
    fn constant(&mut self, value: &Real) -> Result<Real, Self::Error> {
        Ok(value.clone())
    }
    fn add(&mut self, a: &Real, b: &Real) -> Result<Real, Self::Error> {
        Ok(a + b)
    }
    fn multiply(&mut self, a: &Real, b: &Real) -> Result<Real, Self::Error> {
        Ok(a * b)
    }
    fn scale(&mut self, value: &Real, scale: &Real) -> Result<Real, Self::Error> {
        Ok(value * scale)
    }
    fn negate(&mut self, value: Real) -> Result<Real, Self::Error> {
        Ok(-value)
    }
    fn add_assign(&mut self, value: &mut Real, increment: &Real) -> Result<(), Self::Error> {
        // Preserve the original rational in-place fast path and dispatch.
        *value += increment.clone();
        Ok(())
    }
}
fn pivot_free_determinant(matrix: &[Vec<Real>]) -> BareissDeterminantReport {
    let determinant = pivot_free_determinant_with(matrix, &mut RealDeterminantArithmetic)
        .unwrap_or_else(|never| match never {});
    BareissDeterminantReport {
        determinant,
        swaps: 0,
        pivots: Vec::new(),
        method: BareissDeterminantMethod::PivotFreeFaddeevLeverrier,
    }
}

/// Computes an exact determinant with Bareiss fraction-free elimination.
///
/// Pivot choices are certified through [`Real::certified_sign_until`]. A
/// certified zero determinant is returned as a successful report with
/// `determinant == 0`. If a pivot cannot be certified within the fast bound,
/// or a fraction-free intermediate is unavailable, a pivot-free exact
/// Faddeev-LeVerrier construction completes the determinant without making a
/// topology decision.
/// Rational matrices clear denominators once per row before elimination;
/// determinant and pivot evidence are restored to the original row scales.
pub fn determinant_bareiss(
    matrix: &[Vec<Real>],
    min_precision: i32,
) -> Result<BareissDeterminantReport, BareissError> {
    if matrix.iter().any(|row| row.len() != matrix.len()) {
        return Err(BareissError::DimensionMismatch);
    }

    let n = matrix.len();
    if n == 0 {
        return Ok(BareissDeterminantReport {
            determinant: Real::one(),
            swaps: 0,
            pivots: Vec::new(),
            method: BareissDeterminantMethod::FractionFree,
        });
    }
    if n == 1 {
        return Ok(BareissDeterminantReport {
            determinant: matrix[0][0].clone(),
            swaps: 0,
            pivots: Vec::new(),
            method: BareissDeterminantMethod::FractionFree,
        });
    }

    let (mut work, mut row_scales) = match integer_scaled_rational_matrix(matrix) {
        Some((work, scales)) => (work, Some(scales)),
        None => (matrix.to_vec(), None),
    };
    let mut pivot_scale = Real::one();
    let mut swaps = 0;
    let mut pivots = Vec::with_capacity(n - 1);
    let mut previous_pivot = Real::one();

    for pivot in 0..(n - 1) {
        let pivot_row = match select_pivot_row(&work, pivot, min_precision) {
            Ok(pivot_row) => pivot_row,
            Err(BareissError::UndecidedPivot { .. }) => {
                return Ok(pivot_free_determinant(matrix));
            }
            Err(error) => return Err(error),
        };
        let Some(pivot_row) = pivot_row else {
            return Ok(BareissDeterminantReport {
                determinant: Real::zero(),
                swaps,
                pivots,
                method: BareissDeterminantMethod::FractionFree,
            });
        };

        if pivot_row != pivot {
            work.swap(pivot_row, pivot);
            if let Some(scales) = &mut row_scales {
                scales.swap(pivot_row, pivot);
            }
            swaps += 1;
        }

        let pivot_value = work[pivot][pivot].clone();
        let pivot_work_row = work[pivot].clone();
        // A Bareiss pivot is the leading minor of the currently permuted
        // matrix. Its original scale is the product of selected row scales,
        // including the row just brought in by this pivot's swap.
        let reported_pivot = if let Some(scales) = &row_scales {
            pivot_scale *= &scales[pivot];
            &pivot_value * &pivot_scale
        } else {
            pivot_value.clone()
        };
        pivots.push(BareissPivot {
            pivot,
            row: pivot_row,
            value: reported_pivot,
        });

        for row in work.iter_mut().take(n).skip(pivot + 1) {
            for column in (pivot + 1)..n {
                let Some(updated) = bareiss_update(
                    &pivot_value,
                    &row[column],
                    &row[pivot],
                    &pivot_work_row[column],
                    &previous_pivot,
                ) else {
                    return Ok(pivot_free_determinant(matrix));
                };
                row[column] = updated;
            }
        }

        for row in work.iter_mut().take(n).skip(pivot + 1) {
            row[pivot] = Real::zero();
        }
        previous_pivot = pivot_value;
    }

    let mut determinant = work[n - 1][n - 1].clone();
    if let Some(scales) = row_scales {
        determinant *= pivot_scale * &scales[n - 1];
    }
    if swaps % 2 == 1 {
        determinant = -determinant;
    }

    Ok(BareissDeterminantReport {
        determinant,
        swaps,
        pivots,
        method: BareissDeterminantMethod::FractionFree,
    })
}

/// Solves a square dense linear system by fraction-free Bareiss elimination.
///
/// The coefficient matrix and right-hand side are eliminated together, so one
/// augmented fraction-free pass constructs the upper-triangular system. The
/// previous determinant/Cramer construction remains a fallback when the
/// current exact scalar package cannot represent an intermediate augmented
/// division. The returned candidate is immediately replayed through
/// [`crate::replay_dense_linear_residuals`] so the report carries both the
/// construction evidence and the policy-qualified `A*x-b` replay. A zero
/// established only by terminal approximation leaves singularity undecided.
pub fn solve_dense_linear_system_bareiss(
    matrix: &[Vec<Real>],
    rhs: &[Real],
    min_precision: i32,
    policy: PredicatePolicy,
) -> Result<BareissSolveReport, BareissError> {
    if matrix.len() != rhs.len() || matrix.iter().any(|row| row.len() != matrix.len()) {
        return Err(BareissError::DimensionMismatch);
    }

    let n = matrix.len();
    let mut work = matrix.to_vec();
    let mut rhs_work = rhs.to_vec();
    let mut swaps = 0;
    let mut pivots = Vec::with_capacity(n.saturating_sub(1));
    let mut previous_pivot = Real::one();
    let mut solve_certainty = PredicateCertainty::Exact;

    for pivot in 0..n.saturating_sub(1) {
        let pivot_row = match select_pivot_row_for_solve(&work, pivot, min_precision, policy) {
            Ok((pivot_row, certainty)) => {
                solve_certainty = weaker_certainty(solve_certainty, certainty);
                pivot_row
            }
            Err(BareissError::UndecidedPivot { .. }) => {
                return solve_dense_linear_system_bareiss_cramer(
                    matrix,
                    rhs,
                    min_precision,
                    policy,
                );
            }
            Err(error) => return Err(error),
        };
        let Some(pivot_row) = pivot_row else {
            return Err(BareissError::Singular { pivot });
        };
        if pivot_row != pivot {
            work.swap(pivot_row, pivot);
            rhs_work.swap(pivot_row, pivot);
            swaps += 1;
        }

        let pivot_value = work[pivot][pivot].clone();
        let pivot_work_row = work[pivot].clone();
        let pivot_rhs = rhs_work[pivot].clone();
        pivots.push(BareissPivot {
            pivot,
            row: pivot_row,
            value: pivot_value.clone(),
        });

        for row in (pivot + 1)..n {
            let eliminand = work[row][pivot].clone();
            for column in (pivot + 1)..n {
                let Some(updated) = bareiss_update(
                    &pivot_value,
                    &work[row][column],
                    &eliminand,
                    &pivot_work_row[column],
                    &previous_pivot,
                ) else {
                    return solve_dense_linear_system_bareiss_cramer(
                        matrix,
                        rhs,
                        min_precision,
                        policy,
                    );
                };
                work[row][column] = updated;
            }
            rhs_work[row] = match bareiss_update(
                &pivot_value,
                &rhs_work[row],
                &eliminand,
                &pivot_rhs,
                &previous_pivot,
            ) {
                Some(value) => value,
                None => {
                    return solve_dense_linear_system_bareiss_cramer(
                        matrix,
                        rhs,
                        min_precision,
                        policy,
                    );
                }
            };
            work[row][pivot] = Real::zero();
        }
        previous_pivot = pivot_value;
    }

    let mut determinant_value = if n == 0 {
        Real::one()
    } else {
        work[n - 1][n - 1].clone()
    };
    if swaps % 2 == 1 {
        determinant_value = -determinant_value;
    }
    let determinant_certainty = nonzero_determinant_certainty(
        &determinant_value,
        min_precision,
        policy,
        n.saturating_sub(1),
    )?;
    let determinant = BareissDeterminantReport {
        determinant: determinant_value,
        swaps,
        pivots,
        method: BareissDeterminantMethod::FractionFree,
    };

    let mut solution = vec![Real::zero(); n];
    for row in (0..n).rev() {
        let trailing_sum = ((row + 1)..n).fold(Real::zero(), |sum, column| {
            sum + work[row][column].clone() * solution[column].clone()
        });
        solution[row] =
            quotient_after_nonzero(rhs_work[row].clone() - trailing_sum, &work[row][row])
                .map_err(|_| BareissError::UnsupportedSolutionDivision { column: row })?;
    }
    let numerators = solution
        .iter()
        .map(|value| value.clone() * determinant.determinant.clone())
        .collect::<Vec<_>>();

    let residual_replay =
        replay_dense_linear_residuals(matrix, rhs, &solution, min_precision, policy)
            .map_err(map_dense_replay_error)?;
    let certainty = weaker_certainty(
        solve_certainty,
        weaker_certainty(determinant_certainty, residual_replay.certainty),
    );

    Ok(BareissSolveReport {
        solution,
        determinant,
        numerators,
        residual_replay,
        certainty,
    })
}

/// Solves several square dense linear systems with a shared coefficient matrix.
///
/// The matrix is fraction-free eliminated once while every right-hand side is
/// carried through the same certified row operations. Each solution retains
/// its Cramer numerators and an independent exact residual replay. If an
/// augmented intermediate cannot be represented by the current exact scalar
/// package, the implementation falls back to the determinant construction for
/// each right-hand side. Each replay retains its policy qualification. A zero
/// established only by terminal approximation leaves singularity undecided,
/// including for an empty batch, which still checks the matrix.
pub fn solve_dense_linear_system_bareiss_multi_rhs(
    matrix: &[Vec<Real>],
    right_hand_sides: &[Vec<Real>],
    min_precision: i32,
    policy: PredicatePolicy,
) -> Result<BareissMultiRhsSolveReport, BareissError> {
    if matrix.iter().any(|row| row.len() != matrix.len())
        || right_hand_sides.iter().any(|rhs| rhs.len() != matrix.len())
    {
        return Err(BareissError::DimensionMismatch);
    }

    let n = matrix.len();
    let mut work = matrix.to_vec();
    let mut rhs_work = right_hand_sides.to_vec();
    let mut swaps = 0;
    let mut pivots = Vec::with_capacity(n.saturating_sub(1));
    let mut previous_pivot = Real::one();
    let mut solve_certainty = PredicateCertainty::Exact;

    for pivot in 0..n.saturating_sub(1) {
        let pivot_row = match select_pivot_row_for_solve(&work, pivot, min_precision, policy) {
            Ok((pivot_row, certainty)) => {
                solve_certainty = weaker_certainty(solve_certainty, certainty);
                pivot_row
            }
            Err(BareissError::UndecidedPivot { .. }) => {
                return solve_dense_linear_system_bareiss_multi_rhs_cramer(
                    matrix,
                    right_hand_sides,
                    min_precision,
                    policy,
                );
            }
            Err(error) => return Err(error),
        };
        let Some(pivot_row) = pivot_row else {
            return Err(BareissError::Singular { pivot });
        };
        if pivot_row != pivot {
            work.swap(pivot_row, pivot);
            for rhs in &mut rhs_work {
                rhs.swap(pivot_row, pivot);
            }
            swaps += 1;
        }

        let pivot_value = work[pivot][pivot].clone();
        let pivot_work_row = work[pivot].clone();
        let pivot_rhs = rhs_work
            .iter()
            .map(|rhs| rhs[pivot].clone())
            .collect::<Vec<_>>();
        pivots.push(BareissPivot {
            pivot,
            row: pivot_row,
            value: pivot_value.clone(),
        });

        for row in (pivot + 1)..n {
            let eliminand = work[row][pivot].clone();
            for column in (pivot + 1)..n {
                let Some(updated) = bareiss_update(
                    &pivot_value,
                    &work[row][column],
                    &eliminand,
                    &pivot_work_row[column],
                    &previous_pivot,
                ) else {
                    return solve_dense_linear_system_bareiss_multi_rhs_cramer(
                        matrix,
                        right_hand_sides,
                        min_precision,
                        policy,
                    );
                };
                work[row][column] = updated;
            }
            for (rhs_index, rhs) in rhs_work.iter_mut().enumerate() {
                rhs[row] = match bareiss_update(
                    &pivot_value,
                    &rhs[row],
                    &eliminand,
                    &pivot_rhs[rhs_index],
                    &previous_pivot,
                ) {
                    Some(value) => value,
                    None => {
                        return solve_dense_linear_system_bareiss_multi_rhs_cramer(
                            matrix,
                            right_hand_sides,
                            min_precision,
                            policy,
                        );
                    }
                };
            }
            work[row][pivot] = Real::zero();
        }
        previous_pivot = pivot_value;
    }

    let mut determinant_value = if n == 0 {
        Real::one()
    } else {
        work[n - 1][n - 1].clone()
    };
    if swaps % 2 == 1 {
        determinant_value = -determinant_value;
    }
    let determinant_certainty = nonzero_determinant_certainty(
        &determinant_value,
        min_precision,
        policy,
        n.saturating_sub(1),
    )?;
    let determinant = BareissDeterminantReport {
        determinant: determinant_value,
        swaps,
        pivots,
        method: BareissDeterminantMethod::FractionFree,
    };

    let mut solutions = Vec::with_capacity(rhs_work.len());
    for rhs in &rhs_work {
        let mut solution = vec![Real::zero(); n];
        for row in (0..n).rev() {
            let trailing_sum = ((row + 1)..n).fold(Real::zero(), |sum, column| {
                sum + work[row][column].clone() * solution[column].clone()
            });
            solution[row] =
                quotient_after_nonzero(rhs[row].clone() - trailing_sum, &work[row][row])
                    .map_err(|_| BareissError::UnsupportedSolutionDivision { column: row })?;
        }
        solutions.push(solution);
    }
    let numerators = solutions
        .iter()
        .map(|solution| {
            solution
                .iter()
                .map(|value| value.clone() * determinant.determinant.clone())
                .collect::<Vec<_>>()
        })
        .collect::<Vec<_>>();
    let residual_replays = right_hand_sides
        .iter()
        .zip(&solutions)
        .map(|(rhs, solution)| {
            replay_dense_linear_residuals(matrix, rhs, solution, min_precision, policy)
                .map_err(map_dense_replay_error)
        })
        .collect::<Result<Vec<_>, _>>()?;
    let certainty = residual_replays.iter().fold(
        weaker_certainty(solve_certainty, determinant_certainty),
        |certainty, replay| weaker_certainty(certainty, replay.certainty),
    );

    Ok(BareissMultiRhsSolveReport {
        solutions,
        determinant,
        numerators,
        residual_replays,
        certainty,
    })
}

/// Share the fallback determinant and inverse across RHS columns and replay each solution.
fn solve_dense_linear_system_bareiss_multi_rhs_cramer(
    matrix: &[Vec<Real>],
    right_hand_sides: &[Vec<Real>],
    min_precision: i32,
    policy: PredicatePolicy,
) -> Result<BareissMultiRhsSolveReport, BareissError> {
    let determinant = determinant_bareiss(matrix, min_precision)?;
    let determinant_certainty = nonzero_determinant_certainty(
        &determinant.determinant,
        min_precision,
        policy,
        matrix.len().saturating_sub(1),
    )?;
    let Some(inverse) = (!right_hand_sides.is_empty())
        .then(|| determinant.determinant.inverse_ref_assuming_nonzero())
        .transpose()
        .map_err(|_| BareissError::UnsupportedSolutionDivision { column: 0 })?
    else {
        return Ok(BareissMultiRhsSolveReport {
            solutions: Vec::new(),
            determinant,
            numerators: Vec::new(),
            residual_replays: Vec::new(),
            certainty: determinant_certainty,
        });
    };

    let mut solutions = Vec::with_capacity(right_hand_sides.len());
    let mut numerators = Vec::with_capacity(right_hand_sides.len());
    let mut residual_replays = Vec::with_capacity(right_hand_sides.len());
    let mut certainty = determinant_certainty;
    for rhs in right_hand_sides {
        let (solution, rhs_numerators) =
            solve_cramer_coordinates(matrix, rhs, &inverse, min_precision)?;
        let replay = replay_dense_linear_residuals(matrix, rhs, &solution, min_precision, policy)
            .map_err(map_dense_replay_error)?;
        certainty = weaker_certainty(certainty, replay.certainty);
        solutions.push(solution);
        numerators.push(rhs_numerators);
        residual_replays.push(replay);
    }

    Ok(BareissMultiRhsSolveReport {
        determinant,
        solutions,
        numerators,
        residual_replays,
        certainty,
    })
}

/// Use determinant substitution when augmented elimination cannot finish and replay the candidate.
fn solve_dense_linear_system_bareiss_cramer(
    matrix: &[Vec<Real>],
    rhs: &[Real],
    min_precision: i32,
    policy: PredicatePolicy,
) -> Result<BareissSolveReport, BareissError> {
    let determinant = determinant_bareiss(matrix, min_precision)?;
    let determinant_certainty = nonzero_determinant_certainty(
        &determinant.determinant,
        min_precision,
        policy,
        matrix.len().saturating_sub(1),
    )?;
    let inverse = determinant
        .determinant
        .inverse_ref_assuming_nonzero()
        .map_err(|_| BareissError::UnsupportedSolutionDivision { column: 0 })?;
    let (solution, numerators) = solve_cramer_coordinates(matrix, rhs, &inverse, min_precision)?;

    let residual_replay =
        replay_dense_linear_residuals(matrix, rhs, &solution, min_precision, policy)
            .map_err(map_dense_replay_error)?;
    let certainty = weaker_certainty(determinant_certainty, residual_replay.certainty);

    Ok(BareissSolveReport {
        solution,
        determinant,
        numerators,
        residual_replay,
        certainty,
    })
}

fn solve_cramer_coordinates(
    matrix: &[Vec<Real>],
    rhs: &[Real],
    determinant_inverse: &Real,
    min_precision: i32,
) -> Result<(Vec<Real>, Vec<Real>), BareissError> {
    let mut replaced = matrix.to_vec();
    let mut numerators = Vec::with_capacity(matrix.len());
    let mut solution = Vec::with_capacity(matrix.len());
    for column in 0..matrix.len() {
        for (row, value) in rhs.iter().enumerate() {
            replaced[row][column] = value.clone();
        }
        let numerator = determinant_bareiss(&replaced, min_precision)?.determinant;
        solution.push(numerator.clone() * determinant_inverse.clone());
        numerators.push(numerator);
        for (row, coefficients) in matrix.iter().enumerate() {
            replaced[row][column] = coefficients[column].clone();
        }
    }
    Ok((solution, numerators))
}

/// Solves a square sparse linear system with exact Bareiss materialization.
///
/// Sparse terms encode `A[row, column] += coefficient`, with repeated entries
/// accumulated exactly. After shape validation, this function materializes the
/// square matrix and delegates construction to
/// [`solve_dense_linear_system_bareiss`]. The returned solution is then replayed
/// through [`crate::replay_sparse_linear_residuals`] against the original sparse
/// terms. This is a the exactness boundary-aligned proof surface for sparse caller input; a true
/// pattern-preserving exact sparse factorization remains a separate backend.
pub fn solve_sparse_linear_system_bareiss(
    row_count: usize,
    column_count: usize,
    terms: &[SparseResidualTerm],
    rhs: &[Real],
    min_precision: i32,
) -> Result<SparseBareissSolveReport, SparseBareissError> {
    if row_count != column_count || rhs.len() != row_count {
        return Err(SparseBareissError::DimensionMismatch);
    }

    let mut dense_matrix = vec![vec![Real::zero(); column_count]; row_count];
    for term in terms {
        if term.row >= row_count || term.column >= column_count {
            return Err(SparseBareissError::TermOutOfBounds {
                row: term.row,
                column: term.column,
            });
        }
        dense_matrix[term.row][term.column] =
            dense_matrix[term.row][term.column].clone() + term.coefficient.clone();
    }

    let dense_solve = solve_dense_linear_system_bareiss(
        &dense_matrix,
        rhs,
        min_precision,
        PredicatePolicy::STRICT,
    )
    .map_err(SparseBareissError::DenseSolve)?;
    let sparse_residual_replay = replay_sparse_linear_residuals(
        row_count,
        column_count,
        terms,
        rhs,
        &dense_solve.solution,
        min_precision,
    )
    .map_err(SparseBareissError::SparseReplay)?;

    Ok(SparseBareissSolveReport {
        row_count,
        column_count,
        dense_matrix,
        dense_solve,
        sparse_residual_replay,
    })
}

/// Solves a square sparse system with sparse fraction-free Bareiss updates.
///
/// Terms encode `A[row, column] += coefficient`. Duplicate terms are
/// accumulated exactly; certified zeros are removed from the active sparse
/// rows. Before numeric elimination, the same input is audited by
/// [`crate::analyze_sparse_bareiss_elimination_pattern`]. Entry and pivot signs
/// use the caller's fast refinement bound followed by the strict exact
/// predicate cascade; signs still unknown afterward and structural
/// singularity are refused. The numeric phase then applies Bareiss's
/// recurrence only over row map unions that can become nonzero, preserving
/// fill as explicit report evidence rather than hiding it inside a dense
/// matrix.
pub fn solve_sparse_linear_system_bareiss_pattern_preserving(
    row_count: usize,
    column_count: usize,
    terms: &[SparseResidualTerm],
    rhs: &[Real],
    min_precision: i32,
) -> Result<SparsePatternPreservingBareissSolveReport, SparseBareissError> {
    if row_count != column_count || rhs.len() != row_count {
        return Err(SparseBareissError::DimensionMismatch);
    }
    let symbolic_pattern =
        analyze_sparse_bareiss_elimination_pattern(row_count, column_count, terms, min_precision)
            .map_err(SparseBareissError::Pattern)?;
    if !symbolic_pattern.fully_certified_pattern() {
        return Err(SparseBareissError::UncertifiedPattern);
    }

    // The symbolic phase has already accumulated duplicate coordinates and
    // certified every active entry. Reuse that exact work for the numeric
    // phase instead of rebuilding and re-certifying the same sparse rows.
    let mut rows = vec![BTreeMap::<usize, Real>::new(); row_count];
    for entry in &symbolic_pattern.entries {
        match entry.status {
            SparsePatternEntryStatus::CertifiedNonzero => {
                rows[entry.row].insert(entry.column, entry.value.clone());
            }
            SparsePatternEntryStatus::CertifiedZero => {}
            SparsePatternEntryStatus::UnknownSign => {
                unreachable!("a fully certified symbolic pattern cannot contain an unknown entry")
            }
        }
    }
    let proof_rows = rows
        .iter()
        .map(|row| {
            row.iter()
                .map(|(column, coefficient)| (*column, coefficient.clone()))
                .collect::<Vec<_>>()
        })
        .collect::<Vec<_>>();
    let mut rhs_work = rhs.to_vec();
    let mut previous_pivot = Real::one();
    let mut pivots = Vec::with_capacity(row_count.saturating_sub(1));
    let mut fill_in_positions = BTreeSet::<(usize, usize)>::new();

    for pivot in 0..row_count {
        let Some(pivot_row) = select_sparse_pivot_row(&rows, pivot, min_precision)? else {
            return Err(SparseBareissError::Singular { pivot });
        };
        if pivot_row != pivot {
            rows.swap(pivot_row, pivot);
            rhs_work.swap(pivot_row, pivot);
        }
        let pivot_value = rows[pivot]
            .get(&pivot)
            .cloned()
            .ok_or(SparseBareissError::Singular { pivot })?;
        pivots.push(BareissPivot {
            pivot,
            row: pivot_row,
            value: pivot_value.clone(),
        });
        if pivot == row_count - 1 {
            break;
        }

        let pivot_row_map = rows[pivot].clone();
        let pivot_rhs = rhs_work[pivot].clone();
        for row_index in (pivot + 1)..row_count {
            let Some(eliminand) = rows[row_index].remove(&pivot) else {
                continue;
            };
            if is_certified_zero(&eliminand, min_precision)? {
                continue;
            }
            let update_columns = rows[row_index]
                .keys()
                .copied()
                .chain(pivot_row_map.keys().copied())
                .filter(|column| *column > pivot)
                .collect::<BTreeSet<_>>();
            for column in update_columns {
                let row_value = rows[row_index]
                    .get(&column)
                    .cloned()
                    .unwrap_or_else(Real::zero);
                let pivot_column_value = pivot_row_map
                    .get(&column)
                    .cloned()
                    .unwrap_or_else(Real::zero);
                let updated = bareiss_update(
                    &pivot_value,
                    &row_value,
                    &eliminand,
                    &pivot_column_value,
                    &previous_pivot,
                )
                .ok_or(SparseBareissError::UnsupportedDivision { pivot })?;
                if is_certified_zero(&updated, min_precision)? {
                    rows[row_index].remove(&column);
                } else {
                    if !rows[row_index].contains_key(&column) {
                        fill_in_positions.insert((row_index, column));
                    }
                    rows[row_index].insert(column, updated);
                }
            }
            rhs_work[row_index] = bareiss_update(
                &pivot_value,
                &rhs_work[row_index],
                &eliminand,
                &pivot_rhs,
                &previous_pivot,
            )
            .ok_or(SparseBareissError::UnsupportedDivision { pivot })?;
        }
        previous_pivot = pivot_value;
    }

    let solution = sparse_back_substitution(&rows, &rhs_work)?;
    let sparse_residual_replay = replay_assembled_sparse_rows(
        row_count,
        column_count,
        &proof_rows,
        rhs,
        &solution,
        min_precision,
    )
    .map_err(SparseBareissError::SparseReplay)?;
    let upper_rows = rows
        .iter()
        .enumerate()
        .flat_map(|(row, entries)| {
            entries
                .iter()
                .map(move |(column, coefficient)| SparseResidualTerm {
                    row,
                    column: *column,
                    coefficient: coefficient.clone(),
                })
        })
        .fold(vec![Vec::new(); row_count], |mut rows, term| {
            rows[term.row].push(term);
            rows
        });

    Ok(SparsePatternPreservingBareissSolveReport {
        row_count,
        column_count,
        symbolic_pattern,
        pivots,
        fill_in_positions: fill_in_positions.into_iter().collect(),
        upper_rows,
        solution,
        sparse_residual_replay,
    })
}

/// Solves a square sparse system after a deterministic symmetric
/// minimum-degree permutation.
///
/// The ordering graph is the symmetrized certified-nonzero pattern. At each
/// step the active vertex with the smallest degree is eliminated, ties are
/// resolved by source index, and its active neighbors are connected to model
/// fill. Rows, columns, and the right-hand side are permuted together. This is
/// an opt-in fill-reducing schedule for sparse systems; the ordinary
/// pattern-preserving entry point retains authored ordering.
pub fn solve_sparse_linear_system_bareiss_minimum_degree(
    row_count: usize,
    column_count: usize,
    terms: &[SparseResidualTerm],
    rhs: &[Real],
    min_precision: i32,
) -> Result<SparseMinimumDegreeBareissSolveReport, SparseBareissError> {
    if row_count != column_count || rhs.len() != row_count {
        return Err(SparseBareissError::DimensionMismatch);
    }
    let source_symbolic_pattern =
        analyze_sparse_bareiss_elimination_pattern(row_count, column_count, terms, min_precision)
            .map_err(SparseBareissError::Pattern)?;
    if !source_symbolic_pattern.fully_certified_pattern() {
        return Err(SparseBareissError::UncertifiedPattern);
    }

    let permuted_to_source = minimum_degree_symmetric_permutation(
        row_count,
        source_symbolic_pattern
            .entries
            .iter()
            .filter(|entry| entry.status == SparsePatternEntryStatus::CertifiedNonzero)
            .map(|entry| (entry.row, entry.column)),
    );
    let mut source_to_permuted = vec![0; row_count];
    for (permuted, source) in permuted_to_source.iter().copied().enumerate() {
        source_to_permuted[source] = permuted;
    }

    let permuted_terms = terms
        .iter()
        .map(|term| SparseResidualTerm {
            row: source_to_permuted[term.row],
            column: source_to_permuted[term.column],
            coefficient: term.coefficient.clone(),
        })
        .collect::<Vec<_>>();
    let permuted_rhs = permuted_to_source
        .iter()
        .map(|source| rhs[*source].clone())
        .collect::<Vec<_>>();
    let permuted_solve = solve_sparse_linear_system_bareiss_pattern_preserving(
        row_count,
        column_count,
        &permuted_terms,
        &permuted_rhs,
        min_precision,
    )?;

    let mut solution = vec![Real::zero(); column_count];
    for (permuted, source) in permuted_to_source.iter().copied().enumerate() {
        solution[source] = permuted_solve.solution[permuted].clone();
    }
    let source_residual_replay = replay_sparse_linear_residuals(
        row_count,
        column_count,
        terms,
        rhs,
        &solution,
        min_precision,
    )
    .map_err(SparseBareissError::SparseReplay)?;

    Ok(SparseMinimumDegreeBareissSolveReport {
        source_symbolic_pattern,
        permuted_to_source,
        source_to_permuted,
        permuted_solve,
        solution,
        source_residual_replay,
    })
}

fn minimum_degree_symmetric_permutation(
    order: usize,
    positions: impl IntoIterator<Item = (usize, usize)>,
) -> Vec<usize> {
    let mut adjacency = vec![BTreeSet::new(); order];
    for (row, column) in positions {
        if row != column {
            adjacency[row].insert(column);
            adjacency[column].insert(row);
        }
    }

    let mut active = vec![true; order];
    let mut permutation = Vec::with_capacity(order);
    for _ in 0..order {
        let selected = (0..order)
            .filter(|index| active[*index])
            .min_by_key(|index| {
                (
                    adjacency[*index]
                        .iter()
                        .filter(|neighbor| active[**neighbor])
                        .count(),
                    *index,
                )
            })
            .expect("one active vertex remains per ordering step");
        let neighbors = adjacency[selected]
            .iter()
            .copied()
            .filter(|neighbor| active[*neighbor])
            .collect::<Vec<_>>();
        for (offset, left) in neighbors.iter().copied().enumerate() {
            adjacency[left].remove(&selected);
            for right in neighbors.iter().copied().skip(offset + 1) {
                adjacency[left].insert(right);
                adjacency[right].insert(left);
            }
        }
        active[selected] = false;
        permutation.push(selected);
    }
    permutation
}

/// Search the active column for a nonzero pivot and retain its decision certainty.
/// An exhausted search proves a zero column only if every zero was certified.
fn select_pivot_row_for_solve(
    matrix: &[Vec<Real>],
    pivot: usize,
    min_precision: i32,
    policy: PredicatePolicy,
) -> Result<(Option<usize>, PredicateCertainty), BareissError> {
    match select_pivot_row(matrix, pivot, min_precision) {
        Ok(row) => return Ok((row, PredicateCertainty::Exact)),
        Err(BareissError::UndecidedPivot { .. }) => {}
        Err(error) => return Err(error),
    }

    let mut saw_unknown = false;
    for (row, matrix_row) in matrix.iter().enumerate().skip(pivot) {
        match certified_sign_with_policy(&matrix_row[pivot], min_precision, policy) {
            Ok((RealSign::Negative | RealSign::Positive, certainty)) => {
                return Ok((Some(row), certainty));
            }
            Ok((RealSign::Zero, PredicateCertainty::Exact | PredicateCertainty::Filtered)) => {}
            Ok((RealSign::Zero, PredicateCertainty::Approximate)) => saw_unknown = true,
            Err(BareissError::UndecidedPivot { .. }) => saw_unknown = true,
            Err(error) => return Err(error),
        }
    }

    if saw_unknown {
        Err(BareissError::UndecidedPivot { pivot })
    } else {
        Ok((None, PredicateCertainty::Exact))
    }
}

fn select_pivot_row(
    matrix: &[Vec<Real>],
    pivot: usize,
    min_precision: i32,
) -> Result<Option<usize>, BareissError> {
    let mut saw_unknown = false;
    for (row, matrix_row) in matrix.iter().enumerate().skip(pivot) {
        match certified_sign(&matrix_row[pivot], min_precision) {
            Ok(RealSign::Negative | RealSign::Positive) => return Ok(Some(row)),
            Ok(RealSign::Zero) => {}
            Err(BareissError::UndecidedPivot { .. }) => saw_unknown = true,
            Err(error) => return Err(error),
        }
    }

    if saw_unknown {
        Err(BareissError::UndecidedPivot { pivot })
    } else {
        Ok(None)
    }
}

fn select_sparse_pivot_row(
    rows: &[BTreeMap<usize, Real>],
    pivot: usize,
    min_precision: i32,
) -> Result<Option<usize>, SparseBareissError> {
    let mut saw_unknown = false;
    for (row, entries) in rows.iter().enumerate().skip(pivot) {
        let Some(value) = entries.get(&pivot) else {
            continue;
        };
        match sparse_certified_sign(value, min_precision) {
            Ok(RealSign::Negative | RealSign::Positive) => return Ok(Some(row)),
            Ok(RealSign::Zero) => {}
            Err(SparseBareissError::UndecidedPivot { .. }) => saw_unknown = true,
            Err(error) => return Err(error),
        }
    }
    if saw_unknown {
        Err(SparseBareissError::UndecidedPivot { pivot })
    } else {
        Ok(None)
    }
}

fn sparse_back_substitution(
    rows: &[BTreeMap<usize, Real>],
    rhs: &[Real],
) -> Result<Vec<Real>, SparseBareissError> {
    let mut solution = vec![Real::zero(); rows.len()];
    for row in (0..rows.len()).rev() {
        let pivot = rows[row]
            .get(&row)
            .ok_or(SparseBareissError::Singular { pivot: row })?;
        let trailing_sum = rows[row]
            .iter()
            .filter(|(column, _)| **column > row)
            .fold(Real::zero(), |sum, (column, coefficient)| {
                sum + coefficient.clone() * solution[*column].clone()
            });
        let numerator = rhs[row].clone() - trailing_sum;
        solution[row] = match numerator.clone() / pivot.clone() {
            Ok(quotient) => quotient,
            Err(_) => sparse_quotient_after_division_failure(numerator, pivot)
                .map_err(|_| SparseBareissError::UnsupportedSolutionDivision { row })?,
        };
    }
    Ok(solution)
}

fn is_certified_zero(value: &Real, min_precision: i32) -> Result<bool, SparseBareissError> {
    match sparse_certified_sign(value, min_precision)? {
        RealSign::Zero => Ok(true),
        RealSign::Negative | RealSign::Positive => Ok(false),
    }
}

fn sparse_certified_sign(value: &Real, min_precision: i32) -> Result<RealSign, SparseBareissError> {
    crate::policy_division::strict_sign_after_refinement(value, min_precision)
        .ok_or(SparseBareissError::UndecidedPivot { pivot: 0 })
}

fn certified_sign(value: &Real, min_precision: i32) -> Result<RealSign, BareissError> {
    match value.certified_sign_until(min_precision) {
        CertifiedRealSign::Known { sign, .. } => Ok(sign),
        CertifiedRealSign::Unknown { .. } => Err(BareissError::UndecidedPivot { pivot: 0 }),
    }
}

fn certified_sign_with_policy(
    value: &Real,
    min_precision: i32,
    policy: PredicatePolicy,
) -> Result<(RealSign, PredicateCertainty), BareissError> {
    if let CertifiedRealSign::Known { sign, .. } = value.certified_sign_until(min_precision) {
        return Ok((sign, PredicateCertainty::Exact));
    }
    match hyperlimit::classify_real_sign(value, policy) {
        PredicateOutcome::Decided {
            value, certainty, ..
        } => Ok((
            match value {
                Sign::Negative => RealSign::Negative,
                Sign::Zero => RealSign::Zero,
                Sign::Positive => RealSign::Positive,
            },
            certainty,
        )),
        PredicateOutcome::Unknown { .. } => Err(BareissError::UndecidedPivot { pivot: 0 }),
    }
}

/// Authorize division under the selected policy. Only a certified zero can establish singularity.
fn nonzero_determinant_certainty(
    determinant: &Real,
    min_precision: i32,
    policy: PredicatePolicy,
    pivot: usize,
) -> Result<PredicateCertainty, BareissError> {
    match certified_sign_with_policy(determinant, min_precision, policy) {
        Ok((RealSign::Zero, PredicateCertainty::Exact | PredicateCertainty::Filtered)) => {
            Err(BareissError::Singular { pivot })
        }
        Ok((RealSign::Zero, PredicateCertainty::Approximate)) => {
            Err(BareissError::UndecidedPivot { pivot })
        }
        Ok((RealSign::Negative | RealSign::Positive, certainty)) => Ok(certainty),
        Err(BareissError::UndecidedPivot { .. }) => Err(BareissError::UndecidedPivot { pivot }),
        Err(error) => Err(error),
    }
}

fn quotient_after_nonzero(numerator: Real, denominator: &Real) -> Result<Real, hyperreal::Problem> {
    denominator
        .inverse_ref_assuming_nonzero()
        .map(|inverse| numerator * inverse)
}

/// Every sparse diagonal was already selected and certified nonzero. Keep the
/// ordinary exact division hot, then reuse that proof only when `Real` cannot
/// rediscover the denominator sign within its local bound.
#[cold]
fn sparse_quotient_after_division_failure(
    numerator: Real,
    denominator: &Real,
) -> Result<Real, hyperreal::Problem> {
    quotient_after_nonzero(numerator, denominator)
}

fn map_dense_replay_error(error: crate::residual_replay::DenseResidualReplayError) -> BareissError {
    match error {
        crate::residual_replay::DenseResidualReplayError::DimensionMismatch => {
            BareissError::DimensionMismatch
        }
        crate::residual_replay::DenseResidualReplayError::UnknownResidual => {
            BareissError::UnknownResidual
        }
    }
}

/// Exact determinant over `Z[t]`, with quadratic matrix storage. Bareiss
/// division is exact in the polynomial ring; every quotient is checked before
/// publication. Row swaps preserve the determinant's authored sign.
pub(crate) fn determinant_integer_polynomial_matrix(
    entries: &[Vec<BigInt>],
    dimension: usize,
) -> Option<Vec<BigInt>> {
    fn trim(polynomial: &mut Vec<BigInt>) {
        while polynomial.last().is_some_and(BigInt::is_zero) {
            polynomial.pop();
        }
    }
    fn cross_difference(
        a: &[BigInt],
        b: &[BigInt],
        c: &[BigInt],
        d: &[BigInt],
    ) -> Option<Vec<BigInt>> {
        let mut result = integer_polynomial_product(a, b)?;
        let subtrahend = integer_polynomial_product(c, d)?;
        result.resize(result.len().max(subtrahend.len()), BigInt::zero());
        for (value, subtract) in result.iter_mut().zip(subtrahend) {
            *value -= subtract;
        }
        trim(&mut result);
        Some(result)
    }

    if entries.len() != dimension.checked_mul(dimension)? {
        return None;
    }
    if dimension == 0 {
        return Some(vec![BigInt::one()]);
    }
    let mut matrix = entries.to_vec();
    matrix.iter_mut().for_each(trim);
    let mut previous_pivot = vec![BigInt::one()];
    let mut negate = false;
    for pivot in 0..dimension - 1 {
        let row = (pivot..dimension)
            .filter(|row| !matrix[row * dimension + pivot].is_empty())
            .min_by_key(|row| matrix[row * dimension + pivot].len());
        let Some(row) = row else {
            return Some(vec![BigInt::zero()]);
        };
        if row != pivot {
            for column in 0..dimension {
                matrix.swap(pivot * dimension + column, row * dimension + column);
            }
            negate = !negate;
        }
        let pivot_value = matrix[pivot * dimension + pivot].clone();
        for row in pivot + 1..dimension {
            for column in pivot + 1..dimension {
                // A cancelled or exhausted scope stops between entry updates;
                // the unavailable determinant is never a zero result.
                if crate::work_budget::exhaustion().is_some() {
                    return None;
                }
                let numerator = cross_difference(
                    &pivot_value,
                    &matrix[row * dimension + column],
                    &matrix[row * dimension + pivot],
                    &matrix[pivot * dimension + column],
                )?;
                let mut quotient = integer_polynomial_exact_quotient(&numerator, &previous_pivot)?;
                trim(&mut quotient);
                if crate::work_budget::is_active() {
                    let bits = quotient.iter().map(BigInt::bits).max().unwrap_or(0);
                    if crate::work_budget::observe_coefficient_bits(bits).is_err() {
                        return None;
                    }
                }
                matrix[row * dimension + column] = quotient;
            }
            matrix[row * dimension + pivot].clear();
        }
        previous_pivot = pivot_value;
    }
    let mut result = matrix.pop()?;
    if negate {
        result.iter_mut().for_each(|value| *value = -value.clone());
    }
    if result.is_empty() {
        result.push(BigInt::zero());
    }
    Some(result)
}

#[cfg(test)]
mod tests {
    use proptest::prelude::*;

    use super::*;

    fn real(value: i64) -> Real {
        Real::from(value)
    }

    fn fraction(numerator: i64, denominator: u64) -> Real {
        Real::from(hyperreal::Rational::fraction(numerator, denominator).unwrap())
    }

    fn laplace_determinant(matrix: &[Vec<Real>]) -> Real {
        if matrix.is_empty() {
            return Real::one();
        }
        let mut determinant = Real::zero();
        for (column, value) in matrix[0].iter().enumerate() {
            let minor = matrix[1..]
                .iter()
                .map(|row| {
                    row.iter()
                        .enumerate()
                        .filter(|(index, _)| *index != column)
                        .map(|(_, entry)| entry.clone())
                        .collect()
                })
                .collect::<Vec<_>>();
            let term = value * laplace_determinant(&minor);
            determinant += if column % 2 == 0 { term } else { -term };
        }
        determinant
    }

    fn arrowhead_system(order: usize) -> (Vec<SparseResidualTerm>, Vec<Real>) {
        let mut terms = Vec::with_capacity(order.saturating_mul(3));
        terms.push(SparseResidualTerm {
            row: 0,
            column: 0,
            coefficient: real(order as i64 + 1),
        });
        for index in 1..order {
            terms.extend([
                SparseResidualTerm {
                    row: 0,
                    column: index,
                    coefficient: real(1),
                },
                SparseResidualTerm {
                    row: index,
                    column: 0,
                    coefficient: real(1),
                },
                SparseResidualTerm {
                    row: index,
                    column: index,
                    coefficient: real(2),
                },
            ]);
        }
        let mut rhs = vec![real(3); order];
        if order > 0 {
            rhs[0] = real((2 * order) as i64);
        }
        (terms, rhs)
    }

    #[test]
    fn bareiss_determinant_reports_swaps_and_exact_value() {
        let report =
            determinant_bareiss(&[vec![real(0), real(2)], vec![real(3), real(4)]], -64).unwrap();

        assert_eq!(report.determinant, real(-6));
        assert_eq!(report.swaps, 1);
        assert_eq!(report.pivots.len(), 1);
        assert_eq!(report.pivots[0].row, 1);
    }

    #[test]
    fn rational_row_scales_preserve_original_pivots_through_swaps() {
        let matrix = vec![
            vec![
                fraction(0, 1),
                fraction(0, 1),
                fraction(5, 7),
                fraction(6, 7),
            ],
            vec![
                fraction(0, 1),
                fraction(2, 5),
                fraction(3, 5),
                fraction(4, 5),
            ],
            vec![
                fraction(7, 3),
                fraction(8, 3),
                fraction(9, 3),
                fraction(10, 3),
            ],
            vec![
                fraction(0, 1),
                fraction(0, 1),
                fraction(0, 1),
                fraction(11, 2),
            ],
        ];
        let report = determinant_bareiss(&matrix, -64).unwrap();
        assert_eq!(report.swaps, 1);
        assert_eq!(report.determinant, fraction(-11, 3));
        assert_eq!(
            report
                .pivots
                .iter()
                .map(|pivot| pivot.value.clone())
                .collect::<Vec<_>>(),
            vec![fraction(7, 3), fraction(14, 15), fraction(2, 3)]
        );
    }

    #[test]
    fn integer_and_arbitrary_real_matrices_keep_their_native_determinant_path() {
        let integers = vec![vec![real(1), real(2), real(3)]; 3];
        assert!(integer_scaled_rational_matrix(&integers).is_none());
        let root = real(2).sqrt().unwrap();
        let exact = vec![
            vec![fraction(1, 3), real(1), real(2)],
            vec![real(0), root.clone(), real(1)],
            vec![real(0), real(0), real(3)],
        ];
        assert!(integer_scaled_rational_matrix(&exact).is_none());
        assert_eq!(determinant_bareiss(&exact, -64).unwrap().determinant, root);
    }

    #[test]
    fn bareiss_determinant_retains_general_rational_fallback() {
        let report = determinant_bareiss(
            &[
                vec![fraction(1, 2), fraction(1, 3)],
                vec![fraction(2, 5), fraction(3, 7)],
            ],
            -64,
        )
        .unwrap();

        assert_eq!(report.determinant, fraction(17, 210));
    }

    #[test]
    fn pivot_free_determinant_matches_closed_forms_through_order_three() {
        assert_eq!(pivot_free_determinant(&[]).determinant, real(1));
        assert_eq!(
            pivot_free_determinant(&[vec![real(7)]]).determinant,
            real(7)
        );
        assert_eq!(
            pivot_free_determinant(&[vec![real(2), real(3)], vec![real(5), real(7)]]).determinant,
            real(-1)
        );
        assert_eq!(
            pivot_free_determinant(&[
                vec![real(1), real(2), real(3)],
                vec![real(0), real(4), real(5)],
                vec![real(1), real(0), real(6)],
            ])
            .determinant,
            real(22)
        );
    }

    #[test]
    fn bareiss_determinant_uses_pivot_free_exact_fallback_before_policy_decision() {
        let [_lower, upper] = Real::pi()
            .certified_rational_interval(-256)
            .expect("pi exposes certified dyadic intervals");
        let delayed_positive = Real::from(upper) - Real::pi();
        assert!(matches!(
            delayed_positive.certified_sign_until(-128),
            CertifiedRealSign::Unknown { .. }
        ));
        let matrix = [
            vec![delayed_positive.clone(), Real::zero()],
            vec![Real::zero(), Real::one()],
        ];

        let determinant = determinant_bareiss(&matrix, -128).unwrap();
        assert_eq!(
            determinant.method,
            BareissDeterminantMethod::PivotFreeFaddeevLeverrier
        );
        let solve = solve_dense_linear_system_bareiss(
            &matrix,
            &[Real::zero(), Real::zero()],
            -128,
            PredicatePolicy::STRICT,
        )
        .unwrap();
        assert!(solve.residual_replay.accepted);
        assert_eq!(solve.certainty, PredicateCertainty::Exact);
        assert_eq!(
            solve.determinant.method,
            BareissDeterminantMethod::FractionFree
        );
        assert_eq!(solve.solution, vec![Real::zero(), Real::zero()]);
        assert!(matches!(
            hyperlimit::classify_real_sign(&determinant.determinant, PredicatePolicy::STRICT),
            PredicateOutcome::Decided {
                value: Sign::Positive,
                certainty: PredicateCertainty::Exact,
                ..
            }
        ));
    }

    #[test]
    fn bareiss_solve_obeys_terminal_residual_policy() {
        let e = Real::e();
        let pi = Real::pi();
        let matrix = [vec![e.clone(), pi.clone()], vec![pi, e]];
        let rhs = [real(1), real(2)];
        assert_eq!(
            solve_dense_linear_system_bareiss(&matrix, &rhs, -128, PredicatePolicy::STRICT,)
                .unwrap_err(),
            BareissError::UnknownResidual
        );

        let approximate = solve_dense_linear_system_bareiss(
            &matrix,
            &rhs,
            -128,
            PredicatePolicy::APPROXIMATE_512,
        )
        .unwrap();
        assert!(approximate.residual_replay.accepted);
        assert_eq!(approximate.certainty, PredicateCertainty::Approximate);
    }

    #[test]
    fn bareiss_solve_replays_exact_solution() {
        let report = solve_dense_linear_system_bareiss(
            &[vec![real(2), real(1)], vec![real(1), real(-1)]],
            &[real(5), real(1)],
            -64,
            PredicatePolicy::STRICT,
        )
        .unwrap();

        assert_eq!(report.solution, vec![real(2), real(1)]);
        assert_eq!(report.determinant.determinant, real(-3));
        assert_eq!(report.numerators, vec![real(-6), real(-3)]);
        assert!(report.residual_replay.accepted);
        assert_eq!(
            report,
            solve_dense_linear_system_bareiss_cramer(
                &[vec![real(2), real(1)], vec![real(1), real(-1)]],
                &[real(5), real(1)],
                -64,
                PredicatePolicy::STRICT,
            )
            .unwrap()
        );
    }

    #[test]
    fn bareiss_solve_swaps_augmented_rhs_with_the_pivot_row() {
        let report = solve_dense_linear_system_bareiss(
            &[vec![real(0), real(2)], vec![real(3), real(4)]],
            &[real(4), real(11)],
            -64,
            PredicatePolicy::STRICT,
        )
        .unwrap();

        assert_eq!(report.solution, vec![real(1), real(2)]);
        assert_eq!(report.determinant.determinant, real(-6));
        assert_eq!(report.numerators, vec![real(-6), real(-12)]);
        assert_eq!(report.determinant.swaps, 1);
        assert!(report.residual_replay.accepted);
    }

    #[test]
    fn bareiss_multi_rhs_solve_shares_elimination_and_replays_each_solution() {
        let matrix = [vec![real(2), real(1)], vec![real(1), real(-1)]];
        let right_hand_sides = [vec![real(5), real(1)], vec![real(0), real(3)]];
        let report = solve_dense_linear_system_bareiss_multi_rhs(
            &matrix,
            &right_hand_sides,
            -64,
            PredicatePolicy::STRICT,
        )
        .unwrap();

        assert_eq!(
            report.solutions,
            vec![vec![real(2), real(1)], vec![real(1), real(-2)]]
        );
        assert_eq!(report.determinant.determinant, real(-3));
        assert_eq!(
            report.numerators,
            vec![vec![real(-6), real(-3)], vec![real(-3), real(6)]]
        );
        assert!(report.residual_replays.iter().all(|replay| replay.accepted));
        for (index, rhs) in right_hand_sides.iter().enumerate() {
            let single =
                solve_dense_linear_system_bareiss(&matrix, rhs, -64, PredicatePolicy::STRICT)
                    .unwrap();
            assert_eq!(report.solutions[index], single.solution);
            assert_eq!(report.numerators[index], single.numerators);
            assert_eq!(report.residual_replays[index], single.residual_replay);
        }
    }

    #[test]
    fn bareiss_multi_rhs_solve_swaps_every_augmented_column() {
        let report = solve_dense_linear_system_bareiss_multi_rhs(
            &[vec![real(0), real(2)], vec![real(3), real(4)]],
            &[vec![real(4), real(11)], vec![real(6), real(15)]],
            -64,
            PredicatePolicy::STRICT,
        )
        .unwrap();

        assert_eq!(
            report.solutions,
            vec![vec![real(1), real(2)], vec![real(1), real(3)]]
        );
        assert_eq!(report.determinant.swaps, 1);
        assert!(report.residual_replays.iter().all(|replay| replay.accepted));
    }

    #[test]
    fn bareiss_rejects_bad_shapes_and_singular_solves() {
        assert_eq!(
            determinant_bareiss(&[vec![real(1), real(2)]], -64).unwrap_err(),
            BareissError::DimensionMismatch
        );
        assert_eq!(
            solve_dense_linear_system_bareiss(
                &[vec![real(1)]],
                &[real(1), real(2)],
                -64,
                PredicatePolicy::STRICT,
            )
            .unwrap_err(),
            BareissError::DimensionMismatch
        );
        assert_eq!(
            solve_dense_linear_system_bareiss_multi_rhs(
                &[vec![real(1)]],
                &[vec![real(1), real(2)]],
                -64,
                PredicatePolicy::STRICT,
            )
            .unwrap_err(),
            BareissError::DimensionMismatch
        );
        assert_eq!(
            solve_dense_linear_system_bareiss(
                &[vec![real(1), real(2)], vec![real(2), real(4)]],
                &[real(1), real(2)],
                -64,
                PredicatePolicy::STRICT,
            )
            .unwrap_err(),
            BareissError::Singular { pivot: 1 }
        );
    }

    #[test]
    fn sparse_bareiss_solve_accumulates_terms_and_replays_sparse_input() {
        let report = solve_sparse_linear_system_bareiss(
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
            -64,
        )
        .unwrap();

        assert_eq!(report.dense_solve.solution, vec![real(2), real(1)]);
        assert_eq!(
            report.dense_matrix,
            vec![vec![real(2), real(1)], vec![real(1), real(-1)]]
        );
        assert!(report.sparse_residual_replay.accepted);
    }

    #[test]
    fn sparse_pattern_preserving_bareiss_tracks_fill_and_replays_solution() {
        let terms = vec![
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
                column: 2,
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
                coefficient: real(1),
            },
            SparseResidualTerm {
                row: 2,
                column: 0,
                coefficient: real(1),
            },
            SparseResidualTerm {
                row: 2,
                column: 0,
                coefficient: real(-1),
            },
            SparseResidualTerm {
                row: 2,
                column: 2,
                coefficient: real(3),
            },
        ];
        let report = solve_sparse_linear_system_bareiss_pattern_preserving(
            3,
            3,
            &terms,
            &[real(4), real(3), real(6)],
            -64,
        )
        .unwrap();

        assert_eq!(report.solution, vec![real(1), real(2), real(2)]);
        assert!(report.fill_in_positions.contains(&(1, 2)));
        assert!(report.symbolic_pattern.fill_in_positions.contains(&(1, 2)));
        assert!(report.sparse_residual_replay.accepted);
        assert_eq!(
            report.sparse_residual_replay,
            replay_sparse_linear_residuals(
                3,
                3,
                &terms,
                &[real(4), real(3), real(6)],
                &report.solution,
                -64,
            )
            .unwrap()
        );
        assert_eq!(report.upper_rows.len(), 3);
    }

    #[test]
    fn sparse_pattern_preserving_bareiss_rejects_singular_and_bad_terms() {
        assert_eq!(
            solve_sparse_linear_system_bareiss_pattern_preserving(
                1,
                1,
                &[SparseResidualTerm {
                    row: 0,
                    column: 1,
                    coefficient: real(1),
                }],
                &[real(0)],
                -64,
            )
            .unwrap_err(),
            SparseBareissError::Pattern(SparsePatternError::TermOutOfBounds { row: 0, column: 1 })
        );
        assert_eq!(
            solve_sparse_linear_system_bareiss_pattern_preserving(
                2,
                2,
                &[SparseResidualTerm {
                    row: 0,
                    column: 0,
                    coefficient: real(1),
                }],
                &[real(1), real(0)],
                -64,
            )
            .unwrap_err(),
            SparseBareissError::UncertifiedPattern
        );
    }

    #[test]
    fn sparse_bareiss_reuses_strictly_certified_nonzero_pivot() {
        let pivot = crate::test_support::exact_normal_positive();
        let report = solve_sparse_linear_system_bareiss_pattern_preserving(
            1,
            1,
            &[SparseResidualTerm {
                row: 0,
                column: 0,
                coefficient: pivot.clone(),
            }],
            &[pivot],
            -64,
        )
        .unwrap();

        assert_eq!(
            hyperlimit::compare_reals(&report.solution[0], &Real::one(), PredicatePolicy::STRICT,)
                .value(),
            Some(std::cmp::Ordering::Equal)
        );
        assert!(report.sparse_residual_replay.accepted);
    }

    #[test]
    fn minimum_degree_sparse_bareiss_reduces_arrowhead_fill_and_replays_source_order() {
        let order = 8;
        let (terms, rhs) = arrowhead_system(order);
        let authored =
            solve_sparse_linear_system_bareiss_pattern_preserving(order, order, &terms, &rhs, -64)
                .unwrap();
        let reordered =
            solve_sparse_linear_system_bareiss_minimum_degree(order, order, &terms, &rhs, -64)
                .unwrap();

        assert!(
            reordered
                .permuted_to_source
                .iter()
                .position(|source| *source == 0)
                .is_some_and(|position| position >= order - 2)
        );
        assert_eq!(reordered.solution, vec![real(1); order]);
        assert!(reordered.source_residual_replay.accepted);
        assert_eq!(
            reordered.source_residual_replay,
            replay_sparse_linear_residuals(order, order, &terms, &rhs, &reordered.solution, -64)
                .unwrap()
        );
        assert!(
            reordered.permuted_solve.fill_in_positions.len() < authored.fill_in_positions.len()
        );
    }

    #[test]
    fn sparse_bareiss_rejects_bad_shapes_bounds_and_singular_systems() {
        assert_eq!(
            solve_sparse_linear_system_bareiss(1, 2, &[], &[real(0)], -64).unwrap_err(),
            SparseBareissError::DimensionMismatch
        );
        assert_eq!(
            solve_sparse_linear_system_bareiss(
                1,
                1,
                &[SparseResidualTerm {
                    row: 0,
                    column: 1,
                    coefficient: real(1),
                }],
                &[real(0)],
                -64,
            )
            .unwrap_err(),
            SparseBareissError::TermOutOfBounds { row: 0, column: 1 }
        );
        assert_eq!(
            solve_sparse_linear_system_bareiss(
                2,
                2,
                &[
                    SparseResidualTerm {
                        row: 0,
                        column: 0,
                        coefficient: real(1),
                    },
                    SparseResidualTerm {
                        row: 1,
                        column: 0,
                        coefficient: real(2),
                    },
                ],
                &[real(1), real(2)],
                -64,
            )
            .unwrap_err(),
            SparseBareissError::DenseSolve(BareissError::Singular { pivot: 1 })
        );
    }

    proptest! {
        #[test]
        fn rational_determinants_and_pivot_minors_match_independent_laplace_expansion(
            entries in prop::collection::vec((-12_i64..13, 1_u64..15), 16),
        ) {
            let matrix = entries.chunks(4).map(|row|
                row.iter().map(|&(numerator, denominator)| fraction(numerator, denominator)).collect::<Vec<_>>()
            ).collect::<Vec<_>>();
            let report = determinant_bareiss(&matrix, -64).unwrap();
            prop_assert_eq!(&report.determinant, &laplace_determinant(&matrix));
            let mut permuted = matrix.clone();
            for pivot in report.pivots {
                permuted.swap(pivot.pivot, pivot.row);
                let order = pivot.pivot + 1;
                let minor = permuted[..order].iter().map(|row| row[..order].to_vec()).collect::<Vec<_>>();
                prop_assert_eq!(&pivot.value, &laplace_determinant(&minor));
            }
        }

        #[test]
        fn generated_triangular_determinants_match_diagonal_product(
            a in 1_i16..=16,
            b in 1_i16..=16,
            c in -16_i16..=16,
        ) {
            let a = i64::from(a);
            let b = i64::from(b);
            let c = i64::from(c);
            let report = determinant_bareiss(
                &[vec![real(a), real(c)], vec![Real::zero(), real(b)]],
                -64,
            ).unwrap();

            prop_assert_eq!(report.determinant, real(a * b));
        }

        #[test]
        fn generated_diagonal_systems_solve_and_replay_exactly(
            a in 1_i16..=16,
            b in 1_i16..=16,
            x in -32_i16..=32,
            y in -32_i16..=32,
        ) {
            let a = i64::from(a);
            let b = i64::from(b);
            let x = i64::from(x);
            let y = i64::from(y);
            let report = solve_dense_linear_system_bareiss(
                &[vec![real(a), Real::zero()], vec![Real::zero(), real(b)]],
                &[real(a * x), real(b * y)],
                -64,
                PredicatePolicy::STRICT,
            ).unwrap();

            prop_assert_eq!(report.solution, vec![real(x), real(y)]);
            prop_assert!(report.residual_replay.accepted);
        }

        #[test]
        fn generated_nonsingular_two_by_two_systems_solve_and_replay_exactly(
            a in -8_i16..=8,
            b in -8_i16..=8,
            c in -8_i16..=8,
            d in -8_i16..=8,
            x in -16_i16..=16,
            y in -16_i16..=16,
        ) {
            let a = i64::from(a);
            let b = i64::from(b);
            let c = i64::from(c);
            let d = i64::from(d);
            let x = i64::from(x);
            let y = i64::from(y);
            let determinant = a * d - b * c;
            prop_assume!(determinant != 0);

            let report = solve_dense_linear_system_bareiss(
                &[vec![real(a), real(b)], vec![real(c), real(d)]],
                &[real(a * x + b * y), real(c * x + d * y)],
                -64,
                PredicatePolicy::STRICT,
            ).unwrap();

            prop_assert_eq!(report.solution, vec![real(x), real(y)]);
            prop_assert_eq!(report.determinant.determinant, real(determinant));
            prop_assert_eq!(
                report.numerators,
                vec![real(determinant * x), real(determinant * y)]
            );
            prop_assert!(report.residual_replay.accepted);
        }

        #[test]
        fn generated_sparse_diagonal_systems_solve_and_replay_exactly(
            a in 1_i16..=16,
            b in 1_i16..=16,
            x in -32_i16..=32,
            y in -32_i16..=32,
        ) {
            let a = i64::from(a);
            let b = i64::from(b);
            let x = i64::from(x);
            let y = i64::from(y);
            let report = solve_sparse_linear_system_bareiss(
                2,
                2,
                &[
                    SparseResidualTerm { row: 0, column: 0, coefficient: real(a) },
                    SparseResidualTerm { row: 1, column: 1, coefficient: real(b) },
                ],
                &[real(a * x), real(b * y)],
                -64,
            ).unwrap();

            prop_assert_eq!(report.dense_solve.solution, vec![real(x), real(y)]);
            prop_assert!(report.sparse_residual_replay.accepted);
        }

        #[test]
        fn generated_pattern_preserving_diagonal_systems_solve_and_replay_exactly(
            a in 1_i16..=16,
            b in 1_i16..=16,
            x in -32_i16..=32,
            y in -32_i16..=32,
        ) {
            let a = i64::from(a);
            let b = i64::from(b);
            let x = i64::from(x);
            let y = i64::from(y);
            let report = solve_sparse_linear_system_bareiss_pattern_preserving(
                2,
                2,
                &[
                    SparseResidualTerm { row: 0, column: 0, coefficient: real(a) },
                    SparseResidualTerm { row: 1, column: 1, coefficient: real(b) },
                ],
                &[real(a * x), real(b * y)],
                -64,
            ).unwrap();

            prop_assert_eq!(report.solution, vec![real(x), real(y)]);
            prop_assert!(report.fill_in_positions.is_empty());
            prop_assert!(report.sparse_residual_replay.accepted);
        }
    }

    #[test]
    fn determinant_beyond_a_coefficient_bit_limit_is_unavailable() {
        use crate::work_budget::{WorkKind, with_coefficient_bit_limit};
        // [[t, 2^40], [2^40, t]] has determinant t^2 - 2^80; the Bareiss
        // cross term needs 81 bits.
        let big = BigInt::from(1_u64 << 40);
        let entries = vec![
            vec![BigInt::zero(), BigInt::one()],
            vec![big.clone()],
            vec![big.clone()],
            vec![BigInt::zero(), BigInt::one()],
        ];
        let expected = vec![-(&big * &big), BigInt::zero(), BigInt::one()];
        let denied = with_coefficient_bit_limit(64, || {
            assert_eq!(determinant_integer_polynomial_matrix(&entries, 2), None);
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::CoefficientGrowth
        );
        let allowed =
            with_coefficient_bit_limit(128, || determinant_integer_polynomial_matrix(&entries, 2));
        assert_eq!(allowed.result.unwrap(), Some(expected));
    }

    #[test]
    fn cancelled_polynomial_determinant_is_unavailable_not_zero() {
        use crate::work_budget::{
            CancellationToken, WorkBudget, WorkKind, with_budget, with_cancellable_budget,
        };
        // [[t, 1, 0], [1, t, 1], [0, 1, t]] has determinant t^3 - 2t.
        let int = |values: &[i64]| values.iter().copied().map(BigInt::from).collect::<Vec<_>>();
        let entries = vec![
            int(&[0, 1]),
            int(&[1]),
            int(&[]),
            int(&[1]),
            int(&[0, 1]),
            int(&[1]),
            int(&[]),
            int(&[1]),
            int(&[0, 1]),
        ];
        let expected = int(&[0, -2, 0, 1]);
        assert_eq!(
            determinant_integer_polynomial_matrix(&entries, 3),
            Some(expected.clone())
        );
        let token = CancellationToken::new();
        token.cancel();
        // The determinant itself reports unavailability, never a zero value.
        let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            assert_eq!(determinant_integer_polynomial_matrix(&entries, 3), None);
        });
        assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
        // An exhausted scope stops too, before charging any new unit.
        let exhausted = with_budget(WorkBudget::ZERO, || {
            assert!(crate::work_budget::consume(WorkKind::RootRefinement, 1).is_err());
            assert_eq!(determinant_integer_polynomial_matrix(&entries, 3), None);
        });
        assert_eq!(
            exhausted.result.unwrap_err().kind(),
            WorkKind::RootRefinement
        );
        let fresh =
            with_cancellable_budget(WorkBudget::UNLIMITED, &CancellationToken::new(), || {
                determinant_integer_polynomial_matrix(&entries, 3)
            });
        assert_eq!(fresh.result.unwrap(), Some(expected));
    }
}
