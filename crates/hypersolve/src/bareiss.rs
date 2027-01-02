//! Exact determinants and linear solves for square dense and sparse systems.
//!
//! Each Bareiss entry update divides the cross difference by the preceding
//! pivot. Sparse rows can defer a common scale across untouched columns.
//! The dense determinant also supports a pivot-free recurrence. Solve reports
//! carry candidate coordinates, pivot evidence and the residual replay of
//! the original equations. Dense solve decisions retain their policy certainty.
//!
//! Derived report equality compares the stored fields, including pivot history,
//! residual receipts and each scalar's symbolic representation. To compare
//! solutions across representations, compare coordinates with a certified
//! predicate and check the source-equation replay under its recorded policy.

use crate::sparse_rows::{merge_columns, push};
use std::collections::TryReserveError;

use hyperlimit::{Certainty as PredicateCertainty, PredicateOutcome, PredicatePolicy, Sign};
use hyperreal::{CertifiedRealSign, Rational, Real, RealSign};
use num::{BigInt, One, Zero};

use crate::bivariate_arithmetic::zero_power_row;
use crate::integer_interpolation::{
    collect_row, divide_integer_row, integer_polynomial_product, reserved_row, sturm_primitive_row,
};
use crate::residual_replay::{
    DenseResidualReplayReport, SparseResidualReplayError, SparseResidualReplayReport,
    SparseResidualTerm, replay_assembled_sparse_rows, replay_dense_linear_residuals,
    replay_sparse_linear_residuals, weaker_certainty,
};
use crate::root_isolation::copy_row;
use crate::sparse_pattern::{
    SparsePatternEntryStatus, SparsePatternError, SymbolicSparseFactorizationReport,
    analyze_sparse_bareiss_elimination_pattern,
};

/// Failure mode for exact Bareiss-style dense linear algebra.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum BareissError {
    /// A determinant, rank, dense solve or dense replay table could not be reserved.
    StorageUnavailable,
    /// The active work scope refused further computation.
    WorkDenied(
        /// Original denial from the solver budget, including cancellation.
        crate::work_budget::BudgetExceeded,
    ),
    /// The matrix was not square, or the right-hand side shape did not match.
    DimensionMismatch,
    /// The pivot or final determinant decision could establish neither an
    /// admissible nonzero divisor nor certified singularity under the requested policy.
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
    /// Construction of a reciprocal for back substitution or the shared
    /// determinant inverse for Cramer's rule failed in the scalar layer.
    UnsupportedSolutionDivision {
        /// Coordinate being solved by back substitution, or zero when constructing
        /// the determinant inverse before the first Cramer coordinate.
        column: usize,
    },
    /// Exact residual replay of the solved candidate could not decide a row.
    UnknownResidual,
}

impl From<TryReserveError> for BareissError {
    /// Refused storage cannot justify switching to another determinant algorithm.
    fn from(_: TryReserveError) -> Self {
        Self::StorageUnavailable
    }
}

/// Failure mode for exact sparse-input Bareiss solving.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SparseBareissError {
    /// Numeric elimination or minimum-degree ordering could not reserve a table.
    /// Pattern and replay reservations use their respective nested errors.
    StorageUnavailable,
    /// Denied work during ordering, numeric elimination or back substitution.
    WorkDenied(
        /// First recorded work limit or cancellation in the active solver scope.
        crate::work_budget::BudgetExceeded,
    ),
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
    /// Reserving the dense matrix or solving its exact system failed.
    DenseSolve(
        /// Failure during matrix reservation, dense elimination or replay.
        BareissError,
    ),
    /// Symbolic sparse pattern analysis failed.
    Pattern(
        /// Failure while validating the source pattern.
        SparsePatternError,
    ),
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
    /// A pivot search or sparse entry zero test remained unresolved during elimination.
    UndecidedPivot {
        /// Elimination step whose sign decision remained unresolved.
        pivot: usize,
    },
    /// Exact sparse back substitution could not divide by a certified pivot.
    UnsupportedSolutionDivision {
        /// Solution row whose exact division failed.
        row: usize,
    },
    /// Exact sparse residual replay of the solved candidate failed.
    SparseReplay(
        /// Failure validating the sparse residual replay.
        SparseResidualReplayError,
    ),
}

impl From<TryReserveError> for SparseBareissError {
    /// A refused working row or report stops the entire sparse solve.
    fn from(_: TryReserveError) -> Self {
        Self::StorageUnavailable
    }
}

/// Preserve the active scope's first denial without charging a scalar refinement.
fn check_sparse_work() -> Result<(), SparseBareissError> {
    crate::work_budget::check_work().map_err(SparseBareissError::WorkDenied)
}

/// A selected elimination pivot. A policy-controlled dense solve qualifies its decisions
/// in the enclosing solve report.
#[derive(Clone, Debug, PartialEq)]
pub struct BareissPivot {
    /// Pivot column.
    pub pivot: usize,
    /// Working row index before this step’s swap. Apply earlier swaps to recover source identity.
    pub row: usize,
    /// Leading minor of the row-permuted coefficient matrix through this pivot.
    pub value: Real,
}

/// Exact determinant construction selected after shape validation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BareissDeterminantMethod {
    /// Used the fraction-free update, including the empty and scalar determinant cases.
    FractionFree,
    /// A pivot-free Faddeev-LeVerrier construction handled an unresolved pivot
    /// or unsupported fraction-free intermediate.
    PivotFreeFaddeevLeverrier,
}

/// Determinant expression and evidence for the construction that returned it.
/// A successful determinant call can still leave the sign of the expression undecided.
#[derive(Clone, Debug, PartialEq)]
pub struct BareissDeterminantReport {
    /// Exact determinant of the input matrix.
    pub determinant: Real,
    /// Swaps used by the reported construction. The pivot-free recurrence restarts
    /// on the source matrix and reports zero.
    pub swaps: usize,
    /// Fraction-free pivot choices preceding the last diagonal entry or early
    /// singular return. The pivot-free recurrence returns an empty list.
    pub pivots: Vec<BareissPivot>,
    /// Exact construction used to produce the determinant expression.
    pub method: BareissDeterminantMethod,
}

/// Candidate from augmented elimination or Cramer's rule, with the determinant
/// construction and policy-qualified replay of the original equations.
#[derive(Clone, Debug, PartialEq)]
pub struct BareissSolveReport {
    /// Candidate coordinates in source column order. Inspect the replay and overall certainty.
    pub solution: Vec<Real>,
    /// Determinant report for the coefficient matrix.
    pub determinant: BareissDeterminantReport,
    /// Numerators from Cramer's rule, one per solution coordinate.
    pub numerators: Vec<Real>,
    /// Exact residual expressions and policy-qualified signs for `A*x-b`.
    /// Inspect the replay's acceptance and certainty together.
    pub residual_replay: DenseResidualReplayReport,
    /// Weakest certainty among the pivot, determinant and residual decisions
    /// used by the construction that returned this candidate.
    pub certainty: PredicateCertainty,
}

/// Candidate columns from a shared elimination or determinant inverse.
/// Each column retains its own replay qualification.
#[derive(Clone, Debug, PartialEq)]
pub struct BareissMultiRhsSolveReport {
    /// Candidate coordinates per right-hand side, in input order. See the replays and overall certainty.
    pub solutions: Vec<Vec<Real>>,
    /// Shared determinant report for the coefficient matrix.
    pub determinant: BareissDeterminantReport,
    /// Cramer numerators for each solution vector, in input order.
    pub numerators: Vec<Vec<Real>>,
    /// Independent `A*x-b` replays in right-hand-side order. A column accepted
    /// with exact signs can coexist with one accepted by terminal approximation.
    pub residual_replays: Vec<DenseResidualReplayReport>,
    /// Weakest certainty of the shared construction and all reported replays.
    pub certainty: PredicateCertainty,
}

/// Sparse-input solution with the exact dense matrix used for elimination.
/// The dense report checks its own equations, and a second replay uses the
/// original sparse terms with duplicate coordinates accumulated.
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

/// Triangular factorization and source-order solution from ordered sparse rows.
/// Row swaps and numeric cancellations can change the symbolic schedule.
/// The numeric pivots and upper rows record the actual elimination. Fill
/// coordinates use working positions at the step when each fill appeared.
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
/// Pivot and fill positions from the inner solve use its permuted working
/// indices. The outer solution and its residual replay use the source order.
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

/// Divide by an already admitted nonzero pivot, trying exact integer division before scalar division.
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

/// Compute (pivot × value − eliminand × pivot-row entry) / divisor, with a fused integer fast path.
/// Use the preceding nonzero pivot, or one before the first step. If the
/// fused path declines, try the exact scalar quotient. Return `None` when
/// neither division nor a reciprocal under the nonzero proof is available.
pub(crate) fn bareiss_update(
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

/// Preserve the original scale of each row during integer elimination.
type ScaledMatrix = (Vec<Vec<Real>>, Vec<Real>);

/// Clear denominators only for rational matrices of order at least three
/// containing fractions. A geometric decline permits a direct copy.
/// Refused storage stops before any retry with unscaled coefficients.
fn integer_scaled_rational_matrix(
    matrix: &[Vec<Real>],
) -> Result<Option<ScaledMatrix>, TryReserveError> {
    if matrix.len() < 3 {
        return Ok(None);
    }
    let mut has_fraction = false;
    for value in matrix.iter().flatten() {
        let Some(rational) = value.exact_rational_ref() else {
            return Ok(None);
        };
        has_fraction |= !rational.is_integer();
    }
    if !has_fraction {
        return Ok(None);
    }
    let mut work = reserved_row(matrix.len())?;
    let mut scales = reserved_row(matrix.len())?;
    for row in matrix {
        let Some(integers) = sturm_primitive_row(row)? else {
            return Ok(None);
        };
        let scale = if let Some(index) = integers.iter().position(|value| {
            !value
                .exact_rational_ref()
                .expect("primitive integer entry")
                .is_zero()
        }) {
            let Ok(scale) = &row[index] / &integers[index] else {
                return Ok(None);
            };
            scale
        } else {
            Real::one()
        };
        work.push(integers);
        scales.push(scale);
    }
    Ok(Some((work, scales)))
}

/// Copy the outer table and each coefficient or right-hand-side vector
/// with separate reservations. Scalar clones can still allocate internally.
fn copy_matrix(matrix: &[Vec<Real>]) -> Result<Vec<Vec<Real>>, TryReserveError> {
    let mut work = reserved_row(matrix.len())?;
    for row in matrix {
        work.push(copy_row(row)?);
    }
    Ok(work)
}

/// Reserve each row of a rectangular matrix before cloning its initial
/// value. Element storage, if any, is separate from the row reservations.
pub(crate) fn filled_grid<T: Clone>(
    rows: usize,
    columns: usize,
    value: T,
) -> Result<Vec<Vec<T>>, TryReserveError> {
    let mut grid = reserved_row(rows)?;
    for _ in 0..rows {
        let mut row = reserved_row(columns)?;
        row.resize(columns, value.clone());
        grid.push(row);
    }
    Ok(grid)
}

/// Ring operations used by the one pivot-free determinant recurrence.
/// Integer reciprocals are exact central scalars; no pivot division is used.
pub(crate) trait DeterminantArithmetic<V> {
    /// Failure returned by coefficient-domain operations.
    type Error;
    /// Embed a scalar constant, including zero and one, in the coefficient domain.
    fn constant(&mut self, value: &Real) -> Result<V, Self::Error>;
    /// Sum two coefficient-domain values.
    fn add(&mut self, first: &V, second: &V) -> Result<V, Self::Error>;
    /// Multiply two coefficient-domain values in the indicated order.
    fn multiply(&mut self, first: &V, second: &V) -> Result<V, Self::Error>;
    /// Multiply by a central exact scalar, including the negative reciprocal of the current step.
    fn scale(&mut self, value: &V, scale: &Real) -> Result<V, Self::Error>;
    /// Return the additive inverse of an owned value.
    fn negate(&mut self, value: V) -> Result<V, Self::Error>;
    /// Add the characteristic coefficient to a diagonal entry, propagating any arithmetic failure.
    fn add_assign(&mut self, value: &mut V, increment: &V) -> Result<(), Self::Error> {
        *value = self.add(value, increment)?;
        Ok(())
    }
}

/// Evaluate a square determinant by Faddeev–LeVerrier using exact rational scalings.
/// The empty determinant is one. A refused recurrence row or an arithmetic failure returns the coefficient domain’s error.
pub(crate) fn pivot_free_determinant_with<V: Clone, A: DeterminantArithmetic<V>>(
    matrix: &[Vec<V>],
    arithmetic: &mut A,
) -> Result<V, A::Error>
where
    A::Error: From<TryReserveError>,
{
    let n = matrix.len();
    debug_assert!(matrix.iter().all(|row| row.len() == n));
    if n == 0 {
        return arithmetic.constant(&Real::one());
    }
    // Faddeev-LeVerrier constructs the characteristic coefficients without a
    // data-dependent division. Its only scale is the exact rational -1/k.
    let zero = arithmetic.constant(&Real::zero())?;
    let mut coefficient_matrix = filled_grid(n, n, zero.clone())?;
    for (index, row) in coefficient_matrix.iter_mut().enumerate() {
        row[index] = arithmetic.constant(&Real::one())?;
    }
    for step in 1..=n {
        let mut product = filled_grid(n, n, arithmetic.constant(&Real::zero())?)?;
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

/// Preserve the caller's work denial before a dense solve, fallback or finished report.
#[inline]
fn check_dense_work() -> Result<(), BareissError> {
    crate::work_budget::check_work().map_err(BareissError::WorkDenied)
}

/// Scalar implementation of the pivot-free recurrence with exact Real expressions.
struct RealDeterminantArithmetic;
impl DeterminantArithmetic<Real> for RealDeterminantArithmetic {
    /// A storage or work denial can interrupt construction of the recurrence matrix.
    type Error = BareissError;
    /// Poll before starting each recurrence cell, then share its initial scalar.
    fn constant(&mut self, value: &Real) -> Result<Real, Self::Error> {
        check_dense_work()?;
        Ok(value.clone())
    }
    /// Construct the sum of two scalar expressions.
    fn add(&mut self, a: &Real, b: &Real) -> Result<Real, Self::Error> {
        Ok(a + b)
    }
    /// Construct the product of two scalar expressions.
    fn multiply(&mut self, a: &Real, b: &Real) -> Result<Real, Self::Error> {
        Ok(a * b)
    }
    /// Apply the rational step factor without materializing a floating value.
    fn scale(&mut self, value: &Real, scale: &Real) -> Result<Real, Self::Error> {
        Ok(value * scale)
    }
    /// Negate the constant term to recover an odd-order determinant.
    fn negate(&mut self, value: Real) -> Result<Real, Self::Error> {
        Ok(-value)
    }
    /// Use scalar addition assignment for the characteristic-coefficient update.
    fn add_assign(&mut self, value: &mut Real, increment: &Real) -> Result<(), Self::Error> {
        // Preserve the original rational in-place fast path and dispatch.
        *value += increment.clone();
        Ok(())
    }
}
/// Return a scalar determinant expression with empty pivot history and zero row swaps.
fn pivot_free_determinant(matrix: &[Vec<Real>]) -> Result<BareissDeterminantReport, BareissError> {
    check_dense_work()?;
    let determinant = pivot_free_determinant_with(matrix, &mut RealDeterminantArithmetic)?;
    check_dense_work()?;
    Ok(BareissDeterminantReport {
        determinant,
        swaps: 0,
        pivots: Vec::new(),
        method: BareissDeterminantMethod::PivotFreeFaddeevLeverrier,
    })
}

/// Construct the determinant of a square matrix, trying fraction-free elimination first.
///
/// Pivot selection uses [`Real::certified_sign_until`]. A column proved to
/// have no pivot yields an exact zero. The last diagonal entry or pivot-free
/// expression can represent zero without a structural zero witness. If a
/// pivot cannot be certified within the fast bound,
/// or a fraction-free intermediate is unavailable, a pivot-free exact
/// Faddeev-LeVerrier construction completes the determinant without making a
/// topology decision.
/// For rational matrices of order at least three containing fractions, rows are
/// reduced to primitive integers. Determinant and pivot values retain the source scale.
/// A nonsquare matrix returns a shape error. The empty determinant is one.
/// For a valid shape, an active work denial blocks even an empty or scalar
/// determinant. Fraction-free rows and pivot-free cells poll for cancellation.
/// A refused matrix row, scale or pivot table returns [`BareissError::StorageUnavailable`].
/// This check covers collection slots. Exact scalar payloads can allocate separately.
pub fn determinant_bareiss(
    matrix: &[Vec<Real>],
    min_precision: i32,
) -> Result<BareissDeterminantReport, BareissError> {
    if matrix.iter().any(|row| row.len() != matrix.len()) {
        return Err(BareissError::DimensionMismatch);
    }

    check_dense_work()?;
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

    let (mut work, mut row_scales) = match integer_scaled_rational_matrix(matrix)? {
        Some((work, scales)) => (work, Some(scales)),
        None => (copy_matrix(matrix)?, None),
    };
    let mut pivot_scale = Real::one();
    let mut swaps = 0;
    let mut pivots = reserved_row(n - 1)?;
    let mut previous_pivot = Real::one();

    for pivot in 0..(n - 1) {
        let pivot_row = match select_pivot_row(&work, pivot, min_precision) {
            Ok(pivot_row) => pivot_row,
            Err(BareissError::UndecidedPivot { .. }) => {
                return pivot_free_determinant(matrix);
            }
            Err(error) => return Err(error),
        };
        let Some(pivot_row) = pivot_row else {
            check_dense_work()?;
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

        let (prefix, remaining) = work.split_at_mut(pivot + 1);
        let pivot_work_row = &prefix[pivot];
        for row in remaining {
            check_dense_work()?;
            for column in (pivot + 1)..n {
                let Some(updated) = bareiss_update(
                    &pivot_value,
                    &row[column],
                    &row[pivot],
                    &pivot_work_row[column],
                    &previous_pivot,
                ) else {
                    return pivot_free_determinant(matrix);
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

    check_dense_work()?;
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
/// augmented fraction-free pass constructs the upper-triangular system. An
/// undecided pivot search or unsupported intermediate division triggers a
/// fresh determinant construction and Cramer's rule. The candidate is replayed through
/// [`crate::replay_dense_linear_residuals`] so the report carries both the
/// construction evidence and the policy-qualified `A*x-b` replay. A zero
/// established only by terminal approximation leaves singularity undecided.
/// An active work denial returns [`BareissError::WorkDenied`] with its receipt.
/// Refused matrix, solution or replay storage returns [`BareissError::StorageUnavailable`]
/// without switching algorithms. Scalar payloads can allocate separately.
pub fn solve_dense_linear_system_bareiss(
    matrix: &[Vec<Real>],
    rhs: &[Real],
    min_precision: i32,
    policy: PredicatePolicy,
) -> Result<BareissSolveReport, BareissError> {
    if matrix.len() != rhs.len() || matrix.iter().any(|row| row.len() != matrix.len()) {
        return Err(BareissError::DimensionMismatch);
    }

    check_dense_work()?;
    let n = matrix.len();
    let mut work = copy_matrix(matrix)?;
    let mut rhs_work = copy_row(rhs)?;
    let mut swaps = 0;
    let mut pivots = reserved_row(n.saturating_sub(1))?;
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
        let (prefix, remaining) = work.split_at_mut(pivot + 1);
        let pivot_work_row = &prefix[pivot];
        let pivot_rhs = rhs_work[pivot].clone();
        pivots.push(BareissPivot {
            pivot,
            row: pivot_row,
            value: pivot_value.clone(),
        });

        for (offset, current) in remaining.iter_mut().enumerate() {
            let row = pivot + 1 + offset;
            check_dense_work()?;
            let eliminand = current[pivot].clone();
            for column in (pivot + 1)..n {
                let Some(updated) = bareiss_update(
                    &pivot_value,
                    &current[column],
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
                current[column] = updated;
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
            current[pivot] = Real::zero();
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

    let mut solution = zero_power_row(n)?;
    for row in (0..n).rev() {
        check_dense_work()?;
        let trailing_sum = ((row + 1)..n).fold(Real::zero(), |sum, column| {
            sum + work[row][column].clone() * solution[column].clone()
        });
        solution[row] = quotient_after_nonzero(
            back_substitution_numerator(&rhs_work[row], trailing_sum),
            &work[row][row],
        )
        .map_err(|_| BareissError::UnsupportedSolutionDivision { column: row })?;
    }
    let numerators = collect_row(
        solution
            .iter()
            .map(|value| value.clone() * determinant.determinant.clone()),
    )?;

    let residual_replay =
        replay_dense_linear_residuals(matrix, rhs, &solution, min_precision, policy)
            .map_err(map_dense_replay_error)?;
    let certainty = weaker_certainty(
        solve_certainty,
        weaker_certainty(determinant_certainty, residual_replay.certainty),
    );

    check_dense_work()?;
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
/// carried through the same row operations under the chosen policy. Each solution
/// retains its Cramer numerators and its own residual sign decisions. An
/// undecided pivot search or unsupported intermediate division triggers the
/// Cramer fallback, sharing the matrix determinant and its inverse across
/// the columns of a nonempty batch. Each replay retains its policy qualification. A zero
/// established only by terminal approximation leaves singularity undecided,
/// including for an empty batch, which still checks the matrix. A denied work
/// scope blocks all batches before a solution or residual report can be returned.
/// A refused workspace or output table stops the whole batch with
/// [`BareissError::StorageUnavailable`]. Scalar payloads can allocate separately.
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

    check_dense_work()?;
    let n = matrix.len();
    let mut work = copy_matrix(matrix)?;
    let mut rhs_work = copy_matrix(right_hand_sides)?;
    let mut swaps = 0;
    let mut pivots = reserved_row(n.saturating_sub(1))?;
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
        let (prefix, remaining) = work.split_at_mut(pivot + 1);
        let pivot_work_row = &prefix[pivot];
        pivots.push(BareissPivot {
            pivot,
            row: pivot_row,
            value: pivot_value.clone(),
        });

        for (offset, current) in remaining.iter_mut().enumerate() {
            let row = pivot + 1 + offset;
            check_dense_work()?;
            let eliminand = current[pivot].clone();
            for column in (pivot + 1)..n {
                let Some(updated) = bareiss_update(
                    &pivot_value,
                    &current[column],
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
                current[column] = updated;
            }
            for rhs in &mut rhs_work {
                rhs[row] = match bareiss_update(
                    &pivot_value,
                    &rhs[row],
                    &eliminand,
                    &rhs[pivot],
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
            current[pivot] = Real::zero();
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

    let mut solutions = reserved_row(rhs_work.len())?;
    for rhs in &rhs_work {
        let mut solution = zero_power_row(n)?;
        for row in (0..n).rev() {
            check_dense_work()?;
            let trailing_sum = ((row + 1)..n).fold(Real::zero(), |sum, column| {
                sum + work[row][column].clone() * solution[column].clone()
            });
            solution[row] = quotient_after_nonzero(
                back_substitution_numerator(&rhs[row], trailing_sum),
                &work[row][row],
            )
            .map_err(|_| BareissError::UnsupportedSolutionDivision { column: row })?;
        }
        solutions.push(solution);
    }
    let mut numerators = reserved_row(solutions.len())?;
    for solution in &solutions {
        numerators.push(collect_row(
            solution
                .iter()
                .map(|value| value.clone() * determinant.determinant.clone()),
        )?);
    }
    let mut residual_replays = reserved_row(solutions.len())?;
    for (rhs, solution) in right_hand_sides.iter().zip(&solutions) {
        residual_replays.push(
            replay_dense_linear_residuals(matrix, rhs, solution, min_precision, policy)
                .map_err(map_dense_replay_error)?,
        );
    }
    let certainty = residual_replays.iter().fold(
        weaker_certainty(solve_certainty, determinant_certainty),
        |certainty, replay| weaker_certainty(certainty, replay.certainty),
    );

    check_dense_work()?;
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
        check_dense_work()?;
        return Ok(BareissMultiRhsSolveReport {
            solutions: Vec::new(),
            determinant,
            numerators: Vec::new(),
            residual_replays: Vec::new(),
            certainty: determinant_certainty,
        });
    };

    let mut solutions = reserved_row(right_hand_sides.len())?;
    let mut numerators = reserved_row(right_hand_sides.len())?;
    let mut residual_replays = reserved_row(right_hand_sides.len())?;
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

    check_dense_work()?;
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

    check_dense_work()?;
    Ok(BareissSolveReport {
        solution,
        determinant,
        numerators,
        residual_replay,
        certainty,
    })
}

/// Replace one matrix column at a time by the RHS and multiply each determinant by the shared inverse.
fn solve_cramer_coordinates(
    matrix: &[Vec<Real>],
    rhs: &[Real],
    determinant_inverse: &Real,
    min_precision: i32,
) -> Result<(Vec<Real>, Vec<Real>), BareissError> {
    let mut replaced = copy_matrix(matrix)?;
    let mut numerators = reserved_row(matrix.len())?;
    let mut solution = reserved_row(matrix.len())?;
    for column in 0..matrix.len() {
        check_dense_work()?;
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

/// Accumulate duplicate sparse coordinates into a square dense matrix, solve
/// under strict predicate policy and replay the candidate against the source terms.
/// Requires a square shape and one RHS value per row. Returns typed shape, index,
/// dense solve and sparse replay errors. Dense matrix storage is quadratic in the order.
/// A refused dense table preserves [`BareissError::StorageUnavailable`] inside
/// [`SparseBareissError::DenseSolve`]. Sparse replay has its own storage contract.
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

    check_dense_work().map_err(SparseBareissError::DenseSolve)?;
    let mut dense_matrix = filled_grid(row_count, column_count, Real::zero())
        .map_err(|error| SparseBareissError::DenseSolve(error.into()))?;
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

    check_dense_work().map_err(SparseBareissError::DenseSolve)?;
    Ok(SparseBareissSolveReport {
        row_count,
        column_count,
        dense_matrix,
        dense_solve,
        sparse_residual_replay,
    })
}

/// Factor a square system on ordered sparse rows and replay its RHS in source order.
/// The symbolic audit must certify the accumulated input entries and find a
/// structural pivot in each column. Numeric pivots, entry zero tests and residual
/// signs use strict predicates. A numeric singularity can follow a successful
/// pattern audit.
///
/// Rows that skip an elimination step carry their last pivot scale until the
/// next update or pivot selection. Published upper entries are bordered minors
/// of the row-permuted input. Integer input therefore has integer upper entries.
/// Fill and scalar coefficient growth can be substantial even for sparse input.
/// Refused tables and work denial discard all provisional rows. Failures within
/// scheduling and replay retain their respective nested errors. Polling between
/// steps does not bound scalar payload allocation or individual operations.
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

    // The pattern classified the accumulated coordinates in row-major order.
    // Preserve those exact rows separately for source replay after pivot swaps.
    check_sparse_work()?;
    let mut proof_rows = reserved_row(row_count)?;
    proof_rows.resize_with(row_count, Vec::new);
    for positions in symbolic_pattern
        .certified_nonzero_positions
        .chunk_by(|a, b| a.0 == b.0)
    {
        proof_rows[positions[0].0].try_reserve_exact(positions.len())?;
    }
    for entry in &symbolic_pattern.entries {
        if entry.status == SparsePatternEntryStatus::CertifiedNonzero {
            proof_rows[entry.row].push((entry.column, entry.value.clone()));
        }
    }
    let mut rows = reserved_row(row_count)?;
    for row in &proof_rows {
        check_sparse_work()?;
        rows.push(copy_row(row)?);
    }
    let mut rhs_work = copy_row(rhs)?;
    let unit = Real::one();
    // A dormant row still represents its equation at the scale of its last
    // update. None denotes the original unit scale.
    let mut last_update = reserved_row::<Option<usize>>(row_count)?;
    last_update.resize(row_count, None);
    let mut upper_rows = reserved_row(row_count)?;
    let mut pivots = reserved_row::<BareissPivot>(row_count)?;
    let mut fill_in_positions = Vec::new();
    let mut scratch = Vec::new();

    for pivot in 0..row_count {
        check_sparse_work()?;
        let Some(pivot_row) = select_sparse_pivot_row(&rows, pivot, min_precision)? else {
            return Err(SparseBareissError::Singular { pivot });
        };
        if pivot_row != pivot {
            rows.swap(pivot_row, pivot);
            rhs_work.swap(pivot_row, pivot);
            last_update.swap(pivot_row, pivot);
        }
        // Retain the row at its native scale for back substitution. Multiplying
        // an independent equation by an unrelated symbolic pivot can obscure
        // an otherwise structural identity in its candidate coordinates.
        let mut upper =
            collect_row(
                rows[pivot]
                    .iter()
                    .map(|(column, coefficient)| SparseResidualTerm {
                        row: pivot,
                        column: *column,
                        coefficient: coefficient.clone(),
                    }),
            )?;
        let mut pivot_rhs = rhs_work[pivot].clone();
        if last_update[pivot] != pivot.checked_sub(1) {
            let previous = &pivots[pivot - 1].value;
            let divisor = last_update[pivot].map_or(&unit, |step| &pivots[step].value);
            for value in upper
                .iter_mut()
                .map(|term| &mut term.coefficient)
                .chain(std::iter::once(&mut pivot_rhs))
            {
                check_sparse_work()?;
                *value = bareiss_quotient(previous * &*value, divisor)
                    .ok_or(SparseBareissError::UnsupportedDivision { pivot })?;
            }
        }
        // Every preceding column was removed before selection. The first
        // entry is the certified pivot even after restoring its scale.
        let pivot_value = &upper[0].coefficient;
        pivots.push(BareissPivot {
            pivot,
            row: pivot_row,
            value: pivot_value.clone(),
        });
        for row_index in (pivot + 1)..row_count {
            let row = &mut rows[row_index];
            let Some((_, eliminand)) = row.first().filter(|(column, _)| *column == pivot) else {
                continue;
            };
            if is_certified_zero(eliminand, min_precision, pivot)? {
                row.remove(0);
                continue;
            }
            // In the cross difference the factor skipped by this row cancels
            // the global previous pivot. Divide by the row's own old scale.
            let divisor = last_update[row_index].map_or(&unit, |step| &pivots[step].value);
            // Size the empty scratch row for the wider tail. Shared columns
            // occupy one slot and disjoint tails can still grow on demand.
            scratch.try_reserve_exact(row.len().max(upper.len()) - 1)?;
            for (column, existing, from_pivot) in merge_columns(
                row[1..].iter().map(|(column, value)| (*column, value)),
                upper[1..]
                    .iter()
                    .map(|term| (term.column, &term.coefficient)),
            ) {
                let row_value = existing.cloned().unwrap_or_else(Real::zero);
                let pivot_column_value = from_pivot.cloned().unwrap_or_else(Real::zero);
                let updated = bareiss_update(
                    pivot_value,
                    &row_value,
                    eliminand,
                    &pivot_column_value,
                    divisor,
                )
                .ok_or(SparseBareissError::UnsupportedDivision { pivot })?;
                if !is_certified_zero(&updated, min_precision, pivot)? {
                    if existing.is_none() {
                        push(&mut fill_in_positions, (row_index, column))?;
                    }
                    push(&mut scratch, (column, updated))?;
                }
            }
            rhs_work[row_index] = bareiss_update(
                pivot_value,
                &rhs_work[row_index],
                eliminand,
                &pivot_rhs,
                divisor,
            )
            .ok_or(SparseBareissError::UnsupportedDivision { pivot })?;
            std::mem::swap(row, &mut scratch);
            scratch.clear();
            last_update[row_index] = Some(pivot);
        }
        upper_rows.push(upper);
    }
    fill_in_positions.sort_unstable();
    fill_in_positions.dedup();
    let solution = sparse_back_substitution(&rows, &rhs_work)?;
    // Replay uses the original equations and no elimination workspace.
    drop((rows, rhs_work, last_update, scratch));
    let sparse_residual_replay = replay_assembled_sparse_rows(
        row_count,
        column_count,
        &proof_rows,
        rhs,
        &solution,
        min_precision,
    )
    .map_err(SparseBareissError::SparseReplay)?;
    check_sparse_work()?;
    Ok(SparsePatternPreservingBareissSolveReport {
        row_count,
        column_count,
        symbolic_pattern,
        pivots,
        fill_in_positions,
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
/// pattern-preserving entry point retains authored ordering. The graph can
/// become dense. Reservations and work checks cover the ordering, both
/// permutations and the inner solve. No partial permutation is returned.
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
    )?;
    let mut source_to_permuted = reserved_row(row_count)?;
    source_to_permuted.resize(row_count, 0);
    for (permuted, source) in permuted_to_source.iter().copied().enumerate() {
        source_to_permuted[source] = permuted;
    }

    let permuted_terms = collect_row(terms.iter().map(|term| SparseResidualTerm {
        row: source_to_permuted[term.row],
        column: source_to_permuted[term.column],
        coefficient: term.coefficient.clone(),
    }))?;
    let permuted_rhs = collect_row(permuted_to_source.iter().map(|source| rhs[*source].clone()))?;
    let permuted_solve = solve_sparse_linear_system_bareiss_pattern_preserving(
        row_count,
        column_count,
        &permuted_terms,
        &permuted_rhs,
        min_precision,
    )?;

    check_sparse_work()?;
    let mut solution = zero_power_row(column_count)?;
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

    check_sparse_work()?;
    Ok(SparseMinimumDegreeBareissSolveReport {
        source_symbolic_pattern,
        permuted_to_source,
        source_to_permuted,
        permuted_solve,
        solution,
        source_residual_replay,
    })
}

/// Eliminate the lowest-degree active vertex of the symmetrized graph, joining its neighbors.
/// Source indices break ties and the result maps elimination positions to source indices.
/// Each active adjacency list is sorted, unique and excludes eliminated vertices.
fn minimum_degree_symmetric_permutation(
    order: usize,
    positions: impl IntoIterator<Item = (usize, usize)>,
) -> Result<Vec<usize>, SparseBareissError> {
    let mut adjacency = reserved_row(order)?;
    adjacency.resize_with(order, Vec::new);
    for (row, column) in positions {
        if row != column {
            push(&mut adjacency[row], column)?;
            push(&mut adjacency[column], row)?;
        }
    }
    for neighbors in &mut adjacency {
        check_sparse_work()?;
        neighbors.sort_unstable();
        neighbors.dedup();
    }
    let mut active = reserved_row(order)?;
    active.resize(order, true);
    let mut permutation = reserved_row(order)?;
    let mut scratch = Vec::new();
    for _ in 0..order {
        check_sparse_work()?;
        let selected = (0..order)
            .filter(|index| active[*index])
            .min_by_key(|index| (adjacency[*index].len(), *index))
            .expect("one active vertex remains per ordering step");
        let neighbors = std::mem::take(&mut adjacency[selected]);
        for &other in &neighbors {
            check_sparse_work()?;
            let row = &mut adjacency[other];
            scratch.clear();
            for (index, _, _) in merge_columns(
                row.iter().map(|&i| (i, ())),
                neighbors.iter().map(|&i| (i, ())),
            ) {
                if index != selected && index != other {
                    push(&mut scratch, index)?;
                }
            }
            std::mem::swap(row, &mut scratch);
        }
        active[selected] = false;
        permutation.push(selected);
    }
    check_sparse_work()?;
    Ok(permutation)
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

/// Choose the first certified nonzero entry below or on the diagonal. A column of certified zeros returns None.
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

/// Search occupied entries in working-row order. A later nonzero may settle an earlier unresolved comparison.
fn select_sparse_pivot_row(
    rows: &[Vec<(usize, Real)>],
    pivot: usize,
    min_precision: i32,
) -> Result<Option<usize>, SparseBareissError> {
    let mut saw_unknown = false;
    for (row, entries) in rows.iter().enumerate().skip(pivot) {
        let Some((_, value)) = entries.first().filter(|(column, _)| *column == pivot) else {
            continue;
        };
        match sparse_certified_sign(value, min_precision, pivot) {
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

/// Subtract the known contribution from an upper-triangular equation.
/// For integer right-hand sides minus one, use the signed pool for
/// this temporary numerator. An outer reuse-only scope still wins.
/// Other differences keep the caller's arithmetic retention policy.
fn back_substitution_numerator(rhs: &Real, trailing_sum: Real) -> Real {
    if trailing_sum
        .exact_rational_ref()
        .is_some_and(|q| q.is_one())
        && rhs.is_integer()
    {
        hyperreal::TransientArithmetic::InternIntegers.run(|| rhs - trailing_sum)
    } else {
        rhs - trailing_sum
    }
}

/// Visit upper rows in reverse order, subtract the known trailing contributions and divide by the admitted diagonal.
fn sparse_back_substitution(
    rows: &[Vec<(usize, Real)>],
    rhs: &[Real],
) -> Result<Vec<Real>, SparseBareissError> {
    check_sparse_work()?;
    let mut solution = zero_power_row(rows.len())?;
    for row in (0..rows.len()).rev() {
        check_sparse_work()?;
        let (_, pivot) = rows[row]
            .first()
            .filter(|(column, _)| *column == row)
            .ok_or(SparseBareissError::Singular { pivot: row })?;
        let trailing_sum = rows[row][1..]
            .iter()
            .fold(Real::zero(), |sum, (column, coefficient)| {
                sum + coefficient.clone() * solution[*column].clone()
            });
        let numerator = back_substitution_numerator(&rhs[row], trailing_sum);
        solution[row] = match numerator.clone() / pivot.clone() {
            Ok(quotient) => quotient,
            Err(_) => sparse_quotient_after_division_failure(numerator, pivot)
                .map_err(|_| SparseBareissError::UnsupportedSolutionDivision { row })?,
        };
    }
    Ok(solution)
}

/// Decide whether an entry can be removed while preserving exact numeric fill.
fn is_certified_zero(
    value: &Real,
    min_precision: i32,
    pivot: usize,
) -> Result<bool, SparseBareissError> {
    match sparse_certified_sign(value, min_precision, pivot)? {
        RealSign::Zero => Ok(true),
        RealSign::Negative | RealSign::Positive => Ok(false),
    }
}

/// Try bounded scalar refinement then the strict predicate cascade, recording the current elimination step on failure.
fn sparse_certified_sign(
    value: &Real,
    min_precision: i32,
    pivot: usize,
) -> Result<RealSign, SparseBareissError> {
    let sign = crate::policy_division::strict_sign_after_refinement(value, min_precision);
    check_sparse_work()?;
    sign.ok_or(SparseBareissError::UndecidedPivot { pivot })
}

/// Use bounded certified refinement for a dense pivot candidate. The column search supplies the final error index.
fn certified_sign(value: &Real, min_precision: i32) -> Result<RealSign, BareissError> {
    let sign = value.certified_sign_until(min_precision);
    check_dense_work()?;
    match sign {
        CertifiedRealSign::Known { sign, .. } => Ok(sign),
        CertifiedRealSign::Unknown { .. } => Err(BareissError::UndecidedPivot { pivot: 0 }),
    }
}

/// Try the requested scalar refinement bound before consulting the caller’s sign policy. Keep any terminal qualification.
fn certified_sign_with_policy(
    value: &Real,
    min_precision: i32,
    policy: PredicatePolicy,
) -> Result<(RealSign, PredicateCertainty), BareissError> {
    let bounded = value.certified_sign_until(min_precision);
    check_dense_work()?;
    if let CertifiedRealSign::Known { sign, .. } = bounded {
        return Ok((sign, PredicateCertainty::Exact));
    }
    let decision = hyperlimit::classify_real_sign(value, policy);
    check_dense_work()?;
    match decision {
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

/// Multiply by the reciprocal of a denominator whose nonzero status the caller has already decided.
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

/// Preserve dense replay failures, including storage and work denial, in the solve result.
fn map_dense_replay_error(error: crate::residual_replay::DenseResidualReplayError) -> BareissError {
    match error {
        crate::residual_replay::DenseResidualReplayError::StorageUnavailable => {
            BareissError::StorageUnavailable
        }
        crate::residual_replay::DenseResidualReplayError::WorkDenied(error) => {
            BareissError::WorkDenied(error)
        }
        crate::residual_replay::DenseResidualReplayError::DimensionMismatch => {
            BareissError::DimensionMismatch
        }
        crate::residual_replay::DenseResidualReplayError::UnknownResidual => {
            BareissError::UnknownResidual
        }
    }
}

/// Fraction-free determinant over `Z[t]`, consuming the caller's
/// disposable matrix so elimination needs no duplicate entry table.
/// Each flat row-major entry stores coefficients in ascending powers. A
/// shape mismatch or inexact division declines the determinant. Work
/// exhaustion returns no polynomial and leaves its receipt in the
/// enclosing scope. Check that receipt before any fallback. A refused
/// coefficient row returns an error. Individual magnitudes allocate
/// separately. The empty determinant is one and a missing pivot gives
/// zero. Poll before shortcuts and between updates and observe the
/// largest coefficient bit length of each computed quotient.
pub(crate) fn determinant_integer_polynomial_matrix(
    mut matrix: Vec<Vec<BigInt>>,
    dimension: usize,
) -> Result<Option<Vec<BigInt>>, TryReserveError> {
    /// Reserve the one slot required even by a zero or empty determinant.
    fn constant(value: BigInt) -> Result<Vec<BigInt>, TryReserveError> {
        let mut row = reserved_row(1)?;
        row.push(value);
        Ok(row)
    }
    /// Remove high zero coefficients. The internal empty vector denotes the zero polynomial.
    fn trim(polynomial: &mut Vec<BigInt>) {
        while polynomial.last().is_some_and(BigInt::is_zero) {
            polynomial.pop();
        }
    }
    /// Compute a·b − c·d in ascending integer coefficients and trim exact cancellation.
    fn cross_difference(
        a: &[BigInt],
        b: &[BigInt],
        c: &[BigInt],
        d: &[BigInt],
    ) -> Result<Option<Vec<BigInt>>, TryReserveError> {
        let Some(mut result) = integer_polynomial_product(a, b)? else {
            return Ok(None);
        };
        let Some(subtrahend) = integer_polynomial_product(c, d)? else {
            return Ok(None);
        };
        if subtrahend.len() > result.len() {
            result.try_reserve_exact(subtrahend.len() - result.len())?;
            result.resize_with(subtrahend.len(), BigInt::zero);
        }
        for (value, subtract) in result.iter_mut().zip(subtrahend) {
            *value -= subtract;
        }
        trim(&mut result);
        Ok(Some(result))
    }

    if dimension.checked_mul(dimension) != Some(matrix.len())
        || crate::work_budget::exhaustion().is_some()
    {
        return Ok(None);
    }
    if dimension == 0 {
        return constant(BigInt::one()).map(Some);
    }
    matrix.iter_mut().for_each(trim);
    let mut previous_pivot = constant(BigInt::one())?;
    let mut negate = false;
    for pivot in 0..dimension - 1 {
        let row = (pivot..dimension)
            .filter(|row| !matrix[row * dimension + pivot].is_empty())
            .min_by_key(|row| matrix[row * dimension + pivot].len());
        let Some(row) = row else {
            return constant(BigInt::zero()).map(Some);
        };
        if row != pivot {
            for column in 0..dimension {
                matrix.swap(pivot * dimension + column, row * dimension + column);
            }
            negate = !negate;
        }
        // The active submatrix never reads this diagonal slot again.
        let pivot_value = std::mem::take(&mut matrix[pivot * dimension + pivot]);
        for row in pivot + 1..dimension {
            for column in pivot + 1..dimension {
                // A cancelled or exhausted scope stops between entry updates;
                // the unavailable determinant is never a zero result.
                if crate::work_budget::exhaustion().is_some() {
                    return Ok(None);
                }
                let Some(numerator) = cross_difference(
                    &pivot_value,
                    &matrix[row * dimension + column],
                    &matrix[row * dimension + pivot],
                    &matrix[pivot * dimension + column],
                )?
                else {
                    return Ok(None);
                };
                let Some(mut quotient) = divide_integer_row(numerator, &previous_pivot)? else {
                    return Ok(None);
                };
                trim(&mut quotient);
                if crate::work_budget::is_active() {
                    let bits = quotient.iter().map(BigInt::bits).max().unwrap_or(0);
                    if crate::work_budget::observe_coefficient_bits(bits).is_err() {
                        return Ok(None);
                    }
                }
                matrix[row * dimension + column] = quotient;
            }
            matrix[row * dimension + pivot].clear();
        }
        previous_pivot = pivot_value;
    }
    let mut result = matrix.pop().expect("nonempty square matrix");
    if negate {
        result
            .iter_mut()
            .for_each(|value| *value = -std::mem::take(value));
    }
    if result.is_empty() {
        return constant(BigInt::zero()).map(Some);
    }
    Ok(Some(result))
}

#[cfg(test)]
/// Check determinant minors, pivot and RHS permutations, sparse fill, solve evidence and resource failures.
mod tests {
    use proptest::prelude::*;

    use super::*;

    /// Lift a signed integer into exact scalar arithmetic.
    fn real(value: i64) -> Real {
        Real::from(value)
    }

    /// Construct an exact rational test coefficient with a nonzero denominator.
    fn fraction(numerator: i64, denominator: u64) -> Real {
        Real::from(hyperreal::Rational::fraction(numerator, denominator).unwrap())
    }

    /// Expand recursively along the first row as an independent small-matrix oracle.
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

    /// Build a hub-and-leaf matrix with all-ones solution for the positive orders used here.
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

    /// A zero leading entry forces one swap and a negative determinant.
    #[test]
    fn bareiss_determinant_reports_swaps_and_exact_value() {
        let report =
            determinant_bareiss(&[vec![real(0), real(2)], vec![real(3), real(4)]], -64).unwrap();

        assert_eq!(report.determinant, real(-6));
        assert_eq!(report.swaps, 1);
        assert_eq!(report.pivots.len(), 1);
        assert_eq!(report.pivots[0].row, 1);
    }

    /// Check the original rational leading minors after clearing unequal row denominators and pivoting.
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

    /// Integer and nonrational inputs both bypass rational row normalization.
    #[test]
    fn integer_and_arbitrary_real_matrices_keep_their_native_determinant_path() {
        let integers = vec![vec![real(1), real(2), real(3)]; 3];
        assert!(integer_scaled_rational_matrix(&integers).unwrap().is_none());
        let root = real(2).sqrt().unwrap();
        let exact = vec![
            vec![fraction(1, 3), real(1), real(2)],
            vec![real(0), root.clone(), real(1)],
            vec![real(0), real(0), real(3)],
        ];
        assert!(integer_scaled_rational_matrix(&exact).unwrap().is_none());
        assert_eq!(determinant_bareiss(&exact, -64).unwrap().determinant, root);
    }

    /// A small matrix of fractions has determinant 17/210 on the scalar path.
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

    /// A refused coefficient observation survives entry into the pivot-free recurrence
    /// and both Cramer fallbacks. Retrying the two-column system gives its exact solution.
    #[test]
    fn denied_fallbacks_preserve_coefficient_receipt() {
        use crate::work_budget::{observe_coefficient_bits, with_coefficient_bit_limit};
        let matrix = [vec![real(2), real(1)], vec![real(1), real(3)]];
        let rhs = vec![real(4), real(7)];
        let policy = PredicatePolicy::STRICT;
        let denied = with_coefficient_bit_limit(3, || {
            let error = BareissError::WorkDenied(observe_coefficient_bits(4).unwrap_err());
            assert_eq!(pivot_free_determinant(&matrix).unwrap_err(), error);
            assert_eq!(
                solve_dense_linear_system_bareiss_cramer(&matrix, &rhs, -64, policy).unwrap_err(),
                error
            );
            assert_eq!(
                solve_dense_linear_system_bareiss_multi_rhs_cramer(
                    &matrix,
                    std::slice::from_ref(&rhs),
                    -64,
                    policy
                )
                .unwrap_err(),
                error
            );
        });
        assert_eq!(denied.result.unwrap_err().requested(), 4);
        let solved =
            solve_dense_linear_system_bareiss_multi_rhs_cramer(&matrix, &[rhs], -64, policy)
                .unwrap();
        assert_eq!(solved.determinant.determinant, real(5));
        assert_eq!(solved.solutions, [vec![real(1), real(2)]]);
        assert!(solved.residual_replays[0].accepted);
    }

    /// Check the characteristic-coefficient signs against fixed determinants of orders zero through three.
    #[test]
    fn pivot_free_determinant_matches_closed_forms_through_order_three() {
        assert_eq!(pivot_free_determinant(&[]).unwrap().determinant, real(1));
        assert_eq!(
            pivot_free_determinant(&[vec![real(7)]])
                .unwrap()
                .determinant,
            real(7)
        );
        assert_eq!(
            pivot_free_determinant(&[vec![real(2), real(3)], vec![real(5), real(7)]])
                .unwrap()
                .determinant,
            real(-1)
        );
        assert_eq!(
            pivot_free_determinant(&[
                vec![real(1), real(2), real(3)],
                vec![real(0), real(4), real(5)],
                vec![real(1), real(0), real(6)],
            ])
            .unwrap()
            .determinant,
            real(22)
        );
    }

    /// An unresolved bounded pivot triggers the pivot-free determinant while a strict solve can certify its sign.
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

    /// Compare unresolved strict residuals with a policy-qualified candidate on the same transcendental system.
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

    /// Verify solution, determinant and Cramer numerators against a two-equation system.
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

    /// A pivot row exchange carries the RHS and preserves the source determinant sign.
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

    /// Check both solutions, numerator vectors and independent replays from shared elimination.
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

    /// A forced pivot swap must move the corresponding entry of every RHS column.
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

    /// Distinguish invalid matrix or RHS shapes from a proved singular square matrix.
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

    /// Sum duplicated source entries and check the materialized system and the original sparse equations.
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

    /// Check both symbolic and numeric fill, the solution and independent source replay.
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

    /// Reject an invalid coordinate and a pattern with a missing structural pivot.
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

    /// Back substitution reuses a strict nonzero proof for a pivot whose sign is costly to rediscover.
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

    /// A minimum-degree schedule reduces arrowhead fill while preserving the all-ones source solution.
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

    /// Distinguish malformed sparse coordinates from a singular dense materialization.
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
        /// Compare rational determinants and every permuted leading pivot minor to Laplace expansion.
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

        /// Each retained upper coefficient is a bordered minor of the permuted source.
        /// Sparse inputs exercise row swaps and different numbers of skipped updates.
        #[test]
        fn sparse_upper_coefficients_match_independent_minors(
            entries in prop::collection::vec(prop_oneof![2 => Just(0_i64), 3 => -4_i64..=4], 16),
        ) {
            let mut matrix: Vec<Vec<_>> = entries.chunks(4)
                .map(|row| row.iter().copied().map(real).collect()).collect();
            prop_assume!(laplace_determinant(&matrix) != Real::zero());
            let mut terms = Vec::new();
            for (row, values) in matrix.iter().enumerate() {
                for (column, coefficient) in values.iter().enumerate() {
                    if coefficient != &Real::zero() {
                        terms.push(SparseResidualTerm {row, column, coefficient: coefficient.clone()});
                    }
                }
            }
            let rhs: Vec<_> = matrix.iter().map(|row|
                row.iter().enumerate().fold(Real::zero(), |sum,(column, a)| sum + a * real(column as i64 + 1))
            ).collect();
            let report = solve_sparse_linear_system_bareiss_pattern_preserving(4, 4, &terms, &rhs, -64).unwrap();
            prop_assert_eq!(report.solution, vec![real(1),real(2),real(3),real(4)]);
            prop_assert!(report.sparse_residual_replay.accepted);
            for pivot in &report.pivots {
                let k = pivot.pivot;
                matrix.swap(k, pivot.row);
                for j in k..4 {
                    let minor = matrix[..=k].iter().map(|source| {
                        let mut row = source[..k].to_vec();
                        row.push(source[j].clone());
                        row
                    }).collect::<Vec<_>>();
                    let expected = laplace_determinant(&minor);
                    let stored = report.upper_rows[k].iter().find(|term| term.column == j);
                    prop_assert_eq!(stored.map(|term| term.coefficient.clone()).unwrap_or_else(Real::zero), expected.clone());
                    if j == k {
                        prop_assert_eq!(&pivot.value, &expected);
                    }
                }
            }
        }

        /// An arbitrary off-diagonal term leaves the product of diagonal entries as the determinant.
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

        /// Generate RHS entries from a known solution and verify the recovered coordinates and residuals.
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

        /// Check generated invertible two-by-two systems against independently prescribed solutions.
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

        /// Recover a known solution from signed integer diagonal terms via dense materialization.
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

        /// Recover a known diagonal solution without introducing numeric fill.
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

    /// The 81-bit constant term must fail a 64-bit cap and succeed on a larger-budget retry.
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
            assert_eq!(
                determinant_integer_polynomial_matrix(entries.clone(), 2).unwrap(),
                None
            );
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::CoefficientGrowth
        );
        let allowed = with_coefficient_bit_limit(128, || {
            determinant_integer_polynomial_matrix(entries.clone(), 2).unwrap()
        });
        assert_eq!(allowed.result.unwrap(), Some(expected));
    }

    /// An exhausted caller cannot consume a determinant from an early return,
    /// including an empty matrix, a scalar or a missing first pivot.
    #[test]
    fn polynomial_determinant_shortcuts_observe_prior_exhaustion() {
        use crate::work_budget::{WorkBudget, WorkKind, consume, with_budget};
        for (n, entries) in [
            (0, vec![]),
            (1, vec![vec![BigInt::one()]]),
            (2, vec![vec![]; 4]),
        ] {
            let denied = with_budget(WorkBudget::ZERO, || {
                assert!(consume(WorkKind::RootRefinement, 1).is_err());
                assert!(
                    determinant_integer_polynomial_matrix(entries.clone(), n)
                        .unwrap()
                        .is_none()
                );
            });
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
            let expected = if n == 2 {
                BigInt::zero()
            } else {
                BigInt::one()
            };
            assert_eq!(
                determinant_integer_polynomial_matrix(entries.clone(), n).unwrap(),
                Some(vec![expected])
            );
        }
    }

    /// Preserve unavailability on cancellation or exhausted units and reproduce the unrestricted polynomial.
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
            determinant_integer_polynomial_matrix(entries.clone(), 3).unwrap(),
            Some(expected.clone())
        );
        let token = CancellationToken::new();
        token.cancel();
        // The determinant itself reports unavailability, never a zero value.
        let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            assert_eq!(
                determinant_integer_polynomial_matrix(entries.clone(), 3).unwrap(),
                None
            );
        });
        assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
        // An exhausted scope stops too, before charging any new unit.
        let exhausted = with_budget(WorkBudget::ZERO, || {
            assert!(crate::work_budget::consume(WorkKind::RootRefinement, 1).is_err());
            assert_eq!(
                determinant_integer_polynomial_matrix(entries.clone(), 3).unwrap(),
                None
            );
        });
        assert_eq!(
            exhausted.result.unwrap_err().kind(),
            WorkKind::RootRefinement
        );
        let fresh =
            with_cancellable_budget(WorkBudget::UNLIMITED, &CancellationToken::new(), || {
                determinant_integer_polynomial_matrix(entries.clone(), 3).unwrap()
            });
        assert_eq!(fresh.result.unwrap(), Some(expected));
    }

    /// The upper row has trailing contribution one. Its remaining
    /// numerator is the signed integer three, shared by all three
    /// substitution paths. A separate RHS checks the negative case.
    #[test]
    fn back_substitution_reuses_integer_unit_difference() {
        let matrix = [vec![real(1), real(1)], vec![real(0), real(1)]];
        let sparse = [vec![(0, real(1)), (1, real(1))], vec![(1, real(1))]];
        let columns = [vec![real(4), real(1)], vec![real(-2), real(1)]];
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let expected = [vec![real(3), real(1)], vec![real(-3), real(1)]];
            let batch = solve_dense_linear_system_bareiss_multi_rhs(&matrix, &columns, -64, policy)
                .unwrap();
            assert_eq!(batch.certainty, PredicateCertainty::Exact);
            assert_eq!(batch.solutions, expected);
            assert!(batch.residual_replays.iter().all(|replay| replay.accepted));
            for (index, rhs) in columns.iter().enumerate() {
                let one = solve_dense_linear_system_bareiss(&matrix, rhs, -64, policy).unwrap();
                assert_eq!(one.certainty, PredicateCertainty::Exact);
                assert!(one.residual_replay.accepted);
                let patterned = sparse_back_substitution(&sparse, rhs).unwrap();
                for row in [&batch.solutions[index], &one.solution, &patterned] {
                    assert_eq!(row, &expected[index]);
                    assert_eq!(
                        row[0].exact_rational_ref().unwrap().storage_identity(),
                        expected[index][0]
                            .exact_rational_ref()
                            .unwrap()
                            .storage_identity()
                    );
                }
            }
        }
    }
}
