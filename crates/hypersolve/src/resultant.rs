//! Exact univariate resultant reports.
//!
//! The public resultant preserves the signed Sylvester determinant and the
//! trimmed power-basis operands. The scheduler uses strict sign decisions and
//! signed pseudo-remainders to test for common factors. A zero polynomial is
//! stored as one zero coefficient. Two such inputs give an empty determinant
//! but no nonzero member from which to report a common factor.
//!
//! The internal quotient-ring helpers also project parameterized relations.
//! They can retain a fixed nonzero scale across the resulting polynomial.

use hyperreal::{CertifiedRealSign, Rational, Real, RealSign, ZeroKnowledge};
use num::Integer;
use num::{BigInt, One, Zero};
use std::collections::TryReserveError;

use crate::bareiss::{
    BareissDeterminantReport, BareissError, determinant_bareiss,
    determinant_integer_polynomial_matrix,
};
use crate::integer_interpolation::{
    array_row, integer_coefficients, rational_integer_row, real_row, reserved_row,
    sturm_primitive_row,
};
use crate::policy_division::strict_exact_zero_for_storage;
use crate::root_isolation::copy_row;

/// Failure mode for exact univariate resultant construction.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum UnivariateResultantError {
    /// A trimmed row, Sylvester matrix or determinant workspace could not be reserved.
    StorageUnavailable,
    /// The enclosing work scope stopped this computation, including on a scalar path.
    WorkDenied(
        /// First denial recorded by the scope, including cancellation.
        crate::work_budget::BudgetExceeded,
    ),
    /// One of the input coefficient slices was empty.
    EmptyPolynomial,
    /// A coefficient needed for degree trimming remained unknown after the
    /// requested refinement bound and strict exact predicate cascade.
    UndecidedCoefficient {
        /// Input side whose coefficient was undecided.
        side: ResultantInputSide,
        /// Coefficient index in ascending power order.
        index: usize,
    },
    /// The Sylvester determinant could not be computed exactly.
    Determinant(
        /// Underlying pivot, division, or matrix error from elimination.
        BareissError,
    ),
}

impl UnivariateResultantError {
    /// Project a failed elimination into the selected-root proof channel.
    /// Work denial remains in the enclosing operation's work receipt.
    pub(crate) fn image_error(self) -> crate::root_isolation::SturmError {
        use crate::root_isolation::SturmError;
        match self {
            Self::StorageUnavailable => SturmError::StorageUnavailable,
            _ => SturmError::Undecided,
        }
    }
}

impl From<BareissError> for UnivariateResultantError {
    /// Report work and storage failures at the same level for every path.
    /// Preserve the determinant cause for arithmetic and shape failures.
    fn from(error: BareissError) -> Self {
        match error {
            BareissError::StorageUnavailable => Self::StorageUnavailable,
            BareissError::WorkDenied(denial) => Self::WorkDenied(denial),
            error => Self::Determinant(error),
        }
    }
}

impl From<TryReserveError> for UnivariateResultantError {
    /// Keep a refused reservation distinct from an undecided coefficient.
    fn from(_: TryReserveError) -> Self {
        Self::StorageUnavailable
    }
}

/// Failure mode for exact univariate pseudo-remainder chain construction.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum UnivariateSubresultantChainError {
    /// A coefficient row or an entry of the signed remainder chain could not be reserved.
    StorageUnavailable,
    /// The enclosing work scope stopped this computation, including on a scalar path.
    WorkDenied(
        /// First denial recorded by the scope, including cancellation.
        crate::work_budget::BudgetExceeded,
    ),
    /// One of the input coefficient slices was empty.
    EmptyPolynomial,
    /// Neither input supplies a last nonzero member of a pseudo-remainder chain.
    BothPolynomialsZero,
    /// An exact decision about a working polynomial failed after both input degrees were certified.
    UndecidedChainCoefficient {
        /// Power of the unresolved coefficient in the current working polynomial.
        index: usize,
    },
    /// A coefficient needed for degree trimming remained unknown after the
    /// requested refinement bound and strict exact predicate cascade.
    UndecidedCoefficient {
        /// Input side whose coefficient was undecided.
        side: ResultantInputSide,
        /// Coefficient index in ascending power order.
        index: usize,
    },
}

impl From<TryReserveError> for UnivariateSubresultantChainError {
    /// Keep a refused reservation distinct from an undecided coefficient.
    fn from(_: TryReserveError) -> Self {
        Self::StorageUnavailable
    }
}

/// Identifies the input polynomial that produced a resultant error.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ResultantInputSide {
    /// Left-hand polynomial.
    Left,
    /// Right-hand polynomial.
    Right,
}

/// Exact Sylvester-resultant report for two univariate polynomials.
#[derive(Clone, Debug, PartialEq)]
pub struct UnivariateResultantReport {
    /// Trimmed left polynomial coefficients in ascending power order.
    pub left_coefficients: Vec<Real>,
    /// Trimmed right polynomial coefficients in ascending power order.
    pub right_coefficients: Vec<Real>,
    /// Highest retained left power. The scalar zero encoding has index zero.
    pub left_degree: usize,
    /// Highest retained right power. The scalar zero encoding has index zero.
    pub right_degree: usize,
    /// Size of the square Sylvester matrix.
    pub sylvester_dimension: usize,
    /// Exact resultant value.
    pub resultant: Real,
    /// Determinant report for nonconstant/nonconstant inputs.
    pub determinant: Option<BareissDeterminantReport>,
}

impl UnivariateResultantReport {
    /// Consume the trimmed resultant as a sample of Res(P, Q) with a
    /// fixed nominal degree for Q. A specialization that cancels k
    /// leading powers needs k factors of the leading coefficient of P.
    /// Use this only when P keeps its degree across samples. For a constant
    /// P the same rule raises its value to the nominal degree of Q,
    /// including the empty determinant one when both degrees are zero.
    /// Exponentiation uses repeated squaring. The size of the resulting
    /// coefficients is independent of the original precision limit.
    /// Return `None` for a smaller nominal degree or a missing left lead.
    pub fn into_resultant_with_right_degree(self, degree: usize) -> Option<Real> {
        let lost = degree.checked_sub(self.right_degree)?;
        let leading = self.left_coefficients.get(self.left_degree)?;
        let mut value = self.resultant;
        if lost != 0 {
            value *= real_pow(leading, lost);
        }
        Some(value)
    }
}

/// One step in the exact pseudo-remainder chain.
#[derive(Clone, Debug, PartialEq)]
pub struct UnivariateSubresultantChainStep {
    /// Dividend degree entering this step.
    pub dividend_degree: usize,
    /// Divisor degree entering this step.
    pub divisor_degree: usize,
    /// Leading coefficient of the divisor used by pseudo-division.
    pub divisor_leading_coefficient: Real,
    /// Signed pseudo-remainder coefficients in ascending power order.
    pub remainder: Vec<Real>,
    /// Highest retained remainder power. A zero remainder has the sentinel value zero.
    pub remainder_degree: usize,
    /// True when the chain terminated with a zero pseudo-remainder.
    pub zero_remainder: bool,
}

/// Exact pseudo-remainder chain report for two univariate polynomials.
#[derive(Clone, Debug, PartialEq)]
pub struct UnivariateSubresultantChainReport {
    /// Trimmed left polynomial coefficients in ascending power order.
    pub left_coefficients: Vec<Real>,
    /// Trimmed right polynomial coefficients in ascending power order.
    pub right_coefficients: Vec<Real>,
    /// Fraction-free signed pseudo-remainder steps.
    pub steps: Vec<UnivariateSubresultantChainStep>,
    /// Last nonzero polynomial in the chain, in ascending power order.
    pub last_nonzero: Vec<Real>,
    /// Degree of the last nonzero polynomial.
    pub last_nonzero_degree: usize,
    /// True when the last nonzero polynomial is nonconstant, proving a common
    /// factor over exact arithmetic.
    pub has_nonconstant_common_factor: bool,
}

/// Two power-basis polynomials for elimination. Each row must have at
/// least one coefficient. A row of zeros denotes the zero polynomial.
/// Padding is removed only after a certified zero decision.
#[derive(Clone, Debug, PartialEq)]
pub struct UnivariateResultantPairInput {
    /// Caller label preserved verbatim. Repeated labels do not merge pairs.
    pub pair_index: usize,
    /// Left polynomial coefficients in ascending power order.
    pub left_coefficients: Vec<Real>,
    /// Right polynomial coefficients in ascending power order.
    pub right_coefficients: Vec<Real>,
}

/// What the strict resultant and, when needed, signed pseudo-remainders
/// establish for one pair. Each variant retains every completed proof stage.
/// A nonconstant factor need not have a real root on a particular curve span.
#[derive(Clone, Debug, PartialEq)]
pub enum UnivariateResultantPairOutcome {
    /// A nonzero resultant after excluding the pair of zero polynomials.
    CertifiedCoprime(
        /// Signed determinant and trimmed operands.
        UnivariateResultantReport,
    ),
    /// A nonconstant last nonzero chain member witnesses a shared factor.
    CertifiedCommonFactor {
        /// The zero resultant that prompted the chain.
        resultant: UnivariateResultantReport,
        /// Signed steps and the retained common factor.
        chain: UnivariateSubresultantChainReport,
    },
    /// The chain ended in a constant despite a zero resultant. Withhold
    /// both certifications so the caller can investigate the discrepancy.
    ZeroWithoutFactor {
        /// The zero resultant that prompted the chain.
        resultant: UnivariateResultantReport,
        /// Completed steps without a nonconstant final member.
        chain: UnivariateSubresultantChainReport,
    },
    /// Elimination stopped before producing a resultant.
    ResultantError(
        /// Original input, storage, coefficient or determinant failure.
        UnivariateResultantError,
    ),
    /// The determinant exists but the common-factor test failed.
    SubresultantChainError {
        /// Either a zero resultant or the empty determinant one for two zeros.
        resultant: UnivariateResultantReport,
        /// The chain failure, including the absence of any nonzero member.
        error: UnivariateSubresultantChainError,
    },
    /// Neither refinement nor the strict fallback proved the determinant sign.
    UndecidedResultantSign(
        /// Completed determinant, with no claim of a zero or nonzero value.
        UnivariateResultantReport,
    ),
}

impl UnivariateResultantPairOutcome {
    /// Whether this outcome claims coprimality or a nonconstant common factor.
    /// This reads the variant without replaying its evidence.
    pub fn is_certified(&self) -> bool {
        matches!(
            self,
            Self::CertifiedCoprime(_) | Self::CertifiedCommonFactor { .. }
        )
    }
}

/// One input label and its elimination evidence. Equal labels stay separate.
#[derive(Clone, Debug, PartialEq)]
pub struct UnivariateResultantPairReport {
    /// Label copied from the input at the same position.
    pub pair_index: usize,
    /// The certified claim or the stage that prevented one.
    pub outcome: UnivariateResultantPairOutcome,
}

/// A failure of the complete batch. Individual polynomial failures live in
/// [`UnivariateResultantPairOutcome`] and leave other pairs available.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum UnivariateResultantScheduleError {
    /// The complete report vector could not be reserved before elimination.
    StorageUnavailable,
    /// The enclosing work scope stopped the batch. No prefix is returned.
    WorkDenied(
        /// First recorded denial, including cancellation.
        crate::work_budget::BudgetExceeded,
    ),
}

/// Ordered elimination results. Summary queries scan the current outcomes
/// without allocating or replaying proofs. Replacing or removing a report
/// changes the counts immediately.
#[derive(Clone, Debug, PartialEq)]
pub struct UnivariateResultantScheduleReport {
    /// One report per input in request order when the schedule returns.
    pub pairs: Vec<UnivariateResultantPairReport>,
}

impl UnivariateResultantScheduleReport {
    /// Count outcomes carrying a nonzero resultant that certifies coprimality.
    pub fn certified_coprime_pairs(&self) -> usize {
        self.pairs
            .iter()
            .filter(|pair| {
                matches!(
                    pair.outcome,
                    UnivariateResultantPairOutcome::CertifiedCoprime(_)
                )
            })
            .count()
    }

    /// Count outcomes carrying a chain with a nonconstant common factor.
    pub fn certified_common_factor_pairs(&self) -> usize {
        self.pairs
            .iter()
            .filter(|pair| {
                matches!(
                    pair.outcome,
                    UnivariateResultantPairOutcome::CertifiedCommonFactor { .. }
                )
            })
            .count()
    }

    /// Count errors, undecided signs and zero determinants lacking a factor witness.
    pub fn unresolved_pairs(&self) -> usize {
        self.pairs
            .iter()
            .filter(|pair| !pair.outcome.is_certified())
            .count()
    }

    /// Stop at the first unresolved pair. An empty batch is fully classified.
    pub fn all_classified(&self) -> bool {
        self.pairs.iter().all(|pair| pair.outcome.is_certified())
    }
}

/// Computes the exact Sylvester resultant of two univariate polynomials.
///
/// Coefficients are supplied in ascending power order. Constant inputs use the
/// standard resultant convention `Res(f, c) = c^deg(f)` and
/// `Res(c, g) = c^deg(g)`, avoiding an artificial zero-size determinant. For
/// two nonconstant inputs, the Sylvester matrix is built exactly and evaluated
/// through Bareiss fraction-free elimination. Two scalar inputs give the
/// empty determinant one, including when both are zero. In that case the
/// determinant supplies no coprimality certificate.
///
/// For two positive degrees, matrix storage is quadratic in their sum.
/// `min_precision` sets the initial scalar refinement limit before strict
/// predicate fallback. It places no bound on matrix size or coefficient growth.
/// A refused coefficient row, matrix or pivot list returns
/// [`UnivariateResultantError::StorageUnavailable`]. Scalar arithmetic
/// and the digits of large coefficients can allocate independently.
///
/// An active work scope is checked before validation and before returning
/// evidence. [`UnivariateResultantError::WorkDenied`] carries
/// the first denial. These polls do not charge work units.
pub fn resultant_univariate_polynomials(
    left: &[Real],
    right: &[Real],
    min_precision: i32,
) -> Result<UnivariateResultantReport, UnivariateResultantError> {
    let poll = || crate::work_budget::check_work().map_err(UnivariateResultantError::WorkDenied);
    poll()?;
    let result = sylvester_resultant(left, right, min_precision);
    poll()?;
    result
}

/// Apply scalar rules or eliminate the trimmed pair with its full determinant evidence.
fn sylvester_resultant(
    left: &[Real],
    right: &[Real],
    min_precision: i32,
) -> Result<UnivariateResultantReport, UnivariateResultantError> {
    if left.is_empty() || right.is_empty() {
        return Err(UnivariateResultantError::EmptyPolynomial);
    }

    let left = trim_coefficients(left, min_precision, |index| {
        UnivariateResultantError::UndecidedCoefficient {
            side: ResultantInputSide::Left,
            index,
        }
    })?;
    crate::work_budget::check_work().map_err(UnivariateResultantError::WorkDenied)?;
    let right = trim_coefficients(right, min_precision, |index| {
        UnivariateResultantError::UndecidedCoefficient {
            side: ResultantInputSide::Right,
            index,
        }
    })?;
    crate::work_budget::check_work().map_err(UnivariateResultantError::WorkDenied)?;
    let left_degree = left.len() - 1;
    let right_degree = right.len() - 1;

    if left_degree == 0 && right_degree == 0 {
        return Ok(resultant_report(left, right, Real::one(), None));
    }
    if right_degree == 0 {
        let resultant = real_pow(&right[0], left_degree);
        return Ok(resultant_report(left, right, resultant, None));
    }
    if left_degree == 0 {
        let resultant = real_pow(&left[0], right_degree);
        return Ok(resultant_report(left, right, resultant, None));
    }

    let sylvester = sylvester_matrix(&left, &right)?;
    let determinant = determinant_bareiss(&sylvester, min_precision)?;
    Ok(resultant_report(
        left,
        right,
        determinant.determinant.clone(),
        Some(determinant),
    ))
}

/// Computes only the exact resultant value for exact-rational inputs.
///
/// Internal interpolation kernels already prove this coefficient boundary and
/// discard the public report at every sample. Borrowing the certified-trimmed
/// inputs avoids cloning two coefficient vectors merely to drop them with that
/// report. General callers should keep using [`resultant_univariate_polynomials`]
/// so unresolved coefficients retain the full predicate cascade and evidence.
///
/// An active work scope is checked before validation and before returning
/// evidence. [`UnivariateResultantError::WorkDenied`] carries
/// the first denial. These polls do not charge work units.
pub(crate) fn resultant_exact_rational_polynomials_value(
    left: &[Real],
    right: &[Real],
    min_precision: i32,
) -> Result<Real, UnivariateResultantError> {
    let poll = || crate::work_budget::check_work().map_err(UnivariateResultantError::WorkDenied);
    poll()?;
    let result = rational_sample(left, right, min_precision);
    poll()?;
    result
}

/// Evaluate a rational sample, restoring both signed contents after integer elimination.
fn rational_sample(
    left: &[Real],
    right: &[Real],
    min_precision: i32,
) -> Result<Real, UnivariateResultantError> {
    if left.is_empty() || right.is_empty() {
        return Err(UnivariateResultantError::EmptyPolynomial);
    }
    let left = trim_exact_rational_coefficients(left, ResultantInputSide::Left)?;
    crate::work_budget::check_work().map_err(UnivariateResultantError::WorkDenied)?;
    let right = trim_exact_rational_coefficients(right, ResultantInputSide::Right)?;
    crate::work_budget::check_work().map_err(UnivariateResultantError::WorkDenied)?;
    let left_degree = left.len() - 1;
    let right_degree = right.len() - 1;

    if left_degree == 0 && right_degree == 0 {
        return Ok(Real::one());
    }
    if right_degree == 0 {
        return Ok(real_pow(&right[0], left_degree));
    }
    if left_degree == 0 {
        return Ok(real_pow(&left[0], right_degree));
    }

    // Normalize each input once, instead of clearing the same polynomial's
    // denominators independently in every Sylvester row. Restore both signed
    // contents to their resultant homogeneity powers after integer elimination.
    let integer_content = |coefficients: &[Real]| {
        let Some(integers) = rational_integer_row(coefficients)? else {
            return Ok::<_, TryReserveError>(None);
        };
        let Some(index) = integers.iter().position(|value| !value.is_zero()) else {
            return Ok(None);
        };
        let scale = coefficients[index]
            .exact_rational_ref()
            .expect("cleared rational row")
            / Rational::from_bigint(integers[index].clone());
        Ok(Some((integers, scale)))
    };
    if let (Some((left_integers, left_scale)), Some((right_integers, right_scale))) =
        (integer_content(left)?, integer_content(right)?)
    {
        // Both source slices fit in isize::MAX bytes. Saturate an
        // unaddressable square so the checked reservation rejects it.
        let dimension = left_degree + right_degree;
        let entries = dimension.saturating_mul(dimension);
        let mut sylvester = reserved_row(entries)?;
        sylvester.resize(entries, BigInt::zero());
        for row in 0..right_degree {
            crate::work_budget::check_work().map_err(UnivariateResultantError::WorkDenied)?;
            for (degree, coefficient) in left_integers.iter().enumerate() {
                sylvester[row * dimension + row + left_degree - degree] = coefficient.clone();
            }
        }
        for row in 0..left_degree {
            crate::work_budget::check_work().map_err(UnivariateResultantError::WorkDenied)?;
            for (degree, coefficient) in right_integers.iter().enumerate() {
                sylvester[(right_degree + row) * dimension + row + right_degree - degree] =
                    coefficient.clone();
            }
        }
        if let Some(determinant) = determinant_integer_bareiss_flat(&mut sylvester, dimension) {
            return Ok(if determinant.is_zero() {
                Real::zero()
            } else {
                Real::from(Rational::from_bigint(determinant))
                    * real_pow(&Real::from(left_scale), right_degree)
                    * real_pow(&Real::from(right_scale), left_degree)
            });
        }
    }

    crate::work_budget::check_work().map_err(UnivariateResultantError::WorkDenied)?;
    let sylvester = sylvester_matrix(left, right)?;
    determinant_bareiss(&sylvester, min_precision)
        .map(|report| report.determinant)
        .map_err(UnivariateResultantError::from)
}

/// Constructs `Res_x(P(x), N(x) - y D(x))` up to one shared nonzero scale.
///
/// Multiplication by the relation in `Q[x] / (P)` has dimension `deg(P)`,
/// independent of the relation degree. Its determinant is the relation norm
/// and differs from the Sylvester resultant only by a source-leading-
/// coefficient power that is constant across `y`. Clearing all entries of the
/// two multiplication matrices with one shared scale keeps the determinant
/// polynomial integral and preserves its roots. Only `Ok(None)` permits
/// an arithmetic fallback. A refused row or matrix stops the image proof.
/// The determinant checks product and exact division rows. Integer
/// magnitudes still allocate separately. Check the work receipt before
/// interpolation if the determinant returned no polynomial.
pub(crate) fn quotient_ring_resultant_polynomial(
    source: &[Real],
    numerator: &[Real],
    denominator: &[Real],
) -> Result<Option<Vec<Real>>, TryReserveError> {
    if source.len() < 2 || numerator.is_empty() || denominator.is_empty() {
        return Ok(None);
    }
    let degree = source.len() - 1;
    let relation_degree = numerator.len().max(denominator.len()) - 1;
    let Some([top, bottom]) =
        pseudo_quotient_multiplication_matrices(source, numerator, denominator, relation_degree)?
    else {
        return Ok(None);
    };
    determinant_linear_polynomial_matrix(&top, &bottom, degree)?
        .map(real_row)
        .transpose()
}

/// Coefficient convention required by the consumer of a quotient-ring norm.
pub(crate) enum FiberNormScale {
    /// Return a defining polynomial up to nonzero scale, removing rational content where available.
    RootPolynomial,
    /// For a source already normalized to monic, return the determinant with its full scalar content.
    MonicResultant,
}

/// Constructs the norm of a polynomial fiber over one quotient ring.
///
/// `fiber_coefficients[k]` is the source-variable polynomial multiplying the
/// `k`th power of the fiber parameter. The returned polynomial is the
/// determinant of multiplication by that fiber in the source quotient ring,
/// with the coefficient convention selected by `scale`. Matrix dimension is `deg(source)`; the fiber
/// degree affects only polynomial-entry multiplication, not determinant size.
/// A declined specialization returns `Ok(None)`. Failure to reserve a
/// coefficient table, multiplication matrix or integer determinant row
/// is terminal for this attempt. Consult the enclosing work receipt before
/// trying a different method on a declined specialization.
pub(crate) fn quotient_ring_fiber_resultant_polynomial(
    source: &[Real],
    fiber_coefficients: &[Vec<Real>],
    max_source_degree: usize,
    scale: FiberNormScale,
) -> Result<Option<Vec<Real>>, TryReserveError> {
    if source.len() < 2 || source.len() - 1 > max_source_degree || fiber_coefficients.is_empty() {
        return Ok(None);
    }
    let degree = source.len() - 1;
    let mut rationals = reserved_row(
        fiber_coefficients
            .iter()
            .fold(source.len(), |n, row| n.saturating_add(row.len())),
    )?;
    for value in source.iter().chain(fiber_coefficients.iter().flatten()) {
        let Some(rational) = value.exact_rational_ref() else {
            return quotient_ring_fiber_resultant_polynomial_real(
                source,
                fiber_coefficients,
                degree,
            );
        };
        rationals.push(rational);
    }
    let mut integers = Vec::new();
    Rational::write_primitive_bigint_ratio(&rationals, &mut integers)?;
    drop(rationals);
    let (source, coefficients) = integers.split_at(source.len());
    let leading = &source[degree];
    if leading.is_zero() {
        return Ok(None);
    }
    let relation_degree = fiber_coefficients
        .iter()
        .map(Vec::len)
        .max()
        .unwrap_or(0)
        .saturating_sub(1);
    let mut polynomial_entries = polynomial_matrix(degree, fiber_coefficients.len())?;
    let mut rest = coefficients;
    for row in fiber_coefficients {
        let (relation, tail) = rest.split_at(row.len());
        rest = tail;
        // Empty coefficient rows denote the constant zero relation.
        let zero = BigInt::zero();
        let relation = if relation.is_empty() {
            std::slice::from_ref(&zero)
        } else {
            relation
        };
        let Some(matrix) =
            pseudo_quotient_multiplication_matrix(source, relation, relation_degree)?
        else {
            return Ok(None);
        };
        for (entry, coefficient) in polynomial_entries.iter_mut().zip(matrix) {
            entry.push(coefficient);
        }
    }
    let Some(mut polynomial) = determinant_integer_polynomial_matrix(polynomial_entries, degree)?
    else {
        return Ok(None);
    };
    while polynomial.len() > 1 && polynomial.last().is_some_and(BigInt::is_zero) {
        polynomial.pop();
    }
    if let FiberNormScale::MonicResultant = scale {
        // Clearing denominators jointly sends the monic leading coefficient to L
        // and multiplies each relation by L. Pseudo-reduction multiplies every
        // matrix column by another L^relation_degree. Undo both in the determinant.
        let leading = leading.magnitude();
        if leading.is_one() {
            return real_row(polynomial).map(Some);
        }
        let column_scale = num::pow(leading.clone(), relation_degree) * leading;
        let denominator = num::pow(column_scale, degree);
        let mut output = reserved_row(polynomial.len())?;
        for coefficient in polynomial {
            let Ok(value) = Rational::from_bigint_fraction(coefficient, denominator.clone()) else {
                return Ok(None);
            };
            output.push(Real::from(value));
        }
        return Ok(Some(output));
    }
    sturm_primitive_row(&real_row(polynomial)?)
}

/// Reserve every row-major matrix entry and its ascending coefficient
/// slots before filling any column. Saturating a square that exceeds
/// usize forces the nonempty Vec layout to fail reservation.
fn polynomial_matrix<T>(degree: usize, width: usize) -> Result<Vec<Vec<T>>, TryReserveError> {
    let entries = degree.saturating_mul(degree);
    let mut matrix = reserved_row(entries)?;
    for _ in 0..entries {
        matrix.push(reserved_row(width)?);
    }
    Ok(matrix)
}

/// Use the same pseudo-reduction for nonrational exact coefficients.
/// The division-free determinant needs no field inversion. An invalid
/// leading coefficient or missing determinant leaves this path undecided.
fn quotient_ring_fiber_resultant_polynomial_real(
    source: &[Real],
    fiber_coefficients: &[Vec<Real>],
    degree: usize,
) -> Result<Option<Vec<Real>>, TryReserveError> {
    if source.len() != degree + 1 || source[degree].zero_status() == ZeroKnowledge::Zero {
        return Ok(None);
    }
    let relation_degree = fiber_coefficients
        .iter()
        .map(Vec::len)
        .max()
        .unwrap_or(0)
        .saturating_sub(1);
    let mut polynomial_entries = polynomial_matrix(degree, fiber_coefficients.len())?;
    for (fiber_power, relation) in fiber_coefficients.iter().enumerate() {
        let Some(matrix) =
            pseudo_quotient_multiplication_matrix_real(source, relation, relation_degree)?
        else {
            return Ok(None);
        };
        for (entry, coefficient) in polynomial_entries.iter_mut().zip(matrix) {
            // Preserve the zero initialization used in the coefficient scan.
            entry.resize(fiber_power + 1, Real::zero());
            entry[fiber_power] = coefficient;
        }
    }
    let Some(mut polynomial) = determinant_polynomial_matrix_real(&polynomial_entries, degree)?
    else {
        return Ok(None);
    };
    while polynomial.len() > 1 && polynomial.last().is_some_and(strict_exact_zero_for_storage) {
        polynomial.pop();
    }
    Ok(Some(polynomial))
}

/// Compute a division-free determinant over real-coefficient polynomials. Each subset of
/// columns indexes the signed partial determinant for that many rows. State count grows as
/// two to the matrix dimension. A dimension too wide for a subset mask
/// declines the algorithm. Stop between subsets on work denial, leaving
/// the cause in the work receipt. A refused state table or partial is an error.
fn determinant_polynomial_matrix_real(
    entries: &[Vec<Real>],
    dimension: usize,
) -> Result<Option<Vec<Real>>, TryReserveError> {
    if crate::work_budget::exhaustion().is_some()
        || dimension.checked_mul(dimension) != Some(entries.len())
        || dimension >= usize::BITS as usize
    {
        return Ok(None);
    }
    let state_count = 1usize << dimension;
    let mut partials = reserved_row(state_count)?;
    partials.resize_with(state_count, || None);
    let mut unit = reserved_row(1)?;
    unit.push(Real::one());
    partials[0] = Some(unit);
    for mask in 0..state_count {
        if crate::work_budget::exhaustion().is_some() {
            return Ok(None);
        }
        let row = mask.count_ones() as usize;
        if row == dimension {
            continue;
        }
        let Some(partial) = partials[mask].take() else {
            continue;
        };
        for column in 0..dimension {
            let column_bit = 1usize << column;
            if mask & column_bit != 0 {
                continue;
            }
            let entry = &entries[row * dimension + column];
            if entry
                .iter()
                .all(|coefficient| coefficient.zero_status() == ZeroKnowledge::Zero)
            {
                continue;
            }
            let sign_is_negative = (mask >> (column + 1)).count_ones() % 2 != 0;
            let next_mask = mask | column_bit;
            let next_length = partial.len().saturating_add(entry.len() - 1);
            let next = partials[next_mask].get_or_insert_with(Vec::new);
            if next.len() < next_length {
                next.try_reserve_exact(next_length - next.len())?;
                next.resize(next_length, Real::zero());
            }
            for (left_power, left) in partial.iter().enumerate() {
                if left.zero_status() == ZeroKnowledge::Zero {
                    continue;
                }
                for (right_power, right) in entry.iter().enumerate() {
                    if right.zero_status() == ZeroKnowledge::Zero {
                        continue;
                    }
                    let term = left * right;
                    if sign_is_negative {
                        next[left_power + right_power] -= term;
                    } else {
                        next[left_power + right_power] += term;
                    }
                }
            }
        }
    }
    if let Some(result) = partials.pop().flatten() {
        return Ok(Some(result));
    }
    let mut zero = reserved_row(1)?;
    zero.push(Real::zero());
    Ok(Some(zero))
}

/// Build row-major entries c−x·l from the paired integer arrays, requiring a full square
/// matrix, then compute their exact polynomial determinant.
fn determinant_linear_polynomial_matrix(
    constants: &[BigInt],
    negative_linear_coefficients: &[BigInt],
    dimension: usize,
) -> Result<Option<Vec<BigInt>>, TryReserveError> {
    if dimension.checked_mul(dimension) != Some(constants.len())
        || constants.len() != negative_linear_coefficients.len()
    {
        return Ok(None);
    }
    let mut matrix = polynomial_matrix(dimension, 2)?;
    for ((entry, constant), linear) in matrix
        .iter_mut()
        .zip(constants)
        .zip(negative_linear_coefficients)
    {
        entry.push(constant.clone());
        entry.push(-linear);
    }
    determinant_integer_polynomial_matrix(matrix, dimension)
}

/// Ring authority for the one shared Bezout coefficient construction.
pub(crate) trait BezoutArithmetic<P>: crate::bareiss::DeterminantArithmetic<P> {
    /// Subtract ring elements in the given order to construct each signed Bézout coefficient.
    fn subtract(&mut self, first: &P, second: &P) -> Result<P, Self::Error>;
    /// A sufficient exact zero certificate; false may mean unavailable.
    fn is_zero(&mut self, value: &P) -> Result<bool, Self::Error>;
}

/// Flat Bezout matrix in the same coefficient ring as the two polynomials.
/// Callers supply that ring's zero. Size/storage failure is not a zero matrix.
pub(crate) fn bezout_matrix_with<P: Clone, A: BezoutArithmetic<P>>(
    first: &[P],
    second: &[P],
    degree: usize,
    zero: P,
    arithmetic: &mut A,
) -> Result<Option<Vec<P>>, A::Error> {
    let Some(count) = degree.checked_add(1) else {
        return Ok(None);
    };
    if first.len() != count || second.len() != count {
        return Ok(None);
    }
    let Some(size) = degree.checked_mul(degree) else {
        return Ok(None);
    };
    let mut matrix = Vec::new();
    if matrix.try_reserve_exact(size).is_err() {
        return Ok(None);
    }
    matrix.resize(size, zero);
    for high in 1..=degree {
        for low in 0..high {
            let first_product = arithmetic.multiply(&first[high], &second[low])?;
            let second_product = arithmetic.multiply(&first[low], &second[high])?;
            let cross = arithmetic.subtract(&first_product, &second_product)?;
            // Preserve the native builder's temporary-lifetime boundary.
            drop(first_product);
            drop(second_product);
            if arithmetic.is_zero(&cross)? {
                continue;
            }
            for offset in 0..(high - low) {
                let row = high - 1 - offset;
                let column = low + offset;
                let index = row * degree + column;
                matrix[index] = arithmetic.add(&matrix[index], &cross)?;
            }
        }
    }
    Ok(Some(matrix))
}

/// For an integer source of degree d, evaluate the determinant of the scaled
/// numerator minus t times the scaled denominator multiplication matrix at
/// t = 0 through d. A failed matrix construction or exact determinant gives
/// `None`. These samples retain the common pseudo-division scale.
#[cfg(test)]
fn quotient_ring_resultant_samples(
    source: &[Real],
    numerator: &[Real],
    denominator: &[Real],
) -> Option<Vec<Real>> {
    let degree = source.len().checked_sub(1)?;
    let matrix_entries = degree.checked_mul(degree)?;
    let relation_degree = numerator.len().max(denominator.len()).checked_sub(1)?;
    let [numerator_entries, denominator_entries] =
        pseudo_quotient_multiplication_matrices(source, numerator, denominator, relation_degree)
            .unwrap()?;
    let mut samples = Vec::with_capacity(degree + 1);
    let mut matrix = vec![BigInt::zero(); matrix_entries];
    for sample in 0..=degree {
        let image_value = i64::try_from(sample).ok()?;
        for ((entry, numerator), denominator) in matrix
            .iter_mut()
            .zip(&numerator_entries)
            .zip(&denominator_entries)
        {
            entry.clone_from(numerator);
            if image_value != 0 {
                *entry -= denominator * image_value;
            }
        }
        samples.push(Real::from(Rational::from_bigint(
            determinant_integer_bareiss_flat(&mut matrix, degree)?,
        )));
    }
    Some(samples)
}

/// Overwrite a flat square integer matrix with fraction-free elimination. Correct the
/// determinant sign for row swaps. A missing pivot gives zero and a nonexact quotient or
/// invalid shape gives None. A stopped work scope also gives None. Inspect its
/// receipt before switching to scalar elimination.
fn determinant_integer_bareiss_flat(matrix: &mut [BigInt], dimension: usize) -> Option<BigInt> {
    crate::work_budget::check_work().ok()?;
    if matrix.len() != dimension.checked_mul(dimension)? {
        return None;
    }
    if dimension == 0 {
        return Some(BigInt::one());
    }
    let mut swaps = 0;
    let mut previous_pivot = BigInt::one();
    for pivot in 0..dimension.saturating_sub(1) {
        let pivot_row = (pivot..dimension).find(|row| !matrix[row * dimension + pivot].is_zero());
        let Some(pivot_row) = pivot_row else {
            return Some(BigInt::zero());
        };
        if pivot_row != pivot {
            for column in 0..dimension {
                matrix.swap(pivot * dimension + column, pivot_row * dimension + column);
            }
            swaps += 1;
        }

        let pivot_value = matrix[pivot * dimension + pivot].clone();
        for row in (pivot + 1)..dimension {
            crate::work_budget::check_work().ok()?;
            let eliminand = matrix[row * dimension + pivot].clone();
            for column in (pivot + 1)..dimension {
                let mut numerator = &pivot_value * &matrix[row * dimension + column];
                numerator -= &eliminand * &matrix[pivot * dimension + column];
                matrix[row * dimension + column] = if previous_pivot.is_one() {
                    numerator
                } else {
                    let (quotient, remainder) = numerator.div_rem(&previous_pivot);
                    if !remainder.is_zero() {
                        return None;
                    }
                    quotient
                };
            }
            matrix[row * dimension + pivot] = BigInt::zero();
        }
        previous_pivot = pivot_value;
    }

    let determinant = matrix[dimension * dimension - 1].clone();
    Some(if swaps % 2 == 0 {
        determinant
    } else {
        -determinant
    })
}

/// Build the two integer multiplication matrices with the same source leading-coefficient
/// scale. Require exact integer coefficients for both relations and the source.
fn pseudo_quotient_multiplication_matrices(
    source: &[Real],
    first_relation: &[Real],
    second_relation: &[Real],
    relation_degree: usize,
) -> Result<Option<[Vec<BigInt>; 2]>, TryReserveError> {
    let Some(source) = integer_coefficients(source)? else {
        return Ok(None);
    };
    let Some(first) = integer_coefficients(first_relation)? else {
        return Ok(None);
    };
    let Some(second) = integer_coefficients(second_relation)? else {
        return Ok(None);
    };
    let Some(left) = pseudo_quotient_multiplication_matrix(&source, &first, relation_degree)?
    else {
        return Ok(None);
    };
    let Some(right) = pseudo_quotient_multiplication_matrix(&source, &second, relation_degree)?
    else {
        return Ok(None);
    };
    Ok(Some([left, right]))
}

/// For each source-basis power, pseudo-reduce its product with the relation into a matrix
/// column. Use the common relation degree to scale constant and nonconstant relations
/// consistently. Observe the maximum bit length per reduced column, once
/// for a repeated diagonal. Work denial leaves no matrix and sets the scope receipt.
fn pseudo_quotient_multiplication_matrix(
    source: &[BigInt],
    relation: &[BigInt],
    relation_degree: usize,
) -> Result<Option<Vec<BigInt>>, TryReserveError> {
    let Some((leading, lower)) = source.split_last() else {
        return Ok(None);
    };
    let degree = lower.len();
    if crate::work_budget::exhaustion().is_some()
        || relation.len().saturating_sub(1) > relation_degree
    {
        return Ok(None);
    }
    if leading.is_zero() {
        return Ok(None);
    }

    let entries = degree.saturating_mul(degree);
    let mut matrix = reserved_row(entries)?;
    matrix.resize(entries, BigInt::zero());
    if relation.len() == 1 {
        let mut diagonal = relation[0].clone();
        for _ in 0..relation_degree {
            if crate::work_budget::exhaustion().is_some() {
                return Ok(None);
            }
            diagonal *= leading;
        }
        // The same scaled coefficient occurs in every column. As on the
        // dense path the limit applies to the finished column, once reduced.
        if degree != 0 && crate::work_budget::observe_coefficient_bits(diagonal.bits()).is_err() {
            return Ok(None);
        }
        for index in 0..degree {
            matrix[index * degree + index] = diagonal.clone();
        }
        return Ok(crate::work_budget::exhaustion().is_none().then_some(matrix));
    }

    let product_len = degree.saturating_add(relation_degree);
    let mut product = reserved_row(product_len)?;
    product.resize(product_len, BigInt::zero());
    for column in 0..degree {
        for (power, coefficient) in relation.iter().enumerate() {
            product[column + power] = coefficient.clone();
        }
        for power in (degree..product_len).rev() {
            // Stop a cancelled or exhausted scope between elimination steps.
            if crate::work_budget::exhaustion().is_some() {
                return Ok(None);
            }
            let eliminand = product[power].clone();
            let shift = power - degree;
            if !leading.is_one() {
                for coefficient in &mut product[..shift] {
                    *coefficient *= leading;
                }
            }
            for (source_power, coefficient) in source[..degree].iter().enumerate() {
                let index = shift + source_power;
                product[index] = leading * &product[index] - coefficient * &eliminand;
            }
            product[power] = BigInt::zero();
        }
        if crate::work_budget::is_active() {
            let bits = product[..degree]
                .iter()
                .map(BigInt::bits)
                .max()
                .unwrap_or(0);
            if crate::work_budget::observe_coefficient_bits(bits).is_err() {
                return Ok(None);
            }
        }
        for row in 0..degree {
            matrix[row * degree + column] = std::mem::take(&mut product[row]);
        }
    }
    Ok(Some(matrix))
}

/// Build multiplication columns in the exact real coefficient ring using the same padded
/// pseudo-reduction as the integer path. Record the algebraically cancelled highest term as
/// zero and stop on an exhausted work scope.
fn pseudo_quotient_multiplication_matrix_real(
    source: &[Real],
    relation: &[Real],
    relation_degree: usize,
) -> Result<Option<Vec<Real>>, TryReserveError> {
    let Some((leading, lower)) = source.split_last() else {
        return Ok(None);
    };
    let degree = lower.len();
    if crate::work_budget::exhaustion().is_some()
        || relation.len().saturating_sub(1) > relation_degree
    {
        return Ok(None);
    }
    if leading.zero_status() == ZeroKnowledge::Zero {
        return Ok(None);
    }

    let entries = degree.saturating_mul(degree);
    let mut matrix = reserved_row(entries)?;
    matrix.resize(entries, Real::zero());
    if relation.len() == 1 {
        let mut diagonal = relation[0].clone();
        for _ in 0..relation_degree {
            if crate::work_budget::exhaustion().is_some() {
                return Ok(None);
            }
            diagonal *= leading;
        }
        for index in 0..degree {
            matrix[index * degree + index] = diagonal.clone();
        }
        return Ok(crate::work_budget::exhaustion().is_none().then_some(matrix));
    }

    let product_len = degree.saturating_add(relation_degree);
    let mut product = reserved_row(product_len)?;
    product.resize(product_len, Real::zero());
    for column in 0..degree {
        for (power, coefficient) in relation.iter().enumerate() {
            product[column + power] = coefficient.clone();
        }
        for power in (degree..product_len).rev() {
            // Stop a cancelled or exhausted scope between elimination steps.
            if crate::work_budget::exhaustion().is_some() {
                return Ok(None);
            }
            let eliminand = product[power].clone();
            let shift = power - degree;
            if leading != &Real::one() {
                for coefficient in &mut product[..shift] {
                    *coefficient *= leading;
                }
            }
            for (source_power, coefficient) in source[..degree].iter().enumerate() {
                let index = shift + source_power;
                product[index] = leading * &product[index] - coefficient * &eliminand;
            }
            // This coefficient cancels algebraically by construction. Publish
            // the identity rather than asking the scalar DAG to rediscover it.
            product[power] = Real::zero();
        }
        for row in 0..degree {
            matrix[row * degree + column] = std::mem::replace(&mut product[row], Real::zero());
        }
    }
    Ok(Some(matrix))
}

/// Builds an exact fraction-free pseudo-remainder chain.
///
/// Each step multiplies the dividend by the divisor's leading coefficient
/// before cancelling its highest power, then retains the negated remainder.
/// The sequence establishes common factors up to nonzero scalar multiples.
/// Its coefficients retain the scale produced by these steps. A successful
/// report always contains a last nonzero polynomial. Two zero inputs give
/// [`UnivariateSubresultantChainError::BothPolynomialsZero`]. The report retains
/// every signed remainder. Fraction-free scaling can increase coefficient size
/// even when successive degrees decrease. A refused row or step list
/// returns [`UnivariateSubresultantChainError::StorageUnavailable`] without
/// publishing a prefix.
///
/// An active work scope is checked before validation and before returning
/// evidence. [`UnivariateSubresultantChainError::WorkDenied`] carries
/// the first denial. These polls do not charge work units.
pub fn subresultant_chain_univariate_polynomials(
    left: &[Real],
    right: &[Real],
    min_precision: i32,
) -> Result<UnivariateSubresultantChainReport, UnivariateSubresultantChainError> {
    let poll =
        || crate::work_budget::check_work().map_err(UnivariateSubresultantChainError::WorkDenied);
    poll()?;
    let result = signed_remainder_chain(left, right, min_precision);
    poll()?;
    result
}

/// Retain successive negated pseudo-remainders through the last nonzero divisor.
fn signed_remainder_chain(
    left: &[Real],
    right: &[Real],
    min_precision: i32,
) -> Result<UnivariateSubresultantChainReport, UnivariateSubresultantChainError> {
    if left.is_empty() || right.is_empty() {
        return Err(UnivariateSubresultantChainError::EmptyPolynomial);
    }

    let left = trim_coefficients(left, min_precision, |index| {
        UnivariateSubresultantChainError::UndecidedCoefficient {
            side: ResultantInputSide::Left,
            index,
        }
    })?;
    crate::work_budget::check_work().map_err(UnivariateSubresultantChainError::WorkDenied)?;
    let right = trim_coefficients(right, min_precision, |index| {
        UnivariateSubresultantChainError::UndecidedCoefficient {
            side: ResultantInputSide::Right,
            index,
        }
    })?;

    crate::work_budget::check_work().map_err(UnivariateSubresultantChainError::WorkDenied)?;
    if both_trimmed_polynomials_zero(&left, &right) {
        return Err(UnivariateSubresultantChainError::BothPolynomialsZero);
    }

    let mut previous = copy_row(&left)?;
    let mut current = copy_row(&right)?;
    if degree(&previous) < degree(&current) {
        std::mem::swap(&mut previous, &mut current);
    }

    let mut steps = Vec::new();
    while !is_zero_polynomial(&current, min_precision)
        .map_err(|index| UnivariateSubresultantChainError::UndecidedChainCoefficient { index })?
        && degree(&current) > 0
    {
        crate::work_budget::check_work().map_err(UnivariateSubresultantChainError::WorkDenied)?;
        let divisor_leading_coefficient = current[current.len() - 1].clone();
        let remainder = pseudo_remainder(&previous, &current, min_precision)?;
        crate::work_budget::check_work().map_err(UnivariateSubresultantChainError::WorkDenied)?;
        let zero_remainder = is_zero_polynomial(&remainder, min_precision).map_err(|index| {
            UnivariateSubresultantChainError::UndecidedChainCoefficient { index }
        })?;
        let mut signed_remainder = remainder;
        if zero_remainder {
            signed_remainder[0] = Real::zero();
            signed_remainder.truncate(1);
        } else {
            for value in &mut signed_remainder {
                *value = -value.clone();
            }
        }
        steps.try_reserve(1)?;
        crate::work_budget::check_work().map_err(UnivariateSubresultantChainError::WorkDenied)?;
        let remainder_degree = degree(&signed_remainder);
        steps.push(UnivariateSubresultantChainStep {
            dividend_degree: degree(&previous),
            divisor_degree: degree(&current),
            divisor_leading_coefficient,
            remainder: copy_row(&signed_remainder)?,
            remainder_degree,
            zero_remainder,
        });

        if zero_remainder {
            break;
        }
        previous = current;
        current = signed_remainder;
    }

    let last_nonzero = if is_zero_polynomial(&current, min_precision)
        .map_err(|index| UnivariateSubresultantChainError::UndecidedChainCoefficient { index })?
    {
        previous
    } else {
        current
    };
    let last_nonzero_degree = degree(&last_nonzero);

    Ok(UnivariateSubresultantChainReport {
        left_coefficients: left,
        right_coefficients: right,
        steps,
        last_nonzero,
        last_nonzero_degree,
        has_nonconstant_common_factor: last_nonzero_degree > 0,
    })
}

/// Classify polynomial pairs in input order using strict sign decisions.
///
/// A nonzero resultant certifies coprimality except for the empty
/// determinant of two zero polynomials. A zero determinant or two zero
/// inputs require a signed pseudo-remainder chain. These are polynomial
/// claims. The caller still owns span selection and geometric incidence.
///
/// Reserve all report slots before the first elimination. Poll the active
/// work scope at entry and after each pair, even for constant inputs.
/// Either batch failure returns no reports. A pair-local failure, including
/// a refused determinant or chain row, retains its position and cause
/// and allows later pairs to run. Inspect
/// [`UnivariateResultantScheduleReport::all_classified`] before using the
/// batch as a complete classification. An empty request succeeds unless
/// work is denied.
///
/// `min_precision` controls initial sign refinement. It does not bound
/// coefficient growth, scalar allocations or the sum of retained reports.
pub fn schedule_univariate_resultant_pairs(
    pairs: &[UnivariateResultantPairInput],
    min_precision: i32,
) -> Result<UnivariateResultantScheduleReport, UnivariateResultantScheduleError> {
    let poll =
        || crate::work_budget::check_work().map_err(UnivariateResultantScheduleError::WorkDenied);
    poll()?;
    let mut reports = reserved_row(pairs.len())
        .map_err(|_| UnivariateResultantScheduleError::StorageUnavailable)?;
    for pair in pairs {
        let outcome = schedule_one_resultant_pair(pair, min_precision);
        poll()?;
        reports.push(UnivariateResultantPairReport {
            pair_index: pair.pair_index,
            outcome,
        });
    }
    Ok(UnivariateResultantScheduleReport { pairs: reports })
}

/// Retain the trimmed inputs and signed scalar, with their stored degrees and the optional
/// determinant trace for two positive degrees.
fn resultant_report(
    left_coefficients: Vec<Real>,
    right_coefficients: Vec<Real>,
    resultant: Real,
    determinant: Option<BareissDeterminantReport>,
) -> UnivariateResultantReport {
    let left_degree = left_coefficients.len() - 1;
    let right_degree = right_coefficients.len() - 1;
    UnivariateResultantReport {
        left_coefficients,
        right_coefficients,
        left_degree,
        right_degree,
        sylvester_dimension: left_degree + right_degree,
        resultant,
        determinant,
    }
}

/// Keep each completed proof stage. A nonzero determinant certifies
/// coprimality except for two zero inputs. A nonconstant last nonzero
/// remainder certifies a shared factor.
fn schedule_one_resultant_pair(
    pair: &UnivariateResultantPairInput,
    min_precision: i32,
) -> UnivariateResultantPairOutcome {
    use UnivariateResultantPairOutcome as Outcome;
    let resultant = match resultant_univariate_polynomials(
        &pair.left_coefficients,
        &pair.right_coefficients,
        min_precision,
    ) {
        Ok(resultant) => resultant,
        Err(error) => return Outcome::ResultantError(error),
    };

    let resultant_sign = match resultant.resultant.certified_sign_until(min_precision) {
        CertifiedRealSign::Known { sign, .. } => sign,
        CertifiedRealSign::Unknown { .. } => {
            let Some(sign) =
                crate::policy_division::strict_sign_after_refinement_failure(&resultant.resultant)
            else {
                return Outcome::UndecidedResultantSign(resultant);
            };
            sign
        }
    };
    if !matches!(resultant_sign, RealSign::Zero)
        && !both_trimmed_polynomials_zero(
            &resultant.left_coefficients,
            &resultant.right_coefficients,
        )
    {
        return Outcome::CertifiedCoprime(resultant);
    }

    match subresultant_chain_univariate_polynomials(
        &pair.left_coefficients,
        &pair.right_coefficients,
        min_precision,
    ) {
        Ok(chain) if chain.has_nonconstant_common_factor => {
            Outcome::CertifiedCommonFactor { resultant, chain }
        }
        Ok(chain) => Outcome::ZeroWithoutFactor { resultant, chain },
        Err(error) => Outcome::SubresultantChainError { resultant, error },
    }
}

/// Scan descending powers with certified signs and return the original prefix through the
/// leading nonzero coefficient. Canonicalize an all-zero sequence to one zero and return the
/// blocking power if degree is undecidable.
#[inline]
fn trim_coefficients<E: From<TryReserveError>>(
    coefficients: &[Real],
    min_precision: i32,
    undecided: impl FnOnce(usize) -> E,
) -> Result<Vec<Real>, E> {
    let mut last_nonzero = None;
    for (index, coefficient) in coefficients.iter().enumerate().rev() {
        match coefficient.certified_sign_until(min_precision) {
            CertifiedRealSign::Known {
                sign: RealSign::Zero,
                ..
            } => {}
            CertifiedRealSign::Known { .. } => {
                last_nonzero = Some(index);
                break;
            }
            CertifiedRealSign::Unknown { .. } => {
                last_nonzero =
                    trim_coefficients_strict_fallback(coefficients, index, min_precision)
                        .map_err(undecided)?;
                break;
            }
        }
    }

    let Some(last_nonzero) = last_nonzero else {
        return Ok(array_row([Real::zero()])?);
    };
    Ok(copy_row(&coefficients[..=last_nonzero])?)
}

/// Return a borrowed prefix for a nonempty exact-rational input. Keep one zero slot for a
/// zero polynomial and report the side and power when a scanned coefficient lacks a rational
/// representation.
fn trim_exact_rational_coefficients(
    coefficients: &[Real],
    side: ResultantInputSide,
) -> Result<&[Real], UnivariateResultantError> {
    for (index, coefficient) in coefficients.iter().enumerate().rev() {
        let Some(coefficient) = coefficient.exact_rational_ref() else {
            return Err(UnivariateResultantError::UndecidedCoefficient { side, index });
        };
        if !coefficient.is_zero() {
            return Ok(&coefficients[..=index]);
        }
    }
    Ok(&coefficients[..1])
}

/// Resume at the unresolved highest power under strict sign classification. Stop at the first
/// proved nonzero or return the first power that still blocks the degree decision.
#[cold]
fn trim_coefficients_strict_fallback(
    coefficients: &[Real],
    start: usize,
    min_precision: i32,
) -> Result<Option<usize>, usize> {
    for (index, coefficient) in coefficients[..=start].iter().enumerate().rev() {
        match crate::policy_division::strict_sign_after_refinement(coefficient, min_precision) {
            Some(RealSign::Zero) => {}
            Some(RealSign::Negative | RealSign::Positive) => {
                return Ok(Some(index));
            }
            None => {
                return Err(index);
            }
        }
    }
    Ok(None)
}

/// Recognize the canonical one-coefficient zeros returned by certified trimming.
fn both_trimmed_polynomials_zero(left: &[Real], right: &[Real]) -> bool {
    matches!((left, right), ([a], [b]) if a.definitely_zero() && b.definitely_zero())
}

/// Cancel the current highest power by multiplying through by the divisor lead and
/// subtracting a shifted divisor multiple. The caller supplies a nonzero divisor of positive
/// degree. Certify each new leading power before continuing.
fn pseudo_remainder(
    dividend: &[Real],
    divisor: &[Real],
    min_precision: i32,
) -> Result<Vec<Real>, UnivariateSubresultantChainError> {
    let mut remainder = copy_row(dividend)?;
    let divisor_degree = degree(divisor);
    let divisor_leading = divisor[divisor_degree].clone();

    while degree(&remainder) >= divisor_degree
        && !is_zero_polynomial(&remainder, min_precision).map_err(|index| {
            UnivariateSubresultantChainError::UndecidedChainCoefficient { index }
        })?
    {
        crate::work_budget::check_work().map_err(UnivariateSubresultantChainError::WorkDenied)?;
        let remainder_degree = degree(&remainder);
        let shift = remainder_degree - divisor_degree;
        let remainder_leading = remainder[remainder_degree].clone();
        let mut next = reserved_row(remainder.len())?;
        next.extend(
            remainder
                .iter()
                .map(|coefficient| divisor_leading.clone() * coefficient.clone()),
        );
        for (index, coefficient) in divisor.iter().enumerate() {
            let target = index + shift;
            next[target] = next[target].clone() - remainder_leading.clone() * coefficient.clone();
        }
        remainder = trim_coefficients(&next, min_precision, |index| {
            UnivariateSubresultantChainError::UndecidedChainCoefficient { index }
        })?;
    }

    Ok(remainder)
}

/// Return the highest stored power, using zero for the single-coefficient zero sentinel.
fn degree(polynomial: &[Real]) -> usize {
    polynomial.len().saturating_sub(1)
}

/// Decide whether every coefficient is zero. One certified nonzero suffices in
/// any position. If only undecided and zero terms remain, return the index of
/// the first undecided coefficient in this polynomial.
#[inline]
pub(crate) fn is_zero_polynomial(polynomial: &[Real], min_precision: i32) -> Result<bool, usize> {
    for (index, coefficient) in polynomial.iter().enumerate() {
        match coefficient.certified_sign_until(min_precision) {
            CertifiedRealSign::Known {
                sign: RealSign::Zero,
                ..
            } => {}
            CertifiedRealSign::Known { .. } => return Ok(false),
            CertifiedRealSign::Unknown { .. } => {
                return is_zero_polynomial_strict_fallback(polynomial, index, min_precision);
            }
        }
    }
    Ok(true)
}

/// Search the remaining suffix for structural nonzero evidence, then use strict
/// sign decisions while retaining the earliest unresolved coefficient index.
#[cold]
fn is_zero_polynomial_strict_fallback(
    polynomial: &[Real],
    start: usize,
    min_precision: i32,
) -> Result<bool, usize> {
    // A nonzero structural fact anywhere already disproves polynomial zero.
    // Check from the leading end, where normalized polynomial callers retain
    // their degree witness, before spending effort on unresolved lower terms.
    // This is only a sufficient test; the full three-valued scan remains below.
    if polynomial[start..]
        .iter()
        .rev()
        .any(|coefficient| coefficient.zero_status() == ZeroKnowledge::NonZero)
    {
        return Ok(false);
    }
    let mut first_undecided = None;
    for (offset, coefficient) in polynomial[start..].iter().enumerate() {
        let index = start + offset;
        match crate::policy_division::strict_sign_after_refinement(coefficient, min_precision) {
            Some(RealSign::Zero) => {}
            Some(RealSign::Negative | RealSign::Positive) => return Ok(false),
            None => {
                first_undecided.get_or_insert(index);
            }
        }
    }
    // One known nonzero coefficient disproves polynomial zero even if an
    // earlier coefficient is unresolved. Otherwise retain the first blocker.
    match first_undecided {
        Some(index) => Err(index),
        None => Ok(true),
    }
}

/// Arrange shifted copies of two nonempty ascending-power inputs as descending-power
/// coefficient rows. Supplied lengths determine the nominal degrees, including zeros
/// deliberately retained after specialization.
/// Refusal of the table or any row drops the unfinished matrix.
pub(crate) fn sylvester_matrix(
    left: &[Real],
    right: &[Real],
) -> Result<Vec<Vec<Real>>, TryReserveError> {
    let left_degree = left.len() - 1;
    let right_degree = right.len() - 1;
    let dimension = left_degree + right_degree;
    let mut matrix = crate::curve_resultant::zero_grid(dimension, dimension)?;

    for row in 0..right_degree {
        for (degree, coefficient) in left.iter().enumerate() {
            matrix[row][row + left_degree - degree] = coefficient.clone();
        }
    }
    for row in 0..left_degree {
        for (degree, coefficient) in right.iter().enumerate() {
            matrix[right_degree + row][row + right_degree - degree] = coefficient.clone();
        }
    }

    Ok(matrix)
}

/// Raise an exact scalar to a nonnegative degree by squaring, including the
/// empty product used by the zero-dimensional Sylvester determinant.
pub(crate) fn real_pow(value: &Real, exponent: usize) -> Real {
    let mut result = Real::one();
    let mut base = value.clone();
    let mut remaining = exponent;
    while remaining > 0 {
        if remaining & 1 == 1 {
            result *= base.clone();
        }
        remaining >>= 1;
        if remaining > 0 {
            base = base.clone() * base;
        }
    }
    result
}

/// Determinant, pseudo-remainder, quotient-ring, and scheduling witnesses.
#[cfg(test)]
mod tests {
    use proptest::prelude::*;

    use super::*;

    /// Lift a signed integer to an exact scalar for matrix entries and polynomial
    /// coefficients.
    fn real(value: i64) -> Real {
        Real::from(value)
    }

    /// Build a logarithmic identity equal to zero whose strict sign remains unresolved at the
    /// fixture refinement bound.
    fn unresolved_zero_coefficient() -> Real {
        let value = (real(1) + real(2).sqrt().unwrap()).ln().unwrap() * real(2)
            - (real(3) + real(2) * real(2).sqrt().unwrap()).ln().unwrap();
        assert_eq!(
            crate::policy_division::strict_sign_after_refinement(&value, -64),
            None
        );
        value
    }

    /// Enumerate all four-term mixtures of zero, signed units and unresolved coefficients. A
    /// nonzero witness settles the polynomial and otherwise the earliest undecided index is
    /// preserved.
    #[test]
    fn polynomial_zero_truth_lets_nonzero_dominate_unknown() {
        let unknown = unresolved_zero_coefficient();
        for code in 0..256 {
            let mut digits = code;
            let mut polynomial = Vec::new();
            let mut first_unknown = None;
            let mut any_nonzero = false;
            for index in 0..4 {
                let digit = digits % 4;
                digits /= 4;
                polynomial.push(match digit {
                    0 => Real::zero(),
                    1 => {
                        any_nonzero = true;
                        Real::one()
                    }
                    2 => {
                        any_nonzero = true;
                        -Real::one()
                    }
                    _ => {
                        first_unknown.get_or_insert(index);
                        unknown.clone()
                    }
                });
            }
            let expected = if any_nonzero {
                Ok(false)
            } else if let Some(index) = first_unknown {
                Err(index)
            } else {
                Ok(true)
            };
            assert_eq!(
                is_zero_polynomial(&polynomial, -64),
                expected,
                "code {code}"
            );
        }
        assert_eq!(is_zero_polynomial(&[], -64), Ok(true));
    }

    /// Compare a monic polynomial with itself and with its unit shift, retaining an
    /// unresolved lower coefficient in both exact factor decisions.
    #[test]
    fn subresultant_chain_keeps_unknown_lower_coefficients() {
        let unknown = unresolved_zero_coefficient();
        let polynomial = [unknown, Real::one()];
        let self_chain = subresultant_chain_univariate_polynomials(&polynomial, &polynomial, -64)
            .expect("a known leading one makes the polynomial nonzero");
        assert_eq!(self_chain.last_nonzero_degree, 1);
        assert!(self_chain.has_nonconstant_common_factor);
        assert_eq!(self_chain.steps.len(), 1);
        assert!(self_chain.steps[0].zero_remainder);
        let shifted = [polynomial[0].clone() + Real::one(), Real::one()];
        let coprime = subresultant_chain_univariate_polynomials(&polynomial, &shifted, -64)
            .expect("a constant-one difference certifies coprimality");
        assert_eq!(coprime.last_nonzero_degree, 0);
        assert!(!coprime.has_nonconstant_common_factor);
    }

    /// Both linear inputs have certified leading ones. Their constant difference is
    /// unresolved only after pseudo-division, including when the inputs are exchanged.
    #[test]
    fn undecided_remainder_identifies_its_working_power() {
        let first = [unresolved_zero_coefficient() + Real::one(), Real::one()];
        let second = [Real::one(), Real::one()];
        for (left, right) in [(&first, &second), (&second, &first)] {
            let error = subresultant_chain_univariate_polynomials(left, right, -64).unwrap_err();
            assert_eq!(
                error,
                UnivariateSubresultantChainError::UndecidedChainCoefficient { index: 0 }
            );
        }
    }

    /// Require the original operand and power when the highest coefficient cannot be classified
    /// during input admission.
    #[test]
    fn subresultant_chain_still_rejects_unknown_leading_degree() {
        let polynomial = [Real::one(), unresolved_zero_coefficient()];
        let valid = [Real::one(), Real::one()];
        for (left, right, side) in [
            (&polynomial, &polynomial, ResultantInputSide::Left),
            (&valid, &polynomial, ResultantInputSide::Right),
        ] {
            assert_eq!(
                subresultant_chain_univariate_polynomials(left, right, -64).unwrap_err(),
                UnivariateSubresultantChainError::UndecidedCoefficient { side, index: 1 },
            );
        }
    }

    /// Check the three-dimensional determinant and its zero value for x−1 and x²−1.
    #[test]
    fn resultant_reports_common_linear_root_as_zero() {
        let report = resultant_univariate_polynomials(
            &[real(-1), real(1)],
            &[real(-1), real(0), real(1)],
            -64,
        )
        .unwrap();

        assert_eq!(report.left_degree, 1);
        assert_eq!(report.right_degree, 2);
        assert_eq!(report.sylvester_dimension, 3);
        assert_eq!(report.resultant, Real::zero());
        assert!(report.determinant.is_some());
    }

    /// Fix the signed order of the determinant for roots two and five.
    #[test]
    fn resultant_of_linear_polynomials_is_exact_difference() {
        let report =
            resultant_univariate_polynomials(&[real(-2), real(1)], &[real(-5), real(1)], -64)
                .unwrap();

        assert_eq!(report.resultant, real(-3));
    }

    /// Compare the rational value-only path with the signed determinant of two monic linear
    /// polynomials with distinct fractional constants.
    #[test]
    fn scalar_resultant_preserves_exact_fractional_scale() {
        let fraction = |numerator, denominator| {
            Real::from(Rational::fraction(numerator, denominator).unwrap())
        };
        let left = [fraction(1, 2), Real::one()];
        let right = [fraction(1, 3), Real::one()];
        let expected = resultant_univariate_polynomials(&left, &right, -64)
            .unwrap()
            .resultant;

        assert_eq!(
            resultant_exact_rational_polynomials_value(&left, &right, -64),
            Ok(expected)
        );
    }

    /// Compare value-only integer elimination with the full Sylvester report at the matrix-
    /// size dispatch boundary.
    #[test]
    fn scalar_integer_resultant_matches_full_report_at_binary_dimension_limit() {
        let mut degree_nine = vec![Real::zero(); 10];
        degree_nine[0] = real(-2);
        degree_nine[9] = Real::one();
        let linear = [real(-3), Real::one()];
        let expected = resultant_univariate_polynomials(&degree_nine, &linear, -64)
            .unwrap()
            .resultant;

        assert_eq!(
            resultant_exact_rational_polynomials_value(&degree_nine, &linear, -64),
            Ok(expected)
        );
    }

    /// Evaluate the polynomial reconstructed in a quotient ring at integer nodes and cross-
    /// multiply against independent scalar Sylvester samples to test a shared scale.
    #[test]
    fn quotient_ring_samples_match_sylvester_resultants_up_to_one_scale() {
        let source = [real(2), real(-3), Real::zero(), real(2)];
        let numerator = [real(1), real(2), real(3)];
        let denominator = [real(2), real(-1)];
        let quotient_samples =
            quotient_ring_resultant_samples(&source, &numerator, &denominator).unwrap();
        let quotient_polynomial =
            quotient_ring_resultant_polynomial(&source, &numerator, &denominator)
                .unwrap()
                .unwrap();
        let polynomial_samples = (0..source.len())
            .map(|sample| {
                let image = real(i64::try_from(sample).unwrap());
                quotient_polynomial
                    .iter()
                    .rev()
                    .fold(Real::zero(), |value, coefficient| {
                        value * image.clone() + coefficient.clone()
                    })
            })
            .collect::<Vec<_>>();
        assert_eq!(polynomial_samples, quotient_samples);
        let sylvester_samples = (0..source.len())
            .map(|sample| {
                let image = real(i64::try_from(sample).unwrap());
                let mut relation = numerator.to_vec();
                for (coefficient, denominator_coefficient) in relation.iter_mut().zip(&denominator)
                {
                    *coefficient =
                        coefficient.clone() - denominator_coefficient.clone() * image.clone();
                }
                resultant_univariate_polynomials(&source, &relation, -64)
                    .unwrap()
                    .resultant
            })
            .collect::<Vec<_>>();
        let pivot = quotient_samples
            .iter()
            .zip(&sylvester_samples)
            .position(|(quotient, sylvester)| {
                quotient != &Real::zero() && sylvester != &Real::zero()
            })
            .unwrap();

        for (quotient, sylvester) in quotient_samples.iter().zip(&sylvester_samples) {
            assert_eq!(
                quotient.clone() * sylvester_samples[pivot].clone(),
                sylvester.clone() * quotient_samples[pivot].clone()
            );
        }
    }

    /// Check that a scalar relation produces a diagonal matrix with the common leading-
    /// coefficient power used for padded reduction.
    #[test]
    fn constant_quotient_relation_retains_padded_pseudo_scale() {
        let source = [2, -3, 0, 2].map(BigInt::from);
        let relation = [BigInt::from(3)];

        assert_eq!(
            pseudo_quotient_multiplication_matrix(&source, &relation, 2).unwrap(),
            Some(vec![
                BigInt::from(12),
                BigInt::zero(),
                BigInt::zero(),
                BigInt::zero(),
                BigInt::from(12),
                BigInt::zero(),
                BigInt::zero(),
                BigInt::zero(),
                BigInt::from(12),
            ])
        );
    }

    /// Modulo 2x²−1, multiplication by 8 with relation degree one has
    /// diagonal 16. Explicit trailing zeroes cannot change its five-bit cost.
    #[test]
    fn constant_column_obeys_the_same_bit_limit_as_a_padded_row() {
        use crate::work_budget::{WorkKind, with_coefficient_bit_limit};
        let source = [-1, 0, 2].map(BigInt::from);
        let padded = [8, 0].map(BigInt::from);
        for relation in [&padded[..1], &padded[..]] {
            let run = || pseudo_quotient_multiplication_matrix(&source, relation, 1).unwrap();
            let stopped = with_coefficient_bit_limit(4, || assert_eq!(run(), None));
            let denial = stopped.result.unwrap_err();
            assert_eq!(denial.kind(), WorkKind::CoefficientGrowth);
            assert_eq!(
                (denial.limit(), denial.used(), denial.requested()),
                (4, 0, 5)
            );
            assert_eq!(
                with_coefficient_bit_limit(5, run).result.unwrap().unwrap(),
                [16, 0, 0, 16].map(BigInt::from)
            );
        }
    }

    /// Inspect internal results before the budget wrapper discards them.
    /// Neither elimination nor a constant relation may publish after cancellation.
    #[test]
    fn cancelled_samples_and_norms_retain_no_value() {
        use crate::work_budget::{
            CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
        };
        let source = [-1, 0, 2].map(Real::from);
        let one = [Real::one()];
        let token = CancellationToken::new();
        let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            token.cancel();
            for right in [&one[..], &source[..]] {
                let Err(UnivariateResultantError::WorkDenied(denial)) =
                    resultant_exact_rational_polynomials_value(&source, right, -64)
                else {
                    panic!("sample escaped cancellation")
                };
                assert_eq!(denial.kind(), WorkKind::Cancellation);
                assert_eq!(
                    UnivariateResultantError::from(BareissError::WorkDenied(denial)),
                    UnivariateResultantError::WorkDenied(denial)
                );
            }
            assert_eq!(
                determinant_integer_bareiss_flat(&mut [BigInt::one()], 1),
                None
            );
            assert_eq!(
                pseudo_quotient_multiplication_matrix_real(&source, &one, 0).unwrap(),
                None
            );
            assert_eq!(
                pseudo_quotient_multiplication_matrix(
                    &[BigInt::one(), BigInt::one()],
                    &[BigInt::one()],
                    0
                )
                .unwrap(),
                None
            );
            assert_eq!(
                determinant_polynomial_matrix_real(&[one.to_vec()], 1).unwrap(),
                None
            );
        });
        assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert_eq!(
            resultant_exact_rational_polynomials_value(&source, &one, -64).unwrap(),
            Real::one()
        );
        assert_eq!(
            determinant_polynomial_matrix_real(&[one.to_vec()], 1)
                .unwrap()
                .unwrap(),
            one
        );
    }

    /// Compare in-place integer elimination with determinant reports and check the empty
    /// square and invalid storage cases.
    #[test]
    fn flat_integer_bareiss_matches_reported_determinants() {
        let cases = [
            (0, vec![]),
            (1, vec![5]),
            (2, vec![0, 2, 3, 4]),
            (2, vec![1, 2, 2, 4]),
            (3, vec![2, -1, 3, 4, 0, 1, -2, 5, 2]),
        ];
        for (dimension, entries) in cases {
            let mut flat = entries
                .iter()
                .copied()
                .map(BigInt::from)
                .collect::<Vec<_>>();
            let matrix = entries
                .chunks(dimension.max(1))
                .map(|row| row.iter().copied().map(real).collect::<Vec<_>>())
                .collect::<Vec<_>>();
            let expected = determinant_bareiss(&matrix, -64).unwrap().determinant;

            assert_eq!(
                determinant_integer_bareiss_flat(&mut flat, dimension)
                    .map(Rational::from_bigint)
                    .map(Real::from),
                Some(expected)
            );
        }
        let mut wrong_size = vec![BigInt::one()];
        assert_eq!(determinant_integer_bareiss_flat(&mut wrong_size, 2), None);
    }

    /// Require a typed failure for a missing input and a zero determinant for an explicit
    /// zero against x−3.
    #[test]
    fn resultant_validates_empty_and_zero_polynomials() {
        assert_eq!(
            resultant_univariate_polynomials(&[], &[real(1)], -64).unwrap_err(),
            UnivariateResultantError::EmptyPolynomial
        );

        let report =
            resultant_univariate_polynomials(&[Real::zero()], &[real(-3), real(1)], -64).unwrap();
        assert_eq!(report.left_degree, 0);
        assert_eq!(report.resultant, Real::zero());
        assert!(report.determinant.is_none());
    }

    /// Distinguish a tiny positive leading term, a proved zero tail, and an unresolved
    /// leading degree during input trimming.
    #[test]
    fn resultant_trimming_uses_strict_exact_signs_without_guessing() {
        let positive = crate::test_support::exact_normal_positive();
        let report =
            resultant_univariate_polynomials(&[real(1), positive], &[real(2)], -64).unwrap();
        assert_eq!(report.left_degree, 1);
        assert_eq!(report.resultant, real(2));

        let normalized_zero =
            real(2).powi_i64(-3000).unwrap() - crate::test_support::exact_normal_positive();
        let report = resultant_univariate_polynomials(
            &[real(-1), real(1), normalized_zero],
            &[real(-2), real(1)],
            -64,
        )
        .unwrap();
        assert_eq!(report.left_degree, 1);
        assert_eq!(report.resultant, real(-1));

        assert_eq!(
            resultant_univariate_polynomials(
                &[real(-1), real(1), crate::test_support::terminal_zero()],
                &[real(-2), real(1)],
                -64,
            )
            .unwrap_err(),
            UnivariateResultantError::UndecidedCoefficient {
                side: ResultantInputSide::Left,
                index: 2,
            }
        );
    }

    /// Check strict normalization before pseudo-division, distinguish close algebraic roots
    /// by an exact resultant, and preserve an unresolved sign.
    #[test]
    fn subresultant_and_scheduler_complete_strict_exact_boundaries() {
        let normalized_zero =
            real(2).powi_i64(-3000).unwrap() - crate::test_support::exact_normal_positive();
        let chain = subresultant_chain_univariate_polynomials(
            &[real(-1), real(1)],
            &[real(-1) + normalized_zero, real(1)],
            -64,
        )
        .unwrap();
        assert!(chain.has_nonconstant_common_factor);
        assert!(chain.steps.last().is_some_and(|step| step.zero_remainder));

        let root = real(2).sqrt().unwrap();
        let shifted = root.clone() + crate::test_support::exact_normal_positive();
        let pair = UnivariateResultantPairInput {
            pair_index: 0,
            left_coefficients: vec![-root.clone(), real(1)],
            right_coefficients: vec![-shifted, real(1)],
        };
        let resultant = resultant_univariate_polynomials(
            &pair.left_coefficients,
            &pair.right_coefficients,
            -64,
        )
        .unwrap();
        assert_eq!(
            resultant.resultant.exact_rational_normal_form(),
            (-real(2).powi_i64(-3000).unwrap()).exact_rational(),
        );
        let report = schedule_univariate_resultant_pairs(&[pair], -64).unwrap();
        assert!(
            matches!(
                &report.pairs[0].outcome,
                UnivariateResultantPairOutcome::CertifiedCoprime(_)
            ),
            "unexpected pair outcome"
        );

        let unsupported_shifted = root.clone() + crate::test_support::terminal_zero();
        let report = schedule_univariate_resultant_pairs(
            &[UnivariateResultantPairInput {
                pair_index: 1,
                left_coefficients: vec![-root, real(1)],
                right_coefficients: vec![-unsupported_shifted, real(1)],
            }],
            -64,
        )
        .unwrap();
        assert!(
            matches!(
                &report.pairs[0].outcome,
                UnivariateResultantPairOutcome::UndecidedResultantSign(_)
            ),
            "unexpected pair outcome"
        );
    }

    /// Check the constant resultant for x⁶⁴−1 and 2 against 64 exact multiplications.
    #[test]
    fn constant_resultant_uses_exact_binary_power_for_high_degree() {
        let mut polynomial = vec![Real::zero(); 65];
        polynomial[0] = real(-1);
        polynomial[64] = Real::one();
        let report = resultant_univariate_polynomials(&polynomial, &[real(2)], -64).unwrap();
        let expected = (0..64).fold(Real::one(), |value, _| value * real(2));

        assert_eq!(report.resultant, expected);
        assert_eq!(report.left_degree, 64);
        assert!(report.determinant.is_none());
    }

    /// Require a positive-degree final member and the recorded terminating zero remainder for
    /// a shared linear factor.
    #[test]
    fn subresultant_chain_reports_common_factor() {
        let report = subresultant_chain_univariate_polynomials(
            &[real(2), real(-3), real(1)],
            &[real(-1), real(1)],
            -64,
        )
        .unwrap();

        assert!(report.has_nonconstant_common_factor);
        assert_eq!(report.last_nonzero_degree, 1);
        assert_eq!(report.last_nonzero, vec![real(-1), real(1)]);
        assert!(report.steps.last().unwrap().zero_remainder);
    }

    /// Check the signed constant last member from two monic lines with distinct roots.
    #[test]
    fn subresultant_chain_reports_coprime_linear_inputs() {
        let report = subresultant_chain_univariate_polynomials(
            &[real(-2), real(1)],
            &[real(-5), real(1)],
            -64,
        )
        .unwrap();

        assert!(!report.has_nonconstant_common_factor);
        assert_eq!(report.last_nonzero_degree, 0);
        assert_eq!(report.last_nonzero, vec![real(-3)]);
    }

    /// Check pair identities, outcome counts, and failure evidence for one coprime pair, one
    /// common factor, and a missing polynomial.
    #[test]
    fn resultant_schedule_classifies_coprime_common_and_bad_pairs() {
        let report = schedule_univariate_resultant_pairs(
            &[
                UnivariateResultantPairInput {
                    pair_index: 10,
                    left_coefficients: vec![real(-1), real(1)],
                    right_coefficients: vec![real(-2), real(1)],
                },
                UnivariateResultantPairInput {
                    pair_index: 11,
                    left_coefficients: vec![real(-1), real(1)],
                    right_coefficients: vec![real(-1), Real::zero(), Real::one()],
                },
                UnivariateResultantPairInput {
                    pair_index: 12,
                    left_coefficients: Vec::new(),
                    right_coefficients: vec![real(1)],
                },
            ],
            -64,
        )
        .unwrap();

        assert_eq!(report.pairs.len(), 3);
        assert_eq!(report.certified_coprime_pairs(), 1);
        assert_eq!(report.certified_common_factor_pairs(), 1);
        assert_eq!(report.unresolved_pairs(), 1);
        assert_eq!(report.pairs[0].pair_index, 10);
        assert!(
            matches!(
                &report.pairs[0].outcome,
                UnivariateResultantPairOutcome::CertifiedCoprime(_)
            ),
            "unexpected pair outcome"
        );
        assert!(
            matches!(
                &report.pairs[1].outcome,
                UnivariateResultantPairOutcome::CertifiedCommonFactor { .. }
            ),
            "unexpected pair outcome"
        );
        assert!(
            matches!(
                &report.pairs[2].outcome,
                UnivariateResultantPairOutcome::ResultantError(
                    UnivariateResultantError::EmptyPolynomial
                )
            ),
            "unexpected pair outcome"
        );
        let UnivariateResultantPairOutcome::CertifiedCommonFactor { chain, .. } =
            &report.pairs[1].outcome
        else {
            panic!("missing chain")
        };
        assert_eq!(chain.last_nonzero, vec![real(-1), real(1)]);
    }

    proptest! {
        /// Compare signed scalar-only rational elimination with the full exact determinant
        /// across generated coefficient sequences.
        #[test]
        fn generated_exact_rational_scalar_resultants_match_full_reports(
            left in prop::collection::vec((-4_i16..=4, 1_u16..=11), 1..=4),
            right in prop::collection::vec((-4_i16..=4, 1_u16..=11), 1..=4),
        ) {
            let left = left
                .into_iter()
                .map(|(numerator, denominator)| Real::from(Rational::fraction(i64::from(numerator), u64::from(denominator)).unwrap()))
                .collect::<Vec<_>>();
            let right = right
                .into_iter()
                .map(|(numerator, denominator)| Real::from(Rational::fraction(i64::from(numerator), u64::from(denominator)).unwrap()))
                .collect::<Vec<_>>();
            let expected = resultant_univariate_polynomials(&left, &right, -64)
                .unwrap()
                .resultant;

            prop_assert!(
                resultant_exact_rational_polynomials_value(&left, &right, -64) == Ok(expected)
            );
        }

        /// Compare each generated 4×4 integer determinant with the exact real Bareiss report
        /// on the same matrix.
        #[test]
        fn generated_flat_integer_bareiss_matches_reported_four_by_four(
            entries in prop::collection::vec(-8_i16..=8, 16),
        ) {
            let mut flat = entries
                .iter()
                .copied()
                .map(|value| BigInt::from(i64::from(value)))
                .collect::<Vec<_>>();
            let matrix = entries
                .as_chunks::<4>()
                .0
                .iter()
                .map(|row| {
                    row.iter()
                        .copied()
                        .map(|value| real(i64::from(value)))
                        .collect::<Vec<_>>()
                })
                .collect::<Vec<_>>();
            let expected = determinant_bareiss(&matrix, -64).unwrap().determinant;

            prop_assert_eq!(
                determinant_integer_bareiss_flat(&mut flat, 4)
                    .map(Rational::from_bigint)
                    .map(Real::from),
                Some(expected)
            );
        }

        /// For monic cubics, compare quotient-ring samples with independent specializations
        /// of the linear parameter relation up to a common scale.
        #[test]
        fn generated_monic_quotient_ring_samples_match_sylvester_up_to_scale(
            source_constant in -4_i16..=4,
            source_linear in -4_i16..=4,
            source_quadratic in -4_i16..=4,
            numerator_constant in -4_i16..=4,
            numerator_linear in -4_i16..=4,
            numerator_quadratic in 1_i16..=4,
            denominator_linear in -4_i16..=4,
        ) {
            let source = [
                real(i64::from(source_constant)),
                real(i64::from(source_linear)),
                real(i64::from(source_quadratic)),
                Real::one(),
            ];
            let numerator = [
                real(i64::from(numerator_constant)),
                real(i64::from(numerator_linear)),
                real(i64::from(numerator_quadratic)),
            ];
            let denominator = [Real::one(), real(i64::from(denominator_linear))];
            let samples =
                quotient_ring_resultant_samples(&source, &numerator, &denominator).unwrap();
            let polynomial =
                quotient_ring_resultant_polynomial(&source, &numerator, &denominator).unwrap().unwrap();
            let polynomial_samples = (0..source.len())
                .map(|sample| {
                    let image = real(i64::try_from(sample).unwrap());
                    polynomial
                        .iter()
                        .rev()
                        .fold(Real::zero(), |value, coefficient| {
                            value * image.clone() + coefficient.clone()
                        })
                })
                .collect::<Vec<_>>();
            prop_assert_eq!(&polynomial_samples, &samples);

            let sylvester_samples = (0..source.len())
                .map(|sample| {
                    let image = real(i64::try_from(sample).unwrap());
                    let mut relation = numerator.to_vec();
                    for (coefficient, denominator_coefficient) in
                        relation.iter_mut().zip(&denominator)
                    {
                        *coefficient =
                            coefficient.clone() - denominator_coefficient.clone() * image.clone();
                    }
                    resultant_univariate_polynomials(&source, &relation, -64)
                        .unwrap()
                        .resultant
                })
                .collect::<Vec<_>>();
            let pivot = samples
                .iter()
                .zip(&sylvester_samples)
                .position(|(quotient, sylvester)| {
                    quotient != &Real::zero() && sylvester != &Real::zero()
                });

            if let Some(pivot) = pivot {
                for (quotient, sylvester) in samples.iter().zip(&sylvester_samples) {
                    prop_assert_eq!(
                        quotient.clone() * sylvester_samples[pivot].clone(),
                        sylvester.clone() * samples[pivot].clone()
                    );
                }
            } else {
                prop_assert!(samples.iter().all(|sample| sample == &Real::zero()));
                prop_assert!(
                    sylvester_samples
                        .iter()
                        .all(|sample| sample == &Real::zero())
                );
            }
        }

        /// Check the sign and value of the resultant against the difference of generated
        /// roots.
        #[test]
        fn generated_linear_resultants_match_root_difference(
            left_root in -64_i16..=64,
            right_root in -64_i16..=64,
        ) {
            let left_root = i64::from(left_root);
            let right_root = i64::from(right_root);
            let report = resultant_univariate_polynomials(
                &[real(-left_root), real(1)],
                &[real(-right_root), real(1)],
                -64,
            ).unwrap();

            prop_assert_eq!(report.resultant, real(left_root - right_root));
        }

        /// Generate pairs sharing a linear factor and require a vanishing exact determinant.
        #[test]
        fn generated_common_linear_factor_resultant_is_zero(
            shared_root in -32_i16..=32,
            other_root in -32_i16..=32,
        ) {
            let shared_root = i64::from(shared_root);
            let other_root = i64::from(other_root);
            let quadratic = vec![
                real(shared_root * other_root),
                real(-(shared_root + other_root)),
                real(1),
            ];
            let report = resultant_univariate_polynomials(
                &[real(-shared_root), real(1)],
                &quadratic,
                -64,
            ).unwrap();

            prop_assert_eq!(report.resultant, Real::zero());
        }

        /// Pair a linear factor with a quadratic multiple and require a degree-one final
        /// member.
        #[test]
        fn generated_subresultant_chain_detects_common_linear_factor(
            shared_root in -32_i16..=32,
            other_root in -32_i16..=32,
        ) {
            let shared_root = i64::from(shared_root);
            let other_root = i64::from(other_root);
            let quadratic = vec![
                real(shared_root * other_root),
                real(-(shared_root + other_root)),
                real(1),
            ];
            let report = subresultant_chain_univariate_polynomials(
                &quadratic,
                &[real(-shared_root), real(1)],
                -64,
            ).unwrap();

            prop_assert!(report.has_nonconstant_common_factor);
            prop_assert_eq!(report.last_nonzero_degree, 1);
        }

        /// Use equality of two generated integer roots as the independent expected batch
        /// classification.
        #[test]
        fn generated_resultant_schedule_classifies_linear_pairs(
            left_root in -32_i16..=32,
            right_root in -32_i16..=32,
        ) {
            let left_root = i64::from(left_root);
            let right_root = i64::from(right_root);
            let report = schedule_univariate_resultant_pairs(
                &[UnivariateResultantPairInput {
                    pair_index: 0,
                    left_coefficients: vec![real(-left_root), real(1)],
                    right_coefficients: vec![real(-right_root), real(1)],
                }],
                -64,
            ).unwrap();

            if left_root == right_root {
                prop_assert!(matches!(&report.pairs[0].outcome, UnivariateResultantPairOutcome::CertifiedCommonFactor { .. }), "unexpected pair outcome");
                prop_assert_eq!(report.certified_common_factor_pairs(), 1);
            } else {
                prop_assert!(matches!(&report.pairs[0].outcome, UnivariateResultantPairOutcome::CertifiedCoprime(_)), "unexpected pair outcome");
                prop_assert_eq!(report.certified_coprime_pairs(), 1);
            }
            prop_assert!(report.all_classified());
        }
    }
}
