//! Exact polynomial elimination for curve intersection and parameter recovery.
//!
//! The bivariate routines project two equations onto a retained parameter,
//! recover rational lifts from cofactors, and extract common factors by exact
//! division. The tensor routines eliminate a selected variable under polynomial
//! constraints. Reports carry the axis order and distinguish construction from
//! degree limits, undecided predicates, and failed arithmetic.
//!
//! A resultant describes the projected polynomial system. To establish a curve
//! intersection, recover a compatible real parameter pair and check the source
//! coordinates, original denominator guards, and both parameter domains.

use std::collections::TryReserveError;

use hyperreal::{CertifiedRealSign, Rational, Real, RealSign};

use crate::bareiss::{BareissError, determinant_bareiss, determinant_integer_polynomial_matrix};
use crate::classification::{Classification, UncertaintyReason};
use crate::curve_substitution::RationalParametricCurve2;
use crate::integer_interpolation::{array_row, collect_row, primitive_gcd_rows, reserved_row};
use crate::resultant::{
    UnivariateResultantError, is_zero_polynomial, real_pow,
    resultant_exact_rational_polynomials_value, resultant_univariate_polynomials, sylvester_matrix,
};
use crate::root_isolation::{
    SturmError, UnivariateSturmPoint, UnivariateSturmSequence, gcd_for_proof,
    polynomial_div_rem_borrowed_divisor,
};

/// Recover rational maps or primitive implicit factors and certify their residuals.
mod component;
/// Recover power coefficients at the original scale on fiber and tensor grids.
mod interpolation;
pub(crate) use component::primitive_common_fiber_component;
use component::{
    common_fiber_component_report_from_coefficients, component_failure, divide_rational_component,
    remove_linear_content,
};
/// Extend a reserved Newton basis for the dense tensor grid.
pub(crate) use interpolation::multiply_by_linear_factor;
use interpolation::{
    InterpolationFailure, check_grid_work, constrained_minor_status, grid_rows,
    interpolate_parameter_values, interpolate_rectangular_tensor_cube,
    interpolate_rectangular_tensor_grid, interpolate_samples, interpolate_samples_untrimmed,
    system_minor_status, trivariate_interpolation_status,
};

/// Selects which curve parameter remains after exact elimination.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CurveResultantParameter {
    /// Retain the first curve's parameter.
    First,
    /// Retain the second curve's parameter.
    Second,
}

/// Power-basis representation of a 2D polynomial parametric curve.
///
/// Coefficients are stored in ascending power order. For example,
/// `x_coefficients = [1, 2, 3]` means `x(t) = 1 + 2*t + 3*t^2`.
#[derive(Clone, Debug, PartialEq)]
pub struct PolynomialParametricCurve2 {
    /// Power-basis coefficients for the x-coordinate.
    pub x_coefficients: Vec<Real>,
    /// Power-basis coefficients for the y-coordinate.
    pub y_coefficients: Vec<Real>,
}

impl PolynomialParametricCurve2 {
    /// Store both power-basis sequences as supplied. Intersection admission
    /// requires a nonempty sequence for each coordinate, including constant zero.
    pub const fn new(x_coefficients: Vec<Real>, y_coefficients: Vec<Real>) -> Self {
        Self {
            x_coefficients,
            y_coefficients,
        }
    }
}

/// Exact polynomial in two parameters.
///
/// `coefficients[first_power][second_power]` multiplies
/// `first_parameter^first_power * second_parameter^second_power`. Rows may be
/// ragged; omitted coefficients are zero.
#[derive(Clone, Debug, PartialEq)]
pub struct BivariatePolynomial {
    /// Coefficient grid in ascending powers of both parameters.
    pub coefficients: Vec<Vec<Real>>,
}

impl BivariatePolynomial {
    /// Constructs a bivariate polynomial from its ascending-power grid.
    pub const fn new(coefficients: Vec<Vec<Real>>) -> Self {
        Self { coefficients }
    }

    /// Copy each row without padding or removing high zeros.
    /// A refused table or row drops the entire partial copy.
    pub(crate) fn copy_coefficients(&self) -> Result<Vec<Vec<Real>>, TryReserveError> {
        let mut rows = reserved_row(self.coefficients.len())?;
        for row in &self.coefficients {
            rows.push(crate::root_isolation::copy_row(row)?);
        }
        Ok(rows)
    }

    /// Recover an exact quotient over the coefficient field under STRICT.
    ///
    /// Use lexicographic long division on ragged ascending rows.
    /// Certify a shared leading reciprocal, trying ordinary inversion
    /// before a strict nonzero proof. Each leading term cancels by
    /// construction. Certify the entire remainder before publication.
    /// A nonzero divisor of zero gives the canonical zero polynomial.
    /// A nonzero remainder, zero divisor or uncertified inverse gives
    /// `Predicate`. A refused coefficient row gives `StorageUnavailable`.
    /// An exhausted work scope takes precedence. No partial quotient
    /// escapes. Use [`Self::certify_multiple_of`] to avoid storing a quotient
    /// when only the identity is needed.
    pub fn exact_quotient(&self, divisor: &Self) -> Classification<Self> {
        division_evidence(|| divide_bivariate_for_proof(self, divisor))
    }

    /// Prove that this polynomial is a multiple of a nonzero divisor
    /// under STRICT, without storing the quotient. A proof lets a caller
    /// certify zero on every selected branch of the divisor.
    ///
    /// A zero divisor, unresolved inverse or failed division gives
    /// `Predicate`. This gives no sign at a particular root. Unavailable
    /// coefficient rows give `StorageUnavailable`. An exhausted scope
    /// gives `BudgetExhausted`. Scalar allocations are separate.
    pub fn certify_multiple_of(&self, divisor: &Self) -> Classification<()> {
        division_evidence(|| {
            divide_bivariate_into(self, divisor, None).map(|proved| proved.then_some(()))
        })
    }

    /// Substitutes independent affine maps into both parameter axes.
    ///
    /// Returns `P(first_scale*x + first_offset, second_scale*y + second_offset)`
    /// without normalizing the result. Negative and zero scales,
    /// ragged rows, and arbitrary exact `Real` coefficients are supported;
    /// this arithmetic operation needs no degree or sign decisions.
    ///
    /// Two univariate Horner passes avoid constructing an outer-product grid
    /// for every monomial. For an m-by-n grid this takes O(m*n*(m+n)) scalar
    /// operations and O(m*n) temporary coefficient slots for positive
    /// dimensions. Trim only structurally zero row tails and trailing
    /// empty rows. A refused table, column or Horner row discards the
    /// entire pullback. Scalar values may allocate separately.
    pub fn substitute_affine(
        &self,
        first_scale: &Real,
        first_offset: &Real,
        second_scale: &Real,
        second_offset: &Real,
    ) -> Result<Self, TryReserveError> {
        let mut rows = reserved_row(self.coefficients.len())?;
        for row in &self.coefficients {
            rows.push(polynomial_affine_substitution(
                row,
                second_scale,
                second_offset,
            )?);
        }
        let width = rows.iter().map(Vec::len).max().unwrap_or(0);
        let mut coefficients = zero_grid(rows.len(), width)?;
        let columns = (0..width).map(|second_power| {
            collect_row(
                rows.iter()
                    .map(|row| row.get(second_power).cloned().unwrap_or_else(Real::zero)),
            )
        });
        for (second_power, column) in columns.enumerate() {
            for (first_power, value) in
                polynomial_affine_substitution(&column?, first_scale, first_offset)?
                    .into_iter()
                    .enumerate()
            {
                coefficients[first_power][second_power] = value;
            }
        }
        for row in &mut coefficients {
            while row.last().is_some_and(Real::definitely_zero) {
                row.pop();
            }
        }
        while coefficients.last().is_some_and(Vec::is_empty) {
            coefficients.pop();
        }
        Ok(Self::new(coefficients))
    }
}

/// Expand P(scale·x + offset) in ascending powers by Horner composition. An empty input
/// stays empty. A structurally zero scale evaluates the constant image.
/// Identity preserves padding. Reserve the output before computing any terms.
fn polynomial_affine_substitution(
    coefficients: &[Real],
    scale: &Real,
    offset: &Real,
) -> Result<Vec<Real>, TryReserveError> {
    let Some(leading) = coefficients.last() else {
        return Ok(Vec::new());
    };
    if scale.definitely_zero() {
        let mut row = reserved_row(1)?;
        row.push(Real::eval_poly(coefficients, offset));
        return Ok(row);
    }
    if scale.definitely_one() && offset.definitely_zero() {
        return crate::root_isolation::copy_row(coefficients);
    }
    let mut result = reserved_row(coefficients.len())?;
    result.push(leading.clone());
    for coefficient in coefficients[..coefficients.len() - 1].iter().rev() {
        let length = result.len();
        result.push(&result[length - 1] * scale);
        for index in (1..length).rev() {
            result[index] = Real::mul_add(&result[index], offset, &(&result[index - 1] * scale));
        }
        result[0] = Real::mul_add(&result[0], offset, coefficient);
    }
    Ok(result)
}

/// Exact polynomial in three parameters.
///
/// `coefficients[first_power][second_power][third_power]` multiplies the
/// corresponding ascending powers. Rows and columns may be ragged; omitted
/// coefficients are zero.
#[derive(Clone, Debug, PartialEq)]
pub struct TrivariatePolynomial {
    /// Coefficient tensor in ascending powers of all three parameters.
    pub coefficients: Vec<Vec<Vec<Real>>>,
}

/// Exact polynomial in four parameters.
///
/// `coefficients[first_power][second_power][third_power][fourth_power]`
/// multiplies the corresponding ascending powers.  The fourth axis is the
/// constrained fiber axis used by the bounded resultant helpers below; the
/// first three axes remain as one exact [`TrivariatePolynomial`].
#[derive(Clone, Debug, PartialEq)]
pub struct QuadrivariatePolynomial {
    /// Coefficient tensor in ascending powers of all four parameters.
    pub coefficients: Vec<Vec<Vec<Vec<Real>>>>,
}

impl QuadrivariatePolynomial {
    /// Constructs a quadrivariate polynomial from its ascending-power tensor.
    pub const fn new(coefficients: Vec<Vec<Vec<Vec<Real>>>>) -> Self {
        Self { coefficients }
    }
}

impl TrivariatePolynomial {
    /// Constructs a trivariate polynomial from its ascending-power tensor.
    pub const fn new(coefficients: Vec<Vec<Vec<Real>>>) -> Self {
        Self { coefficients }
    }
}

/// Selects one axis of a [`TrivariatePolynomial`].
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TrivariatePolynomialAxis {
    /// The first tensor index.
    First,
    /// The second tensor index.
    Second,
    /// The third tensor index.
    Third,
}

impl TrivariatePolynomialAxis {
    /// Return the zero-based coefficient-tensor dimension selected by this axis.
    const fn index(self) -> usize {
        match self {
            Self::First => 0,
            Self::Second => 1,
            Self::Third => 2,
        }
    }
}

/// Outcome of projecting a tensor along an axis constrained by a univariate
/// polynomial. Selecting a particular real root requires downstream evidence.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum TrivariateConstraintResultantStatus {
    /// The projected polynomial in the remaining axes was constructed exactly.
    Constructed,
    /// A checked row or table could not be reserved during
    /// elimination or interpolation. Retry without partial evidence.
    StorageUnavailable,
    /// The enclosing operation declined this algebraic elimination.
    BudgetExhausted,
    /// The tensor or constraint had no stored entries. A stored zero
    /// tensor with a valid constraint projects to the zero polynomial.
    EmptyPolynomial,
    /// A coefficient remained unknown after bounded refinement and the strict
    /// exact predicate cascade.
    UndecidedCoefficient,
    /// The constraint was constant after certified trimming.
    InvalidConstraint,
    /// At least one retained-axis degree exceeded the configured or
    /// addressable budget.
    DegreeBoundExceeded,
    /// A sampled univariate resultant failed.
    ResultantError,
    /// Exact tensor-grid interpolation failed.
    InterpolationDivisionFailed,
}

/// Exact report for eliminating one constrained trivariate axis.
#[derive(Clone, Debug, PartialEq)]
pub struct TrivariateConstraintResultantReport {
    /// Final construction status.
    pub status: TrivariateConstraintResultantStatus,
    /// Tensor axis removed by the resultant.
    pub eliminated_axis: TrivariatePolynomialAxis,
    /// Remaining tensor axes, in ascending original-axis order.
    pub retained_axes: [TrivariatePolynomialAxis; 2],
    /// Conservative resultant degree bound on each retained axis.
    pub degree_bounds: [usize; 2],
    /// Exact resultant in `retained_axes` order when construction succeeded.
    pub resultant: Option<BivariatePolynomial>,
    /// Sampled resultant error, when construction stopped at that boundary.
    pub resultant_error: Option<UnivariateResultantError>,
}

/// Final status for one exact constrained-axis trivariate subresultant.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum TrivariateConstraintSubresultantStatus {
    /// Every coefficient of the requested subresultant was reconstructed.
    Constructed,
    /// A checked row or table could not be reserved during
    /// elimination or interpolation. Retry without partial evidence.
    StorageUnavailable,
    /// The enclosing operation declined this algebraic elimination.
    BudgetExhausted,
    /// Either input had no stored scalar entries or the tensor was
    /// identically zero, so there is no positive order to construct.
    EmptyPolynomial,
    /// A coefficient remained unknown after bounded refinement and the strict
    /// exact predicate cascade.
    UndecidedCoefficient,
    /// The constraint was constant after certified trimming.
    InvalidConstraint,
    /// The requested order was zero or exceeded the smaller input degree.
    InvalidOrder,
    /// At least one retained-axis degree exceeded the configured or
    /// addressable budget.
    DegreeBoundExceeded,
    /// A sampled exact subresultant determinant failed.
    DeterminantError,
    /// Exact tensor-grid interpolation failed.
    InterpolationDivisionFailed,
}

/// Exact coefficient tensors for one constrained-axis subresultant.
///
/// `coefficients[k]` is the bivariate coefficient of eliminated-axis power
/// `k`.  Callers select the first order whose coefficients do not all vanish
/// in their retained algebraic fiber; that polynomial is the fiber GCD up to a
/// nonzero scalar.
#[derive(Clone, Debug, PartialEq)]
pub struct TrivariateConstraintSubresultantReport {
    /// Final construction status.
    pub status: TrivariateConstraintSubresultantStatus,
    /// Tensor axis on which both input polynomials were compared.
    pub eliminated_axis: TrivariatePolynomialAxis,
    /// Remaining tensor axes, in ascending original-axis order.
    pub retained_axes: [TrivariatePolynomialAxis; 2],
    /// Requested subresultant order.
    pub order: usize,
    /// Conservative coefficient degree bound on each retained axis.
    pub degree_bounds: [usize; 2],
    /// Coefficients in ascending eliminated-axis power order.
    pub coefficients: Vec<BivariatePolynomial>,
    /// Sampled determinant error, when construction stopped there.
    pub determinant_error: Option<BareissError>,
}

/// Final status for one exact subresultant of two trivariate polynomials.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum TrivariatePolynomialSystemSubresultantStatus {
    /// Every retained-axis coefficient of the requested subresultant was
    /// reconstructed exactly.
    Constructed,
    /// A checked row or table could not be reserved during
    /// elimination or interpolation. Retry without partial evidence.
    StorageUnavailable,
    /// The enclosing operation declined this algebraic elimination.
    BudgetExhausted,
    /// At least one input had no stored entries or was certified identically zero.
    EmptyPolynomial,
    /// A coefficient remained unknown after bounded refinement and the strict
    /// exact predicate cascade.
    UndecidedCoefficient,
    /// The requested order exceeded the smaller eliminated-axis degree.
    InvalidOrder,
    /// At least one retained-axis degree exceeded the configured or
    /// addressable budget.
    DegreeBoundExceeded,
    /// A sampled Sylvester or subresultant determinant failed.
    DeterminantError,
    /// Exact tensor-grid interpolation failed.
    InterpolationDivisionFailed,
}

/// Exact subresultant of two trivariate polynomials on one eliminated axis.
///
/// Order zero is their resultant. For positive order,
/// `coefficients[k]` multiplies eliminated-axis power `k`. Scanning orders
/// upward at a retained pair with unchanged fiber degrees gives a GCD
/// up to scale at the first nonzero order. If a leading term vanishes,
/// specialize the original equations and recheck their degrees before
/// interpreting a zero minor as a common root.
#[derive(Clone, Debug, PartialEq)]
pub struct TrivariatePolynomialSystemSubresultantReport {
    /// Final construction status.
    pub status: TrivariatePolynomialSystemSubresultantStatus,
    /// Tensor axis on which the input polynomials were compared.
    pub eliminated_axis: TrivariatePolynomialAxis,
    /// Remaining tensor axes, in ascending original-axis order.
    pub retained_axes: [TrivariatePolynomialAxis; 2],
    /// Requested subresultant order; zero denotes the resultant.
    pub order: usize,
    /// Conservative coefficient degree bound on each retained axis.
    pub degree_bounds: [usize; 2],
    /// Coefficients in ascending eliminated-axis power order.
    pub coefficients: Vec<BivariatePolynomial>,
    /// Sampled determinant error, when construction stopped there.
    pub determinant_error: Option<BareissError>,
}

/// Exact report for eliminating the fourth axis of a quadrivariate polynomial
/// under one univariate algebraic constraint.
#[derive(Clone, Debug, PartialEq)]
pub struct QuadrivariateConstraintResultantReport {
    /// Final construction status.
    pub status: TrivariateConstraintResultantStatus,
    /// Conservative resultant degree bound on each retained axis.
    pub degree_bounds: [usize; 3],
    /// Exact resultant on the first three axes when construction succeeded.
    pub resultant: Option<TrivariatePolynomial>,
    /// Sampled resultant error, when construction stopped there.
    pub resultant_error: Option<UnivariateResultantError>,
}

/// Exact fourth-axis subresultant with trivariate coefficient tensors.
///
/// `coefficients[k]` multiplies fourth-axis power `k`.  A caller can sign the
/// coefficient tensors at three already selected roots and thereby recover
/// the first nonzero polynomial in the selected fiber without constructing a
/// primitive element for those roots.
#[derive(Clone, Debug, PartialEq)]
pub struct QuadrivariateConstraintSubresultantReport {
    /// Final construction status.
    pub status: TrivariateConstraintSubresultantStatus,
    /// Requested positive subresultant order.
    pub order: usize,
    /// Conservative coefficient degree bound on each retained axis.
    pub degree_bounds: [usize; 3],
    /// Coefficients in ascending fourth-axis power order.
    pub coefficients: Vec<TrivariatePolynomial>,
    /// Sampled determinant error, when construction stopped there.
    pub determinant_error: Option<BareissError>,
}

/// Final status for exact univariate axis-factor extraction from two bivariate equations.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BivariatePolynomialAxisFactorStatus {
    /// An axis content or GCD workspace could not be reserved. No factors are published.
    StorageUnavailable,
    /// The active operation budget declined a common-factor attempt.
    BudgetExhausted,
    /// The two equations share no nonconstant factor depending on
    /// just one parameter. They can still share a bivariate component.
    Primitive,
    /// At least one nonconstant common axis factor was extracted exactly.
    Reduced,
    /// Both equations are identically zero, so no greatest finite factor exists.
    ZeroSystem,
    /// An authored coefficient tower could not be reduced by exact arithmetic.
    UnsupportedCoefficient,
    /// Division by a computed exact GCD did not leave zero remainder.
    DivisionFailed,
}

/// Exact common axis factors and, when needed, their primitive equation pair.
///
/// Factors are stored in ascending power order. The rational GCD path uses
/// primitive integers with positive leading coefficient. The field GCD path
/// returns monic factors and can retain nonrational coefficients. A successful absent
/// factor is represented by `[1]`; factors are empty when extraction did not
/// complete. `reduced_equations` is allocated only for
/// [`BivariatePolynomialAxisFactorStatus::Reduced`].
///
/// This report does **not** authorize saturation. Removing one of these factors
/// deletes the complete fiber at each of its roots. A geometry caller must first
/// prove that every extracted factor is nonzero throughout that parameter's
/// authored domain before substituting `reduced_equations` for the originals.
#[derive(Clone, Debug, PartialEq)]
pub struct BivariatePolynomialAxisFactorReport {
    /// Final extraction status.
    pub status: BivariatePolynomialAxisFactorStatus,
    /// Greatest common factor depending only on the first parameter.
    pub first_parameter_factor: Vec<Real>,
    /// Greatest common factor depending only on the second parameter after the
    /// first-parameter factor has been divided out.
    pub second_parameter_factor: Vec<Real>,
    /// Primitive equation pair when a nonconstant factor was extracted.
    pub reduced_equations: Option<[BivariatePolynomial; 2]>,
}

/// Extract exact common factors supported on either parameter axis.
///
/// For equations `F(t, u)` and `G(t, u)`, the first factor is the univariate GCD
/// of every `u`-coefficient polynomial in `t` from both equations. After exact
/// division, the second factor is the GCD of every remaining `t`-coefficient
/// polynomial in `u`. Thus genuinely bivariate common components remain in the
/// returned equations; only separable axis content is reported.
///
/// The integer-polynomial route remains the fast path. Exact `Real` coefficient
/// towers fall through to strict field polynomial GCD and division. In
/// particular, APPROXIMATE_512 is never used to infer an algebraic factor.
/// Callers remain responsible for domain-certified saturation as described by
/// [`BivariatePolynomialAxisFactorReport`].
/// A nonzero system charges one promotion before factor discovery and another
/// before an independently scaled retry, if needed. A zero system is free.
/// A refused content, quotient or normalization row returns
/// [`BivariatePolynomialAxisFactorStatus::StorageUnavailable`] without
/// attempting a differently scaled system or publishing a partial factor.
/// A work stop discards both factors and all quotients, including a
/// stop during scale restoration. Checks between rows do not interrupt
/// a single coefficient operation or polynomial division.
pub fn extract_bivariate_polynomial_system_axis_factors(
    first_equation: &BivariatePolynomial,
    second_equation: &BivariatePolynomial,
) -> BivariatePolynomialAxisFactorReport {
    if crate::work_budget::exhaustion().is_some() {
        return axis_factor_failure(BivariatePolynomialAxisFactorStatus::BudgetExhausted);
    }
    let zero = [first_equation, second_equation]
        .iter()
        .all(|equation| exact_bivariate_is_zero(equation));
    if crate::work_budget::check_work().is_err() {
        return axis_factor_failure(BivariatePolynomialAxisFactorStatus::BudgetExhausted);
    }
    if zero {
        return axis_factor_failure(BivariatePolynomialAxisFactorStatus::ZeroSystem);
    }
    if crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1).is_err() {
        return axis_factor_failure(BivariatePolynomialAxisFactorStatus::BudgetExhausted);
    }
    let initial =
        extract_bivariate_polynomial_system_axis_factors_once(first_equation, second_equation);
    let report = match initial.status {
        BivariatePolynomialAxisFactorStatus::UnsupportedCoefficient
        | BivariatePolynomialAxisFactorStatus::DivisionFailed => {
            retry_bivariate_polynomial_system_axis_factors(first_equation, second_equation)
                .unwrap_or(initial)
        }
        _ => initial,
    };
    if crate::work_budget::check_work().is_err() {
        return axis_factor_failure(BivariatePolynomialAxisFactorStatus::BudgetExhausted);
    }
    report
}

/// Removes common axis factors only when none vanishes on a closed rectangle.
///
/// Exact division certifies the factorization, and endpoint Sturm variations
/// certify that every removed factor is nonzero throughout its supplied
/// interval. No root isolation or approximate terminal decision is needed.
/// The returned equations have exactly the original zero set in that box.
/// `Decided(None)` means no factor was removed or a required mathematical proof
/// was unavailable; callers can continue with the original equations. Resource
/// exhaustion is returned separately and must stop the budgeted operation.
/// A refused GCD or Sturm row returns [`UncertaintyReason::StorageUnavailable`].
/// It cannot certify a rootless fiber or authorize another projection.
/// Equal endpoints are allowed. A reversed interval or a root at
/// either endpoint leaves the original system in use. Cancellation
/// during either Sturm proof returns budget uncertainty.
pub fn saturate_rootless_bivariate_axis_factors(
    equations: &[BivariatePolynomial; 2],
    bounds: [[&Real; 2]; 2],
) -> Classification<Option<[BivariatePolynomial; 2]>> {
    let report = extract_bivariate_polynomial_system_axis_factors(&equations[0], &equations[1]);
    if report.status == BivariatePolynomialAxisFactorStatus::StorageUnavailable {
        return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
    }
    if report.status == BivariatePolynomialAxisFactorStatus::BudgetExhausted {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    if report.status != BivariatePolynomialAxisFactorStatus::Reduced {
        return Classification::Decided(None);
    }
    for (factor, interval) in [
        &report.first_parameter_factor,
        &report.second_parameter_factor,
    ]
    .into_iter()
    .zip(bounds)
    {
        let proof = certify_rootless_axis(factor, interval);
        if crate::work_budget::check_work().is_err() {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        match proof {
            Ok(true) => {}
            Err(SturmError::StorageUnavailable) => {
                return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
            }
            Ok(false) | Err(_) => return Classification::Decided(None),
        }
    }
    Classification::Decided(report.reduced_equations)
}

/// Certify one ordered closed interval by equal strict Sturm variations
/// at two nonroot endpoints. The caller checks work before consuming
/// either the proof or an arithmetic decline.
fn certify_rootless_axis(factor: &[Real], [lower, upper]: [&Real; 2]) -> Result<bool, SturmError> {
    let policy = hyperlimit::PredicatePolicy::STRICT;
    if hyperlimit::compare_reals(lower, upper, policy)
        .value()
        .ok_or(SturmError::Undecided)?
        == std::cmp::Ordering::Greater
    {
        return Ok(false);
    }
    let sequence = UnivariateSturmSequence::from_coefficients(factor, policy)?;
    let (UnivariateSturmPoint::NonRoot(first), UnivariateSturmPoint::NonRoot(last)) = (
        sequence.evaluate_at(lower, policy)?,
        sequence.evaluate_at(upper, policy)?,
    ) else {
        return Ok(false);
    };
    Ok(first == last)
}

/// Charge a new promotion and retry after independently scaling each equation. Restore
/// both equation scales on the quotients. An inconclusive retry leaves the initial
/// diagnosis available.
#[cold]
#[inline(never)]
fn retry_bivariate_polynomial_system_axis_factors(
    first_equation: &BivariatePolynomial,
    second_equation: &BivariatePolynomial,
) -> Option<BivariatePolynomialAxisFactorReport> {
    if crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1).is_err() {
        return Some(axis_factor_failure(
            BivariatePolynomialAxisFactorStatus::BudgetExhausted,
        ));
    }
    let normalize = |equation| {
        let value = normalize_bivariate_projective_scale(equation);
        if crate::work_budget::check_work().is_err() {
            return Err(axis_factor_failure(
                BivariatePolynomialAxisFactorStatus::BudgetExhausted,
            ));
        }
        value.map_err(|_| {
            axis_factor_failure(BivariatePolynomialAxisFactorStatus::StorageUnavailable)
        })
    };
    let first = match normalize(first_equation) {
        Ok(value) => value,
        Err(failure) => return Some(failure),
    };
    let second = match normalize(second_equation) {
        Ok(value) => value,
        Err(failure) => return Some(failure),
    };
    let (Some((first_normalized, first_scale)), Some((second_normalized, second_scale))) =
        (first, second)
    else {
        return None;
    };
    let mut retried = extract_bivariate_polynomial_system_axis_factors_once(
        &first_normalized,
        &second_normalized,
    );
    if matches!(
        retried.status,
        BivariatePolynomialAxisFactorStatus::StorageUnavailable
            | BivariatePolynomialAxisFactorStatus::BudgetExhausted
    ) {
        return Some(retried);
    }
    if !matches!(
        retried.status,
        BivariatePolynomialAxisFactorStatus::Primitive
            | BivariatePolynomialAxisFactorStatus::Reduced
    ) {
        return None;
    }
    if let Some(reduced) = &mut retried.reduced_equations {
        for (equation, scale) in reduced.iter_mut().zip([first_scale, second_scale]) {
            scale_bivariate_in_place(equation, &scale);
            if crate::work_budget::check_work().is_err() {
                return Some(axis_factor_failure(
                    BivariatePolynomialAxisFactorStatus::BudgetExhausted,
                ));
            }
        }
    }
    Some(retried)
}

/// Compute first-axis content across both equations, divide it out, then repeat on the
/// second axis. Publish the reduced pair only after every required quotient succeeds.
fn extract_bivariate_polynomial_system_axis_factors_once(
    first_equation: &BivariatePolynomial,
    second_equation: &BivariatePolynomial,
) -> BivariatePolynomialAxisFactorReport {
    let equations = [first_equation, second_equation];
    let has_nonrational_coefficient = equations.iter().any(|equation| {
        equation
            .coefficients
            .iter()
            .flatten()
            .any(|coefficient| coefficient.exact_rational_ref().is_none())
    });
    let content = |pair, axis| match common_axis_factor(pair, axis) {
        Ok(Some(factor)) if !exact_polynomial_is_zero(&factor) => Ok(factor),
        Ok(None) if has_nonrational_coefficient => {
            Err(BivariatePolynomialAxisFactorStatus::UnsupportedCoefficient)
        }
        Ok(_) => Err(BivariatePolynomialAxisFactorStatus::DivisionFailed),
        Err(error) => Err(axis_resource_status(error)),
    };
    let first_parameter_factor = match content(&equations, CurveResultantParameter::First) {
        Ok(factor) => factor,
        Err(status) => return axis_factor_failure(status),
    };

    let mut reduced_equations = if first_parameter_factor.len() > 1 {
        match divide_axis_pair(
            equations,
            &first_parameter_factor,
            CurveResultantParameter::First,
        ) {
            Ok(pair) => Some(pair),
            Err(status) => return axis_factor_failure(status),
        }
    } else {
        None
    };

    let reduced_refs = match &reduced_equations {
        Some(reduced) => [&reduced[0], &reduced[1]],
        None => equations,
    };
    let second_parameter_factor = match content(&reduced_refs, CurveResultantParameter::Second) {
        Ok(factor) => factor,
        Err(status) => return axis_factor_failure(status),
    };

    if second_parameter_factor.len() > 1 {
        let sources = match &reduced_equations {
            Some(reduced) => [&reduced[0], &reduced[1]],
            None => equations,
        };
        reduced_equations = match divide_axis_pair(
            sources,
            &second_parameter_factor,
            CurveResultantParameter::Second,
        ) {
            Ok(pair) => Some(pair),
            Err(status) => return axis_factor_failure(status),
        };
    }

    let status = if reduced_equations.is_some() {
        BivariatePolynomialAxisFactorStatus::Reduced
    } else {
        BivariatePolynomialAxisFactorStatus::Primitive
    };
    BivariatePolynomialAxisFactorReport {
        status,
        first_parameter_factor,
        second_parameter_factor,
        reduced_equations,
    }
}

/// Divide every coefficient by the lexicographically leading stored
/// term and retain the scale for reconstruction. A missing pivot or
/// unproved inverse gives `Ok(None)`. A refused row stops both routes.
pub(crate) fn normalize_bivariate_projective_scale(
    polynomial: &BivariatePolynomial,
) -> Result<Option<(BivariatePolynomial, Real)>, TryReserveError> {
    let Some((_, _, scale)) = leading_bivariate_term(&polynomial.coefficients) else {
        return Ok(None);
    };
    let mut coefficients = reserved_row(polynomial.coefficients.len())?;
    for row in &polynomial.coefficients {
        let mut normalized = reserved_row(row.len())?;
        for coefficient in row {
            let Ok(ratio) = coefficient / &scale else {
                drop(normalized);
                drop(coefficients);
                return normalize_bivariate_projective_scale_policy_fallback(polynomial, scale);
            };
            normalized.push(ratio);
        }
        coefficients.push(normalized);
    }
    Ok(Some((finish_bivariate(coefficients)?, scale)))
}

/// Retry a failed ordinary division with one certified strict inverse.
/// Preserve the original scale and stop on any unavailable output row.
#[cold]
fn normalize_bivariate_projective_scale_policy_fallback(
    polynomial: &BivariatePolynomial,
    scale: Real,
) -> Result<Option<(BivariatePolynomial, Real)>, TryReserveError> {
    let Some(reciprocal) = strict_reciprocal_after_inverse_failure(&scale) else {
        return Ok(None);
    };
    let mut coefficients = reserved_row(polynomial.coefficients.len())?;
    for row in &polynomial.coefficients {
        coefficients.push(collect_row(
            row.iter().map(|coefficient| coefficient * &reciprocal),
        )?);
    }
    Ok(Some((finish_bivariate(coefficients)?, scale)))
}

/// Restore an equation scale by multiplying each stored coefficient, retaining its two
/// tensor indices.
fn scale_bivariate_in_place(polynomial: &mut BivariatePolynomial, scale: &Real) {
    for coefficient in polynomial.coefficients.iter_mut().flatten() {
        *coefficient *= scale;
    }
}

/// Configuration for bounded exact curve resultant construction.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct CurveIntersectionResultantConfig {
    /// Fast scalar-refinement bound used before the strict exact predicate
    /// cascade is attempted for an unresolved coefficient.
    pub min_precision: i32,
    /// Maximum admitted projection degree on each retained axis before interpolation.
    /// An interpolation requiring more than `usize::MAX` nodes on an axis is still declined.
    pub max_resultant_degree: usize,
}

impl Default for CurveIntersectionResultantConfig {
    /// Use the strict scalar refinement limit and cap the projected degree at 32.
    fn default() -> Self {
        Self {
            min_precision: hyperlimit::PredicatePolicy::MAX_REFINEMENT_PRECISION,
            max_resultant_degree: 32,
        }
    }
}

/// Eliminates one axis of a trivariate polynomial under a univariate algebraic
/// constraint on that axis.
///
/// The result is a candidate polynomial on the other two axes. The constraint
/// is normalized to monic form, so specializations where the trivariate
/// polynomial drops degree retain the same resultant scale. Exact resultants
/// are sampled with the monic constraint as the first operand on a tensor-
/// product integer grid and reconstructed by nested
/// Newton interpolation. A zero tensor gives zero after admission of a
/// nonconstant constraint. Downstream callers must still isolate and replay
/// candidate roots against the selected algebraic branches.
/// A work budget charges one promotion after degree admission, before the
/// interpolation grid is constructed. Exhaustion returns no resultant.
///
/// Checked reservations cover input copies, fiber rows, grids and
/// output tables. A storage refusal or work denial, including cancellation
/// during reconstruction, returns no polynomial evidence. Individual
/// scalar operations can allocate separately.
pub fn resultant_trivariate_polynomial_univariate_constraint(
    polynomial: &TrivariatePolynomial,
    constraint: &[Real],
    eliminated_axis: TrivariatePolynomialAxis,
    config: CurveIntersectionResultantConfig,
) -> TrivariateConstraintResultantReport {
    use TrivariateConstraintResultantStatus as Status;
    let retained_axis_indices = match eliminated_axis {
        TrivariatePolynomialAxis::First => [1, 2],
        TrivariatePolynomialAxis::Second => [0, 2],
        TrivariatePolynomialAxis::Third => [0, 1],
    };
    let retained_axes = retained_axis_indices.map(trivariate_axis_from_index);
    let report = |status, degree_bounds, resultant, resultant_error| {
        let (status, resultant) = if crate::work_budget::exhaustion().is_some() {
            (Status::BudgetExhausted, None)
        } else {
            (status, resultant)
        };
        TrivariateConstraintResultantReport {
            status,
            eliminated_axis,
            retained_axes,
            degree_bounds,
            resultant,
            resultant_error,
        }
    };
    if crate::work_budget::exhaustion().is_some() {
        return report(Status::BudgetExhausted, [0, 0], None, None);
    }
    if trivariate_polynomial_is_empty(polynomial) || constraint.is_empty() {
        return report(Status::EmptyPolynomial, [0, 0], None, None);
    }
    let mut constraint = match trimmed_constraint(constraint, config.min_precision) {
        Ok(row) if row.len() > 1 => row,
        Ok(_) => return report(Status::InvalidConstraint, [0, 0], None, None),
        Err(failure) => {
            return report(trivariate_interpolation_status(failure), [0, 0], None, None);
        }
    };
    let degrees = match certified_trivariate_degree(polynomial, config.min_precision) {
        Ok(Some(degrees)) => degrees,
        Ok(None) => {
            return match zero_grid(1, 1) {
                Ok(rows) => report(
                    Status::Constructed,
                    [0, 0],
                    Some(BivariatePolynomial::new(rows)),
                    None,
                ),
                Err(_) => report(Status::StorageUnavailable, [0, 0], None, None),
            };
        }
        Err(()) => {
            return report(Status::UndecidedCoefficient, [0, 0], None, None);
        }
    };
    if let Err(failure) = make_monic(&mut constraint) {
        return report(trivariate_interpolation_status(failure), [0, 0], None, None);
    }
    let constraint_degree = constraint.len() - 1;
    let degree_bounds =
        retained_axis_indices.map(|axis| constraint_degree.saturating_mul(degrees[axis]));
    if interpolation_grid_exceeds_budget(degree_bounds, config.max_resultant_degree) {
        return report(Status::DegreeBoundExceeded, degree_bounds, None, None);
    }

    if crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1).is_err() {
        return report(Status::BudgetExhausted, degree_bounds, None, None);
    }
    let storage = || report(Status::StorageUnavailable, degree_bounds, None, None);
    let exhausted = || report(Status::BudgetExhausted, degree_bounds, None, None);
    let Ok(mut second_axis_polynomials) = reserved_row(degree_bounds[0] + 1) else {
        return storage();
    };
    for first_sample_index in 0..=degree_bounds[0] {
        let first_value = Real::from(first_sample_index as u64);
        let Ok(mut second_samples) = reserved_row(degree_bounds[1] + 1) else {
            return storage();
        };
        for second_sample_index in 0..=degree_bounds[1] {
            if check_grid_work().is_err() {
                return exhausted();
            }
            let second_value = Real::from(second_sample_index as u64);
            let Ok(fiber) = evaluate_trivariate_at_retained_parameters(
                polynomial,
                eliminated_axis,
                &first_value,
                &second_value,
            ) else {
                return storage();
            };
            if check_grid_work().is_err() {
                return exhausted();
            }
            let fiber_degree = match certified_nonzero_degree(&fiber, config.min_precision) {
                Ok(degree) => degree,
                Err(()) => {
                    return report(Status::UndecidedCoefficient, degree_bounds, None, None);
                }
            };
            let resultant = if fiber_degree.is_none() {
                Real::zero()
            } else {
                match resultant_univariate_polynomials(&constraint, &fiber, config.min_precision) {
                    Ok(resultant) => resultant.resultant,
                    Err(error) => {
                        return report(
                            match error {
                                UnivariateResultantError::StorageUnavailable => {
                                    Status::StorageUnavailable
                                }
                                UnivariateResultantError::WorkDenied(_) => Status::BudgetExhausted,
                                _ => Status::ResultantError,
                            },
                            degree_bounds,
                            None,
                            Some(error),
                        );
                    }
                }
            };
            second_samples.push(PolynomialSample {
                parameter_value: second_value,
                value: resultant,
            });
        }
        let interpolated = match interpolate_samples(&second_samples, config.min_precision) {
            Ok(interpolated) => interpolated,
            Err(failure) => {
                return report(
                    trivariate_interpolation_status(failure),
                    degree_bounds,
                    None,
                    None,
                );
            }
        };
        second_axis_polynomials.push(interpolated);
    }

    match interpolation::interpolate_columns(
        &second_axis_polynomials,
        degree_bounds[1] + 1,
        config.min_precision,
    ) {
        Ok(polynomial) => report(Status::Constructed, degree_bounds, Some(polynomial), None),
        Err(error) => report(
            trivariate_interpolation_status(error),
            degree_bounds,
            None,
            None,
        ),
    }
}

/// Reconstructs one exact subresultant of a trivariate polynomial and a
/// univariate constraint on the selected tensor axis.
///
/// This is the multiplicity-preserving companion to
/// [`resultant_trivariate_polynomial_univariate_constraint`].  Order zero is
/// the ordinary resultant and remains owned by that function. For
/// positive orders below the smaller degree, minors keep the global
/// degrees even at a sample with a vanishing leading coefficient.
/// At the terminal order return the lower-degree operand, choosing
/// the monic constraint on a tie. Recheck the specialized degrees
/// before using a first nonzero order as a fiber GCD.
/// A work budget charges one promotion before interpolation. The terminal
/// order reuses an input polynomial without a promotion charge. Degree-limit
/// admission alone also spends no promotion unit.
///
/// Checked reservations cover input copies, fiber rows, grids and
/// output tables. A storage refusal or work denial, including cancellation
/// during reconstruction, returns no polynomial evidence. Individual
/// scalar operations can allocate separately.
pub fn subresultant_trivariate_polynomial_univariate_constraint(
    polynomial: &TrivariatePolynomial,
    constraint: &[Real],
    eliminated_axis: TrivariatePolynomialAxis,
    order: usize,
    config: CurveIntersectionResultantConfig,
) -> TrivariateConstraintSubresultantReport {
    use TrivariateConstraintSubresultantStatus as Status;
    let retained_axis_indices = match eliminated_axis {
        TrivariatePolynomialAxis::First => [1, 2],
        TrivariatePolynomialAxis::Second => [0, 2],
        TrivariatePolynomialAxis::Third => [0, 1],
    };
    let retained_axes = retained_axis_indices.map(trivariate_axis_from_index);
    let report = |status, degree_bounds, coefficients, determinant_error| {
        let (status, coefficients) = if crate::work_budget::exhaustion().is_some() {
            (Status::BudgetExhausted, Vec::new())
        } else {
            (status, coefficients)
        };
        TrivariateConstraintSubresultantReport {
            status,
            eliminated_axis,
            retained_axes,
            order,
            degree_bounds,
            coefficients,
            determinant_error,
        }
    };
    if crate::work_budget::exhaustion().is_some() {
        return report(Status::BudgetExhausted, [0, 0], Vec::new(), None);
    }
    if trivariate_polynomial_is_empty(polynomial) || constraint.is_empty() {
        return report(Status::EmptyPolynomial, [0, 0], Vec::new(), None);
    }
    let degrees = match certified_trivariate_degree(polynomial, config.min_precision) {
        Ok(Some(degrees)) => degrees,
        Ok(None) => {
            return report(Status::EmptyPolynomial, [0, 0], Vec::new(), None);
        }
        Err(()) => {
            return report(Status::UndecidedCoefficient, [0, 0], Vec::new(), None);
        }
    };
    let mut constraint = match trimmed_constraint(constraint, config.min_precision) {
        Ok(row) if row.len() > 1 => row,
        Ok(_) => return report(Status::InvalidConstraint, [0, 0], Vec::new(), None),
        Err(failure) => return report(constrained_minor_status(failure), [0, 0], Vec::new(), None),
    };
    if let Err(failure) = make_monic(&mut constraint) {
        return report(constrained_minor_status(failure), [0, 0], Vec::new(), None);
    }
    let eliminated_index = eliminated_axis.index();
    let polynomial_degree = degrees[eliminated_index];
    let constraint_degree = constraint.len() - 1;
    let terminal_order = polynomial_degree.min(constraint_degree);
    if order == 0 || order > terminal_order {
        return report(Status::InvalidOrder, [0, 0], Vec::new(), None);
    }

    // The terminal subresultant is the smaller input itself.  Returning its
    // coefficient tensors directly avoids determinant sampling and also owns
    // equal-degree proportional fibers.
    if order == terminal_order {
        let reuse_fiber = polynomial_degree < constraint_degree;
        let degree_bounds = if reuse_fiber {
            retained_axis_indices.map(|axis| degrees[axis])
        } else {
            [0, 0]
        };
        let rows = if reuse_fiber {
            grid_rows((0..polynomial_degree + 1).map(|power| {
                trivariate_axis_coefficient_bivariate(polynomial, eliminated_axis, power)
            }))
        } else {
            grid_rows(constraint.iter().map(|coefficient| {
                let row = array_row([coefficient.clone()])?;
                Ok(BivariatePolynomial::new(array_row([row])?))
            }))
        };
        let coefficients = match rows {
            Ok(rows) => rows,
            Err(error) => {
                return report(
                    constrained_minor_status(error),
                    degree_bounds,
                    Vec::new(),
                    None,
                );
            }
        };
        return report(Status::Constructed, degree_bounds, coefficients, None);
    }

    // Only rows contributed by the trivariate operand carry retained-axis
    // degree. Every order-k minor contains `constraint_degree-k` such rows.
    let polynomial_row_count = constraint_degree - order;
    let degree_bounds =
        retained_axis_indices.map(|axis| polynomial_row_count.saturating_mul(degrees[axis]));
    if interpolation_grid_exceeds_budget(degree_bounds, config.max_resultant_degree) {
        return report(Status::DegreeBoundExceeded, degree_bounds, Vec::new(), None);
    }
    let [first_sample_count, second_sample_count] = degree_bounds.map(|degree| degree + 1);

    if crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1).is_err() {
        return report(Status::BudgetExhausted, degree_bounds, Vec::new(), None);
    }
    let storage = || report(Status::StorageUnavailable, degree_bounds, Vec::new(), None);
    let exhausted = || report(Status::BudgetExhausted, degree_bounds, Vec::new(), None);
    let mut samples = match grid_rows(
        (0..order + 1).map(|_| Ok(zero_grid(first_sample_count, second_sample_count)?)),
    ) {
        Ok(samples) => samples,
        Err(failure) => {
            return report(
                constrained_minor_status(failure),
                degree_bounds,
                Vec::new(),
                None,
            );
        }
    };
    for first_sample in 0..first_sample_count {
        let first_value = Real::from(first_sample as u64);
        for second_sample in 0..second_sample_count {
            if check_grid_work().is_err() {
                return exhausted();
            }
            let second_value = Real::from(second_sample as u64);
            let Ok(mut fiber) = evaluate_trivariate_at_retained_parameters(
                polynomial,
                eliminated_axis,
                &first_value,
                &second_value,
            ) else {
                return storage();
            };
            if check_grid_work().is_err() {
                return exhausted();
            }
            fiber.resize(polynomial_degree + 1, Real::zero());
            fiber.truncate(polynomial_degree + 1);
            let coefficients =
                match subresultant_coefficients(&fiber, &constraint, order, config.min_precision) {
                    Ok(coefficients) => coefficients,
                    Err(MinorFailure::StorageUnavailable) => {
                        return report(Status::StorageUnavailable, degree_bounds, Vec::new(), None);
                    }
                    Err(MinorFailure::Determinant(error)) => {
                        return report(
                            Status::DeterminantError,
                            degree_bounds,
                            Vec::new(),
                            Some(error),
                        );
                    }
                };
            for (coefficient_samples, coefficient) in samples.iter_mut().zip(coefficients) {
                coefficient_samples[first_sample][second_sample] = coefficient;
            }
        }
    }
    let coefficients = match grid_rows(
        samples
            .iter()
            .map(|row| interpolate_rectangular_tensor_grid(row, config.min_precision)),
    ) {
        Ok(rows) => rows,
        Err(error) => {
            return report(
                constrained_minor_status(error),
                degree_bounds,
                Vec::new(),
                None,
            );
        }
    };
    report(Status::Constructed, degree_bounds, coefficients, None)
}

/// Reconstructs one exact subresultant of two trivariate polynomials.
///
/// Both operands keep their two retained axes symbolic while the requested
/// eliminated-axis subresultant is sampled on an exact integer tensor grid.
/// Nominal eliminated-axis degrees are preserved at every sample, so a
/// leading coefficient which vanishes only at one grid point does not change
/// the represented Sylvester minor. Order zero returns the resultant as one
/// coefficient of eliminated power zero. At positive terminal order
/// return the lower-degree operand, choosing the second on a tie.
/// For example, two linear fibers can both specialize to distinct
/// nonzero constants. Their nominal determinant vanishes there even
/// though the specialized equations have no common root.
/// A work budget charges one promotion before interpolation, after degree and
/// order admission. A terminal-order input polynomial needs no new promotion.
///
/// Checked reservations cover input copies, fiber rows, grids and
/// output tables. A storage refusal or work denial, including cancellation
/// during reconstruction, returns no polynomial evidence. Individual
/// scalar operations can allocate separately.
pub fn subresultant_trivariate_polynomial_system(
    first: &TrivariatePolynomial,
    second: &TrivariatePolynomial,
    eliminated_axis: TrivariatePolynomialAxis,
    order: usize,
    config: CurveIntersectionResultantConfig,
) -> TrivariatePolynomialSystemSubresultantReport {
    use TrivariatePolynomialSystemSubresultantStatus as Status;
    let retained_axis_indices = match eliminated_axis {
        TrivariatePolynomialAxis::First => [1, 2],
        TrivariatePolynomialAxis::Second => [0, 2],
        TrivariatePolynomialAxis::Third => [0, 1],
    };
    let retained_axes = retained_axis_indices.map(trivariate_axis_from_index);
    let report = |status, degree_bounds, coefficients, determinant_error| {
        let (status, coefficients) = if crate::work_budget::exhaustion().is_some() {
            (Status::BudgetExhausted, Vec::new())
        } else {
            (status, coefficients)
        };
        TrivariatePolynomialSystemSubresultantReport {
            status,
            eliminated_axis,
            retained_axes,
            order,
            degree_bounds,
            coefficients,
            determinant_error,
        }
    };
    if crate::work_budget::exhaustion().is_some() {
        return report(Status::BudgetExhausted, [0, 0], Vec::new(), None);
    }
    if trivariate_polynomial_is_empty(first) || trivariate_polynomial_is_empty(second) {
        return report(Status::EmptyPolynomial, [0, 0], Vec::new(), None);
    }
    let first_degrees = match certified_trivariate_degree(first, config.min_precision) {
        Ok(Some(degrees)) => degrees,
        Ok(None) => {
            return report(Status::EmptyPolynomial, [0, 0], Vec::new(), None);
        }
        Err(()) => {
            return report(Status::UndecidedCoefficient, [0, 0], Vec::new(), None);
        }
    };
    let second_degrees = match certified_trivariate_degree(second, config.min_precision) {
        Ok(Some(degrees)) => degrees,
        Ok(None) => {
            return report(Status::EmptyPolynomial, [0, 0], Vec::new(), None);
        }
        Err(()) => {
            return report(Status::UndecidedCoefficient, [0, 0], Vec::new(), None);
        }
    };

    let eliminated_index = eliminated_axis.index();
    let first_degree = first_degrees[eliminated_index];
    let second_degree = second_degrees[eliminated_index];
    let terminal_order = first_degree.min(second_degree);
    if order > terminal_order {
        return report(Status::InvalidOrder, [0, 0], Vec::new(), None);
    }

    // At terminal order the smaller input is the subresultant. If both
    // degrees are equal, either input is valid once every lower order has
    // vanished in the selected retained fiber; use the second consistently.
    if order > 0 && order == terminal_order {
        let (polynomial, degrees) = if first_degree < second_degree {
            (first, first_degrees)
        } else {
            (second, second_degrees)
        };
        let bounds = retained_axis_indices.map(|axis| degrees[axis]);
        let coefficients =
            match grid_rows((0..terminal_order + 1).map(|power| {
                trivariate_axis_coefficient_bivariate(polynomial, eliminated_axis, power)
            })) {
                Ok(rows) => rows,
                Err(failure) => {
                    return report(system_minor_status(failure), bounds, Vec::new(), None);
                }
            };
        return report(Status::Constructed, bounds, coefficients, None);
    }

    let first_row_count = second_degree - order;
    let second_row_count = first_degree - order;
    let degree_bounds = retained_axis_indices.map(|axis| {
        minor_degree_bound(
            first_row_count,
            first_degrees[axis],
            second_row_count,
            second_degrees[axis],
        )
    });
    if interpolation_grid_exceeds_budget(degree_bounds, config.max_resultant_degree) {
        return report(Status::DegreeBoundExceeded, degree_bounds, Vec::new(), None);
    }
    let Some(first_sample_count) = degree_bounds[0].checked_add(1) else {
        return report(Status::DegreeBoundExceeded, degree_bounds, Vec::new(), None);
    };
    let Some(second_sample_count) = degree_bounds[1].checked_add(1) else {
        return report(Status::DegreeBoundExceeded, degree_bounds, Vec::new(), None);
    };

    if crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1).is_err() {
        return report(Status::BudgetExhausted, degree_bounds, Vec::new(), None);
    }
    let storage = || report(Status::StorageUnavailable, degree_bounds, Vec::new(), None);
    let exhausted = || report(Status::BudgetExhausted, degree_bounds, Vec::new(), None);
    let mut samples = match grid_rows(
        (0..order + 1).map(|_| Ok(zero_grid(first_sample_count, second_sample_count)?)),
    ) {
        Ok(samples) => samples,
        Err(failure) => {
            return report(
                system_minor_status(failure),
                degree_bounds,
                Vec::new(),
                None,
            );
        }
    };
    for first_sample in 0..first_sample_count {
        let first_value = Real::from(first_sample as u64);
        for second_sample in 0..second_sample_count {
            if check_grid_work().is_err() {
                return exhausted();
            }
            let second_value = Real::from(second_sample as u64);
            let Ok(mut first_fiber) = evaluate_trivariate_at_retained_parameters(
                first,
                eliminated_axis,
                &first_value,
                &second_value,
            ) else {
                return storage();
            };
            if check_grid_work().is_err() {
                return exhausted();
            }
            let Ok(mut second_fiber) = evaluate_trivariate_at_retained_parameters(
                second,
                eliminated_axis,
                &first_value,
                &second_value,
            ) else {
                return storage();
            };
            if check_grid_work().is_err() {
                return exhausted();
            }
            first_fiber.resize(first_degree + 1, Real::zero());
            first_fiber.truncate(first_degree + 1);
            second_fiber.resize(second_degree + 1, Real::zero());
            second_fiber.truncate(second_degree + 1);
            let coefficients = if order == 0 {
                let Ok(matrix) = sylvester_matrix(&first_fiber, &second_fiber) else {
                    return report(Status::StorageUnavailable, degree_bounds, Vec::new(), None);
                };
                match determinant_bareiss(&matrix, config.min_precision) {
                    Ok(result) => match array_row([result.determinant]) {
                        Ok(row) => row,
                        Err(_) => {
                            return report(
                                Status::StorageUnavailable,
                                degree_bounds,
                                Vec::new(),
                                None,
                            );
                        }
                    },
                    Err(error) => {
                        return report(
                            match error {
                                BareissError::StorageUnavailable => Status::StorageUnavailable,
                                _ => Status::DeterminantError,
                            },
                            degree_bounds,
                            Vec::new(),
                            Some(error),
                        );
                    }
                }
            } else {
                match subresultant_coefficients(
                    &first_fiber,
                    &second_fiber,
                    order,
                    config.min_precision,
                ) {
                    Ok(coefficients) => coefficients,
                    Err(MinorFailure::StorageUnavailable) => {
                        return report(Status::StorageUnavailable, degree_bounds, Vec::new(), None);
                    }
                    Err(MinorFailure::Determinant(error)) => {
                        return report(
                            Status::DeterminantError,
                            degree_bounds,
                            Vec::new(),
                            Some(error),
                        );
                    }
                }
            };
            for (coefficient_samples, coefficient) in samples.iter_mut().zip(coefficients) {
                coefficient_samples[first_sample][second_sample] = coefficient;
            }
        }
    }
    let coefficients = match grid_rows(
        samples
            .iter()
            .map(|row| interpolate_rectangular_tensor_grid(row, config.min_precision)),
    ) {
        Ok(rows) => rows,
        Err(error) => {
            return report(system_minor_status(error), degree_bounds, Vec::new(), None);
        }
    };
    report(Status::Constructed, degree_bounds, coefficients, None)
}

/// Eliminates the fourth axis of a quadrivariate polynomial under a
/// univariate algebraic constraint on that axis.
///
/// This is the four-field counterpart of
/// [`resultant_trivariate_polynomial_univariate_constraint`].  Only the fourth
/// axis is exposed deliberately: geometry callers use the first three axes as
/// an already selected coefficient field and need one additional fiber GCD,
/// not a general-purpose four-variable elimination package.
/// A work budget charges one promotion after degree admission, before the
/// interpolation grid is constructed. Exhaustion returns no resultant.
///
/// Checked reservations cover input copies, fiber rows, grids and
/// output tables. A storage refusal or work denial, including cancellation
/// during reconstruction, returns no polynomial evidence. Individual
/// scalar operations can allocate separately.
pub fn resultant_quadrivariate_polynomial_fourth_axis_constraint(
    polynomial: &QuadrivariatePolynomial,
    constraint: &[Real],
    config: CurveIntersectionResultantConfig,
) -> QuadrivariateConstraintResultantReport {
    use TrivariateConstraintResultantStatus as Status;
    let report = |status, degree_bounds, resultant, resultant_error| {
        let (status, resultant) = if crate::work_budget::exhaustion().is_some() {
            (Status::BudgetExhausted, None)
        } else {
            (status, resultant)
        };
        QuadrivariateConstraintResultantReport {
            status,
            degree_bounds,
            resultant,
            resultant_error,
        }
    };
    if crate::work_budget::exhaustion().is_some() {
        return report(Status::BudgetExhausted, [0, 0, 0], None, None);
    }
    if quadrivariate_polynomial_is_empty(polynomial) || constraint.is_empty() {
        return report(Status::EmptyPolynomial, [0, 0, 0], None, None);
    }
    let mut constraint = match trimmed_constraint(constraint, config.min_precision) {
        Ok(row) if row.len() > 1 => row,
        Ok(_) => return report(Status::InvalidConstraint, [0, 0, 0], None, None),
        Err(failure) => {
            return report(
                trivariate_interpolation_status(failure),
                [0, 0, 0],
                None,
                None,
            );
        }
    };
    if let Err(failure) = make_monic(&mut constraint) {
        return report(
            trivariate_interpolation_status(failure),
            [0, 0, 0],
            None,
            None,
        );
    }
    let degrees = match certified_quadrivariate_degree(polynomial, config.min_precision) {
        Ok(Some(degrees)) => degrees,
        Ok(None) => {
            return match interpolation::zero_cube(1, 1, 1) {
                Ok(rows) => report(
                    Status::Constructed,
                    [0, 0, 0],
                    Some(TrivariatePolynomial::new(rows)),
                    None,
                ),
                Err(failure) => report(
                    trivariate_interpolation_status(failure),
                    [0, 0, 0],
                    None,
                    None,
                ),
            };
        }
        Err(()) => {
            return report(Status::UndecidedCoefficient, [0, 0, 0], None, None);
        }
    };
    let constraint_degree = constraint.len() - 1;
    let degree_bounds = std::array::from_fn(|axis| constraint_degree.saturating_mul(degrees[axis]));
    if interpolation_grid_exceeds_budget(degree_bounds, config.max_resultant_degree) {
        return report(Status::DegreeBoundExceeded, degree_bounds, None, None);
    }

    if crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1).is_err() {
        return report(Status::BudgetExhausted, degree_bounds, None, None);
    }
    let storage = || report(Status::StorageUnavailable, degree_bounds, None, None);
    let exhausted = || report(Status::BudgetExhausted, degree_bounds, None, None);
    let mut samples = match interpolation::zero_cube(
        degree_bounds[0] + 1,
        degree_bounds[1] + 1,
        degree_bounds[2] + 1,
    ) {
        Ok(samples) => samples,
        Err(failure) => {
            return report(
                trivariate_interpolation_status(failure),
                degree_bounds,
                None,
                None,
            );
        }
    };
    for (first, first_samples) in samples.iter_mut().enumerate() {
        let first_value = Real::from(first as u64);
        for (second, second_samples) in first_samples.iter_mut().enumerate() {
            let second_value = Real::from(second as u64);
            for (third, sample) in second_samples.iter_mut().enumerate() {
                if check_grid_work().is_err() {
                    return exhausted();
                }
                let third_value = Real::from(third as u64);
                let Ok(fiber) = evaluate_quadrivariate_at_first_three_parameters(
                    polynomial,
                    &first_value,
                    &second_value,
                    &third_value,
                ) else {
                    return storage();
                };
                if check_grid_work().is_err() {
                    return exhausted();
                }
                let fiber_degree = match certified_nonzero_degree(&fiber, config.min_precision) {
                    Ok(degree) => degree,
                    Err(()) => {
                        return report(Status::UndecidedCoefficient, degree_bounds, None, None);
                    }
                };
                *sample = if fiber_degree.is_none() {
                    Real::zero()
                } else {
                    match resultant_univariate_polynomials(
                        &constraint,
                        &fiber,
                        config.min_precision,
                    ) {
                        Ok(resultant) => resultant.resultant,
                        Err(error) => {
                            return report(
                                match error {
                                    UnivariateResultantError::StorageUnavailable => {
                                        Status::StorageUnavailable
                                    }
                                    UnivariateResultantError::WorkDenied(_) => {
                                        Status::BudgetExhausted
                                    }
                                    _ => Status::ResultantError,
                                },
                                degree_bounds,
                                None,
                                Some(error),
                            );
                        }
                    }
                };
            }
        }
    }
    let resultant = match interpolate_rectangular_tensor_cube(&samples, config.min_precision) {
        Ok(resultant) => resultant,
        Err(error) => {
            return report(
                trivariate_interpolation_status(error),
                degree_bounds,
                None,
                None,
            );
        }
    };
    report(Status::Constructed, degree_bounds, Some(resultant), None)
}

/// Reconstructs one positive-order fourth-axis subresultant with trivariate
/// coefficients.
///
/// Together with
/// [`resultant_quadrivariate_polynomial_fourth_axis_constraint`], scanning
/// positive orders after a vanishing resultant recovers the GCD up
/// to scale when specialization preserves the fourth-axis degree.
/// The terminal order returns the lower-degree operand, choosing the
/// monic constraint on a tie. Recheck degree drops in the source.
/// A work budget charges one promotion before interpolation. Degree-limit
/// admission and terminal-order reuse do not spend a promotion unit.
///
/// Checked reservations cover input copies, fiber rows, grids and
/// output tables. A storage refusal or work denial, including cancellation
/// during reconstruction, returns no polynomial evidence. Individual
/// scalar operations can allocate separately.
pub fn subresultant_quadrivariate_polynomial_fourth_axis_constraint(
    polynomial: &QuadrivariatePolynomial,
    constraint: &[Real],
    order: usize,
    config: CurveIntersectionResultantConfig,
) -> QuadrivariateConstraintSubresultantReport {
    use TrivariateConstraintSubresultantStatus as Status;
    let report = |status, degree_bounds, coefficients, determinant_error| {
        let (status, coefficients) = if crate::work_budget::exhaustion().is_some() {
            (Status::BudgetExhausted, Vec::new())
        } else {
            (status, coefficients)
        };
        QuadrivariateConstraintSubresultantReport {
            status,
            order,
            degree_bounds,
            coefficients,
            determinant_error,
        }
    };
    if crate::work_budget::exhaustion().is_some() {
        return report(Status::BudgetExhausted, [0, 0, 0], Vec::new(), None);
    }
    if quadrivariate_polynomial_is_empty(polynomial) || constraint.is_empty() {
        return report(Status::EmptyPolynomial, [0, 0, 0], Vec::new(), None);
    }
    let degrees = match certified_quadrivariate_degree(polynomial, config.min_precision) {
        Ok(Some(degrees)) => degrees,
        Ok(None) => {
            return report(Status::EmptyPolynomial, [0, 0, 0], Vec::new(), None);
        }
        Err(()) => {
            return report(Status::UndecidedCoefficient, [0, 0, 0], Vec::new(), None);
        }
    };
    let mut constraint = match trimmed_constraint(constraint, config.min_precision) {
        Ok(row) if row.len() > 1 => row,
        Ok(_) => return report(Status::InvalidConstraint, [0, 0, 0], Vec::new(), None),
        Err(failure) => {
            return report(
                constrained_minor_status(failure),
                [0, 0, 0],
                Vec::new(),
                None,
            );
        }
    };
    if let Err(failure) = make_monic(&mut constraint) {
        return report(
            constrained_minor_status(failure),
            [0, 0, 0],
            Vec::new(),
            None,
        );
    }
    let polynomial_degree = degrees[3];
    let constraint_degree = constraint.len() - 1;
    let terminal_order = polynomial_degree.min(constraint_degree);
    if order == 0 || order > terminal_order {
        return report(Status::InvalidOrder, [0, 0, 0], Vec::new(), None);
    }
    if order == terminal_order {
        let reuse_fiber = polynomial_degree < constraint_degree;
        let degree_bounds = if reuse_fiber {
            [degrees[0], degrees[1], degrees[2]]
        } else {
            [0, 0, 0]
        };
        let rows = if reuse_fiber {
            grid_rows(
                (0..polynomial_degree + 1)
                    .map(|power| quadrivariate_fourth_axis_coefficient(polynomial, power)),
            )
        } else {
            grid_rows(constraint.iter().map(|coefficient| {
                let row = array_row([coefficient.clone()])?;
                let plane = array_row([row])?;
                Ok(TrivariatePolynomial::new(array_row([plane])?))
            }))
        };
        let coefficients = match rows {
            Ok(rows) => rows,
            Err(error) => {
                return report(
                    constrained_minor_status(error),
                    degree_bounds,
                    Vec::new(),
                    None,
                );
            }
        };
        return report(Status::Constructed, degree_bounds, coefficients, None);
    }

    let polynomial_row_count = constraint_degree - order;
    let degree_bounds =
        std::array::from_fn(|axis| polynomial_row_count.saturating_mul(degrees[axis]));
    if interpolation_grid_exceeds_budget(degree_bounds, config.max_resultant_degree) {
        return report(Status::DegreeBoundExceeded, degree_bounds, Vec::new(), None);
    }
    if crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1).is_err() {
        return report(Status::BudgetExhausted, degree_bounds, Vec::new(), None);
    }
    let storage = || report(Status::StorageUnavailable, degree_bounds, Vec::new(), None);
    let exhausted = || report(Status::BudgetExhausted, degree_bounds, Vec::new(), None);
    let mut samples = match grid_rows((0..order + 1).map(|_| {
        interpolation::zero_cube(
            degree_bounds[0] + 1,
            degree_bounds[1] + 1,
            degree_bounds[2] + 1,
        )
    })) {
        Ok(samples) => samples,
        Err(failure) => {
            return report(
                constrained_minor_status(failure),
                degree_bounds,
                Vec::new(),
                None,
            );
        }
    };
    for first in 0..=degree_bounds[0] {
        let first_value = Real::from(first as u64);
        for second in 0..=degree_bounds[1] {
            let second_value = Real::from(second as u64);
            for third in 0..=degree_bounds[2] {
                if check_grid_work().is_err() {
                    return exhausted();
                }
                let third_value = Real::from(third as u64);
                let Ok(mut fiber) = evaluate_quadrivariate_at_first_three_parameters(
                    polynomial,
                    &first_value,
                    &second_value,
                    &third_value,
                ) else {
                    return storage();
                };
                if check_grid_work().is_err() {
                    return exhausted();
                }
                fiber.resize(polynomial_degree + 1, Real::zero());
                fiber.truncate(polynomial_degree + 1);
                let coefficients = match subresultant_coefficients(
                    &fiber,
                    &constraint,
                    order,
                    config.min_precision,
                ) {
                    Ok(coefficients) => coefficients,
                    Err(MinorFailure::StorageUnavailable) => {
                        return report(Status::StorageUnavailable, degree_bounds, Vec::new(), None);
                    }
                    Err(MinorFailure::Determinant(error)) => {
                        return report(
                            Status::DeterminantError,
                            degree_bounds,
                            Vec::new(),
                            Some(error),
                        );
                    }
                };
                for (coefficient_samples, coefficient) in samples.iter_mut().zip(coefficients) {
                    coefficient_samples[first][second][third] = coefficient;
                }
            }
        }
    }
    let coefficients = match grid_rows(
        samples
            .iter()
            .map(|row| interpolate_rectangular_tensor_cube(row, config.min_precision)),
    ) {
        Ok(rows) => rows,
        Err(error) => {
            return report(
                constrained_minor_status(error),
                degree_bounds,
                Vec::new(),
                None,
            );
        }
    };
    report(Status::Constructed, degree_bounds, coefficients, None)
}

/// Extract the coefficient of one power of the eliminated variable, preserving the
/// original order of the other two axes. Missing entries contribute zero.
fn trivariate_axis_coefficient_bivariate(
    polynomial: &TrivariatePolynomial,
    eliminated_axis: TrivariatePolynomialAxis,
    power: usize,
) -> Result<BivariatePolynomial, InterpolationFailure> {
    let dimensions = [
        polynomial.coefficients.len(),
        polynomial
            .coefficients
            .iter()
            .map(Vec::len)
            .max()
            .unwrap_or(0),
        polynomial
            .coefficients
            .iter()
            .flat_map(|rows| rows.iter())
            .map(Vec::len)
            .max()
            .unwrap_or(0),
    ];
    let eliminated_index = eliminated_axis.index();
    let retained_axes = match eliminated_axis {
        TrivariatePolynomialAxis::First => [1, 2],
        TrivariatePolynomialAxis::Second => [0, 2],
        TrivariatePolynomialAxis::Third => [0, 1],
    };
    let mut coefficients = zero_grid(dimensions[retained_axes[0]], dimensions[retained_axes[1]])?;
    for (first, rows) in polynomial.coefficients.iter().enumerate() {
        for (second, row) in rows.iter().enumerate() {
            for (third, coefficient) in row.iter().enumerate() {
                let exponents = [first, second, third];
                if exponents[eliminated_index] == power {
                    coefficients[exponents[retained_axes[0]]][exponents[retained_axes[1]]] =
                        coefficient.clone();
                }
            }
        }
    }
    Ok(finish_bivariate(coefficients)?)
}

/// Final status for a curve intersection resultant report.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum CurveIntersectionResultantStatus {
    /// The retained-parameter resultant polynomial was constructed exactly.
    Constructed,
    /// A coordinate grid, zero result, matrix, sample or interpolation
    /// row could not be reserved. No fallback followed the refusal.
    StorageUnavailable,
    /// The enclosing operation declined this algebraic elimination.
    BudgetExhausted,
    /// A required coordinate, weight, or bivariate equation had no stored coefficients.
    EmptyCoordinatePolynomial,
    /// A coefficient remained unknown after bounded refinement and the strict
    /// exact predicate cascade.
    UndecidedCoefficient,
    /// The degree bound exceeded the configured cap or its inclusive sample count exceeded `usize`.
    DegreeBoundExceeded,
    /// A sampled Sylvester resultant failed.
    ResultantError,
    /// Exact interpolation required a division that failed.
    InterpolationDivisionFailed,
    /// A homogeneous rational curve had certified zero weight everywhere.
    InvalidHomogeneousWeight,
}

/// Temporary exact values used only by polynomial interpolation.
struct PolynomialSample {
    /// Retained-parameter node at which the ordinate was computed.
    parameter_value: Real,
    /// Exact ordinate, including the sign and scale required by reconstruction.
    value: Real,
}

/// Exact report for eliminating one parameter from two parametric curves.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveIntersectionResultantReport {
    /// Final construction status.
    pub status: CurveIntersectionResultantStatus,
    /// Parameter that remains in `resultant_coefficients`.
    pub retained_parameter: CurveResultantParameter,
    /// Parameter eliminated by the Sylvester resultant.
    pub eliminated_parameter: CurveResultantParameter,
    /// Conservative degree bound used to choose interpolation samples, saturated at `usize::MAX`.
    pub degree_bound: usize,
    /// Resultant polynomial coefficients in ascending retained-parameter power
    /// order. Empty unless `status == Constructed`.
    pub resultant_coefficients: Vec<Real>,
    /// Sampled resultant error, if construction failed at that boundary.
    pub resultant_error: Option<UnivariateResultantError>,
}

/// Final status for a rational lift of the eliminated system parameter.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum CurveIntersectionParameterLiftStatus {
    /// Every requested parameter-recovery polynomial was constructed exactly.
    Constructed,
    /// A checked row or table could not be reserved during
    /// elimination or interpolation. Retry without partial evidence.
    StorageUnavailable,
    /// The enclosing operation declined this cofactor interpolation.
    BudgetExhausted,
    /// At least one bivariate equation was empty.
    EmptyEquation,
    /// A coefficient remained unknown after bounded refinement and the strict
    /// exact predicate cascade.
    UndecidedCoefficient,
    /// One equation is constant in the eliminated parameter, so a linear
    /// common-root lift cannot certify the pairing.
    UnsupportedEliminatedDegree,
    /// The cofactor degree exceeded the configured cap or its inclusive sample count exceeded `usize`.
    DegreeBoundExceeded,
    /// An exact cofactor determinant could not be constructed.
    DeterminantError,
    /// A divided difference could not be evaluated during cofactor interpolation.
    InterpolationFailed,
}

/// One exact adjugate ratio for lifting the eliminated parameter.
///
/// At a retained root with a finite common root and Sylvester nullity one,
/// at least one returned denominator is nonzero and
/// `eliminated = numerator(retained) / denominator(retained)`.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveIntersectionParameterLiftMap {
    /// Sylvester row whose two signed cofactors define this ratio.
    pub cofactor_row: usize,
    /// Numerator coefficients in ascending retained-parameter power order.
    pub numerator_coefficients: Vec<Real>,
    /// Denominator coefficients in ascending retained-parameter power order.
    pub denominator_coefficients: Vec<Real>,
}

/// Exact report for linear common-root lifts of one bivariate system parameter.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveIntersectionParameterLiftReport {
    /// Final construction status.
    pub status: CurveIntersectionParameterLiftStatus,
    /// Parameter supplied to every returned rational map.
    pub retained_parameter: CurveResultantParameter,
    /// Parameter produced by every returned rational map.
    pub lifted_parameter: CurveResultantParameter,
    /// Conservative interpolation degree used for every signed cofactor, saturated at `usize::MAX`.
    pub degree_bound: usize,
    /// Candidate adjugate ratios. Identically zero denominators are omitted.
    pub maps: Vec<CurveIntersectionParameterLiftMap>,
    /// Exact determinant failure, when construction stopped at that boundary.
    pub determinant_error: Option<BareissError>,
}

/// Final status for one generic positive-dimensional component of a bivariate system.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BivariatePolynomialComponentStatus {
    /// A checked sample, interpolation, factor, GCD or quotient
    /// reservation failed. No component or residual equations are available.
    StorageUnavailable,
    /// The active operation budget declined common-component discovery.
    BudgetExhausted,
    /// A rational map for one generic linear fiber factor was constructed.
    Rational,
    /// A non-linear generic common-fiber polynomial was constructed exactly.
    Implicit,
    /// At least one bivariate equation was empty.
    EmptyEquation,
    /// A coefficient remained unknown after bounded refinement and the strict
    /// exact predicate cascade.
    UndecidedCoefficient,
    /// One equation is constant in the prospective lifted parameter.
    UnsupportedLiftedDegree,
    /// The coefficient degree exceeded the configured cap or its inclusive sample count exceeded `usize`.
    DegreeBoundExceeded,
    /// No supported component could be extracted from the generic common fiber.
    NoSupportedComponent,
    /// An exact subresultant determinant could not be constructed.
    DeterminantError,
    /// Exact coefficient interpolation did not complete.
    InterpolationFailed,
    /// The constructed component did not divide both authored equations exactly.
    DivisionFailed,
}

/// One exact positive-dimensional bivariate component and its residual system.
///
/// When `status` is [`BivariatePolynomialComponentStatus::Rational`],
/// the prospective lifted parameter is `numerator(retained) / denominator(retained)`.
/// When it is [`BivariatePolynomialComponentStatus::Implicit`],
/// `implicit_component` contains the primitive bivariate common-fiber
/// polynomial. Geometry callers must still certify the finite real branches
/// admitted by the authored parameter domains and geometric predicates.
#[derive(Clone, Debug, PartialEq)]
pub struct BivariatePolynomialComponentReport {
    /// Final construction status.
    pub status: BivariatePolynomialComponentStatus,
    /// Parameter retained while constructing the generic common fiber.
    pub retained_parameter: CurveResultantParameter,
    /// Parameter lifted by the generic common fiber.
    pub lifted_parameter: CurveResultantParameter,
    /// Conservative interpolation degree for the selected construction, saturated at `usize::MAX`.
    pub degree_bound: usize,
    /// Rational-map numerator in ascending retained-parameter power order.
    pub numerator_coefficients: Vec<Real>,
    /// Rational-map denominator in ascending retained-parameter power order.
    pub denominator_coefficients: Vec<Real>,
    /// Primitive non-linear common-fiber polynomial, when the component is not
    /// representable by a supported rational-linear map.
    pub implicit_component: Option<BivariatePolynomial>,
    /// Both authored equations after exact division by the published component.
    /// Present for rational and implicit component reports.
    ///
    /// Geometry callers must solve this residual system as well as transport
    /// the positive-dimensional component. A component and isolated contacts
    /// may coexist in one authored system.
    pub reduced_equations: Option<[BivariatePolynomial; 2]>,
    /// Exact determinant failure, when construction stopped at that boundary.
    pub determinant_error: Option<BareissError>,
}

/// Eliminates one parameter from two exact bivariate polynomial equations.
///
/// Both equations use [`BivariatePolynomial`]'s `(first, second)` coefficient
/// order. Rational systems of modest dimension use a fraction-free polynomial
/// determinant. Other systems interpolate exact values. For a constant fiber
/// the diagonal determinant is its value raised to the other generic degree.
/// For two positive degrees the samples skip certified degree drops. Only the
/// resulting polynomial is retained. It is candidate evidence only; callers
/// must replay isolated roots against their original equations and geometric
/// branch conditions.
/// With the second axis retained, both input equations are negated before
/// elimination to match the curve wrappers' coordinate-difference convention.
/// If both equations are independent of the eliminated parameter and neither
/// is identically zero, the empty determinant is one. Find their common
/// retained-coordinate roots directly in that case.
/// A work budget charges one promotion after degree admission, before the
/// determinant or interpolation. A declined degree limit consumes no promotion
/// unit, so the complete continuation shares the same remaining allowance.
/// Refused symbolic matrix, product and exact quotient rows return
/// [`CurveIntersectionResultantStatus::StorageUnavailable`]. A work or
/// coefficient limit observed during elimination returns
/// [`CurveIntersectionResultantStatus::BudgetExhausted`]. Neither outcome
/// publishes coefficients or starts a fallback. Storage refusal
/// during interpolation also gives `StorageUnavailable`. Scalar
/// magnitudes and individual sampled determinants allocate separately.
pub fn resultant_bivariate_polynomial_system(
    first_equation: &BivariatePolynomial,
    second_equation: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    config: CurveIntersectionResultantConfig,
) -> CurveIntersectionResultantReport {
    let eliminated_parameter = match retained_parameter {
        CurveResultantParameter::First => CurveResultantParameter::Second,
        CurveResultantParameter::Second => CurveResultantParameter::First,
    };
    if crate::work_budget::exhaustion().is_some() {
        return exhausted_resultant_report(retained_parameter, 0);
    }
    if bivariate_polynomial_is_empty(first_equation)
        || bivariate_polynomial_is_empty(second_equation)
    {
        return curve_resultant_report(
            CurveIntersectionResultantStatus::EmptyCoordinatePolynomial,
            retained_parameter,
            eliminated_parameter,
            0,
            Vec::new(),
            None,
        );
    }

    let Ok(first_degree) = certified_bivariate_degree(first_equation, config.min_precision) else {
        return undecided_report(retained_parameter, eliminated_parameter);
    };
    let Ok(second_degree) = certified_bivariate_degree(second_equation, config.min_precision)
    else {
        return undecided_report(retained_parameter, eliminated_parameter);
    };
    if first_degree.is_none() || second_degree.is_none() {
        let (status, coefficients) = match array_row([Real::zero()]) {
            Ok(row) => (CurveIntersectionResultantStatus::Constructed, row),
            Err(_) => (
                CurveIntersectionResultantStatus::StorageUnavailable,
                Vec::new(),
            ),
        };
        return curve_resultant_report(
            status,
            retained_parameter,
            eliminated_parameter,
            0,
            coefficients,
            None,
        );
    }
    let first_degree = first_degree.expect("nonzero bivariate equation has a bidegree");
    let second_degree = second_degree.expect("nonzero bivariate equation has a bidegree");
    let (first_retained_degree, first_eliminated_degree) =
        oriented_bidegree(first_degree, retained_parameter);
    let (second_retained_degree, second_eliminated_degree) =
        oriented_bidegree(second_degree, retained_parameter);
    let degree_bound = minor_degree_bound(
        second_eliminated_degree,
        first_retained_degree,
        first_eliminated_degree,
        second_retained_degree,
    );
    if interpolation_grid_exceeds_budget([degree_bound], config.max_resultant_degree) {
        return curve_resultant_report(
            CurveIntersectionResultantStatus::DegreeBoundExceeded,
            retained_parameter,
            eliminated_parameter,
            degree_bound,
            Vec::new(),
            None,
        );
    }

    if crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1).is_err() {
        return exhausted_resultant_report(retained_parameter, degree_bound);
    }

    // Rational coefficient systems with a modest determinant dimension are
    // substantially cheaper to eliminate as one polynomial determinant than
    // as `degree_bound + 1` independent exact determinants followed by dense
    // interpolation. Equal eliminated degrees use the half-size Bezout matrix;
    // other small systems retain sparse Sylvester rows. Fraction-free
    // polynomial elimination keeps intermediate degrees at minor size and
    // uses quadratic matrix storage instead of exponential subset state.
    // Publish that polynomial directly: interpolation samples are temporary
    // construction data, not additional elimination evidence.
    let sylvester_dimension = first_eliminated_degree + second_eliminated_degree;
    let rational_coefficients = bivariate_has_only_rational_coefficients(first_equation)
        && bivariate_has_only_rational_coefficients(second_equation);
    let symbolic_resultant = if !rational_coefficients {
        Ok(None)
    } else if first_eliminated_degree == second_eliminated_degree && first_eliminated_degree <= 12 {
        symbolic_bivariate_bezout_resultant(
            first_equation,
            second_equation,
            retained_parameter,
            first_eliminated_degree,
        )
    } else if sylvester_dimension <= 12 {
        symbolic_bivariate_sylvester_resultant(
            first_equation,
            second_equation,
            retained_parameter,
            first_eliminated_degree,
            second_eliminated_degree,
        )
        .map_err(|_| CurveIntersectionResultantStatus::StorageUnavailable)
    } else {
        Ok(None)
    };
    if crate::work_budget::exhaustion().is_some() {
        return exhausted_resultant_report(retained_parameter, degree_bound);
    }
    let symbolic_resultant = match symbolic_resultant {
        Ok(candidate) => candidate,
        Err(status) => {
            return curve_resultant_report(
                status,
                retained_parameter,
                eliminated_parameter,
                degree_bound,
                Vec::new(),
                None,
            );
        }
    };
    if let Some(resultant_coefficients) = symbolic_resultant {
        let Ok(resultant_coefficients) =
            trim_trailing_zeroes(resultant_coefficients, config.min_precision)
        else {
            return undecided_report(retained_parameter, eliminated_parameter);
        };
        return curve_resultant_report(
            CurveIntersectionResultantStatus::Constructed,
            retained_parameter,
            eliminated_parameter,
            degree_bound,
            resultant_coefficients,
            None,
        );
    }

    let storage = || {
        curve_resultant_report(
            CurveIntersectionResultantStatus::StorageUnavailable,
            retained_parameter,
            eliminated_parameter,
            degree_bound,
            Vec::new(),
            None,
        )
    };
    let Ok(mut samples) = reserved_row(degree_bound + 1) else {
        return storage();
    };
    let mut index = 0_usize;
    while samples.len() <= degree_bound {
        if check_grid_work().is_err() {
            return exhausted_resultant_report(retained_parameter, degree_bound);
        }
        let parameter_value = Real::from(index as u64);
        index += 1;
        let Ok(mut first) = evaluate_bivariate_at_retained_parameter(
            first_equation,
            &parameter_value,
            retained_parameter,
        ) else {
            return storage();
        };
        let Ok(mut second) = evaluate_bivariate_at_retained_parameter(
            second_equation,
            &parameter_value,
            retained_parameter,
        ) else {
            return storage();
        };
        // Existing curve-resultant callers define both coordinate differences
        // as retained minus eliminated. Preserve that orientation when the
        // second authored parameter is retained.
        if retained_parameter == CurveResultantParameter::Second {
            first
                .iter_mut()
                .for_each(|coefficient| *coefficient = -coefficient.clone());
            second
                .iter_mut()
                .for_each(|coefficient| *coefficient = -coefficient.clone());
        }
        // With a constant fiber the generic Sylvester matrix is diagonal.
        // Its specialization depends only on that constant and the other
        // fiber's generic degree, even at a degree drop of either input.
        if first_eliminated_degree == 0 || second_eliminated_degree == 0 {
            let value = if first_eliminated_degree == 0 {
                real_pow(&first[0], second_eliminated_degree)
            } else {
                real_pow(&second[0], first_eliminated_degree)
            };
            samples.push(PolynomialSample {
                parameter_value,
                value,
            });
            continue;
        }
        let (Ok(first_sample_degree), Ok(second_sample_degree)) = (
            certified_nonzero_degree(&first, config.min_precision),
            certified_nonzero_degree(&second, config.min_precision),
        ) else {
            return undecided_report(retained_parameter, eliminated_parameter);
        };
        // Specializing the retained parameter may cancel an eliminated
        // leading coefficient. A lower-degree Sylvester determinant is not the
        // specialization of the generic resultant, so replace that sample.
        if first_sample_degree != Some(first_eliminated_degree)
            || second_sample_degree != Some(second_eliminated_degree)
        {
            continue;
        }
        // Rationality was established from every original coefficient, so
        // specialization stays in that exact field. Samples need only the
        // value; constructing and discarding pivot reports loses useful work.
        let sampled = if rational_coefficients {
            resultant_exact_rational_polynomials_value(&first, &second, config.min_precision)
        } else {
            resultant_univariate_polynomials(&first, &second, config.min_precision)
                .map(|report| report.resultant)
        };
        let resultant = match sampled {
            Ok(value) => value,
            Err(error) => {
                return curve_resultant_report(
                    match error {
                        UnivariateResultantError::StorageUnavailable => {
                            CurveIntersectionResultantStatus::StorageUnavailable
                        }
                        UnivariateResultantError::WorkDenied(_) => {
                            CurveIntersectionResultantStatus::BudgetExhausted
                        }
                        _ => CurveIntersectionResultantStatus::ResultantError,
                    },
                    retained_parameter,
                    eliminated_parameter,
                    degree_bound,
                    Vec::new(),
                    Some(error),
                );
            }
        };
        samples.push(PolynomialSample {
            parameter_value,
            value: resultant,
        });
    }

    let resultant_coefficients = match interpolate_samples(&samples, config.min_precision) {
        Ok(coefficients) => coefficients,
        Err(failure) => {
            return curve_resultant_report(
                match failure {
                    InterpolationFailure::StorageUnavailable => {
                        CurveIntersectionResultantStatus::StorageUnavailable
                    }
                    InterpolationFailure::BudgetExhausted => {
                        CurveIntersectionResultantStatus::BudgetExhausted
                    }
                    InterpolationFailure::Division => {
                        CurveIntersectionResultantStatus::InterpolationDivisionFailed
                    }
                    InterpolationFailure::UndecidedCoefficient => {
                        CurveIntersectionResultantStatus::UndecidedCoefficient
                    }
                },
                retained_parameter,
                eliminated_parameter,
                degree_bound,
                Vec::new(),
                None,
            );
        }
    };
    let Ok(resultant_coefficients) =
        trim_trailing_zeroes(resultant_coefficients, config.min_precision)
    else {
        return curve_resultant_report(
            CurveIntersectionResultantStatus::UndecidedCoefficient,
            retained_parameter,
            eliminated_parameter,
            degree_bound,
            Vec::new(),
            None,
        );
    };
    curve_resultant_report(
        CurveIntersectionResultantStatus::Constructed,
        retained_parameter,
        eliminated_parameter,
        degree_bound,
        resultant_coefficients,
        None,
    )
}

/// Select the integer determinant path when every stored coefficient exposes an exact
/// rational representation.
fn bivariate_has_only_rational_coefficients(polynomial: &BivariatePolynomial) -> bool {
    polynomial
        .coefficients
        .iter()
        .flatten()
        .all(|coefficient| coefficient.exact_rational_ref().is_some())
}

/// Supplies ascending-power polynomial arithmetic to the generic Bézout matrix
/// builder. The determinant stage separately clears rational row content.
struct NativePolynomialArithmetic;
impl crate::bareiss::DeterminantArithmetic<Vec<Real>> for NativePolynomialArithmetic {
    /// Exact ring arithmetic needs no division. Failure to reserve an
    /// entry must stop before any interpolation fallback.
    type Error = TryReserveError;
    /// Embed a scalar in the constant coefficient of the retained variable.
    fn constant(&mut self, value: &Real) -> Result<Vec<Real>, Self::Error> {
        crate::root_isolation::copy_row(std::slice::from_ref(value))
    }
    /// Add like powers, dropping provably zero trailing coefficients.
    fn add(&mut self, a: &Vec<Real>, b: &Vec<Real>) -> Result<Vec<Real>, Self::Error> {
        add_exact_polynomials(a, b)
    }
    /// Convolve power coefficients for a product in the retained variable.
    fn multiply(&mut self, a: &Vec<Real>, b: &Vec<Real>) -> Result<Vec<Real>, Self::Error> {
        multiply_exact_polynomials(a, b)
    }
    /// Multiply every stored coefficient by the supplied scalar.
    fn scale(&mut self, value: &Vec<Real>, scale: &Real) -> Result<Vec<Real>, Self::Error> {
        scale_exact_polynomial(value, scale)
    }
    /// Reverse each coefficient sign while preserving the stored powers.
    fn negate(&mut self, value: Vec<Real>) -> Result<Vec<Real>, Self::Error> {
        Ok(value.into_iter().map(|c| -c).collect())
    }
}
impl crate::resultant::BezoutArithmetic<Vec<Real>> for NativePolynomialArithmetic {
    /// Form the signed polynomial difference required by the Bézout entries.
    fn subtract(&mut self, a: &Vec<Real>, b: &Vec<Real>) -> Result<Vec<Real>, Self::Error> {
        subtract_exact_polynomials(a, b)
    }
    /// Accept a zero matrix entry only when every coefficient has a zero proof.
    fn is_zero(&mut self, value: &Vec<Real>) -> Result<bool, Self::Error> {
        Ok(exact_polynomial_is_zero(value))
    }
}

/// Form the smaller Bézout matrix for two fibers of equal degree and correct its
/// determinant sign to the Sylvester convention. Invalid degrees decline
/// the method. Propagate a refused row or matrix before any fallback.
fn symbolic_bivariate_bezout_resultant(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    eliminated_degree: usize,
) -> Result<Option<Vec<Real>>, CurveIntersectionResultantStatus> {
    let unavailable = |_: TryReserveError| CurveIntersectionResultantStatus::StorageUnavailable;
    let mut first =
        fiber_coefficient_polynomials(first, retained_parameter).map_err(unavailable)?;
    let mut second =
        fiber_coefficient_polynomials(second, retained_parameter).map_err(unavailable)?;
    first.truncate(eliminated_degree + 1);
    second.truncate(eliminated_degree + 1);
    if first.len() != eliminated_degree + 1 || second.len() != eliminated_degree + 1 {
        return Ok(None);
    }
    let matrix = crate::resultant::bezout_matrix_with(
        &first,
        &second,
        eliminated_degree,
        Vec::new(),
        &mut NativePolynomialArithmetic,
    )
    .map_err(unavailable)?
    // Both input lengths have been checked. The only remaining
    // reason for an absent matrix is an unrepresentable or refused table.
    .ok_or(CurveIntersectionResultantStatus::StorageUnavailable)?;
    let Some(mut determinant) =
        determinant_polynomial_matrix(&matrix, eliminated_degree).map_err(unavailable)?
    else {
        return Ok(None);
    };
    if !(eliminated_degree * eliminated_degree.saturating_sub(1) / 2).is_multiple_of(2) {
        determinant
            .iter_mut()
            .for_each(|coefficient| *coefficient = -coefficient.clone());
    }
    Ok(Some(determinant))
}

/// Lay out the two shifted coefficient blocks in descending eliminated powers. Negate
/// both equations for the second-axis convention and compute their polynomial
/// determinant. Reserve the table and each copied entry before writing.
fn symbolic_bivariate_sylvester_resultant(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    first_eliminated_degree: usize,
    second_eliminated_degree: usize,
) -> Result<Option<Vec<Real>>, TryReserveError> {
    let mut first = fiber_coefficient_polynomials(first, retained_parameter)?;
    let mut second = fiber_coefficient_polynomials(second, retained_parameter)?;
    first.truncate(first_eliminated_degree + 1);
    second.truncate(second_eliminated_degree + 1);
    let dimension = first_eliminated_degree.saturating_add(second_eliminated_degree);
    let size = dimension.saturating_mul(dimension);
    let mut matrix = reserved_row(size)?;
    matrix.resize_with(size, Vec::new);
    let negate = retained_parameter == CurveResultantParameter::Second;
    let oriented = |polynomial: &[Real]| {
        let mut row = crate::root_isolation::copy_row(polynomial)?;
        if negate {
            for value in &mut row {
                *value = -value.clone();
            }
        }
        Ok::<_, TryReserveError>(row)
    };
    for row in 0..second_eliminated_degree {
        for (degree, coefficient) in first.iter().enumerate() {
            matrix[row * dimension + row + first_eliminated_degree - degree] =
                oriented(coefficient)?;
        }
    }
    for row in 0..first_eliminated_degree {
        for (degree, coefficient) in second.iter().enumerate() {
            matrix[(second_eliminated_degree + row) * dimension + row + second_eliminated_degree
                - degree] = oriented(coefficient)?;
        }
    }

    determinant_polynomial_matrix(&matrix, dimension)
}

/// Clear rational content row by row, compute the integer-polynomial determinant, and
/// restore its signed scale. The empty determinant is one and a zero row gives zero.
/// Refusing the integer matrix, a row scale, a Bareiss update or the
/// final scalar slots is an error. Check the work scope on a decline.
fn determinant_polynomial_matrix(
    matrix: &[Vec<Real>],
    dimension: usize,
) -> Result<Option<Vec<Real>>, TryReserveError> {
    if dimension.checked_mul(dimension) != Some(matrix.len()) {
        return Ok(None);
    }
    if dimension == 0 {
        return crate::root_isolation::copy_row(&[Real::one()]).map(Some);
    }
    let mut integers = reserved_row(matrix.len())?;
    let mut determinant_scale = Rational::one();
    for row in matrix.chunks(dimension) {
        let length = row
            .iter()
            .fold(0usize, |sum, entry| sum.saturating_add(entry.len()));
        let mut coefficients = reserved_row(length)?;
        for coefficient in row.iter().flatten() {
            let Some(value) = coefficient.exact_rational_ref() else {
                return Ok(None);
            };
            coefficients.push(value);
        }
        let mut normalized = Vec::new();
        Rational::write_primitive_bigint_ratio(&coefficients, &mut normalized)?;
        let Some((source, target)) = coefficients
            .iter()
            .zip(&normalized)
            .find(|(source, _)| !source.is_zero())
        else {
            return crate::root_isolation::copy_row(&[Real::zero()]).map(Some);
        };
        determinant_scale *= *source / Rational::from_bigint(target.clone());
        let mut normalized = normalized.into_iter();
        for entry in row {
            let mut polynomial = reserved_row(entry.len())?;
            polynomial.extend(normalized.by_ref().take(entry.len()));
            integers.push(polynomial);
        }
        debug_assert!(normalized.next().is_none());
    }
    let Some(determinant) = determinant_integer_polynomial_matrix(integers, dimension)? else {
        return Ok(None);
    };
    let mut output = reserved_row(determinant.len())?;
    output.extend(
        determinant
            .into_iter()
            .map(|coefficient| Real::new(Rational::from_bigint(coefficient) * &determinant_scale)),
    );
    Ok(Some(output))
}

/// Constructs rational lifts for the eliminated parameter of a bivariate system.
///
/// The certified degrees determine the Sylvester dimensions. Ignore
/// trailing zero padding and replace samples that lose degree.
/// After specializing the retained parameter, the Sylvester matrix annihilates
/// `[u^(n-1), ..., u, 1]` at every common root `u`. When that matrix has
/// nullity one, any nonzero adjugate column is a scalar multiple of this power
/// vector, so the ratio of its last two entries is exactly `u`. This function
/// interpolates those signed cofactors as exact polynomials of the retained
/// parameter. Callers must still prove that a denominator is nonzero at their
/// retained root and replay the resulting rational image against the intended
/// lifted-root interval.
/// A work budget charges one promotion before cofactor sampling, after degree
/// admission. A degree-limited request spends no promotion unit.
/// A stop discards every map and retains a nested cofactor denial.
/// Nullity one alone may describe a common root at infinity after both
/// leading coefficients vanish. A zero denominator cannot lift a finite root.
pub fn linear_parameter_lifts_bivariate_polynomial_system(
    first_equation: &BivariatePolynomial,
    second_equation: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    config: CurveIntersectionResultantConfig,
) -> CurveIntersectionParameterLiftReport {
    let lifted_parameter = opposite_parameter(retained_parameter);
    if crate::work_budget::exhaustion().is_some() {
        return parameter_lift_report(
            CurveIntersectionParameterLiftStatus::BudgetExhausted,
            retained_parameter,
            lifted_parameter,
            0,
            Vec::new(),
            None,
        );
    }
    if bivariate_polynomial_is_empty(first_equation)
        || bivariate_polynomial_is_empty(second_equation)
    {
        return parameter_lift_report(
            CurveIntersectionParameterLiftStatus::EmptyEquation,
            retained_parameter,
            lifted_parameter,
            0,
            Vec::new(),
            None,
        );
    }
    let (Ok(first_degree), Ok(second_degree)) = (
        certified_bivariate_degree(first_equation, config.min_precision),
        certified_bivariate_degree(second_equation, config.min_precision),
    ) else {
        return parameter_lift_report(
            CurveIntersectionParameterLiftStatus::UndecidedCoefficient,
            retained_parameter,
            lifted_parameter,
            0,
            Vec::new(),
            None,
        );
    };
    let (Some(first_degree), Some(second_degree)) = (first_degree, second_degree) else {
        return parameter_lift_report(
            CurveIntersectionParameterLiftStatus::UnsupportedEliminatedDegree,
            retained_parameter,
            lifted_parameter,
            0,
            Vec::new(),
            None,
        );
    };
    let (first_retained_degree, first_lifted_degree) =
        oriented_bidegree(first_degree, retained_parameter);
    let (second_retained_degree, second_lifted_degree) =
        oriented_bidegree(second_degree, retained_parameter);
    if first_lifted_degree == 0 || second_lifted_degree == 0 {
        return parameter_lift_report(
            CurveIntersectionParameterLiftStatus::UnsupportedEliminatedDegree,
            retained_parameter,
            lifted_parameter,
            0,
            Vec::new(),
            None,
        );
    }
    let sylvester_dimension = first_lifted_degree + second_lifted_degree;
    let retained_entry_degree = first_retained_degree.max(second_retained_degree);
    let degree_bound = (sylvester_dimension - 1).saturating_mul(retained_entry_degree);
    if interpolation_grid_exceeds_budget([degree_bound], config.max_resultant_degree) {
        return parameter_lift_report(
            CurveIntersectionParameterLiftStatus::DegreeBoundExceeded,
            retained_parameter,
            lifted_parameter,
            degree_bound,
            Vec::new(),
            None,
        );
    }

    if crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1).is_err() {
        return parameter_lift_report(
            CurveIntersectionParameterLiftStatus::BudgetExhausted,
            retained_parameter,
            lifted_parameter,
            degree_bound,
            Vec::new(),
            None,
        );
    }
    let failed = |status, error| {
        parameter_lift_report(
            status,
            retained_parameter,
            lifted_parameter,
            degree_bound,
            Vec::new(),
            error,
        )
    };
    let storage = || {
        failed(
            CurveIntersectionParameterLiftStatus::StorageUnavailable,
            None,
        )
    };
    let exhausted = || failed(CurveIntersectionParameterLiftStatus::BudgetExhausted, None);
    let Ok(mut parameters) = reserved_row(degree_bound + 1) else {
        return storage();
    };
    let Ok(mut numerators) = sample_rows(sylvester_dimension, degree_bound + 1) else {
        return storage();
    };
    let Ok(mut denominators) = sample_rows(sylvester_dimension, degree_bound + 1) else {
        return storage();
    };
    let mut sample_index = 0_usize;
    while parameters.len() <= degree_bound {
        if check_grid_work().is_err() {
            return exhausted();
        }
        let parameter = Real::from(sample_index as u64);
        sample_index += 1;
        let Ok(first) = evaluate_bivariate_at_retained_parameter(
            first_equation,
            &parameter,
            retained_parameter,
        ) else {
            return storage();
        };
        let Ok(second) = evaluate_bivariate_at_retained_parameter(
            second_equation,
            &parameter,
            retained_parameter,
        ) else {
            return storage();
        };
        let (Ok(first_sample_degree), Ok(second_sample_degree)) = (
            certified_nonzero_degree(&first, config.min_precision),
            certified_nonzero_degree(&second, config.min_precision),
        ) else {
            return parameter_lift_report(
                CurveIntersectionParameterLiftStatus::UndecidedCoefficient,
                retained_parameter,
                lifted_parameter,
                degree_bound,
                Vec::new(),
                None,
            );
        };
        if first_sample_degree != Some(first_lifted_degree)
            || second_sample_degree != Some(second_lifted_degree)
        {
            continue;
        }
        // The matrix builder uses slice lengths as degrees. Only pass
        // the certified ranges, even for explicitly padded input rows.
        let Ok(sylvester) = sylvester_matrix(
            &first[..=first_lifted_degree],
            &second[..=second_lifted_degree],
        ) else {
            return storage();
        };
        for cofactor_row in 0..sylvester_dimension {
            let cofactor =
                |column| signed_cofactor(&sylvester, cofactor_row, column, config.min_precision);
            let determinant_failure = |error| {
                let status = match error {
                    BareissError::StorageUnavailable => {
                        CurveIntersectionParameterLiftStatus::StorageUnavailable
                    }
                    BareissError::WorkDenied(_) => {
                        CurveIntersectionParameterLiftStatus::BudgetExhausted
                    }
                    _ => CurveIntersectionParameterLiftStatus::DeterminantError,
                };
                failed(status, Some(error))
            };
            let numerator = match cofactor(sylvester_dimension - 2) {
                Ok(value) => value,
                Err(error) => return determinant_failure(error),
            };
            let denominator = match cofactor(sylvester_dimension - 1) {
                Ok(value) => value,
                Err(error) => return determinant_failure(error),
            };
            numerators[cofactor_row].push(numerator);
            denominators[cofactor_row].push(denominator);
        }
        parameters.push(parameter);
    }

    let Ok(mut maps) = reserved_row(sylvester_dimension) else {
        return storage();
    };
    for cofactor_row in 0..sylvester_dimension {
        let interpolation_failure = |error| {
            let status = match error {
                InterpolationFailure::StorageUnavailable => {
                    CurveIntersectionParameterLiftStatus::StorageUnavailable
                }
                InterpolationFailure::BudgetExhausted => {
                    CurveIntersectionParameterLiftStatus::BudgetExhausted
                }
                InterpolationFailure::UndecidedCoefficient => {
                    CurveIntersectionParameterLiftStatus::UndecidedCoefficient
                }
                InterpolationFailure::Division => {
                    CurveIntersectionParameterLiftStatus::InterpolationFailed
                }
            };
            failed(status, None)
        };
        let numerator = match interpolate_parameter_values(
            &parameters,
            &numerators[cofactor_row],
            config.min_precision,
        ) {
            Ok(row) => row,
            Err(e) => return interpolation_failure(e),
        };
        let denominator = match interpolate_parameter_values(
            &parameters,
            &denominators[cofactor_row],
            config.min_precision,
        ) {
            Ok(row) => row,
            Err(e) => return interpolation_failure(e),
        };
        let Ok(denominator_is_zero) = is_zero_polynomial(&denominator, config.min_precision) else {
            return parameter_lift_report(
                CurveIntersectionParameterLiftStatus::UndecidedCoefficient,
                retained_parameter,
                lifted_parameter,
                degree_bound,
                Vec::new(),
                None,
            );
        };
        if !denominator_is_zero {
            maps.push(CurveIntersectionParameterLiftMap {
                cofactor_row,
                numerator_coefficients: numerator,
                denominator_coefficients: denominator,
            });
        }
    }
    parameter_lift_report(
        CurveIntersectionParameterLiftStatus::Constructed,
        retained_parameter,
        lifted_parameter,
        degree_bound,
        maps,
        None,
    )
}

/// Extracts one exact generic common component and retains both residual equations.
///
/// The first nonzero subresultant of two polynomials in the lifted parameter
/// is their generic GCD up to retained-parameter content. The degree-one path
/// publishes a primitive rational map. Split quadratics and repeated cubics
/// retain their smaller rational-linear fast paths. Otherwise the first
/// nonzero higher subresultant is made primitive and monic, divided exactly
/// from both authored equations, and returned as an implicit component. A
/// sampled-fiber GCD fast path first interpolates the low-degree GCD after
/// scaling it by one authored leading coefficient; polynomial content removes
/// that scale, and exact division of both authored equations is the authority.
/// A missed sampled proposal permits the subresultant scan. A work
/// denial or storage refusal stops both paths. The scan can reach
/// the smaller lifted degree and retain an implicit correspondence. Callers
/// can apply the function again to the exact residual pair. A geometry caller
/// must still replay and decompose the finite real branches as documented by
/// [`BivariatePolynomialComponentReport`].
/// An identically zero equation adds no constraint: its companion supplies
/// the generic component, while the authored zero residual remains explicit.
/// One promotion admits discovery after degree-limit checks. The sampled GCD,
/// subresultant continuation, and exact division share that one attempt.
/// A refused sample, interpolation, content, residual or division row stops
/// the attempt before any other factor or fallback. Neither a partial
/// factor nor a partial residual pair is published. Scalar magnitudes
/// and the underlying determinant solver have separate allocations.
/// Work stops discard the factor and both quotients, including a
/// stop while restoring a zero residual.
pub fn parameter_component_bivariate_polynomial_system(
    first_equation: &BivariatePolynomial,
    second_equation: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    config: CurveIntersectionResultantConfig,
) -> BivariatePolynomialComponentReport {
    let report =
        construct_parameter_component(first_equation, second_equation, retained_parameter, config);
    if check_grid_work().is_err() {
        return component_report(
            BivariatePolynomialComponentStatus::BudgetExhausted,
            retained_parameter,
            report.lifted_parameter,
            report.degree_bound,
            Vec::new(),
            Vec::new(),
            None,
            report.determinant_error,
        );
    }
    report
}

/// Search the sampled and signed minor paths, leaving the final
/// work check to the caller after both residuals have been assembled.
fn construct_parameter_component(
    first_equation: &BivariatePolynomial,
    second_equation: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    config: CurveIntersectionResultantConfig,
) -> BivariatePolynomialComponentReport {
    let lifted_parameter = opposite_parameter(retained_parameter);
    if crate::work_budget::exhaustion().is_some() {
        return component_report(
            BivariatePolynomialComponentStatus::BudgetExhausted,
            retained_parameter,
            lifted_parameter,
            0,
            Vec::new(),
            Vec::new(),
            None,
            None,
        );
    }
    if bivariate_polynomial_is_empty(first_equation)
        || bivariate_polynomial_is_empty(second_equation)
    {
        return component_report(
            BivariatePolynomialComponentStatus::EmptyEquation,
            retained_parameter,
            lifted_parameter,
            0,
            Vec::new(),
            Vec::new(),
            None,
            None,
        );
    }
    let (Ok(first_degree), Ok(second_degree)) = (
        certified_bivariate_degree(first_equation, config.min_precision),
        certified_bivariate_degree(second_equation, config.min_precision),
    ) else {
        return component_report(
            BivariatePolynomialComponentStatus::UndecidedCoefficient,
            retained_parameter,
            lifted_parameter,
            0,
            Vec::new(),
            Vec::new(),
            None,
            None,
        );
    };
    if first_degree.is_none() != second_degree.is_none() {
        // gcd(F,0)=gcd(F,F). Reuse the same primitive factor discovery and
        // exact division proof, then restore the authored zero residual.
        // Certification above distinguishes an identically zero equation
        // from a coefficient or specialized fiber whose sign is undecided.
        let (equation, zero, zero_index) = if first_degree.is_none() {
            (second_equation, first_equation, 0)
        } else {
            (first_equation, second_equation, 1)
        };
        let mut report = parameter_component_bivariate_polynomial_system(
            equation,
            equation,
            retained_parameter,
            config,
        );
        if let Some(residual) = report.reduced_equations.as_mut() {
            let Ok(rows) = zero.copy_coefficients() else {
                return component_report(
                    BivariatePolynomialComponentStatus::StorageUnavailable,
                    retained_parameter,
                    lifted_parameter,
                    report.degree_bound,
                    Vec::new(),
                    Vec::new(),
                    None,
                    None,
                );
            };
            residual[zero_index] = BivariatePolynomial::new(rows);
        }
        return report;
    }
    let (Some(first_degree), Some(second_degree)) = (first_degree, second_degree) else {
        return component_report(
            BivariatePolynomialComponentStatus::NoSupportedComponent,
            retained_parameter,
            lifted_parameter,
            0,
            Vec::new(),
            Vec::new(),
            None,
            None,
        );
    };
    let (first_retained_degree, first_lifted_degree) =
        oriented_bidegree(first_degree, retained_parameter);
    let (second_retained_degree, second_lifted_degree) =
        oriented_bidegree(second_degree, retained_parameter);
    let terminal_degree = first_lifted_degree.min(second_lifted_degree);
    if terminal_degree == 0 {
        return component_report(
            BivariatePolynomialComponentStatus::UnsupportedLiftedDegree,
            retained_parameter,
            lifted_parameter,
            0,
            Vec::new(),
            Vec::new(),
            None,
            None,
        );
    }

    let degree_bound = if terminal_degree == 1 {
        if first_lifted_degree <= second_lifted_degree {
            first_retained_degree
        } else {
            second_retained_degree
        }
    } else {
        minor_degree_bound(
            second_lifted_degree - 1,
            first_retained_degree,
            first_lifted_degree - 1,
            second_retained_degree,
        )
    };
    if terminal_degree >= 2
        && interpolation_grid_exceeds_budget([degree_bound], config.max_resultant_degree)
    {
        return component_report(
            BivariatePolynomialComponentStatus::DegreeBoundExceeded,
            retained_parameter,
            lifted_parameter,
            degree_bound,
            Vec::new(),
            Vec::new(),
            None,
            None,
        );
    }
    if crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1).is_err() {
        return component_report(
            BivariatePolynomialComponentStatus::BudgetExhausted,
            retained_parameter,
            lifted_parameter,
            degree_bound,
            Vec::new(),
            Vec::new(),
            None,
            None,
        );
    }
    let failed = |status, degree, error| {
        component_report(
            status,
            retained_parameter,
            lifted_parameter,
            degree,
            Vec::new(),
            Vec::new(),
            None,
            error,
        )
    };
    if terminal_degree >= 2 {
        match sampled_common_fiber_component_report(
            first_equation,
            second_equation,
            retained_parameter,
            lifted_parameter,
            first_retained_degree,
            first_lifted_degree,
            second_retained_degree,
            second_lifted_degree,
            terminal_degree,
            config,
        ) {
            Ok(Some(report)) => return report,
            Ok(None) => {}
            Err(status) => {
                return failed(
                    status,
                    first_retained_degree.min(second_retained_degree),
                    None,
                );
            }
        }
    }
    if check_grid_work().is_err() {
        return failed(
            BivariatePolynomialComponentStatus::BudgetExhausted,
            degree_bound,
            None,
        );
    }
    let (rows, _) = match common_fiber_subresultant_coefficients(
        first_equation,
        second_equation,
        retained_parameter,
        first_retained_degree,
        first_lifted_degree,
        second_retained_degree,
        second_lifted_degree,
        1,
        config,
    ) {
        Ok(result) => result,
        Err((status, degree, error)) => return failed(status, degree, error),
    };
    if check_grid_work().is_err() {
        return failed(
            BivariatePolynomialComponentStatus::BudgetExhausted,
            degree_bound,
            None,
        );
    }
    let [constant, linear]: [Vec<Real>; 2] =
        rows.try_into().expect("order one has two coefficients");

    if exact_polynomial_is_zero(&linear) {
        if exact_polynomial_is_zero(&constant) && terminal_degree >= 2 {
            return higher_nullity_component_report(
                first_equation,
                second_equation,
                retained_parameter,
                lifted_parameter,
                first_retained_degree,
                first_lifted_degree,
                second_retained_degree,
                second_lifted_degree,
                config,
            );
        }
        return component_report(
            BivariatePolynomialComponentStatus::NoSupportedComponent,
            retained_parameter,
            lifted_parameter,
            degree_bound,
            Vec::new(),
            Vec::new(),
            None,
            None,
        );
    }
    let (constant, denominator_coefficients) = match remove_linear_content(constant, linear) {
        Ok(pair) => pair,
        Err(error) => {
            return failed(
                component_failure(
                    error,
                    BivariatePolynomialComponentStatus::InterpolationFailed,
                ),
                degree_bound,
                None,
            );
        }
    };
    if check_grid_work().is_err() {
        return failed(
            BivariatePolynomialComponentStatus::BudgetExhausted,
            degree_bound,
            None,
        );
    }
    let numerator_coefficients: Vec<Real> = constant.into_iter().map(std::ops::Neg::neg).collect();
    let reduced = match divide_rational_component(
        [first_equation, second_equation],
        &numerator_coefficients,
        &denominator_coefficients,
        retained_parameter,
    ) {
        Ok(reduced) => reduced,
        Err(status) => return failed(status, degree_bound, None),
    };
    component_report(
        BivariatePolynomialComponentStatus::Rational,
        retained_parameter,
        lifted_parameter,
        degree_bound,
        numerator_coefficients,
        denominator_coefficients,
        Some(reduced),
        None,
    )
}

/// Group full-degree specializations by their fiber GCD degree and interpolate scaled
/// coefficients from one such group. Require exact division of both original equations
/// before returning a component.
#[allow(clippy::too_many_arguments)]
fn sampled_common_fiber_component_report(
    first_equation: &BivariatePolynomial,
    second_equation: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    lifted_parameter: CurveResultantParameter,
    first_retained_degree: usize,
    first_lifted_degree: usize,
    second_retained_degree: usize,
    second_lifted_degree: usize,
    terminal_degree: usize,
    config: CurveIntersectionResultantConfig,
) -> Result<Option<BivariatePolynomialComponentReport>, BivariatePolynomialComponentStatus> {
    use BivariatePolynomialComponentStatus::StorageUnavailable;
    let storage = |_: TryReserveError| StorageUnavailable;
    let (scale_first, interpolation_degree) = if first_retained_degree <= second_retained_degree {
        (true, first_retained_degree)
    } else {
        (false, second_retained_degree)
    };
    let sample_count = interpolation_degree + 1;
    let mut samples_by_degree = reserved_row(terminal_degree + 1).map_err(storage)?;
    samples_by_degree.resize_with(terminal_degree + 1, Vec::new);
    let maximum_samples = sample_count
        .saturating_mul(4)
        .saturating_add(terminal_degree)
        .saturating_add(8);

    for sample_index in 0..maximum_samples {
        check_grid_work().map_err(|_| BivariatePolynomialComponentStatus::BudgetExhausted)?;
        let parameter = Real::from(sample_index as u64);
        let first = evaluate_bivariate_at_retained_parameter(
            first_equation,
            &parameter,
            retained_parameter,
        )
        .map_err(storage)?;
        let second = evaluate_bivariate_at_retained_parameter(
            second_equation,
            &parameter,
            retained_parameter,
        )
        .map_err(storage)?;
        let (Ok(Some(first_degree)), Ok(Some(second_degree))) = (
            certified_nonzero_degree(&first, config.min_precision),
            certified_nonzero_degree(&second, config.min_precision),
        ) else {
            continue;
        };
        if first_degree != first_lifted_degree || second_degree != second_lifted_degree {
            continue;
        }
        let scale = if scale_first {
            first[first_degree].clone()
        } else {
            second[second_degree].clone()
        };
        let gcd = match gcd_for_proof(first, second, hyperlimit::PredicatePolicy::STRICT) {
            Ok(gcd) => gcd,
            Err(SturmError::StorageUnavailable) => return Err(StorageUnavailable),
            Err(_) => return Ok(None),
        };
        let Ok(Some(gcd_degree)) = certified_nonzero_degree(&gcd, config.min_precision) else {
            continue;
        };
        if gcd_degree == 0 || gcd_degree > terminal_degree {
            continue;
        }
        let leading = gcd[gcd_degree].clone();
        let mut scaled = gcd;
        scaled.truncate(gcd_degree + 1);
        let reciprocal = if leading == Real::one() {
            None
        } else {
            let Ok(inverse) = crate::policy_division::reciprocal_after_certified_nonzero(&leading)
            else {
                return Ok(None);
            };
            Some(inverse)
        };
        for coefficient in &mut scaled {
            // Ordinary multiplication preserves the zero shortcuts and
            // canonical representation of the sampled GCD.
            let product = &*coefficient * &scale;
            *coefficient = match &reciprocal {
                Some(inverse) => product * inverse,
                None => product,
            };
        }
        let samples = &mut samples_by_degree[gcd_degree];
        if samples.is_empty() {
            samples.try_reserve_exact(sample_count).map_err(storage)?;
        }
        samples.push((parameter, scaled));
        if samples.len() < sample_count {
            continue;
        }

        let parameters = collect_row(samples.iter().map(|(p, _)| p.clone())).map_err(storage)?;
        let mut coefficients = reserved_row(gcd_degree + 1).map_err(storage)?;
        for power in 0..=gcd_degree {
            let values =
                collect_row(samples.iter().map(|(_, row)| row[power].clone())).map_err(storage)?;
            match interpolate_parameter_values(&parameters, &values, config.min_precision) {
                Ok(row) => coefficients.push(row),
                Err(InterpolationFailure::StorageUnavailable) => return Err(StorageUnavailable),
                Err(InterpolationFailure::BudgetExhausted) => {
                    return Err(BivariatePolynomialComponentStatus::BudgetExhausted);
                }
                Err(_) => return Ok(None),
            }
        }
        return match common_fiber_component_report_from_coefficients(
            first_equation,
            second_equation,
            retained_parameter,
            lifted_parameter,
            interpolation_degree,
            coefficients,
        ) {
            Err(BivariatePolynomialComponentStatus::DivisionFailed) => Ok(None),
            result => result,
        };
    }
    Ok(None)
}

/// Try higher subresultants in increasing order to recover a shared fiber component.
/// Preserve a failed determinant or division and report when the supported search finds
/// no component.
#[allow(clippy::too_many_arguments)]
fn higher_nullity_component_report(
    first_equation: &BivariatePolynomial,
    second_equation: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    lifted_parameter: CurveResultantParameter,
    first_retained_degree: usize,
    first_lifted_degree: usize,
    second_retained_degree: usize,
    second_lifted_degree: usize,
    config: CurveIntersectionResultantConfig,
) -> BivariatePolynomialComponentReport {
    let terminal_degree = first_lifted_degree.min(second_lifted_degree);
    for order in 2..=terminal_degree {
        let (coefficients, degree_bound) = match common_fiber_subresultant_coefficients(
            first_equation,
            second_equation,
            retained_parameter,
            first_retained_degree,
            first_lifted_degree,
            second_retained_degree,
            second_lifted_degree,
            order,
            config,
        ) {
            Ok(result) => result,
            Err((status, degree_bound, determinant_error)) => {
                return component_report(
                    status,
                    retained_parameter,
                    lifted_parameter,
                    degree_bound,
                    Vec::new(),
                    Vec::new(),
                    None,
                    determinant_error,
                );
            }
        };
        match common_fiber_component_report_from_coefficients(
            first_equation,
            second_equation,
            retained_parameter,
            lifted_parameter,
            degree_bound,
            coefficients,
        ) {
            Ok(Some(report)) => return report,
            Ok(None) => continue,
            Err(status) => {
                return component_report(
                    status,
                    retained_parameter,
                    lifted_parameter,
                    degree_bound,
                    Vec::new(),
                    Vec::new(),
                    None,
                    None,
                );
            }
        }
    }

    component_report(
        BivariatePolynomialComponentStatus::NoSupportedComponent,
        retained_parameter,
        lifted_parameter,
        0,
        Vec::new(),
        Vec::new(),
        None,
        None,
    )
}

/// At terminal order use the lower-degree input fiber directly. At intermediate orders
/// interpolate each Sylvester minor coefficient from degree-preserving samples within the
/// configured degree bound. Use the certified fiber degrees even when input
/// rows store additional high zeros.
#[allow(clippy::too_many_arguments)]
fn common_fiber_subresultant_coefficients(
    first_equation: &BivariatePolynomial,
    second_equation: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    first_retained_degree: usize,
    first_lifted_degree: usize,
    second_retained_degree: usize,
    second_lifted_degree: usize,
    order: usize,
    config: CurveIntersectionResultantConfig,
) -> Result<(Vec<Vec<Real>>, usize), ComponentConstructionError> {
    let terminal_degree = first_lifted_degree.min(second_lifted_degree);
    let check_sample = |bound| {
        check_grid_work().map_err(|_| {
            (
                BivariatePolynomialComponentStatus::BudgetExhausted,
                bound,
                None,
            )
        })
    };
    check_sample(0)?;
    debug_assert!(order >= 1 && terminal_degree >= order);
    if terminal_degree == order {
        let (equation, degree_bound) = if first_lifted_degree <= second_lifted_degree {
            (first_equation, first_retained_degree)
        } else {
            (second_equation, second_retained_degree)
        };
        let mut coefficients = fiber_coefficient_polynomials(equation, retained_parameter)
            .map_err(|_| {
                (
                    BivariatePolynomialComponentStatus::StorageUnavailable,
                    degree_bound,
                    None,
                )
            })?;
        debug_assert!(
            coefficients.len() > order,
            "certified nonzero leading coefficient"
        );
        coefficients.truncate(order + 1);
        return Ok((coefficients, degree_bound));
    }

    let degree_bound = minor_degree_bound(
        second_lifted_degree - order,
        first_retained_degree,
        first_lifted_degree - order,
        second_retained_degree,
    );
    if interpolation_grid_exceeds_budget([degree_bound], config.max_resultant_degree) {
        return Err((
            BivariatePolynomialComponentStatus::DegreeBoundExceeded,
            degree_bound,
            None,
        ));
    }
    let storage = |_: TryReserveError| {
        (
            BivariatePolynomialComponentStatus::StorageUnavailable,
            degree_bound,
            None,
        )
    };
    let mut parameters = reserved_row(degree_bound + 1).map_err(storage)?;
    let mut coefficient_samples = sample_rows(order + 1, degree_bound + 1).map_err(storage)?;
    let mut sample_index = 0_usize;
    while parameters.len() <= degree_bound {
        check_sample(degree_bound)?;
        let parameter = Real::from(sample_index as u64);
        sample_index += 1;
        let first = evaluate_bivariate_at_retained_parameter(
            first_equation,
            &parameter,
            retained_parameter,
        )
        .map_err(storage)?;
        let second = evaluate_bivariate_at_retained_parameter(
            second_equation,
            &parameter,
            retained_parameter,
        )
        .map_err(storage)?;
        let (Ok(first_sample_degree), Ok(second_sample_degree)) = (
            certified_nonzero_degree(&first, config.min_precision),
            certified_nonzero_degree(&second, config.min_precision),
        ) else {
            return Err((
                BivariatePolynomialComponentStatus::UndecidedCoefficient,
                degree_bound,
                None,
            ));
        };
        if first_sample_degree != Some(first_lifted_degree)
            || second_sample_degree != Some(second_lifted_degree)
        {
            continue;
        }
        check_sample(degree_bound)?;
        // Padding must not add shifts or change the signed minor order.
        let coefficients = match subresultant_coefficients(
            &first[..=first_lifted_degree],
            &second[..=second_lifted_degree],
            order,
            config.min_precision,
        ) {
            Ok(coefficients) => coefficients,
            Err(MinorFailure::StorageUnavailable) => {
                return Err((
                    BivariatePolynomialComponentStatus::StorageUnavailable,
                    degree_bound,
                    None,
                ));
            }
            Err(MinorFailure::Determinant(error)) => {
                return Err((
                    match error {
                        BareissError::WorkDenied(_) => {
                            BivariatePolynomialComponentStatus::BudgetExhausted
                        }
                        _ => BivariatePolynomialComponentStatus::DeterminantError,
                    },
                    degree_bound,
                    Some(error),
                ));
            }
        };
        for (samples, coefficient) in coefficient_samples.iter_mut().zip(coefficients) {
            samples.push(coefficient);
        }
        parameters.push(parameter);
    }
    let coefficients =
        grid_rows(coefficient_samples.into_iter().map(|samples| {
            interpolate_parameter_values(&parameters, &samples, config.min_precision)
        }))
        .map_err(|error| {
            (
                match error {
                    InterpolationFailure::StorageUnavailable => {
                        BivariatePolynomialComponentStatus::StorageUnavailable
                    }
                    InterpolationFailure::BudgetExhausted => {
                        BivariatePolynomialComponentStatus::BudgetExhausted
                    }
                    InterpolationFailure::UndecidedCoefficient => {
                        BivariatePolynomialComponentStatus::UndecidedCoefficient
                    }
                    InterpolationFailure::Division => {
                        BivariatePolynomialComponentStatus::InterpolationFailed
                    }
                },
                degree_bound,
                None,
            )
        })?;
    Ok((coefficients, degree_bound))
}

/// Component status and retained degree bound, with the underlying Bareiss failure when
/// determinant construction failed.
type ComponentConstructionError = (
    BivariatePolynomialComponentStatus,
    usize,
    Option<BareissError>,
);

/// Scale every power coefficient without changing the stored length.
pub(crate) fn scale_exact_polynomial(
    polynomial: &[Real],
    scale: &Real,
) -> Result<Vec<Real>, TryReserveError> {
    let mut row = reserved_row(polynomial.len())?;
    row.extend(polynomial.iter().map(|c| c * scale));
    Ok(row)
}

/// Add the negated second operand with implicit zero padding. Refuse
/// either scratch row before publishing a polynomial difference.
fn subtract_exact_polynomials(
    first: &[Real],
    second: &[Real],
) -> Result<Vec<Real>, TryReserveError> {
    add_exact_polynomials(first, &scale_exact_polynomial(second, &Real::from(-1_i8))?)
}

/// Eliminate one parameter from a pair of 2D polynomial parametric curves.
///
/// For `retained_parameter == First`, this constructs
/// `Res_u(x1(t) - x2(u), y1(t) - y2(u))`. For `Second`, the roles are swapped
/// and the returned polynomial is in the second curve's parameter. The degree
/// bound is the classical bidegree resultant bound
/// `deg_u(g)*deg_t(f) + deg_u(f)*deg_t(g)`, evaluated after certified trimming.
/// Polynomial determinant construction or exact interpolation supplies
/// elimination evidence; downstream exact replay must still establish a
/// candidate root's geometric validity.
/// Both difference grids use checked storage. A refusal before projection
/// gives `StorageUnavailable` with degree bound zero and no coefficients.
/// The degree cap applies to elimination, after forming both grids.
pub fn resultant_parametric_curve_intersection(
    first: &PolynomialParametricCurve2,
    second: &PolynomialParametricCurve2,
    retained_parameter: CurveResultantParameter,
    config: CurveIntersectionResultantConfig,
) -> CurveIntersectionResultantReport {
    if crate::work_budget::exhaustion().is_some() {
        return exhausted_resultant_report(retained_parameter, 0);
    }
    if first.x_coefficients.is_empty()
        || first.y_coefficients.is_empty()
        || second.x_coefficients.is_empty()
        || second.y_coefficients.is_empty()
    {
        return curve_resultant_report(
            CurveIntersectionResultantStatus::EmptyCoordinatePolynomial,
            retained_parameter,
            opposite_parameter(retained_parameter),
            0,
            Vec::new(),
            None,
        );
    }
    project_curve_equations(retained_parameter, config, || {
        Ok([
            parametric_coordinate_difference(&first.x_coefficients, &second.x_coefficients)?,
            parametric_coordinate_difference(&first.y_coefficients, &second.y_coefficients)?,
        ])
    })
}

/// Eliminate one parameter from a pair of homogeneous rational parametric curves.
///
/// Forms the power-basis equations `X1(t) W2(u) − X2(u) W1(t)` and
/// `Y1(t) W2(u) − Y2(u) W1(t)` and projects them onto the retained axis.
/// An identically zero weight invalidates the input. Individual weight roots
/// remain in the polynomial system. For example, the chart
/// `(t(t−1), 0, t−1)` and the line `(2, u, 1)` give the candidate roots
/// `t=1,2`. Only `t=2, u=0` has two defined affine images. Projecting onto
/// `u` gives the zero polynomial because both equations share `t−1`.
/// Callers must verify both original weights and domains at the recovered pair.
/// Both cross products use checked grids before degree admission. Storage
/// refusal or a work stop discards both equations. Individual scalar
/// products may allocate separately.
pub fn resultant_rational_parametric_curve_intersection(
    first: &RationalParametricCurve2,
    second: &RationalParametricCurve2,
    retained_parameter: CurveResultantParameter,
    config: CurveIntersectionResultantConfig,
) -> CurveIntersectionResultantReport {
    if crate::work_budget::exhaustion().is_some() {
        return exhausted_resultant_report(retained_parameter, 0);
    }
    if rational_curve_has_empty_polynomial(first) || rational_curve_has_empty_polynomial(second) {
        return curve_resultant_report(
            CurveIntersectionResultantStatus::EmptyCoordinatePolynomial,
            retained_parameter,
            opposite_parameter(retained_parameter),
            0,
            Vec::new(),
            None,
        );
    }
    let first_zero = is_zero_polynomial(&first.weight, config.min_precision);
    let second_zero = is_zero_polynomial(&second.weight, config.min_precision);
    match (first_zero, second_zero) {
        (Ok(true), _) | (_, Ok(true)) => {
            return curve_resultant_report(
                CurveIntersectionResultantStatus::InvalidHomogeneousWeight,
                retained_parameter,
                opposite_parameter(retained_parameter),
                0,
                Vec::new(),
                None,
            );
        }
        (Ok(false), Ok(false)) => {}
        _ => return undecided_report(retained_parameter, opposite_parameter(retained_parameter)),
    }

    project_curve_equations(retained_parameter, config, || {
        let cross =
            |a: &[Real], b: &[Real]| rational_cross_equation(a, &first.weight, b, &second.weight);
        Ok([
            cross(&first.x_numerator, &second.x_numerator)?,
            cross(&first.y_numerator, &second.y_numerator)?,
        ])
    })
}

/// Admit both coordinate equations before spending a projection unit.
/// A failed grid leaves the projected degree unknown and no samples.
fn project_curve_equations(
    retained: CurveResultantParameter,
    config: CurveIntersectionResultantConfig,
    build: impl FnOnce() -> Result<[BivariatePolynomial; 2], PolynomialProofError>,
) -> CurveIntersectionResultantReport {
    match build() {
        Ok([x, y]) => resultant_bivariate_polynomial_system(&x, &y, retained, config),
        Err(PolynomialProofError::BudgetExceeded(_)) => exhausted_resultant_report(retained, 0),
        Err(PolynomialProofError::StorageUnavailable) => curve_resultant_report(
            CurveIntersectionResultantStatus::StorageUnavailable,
            retained,
            opposite_parameter(retained),
            0,
            Vec::new(),
            None,
        ),
    }
}

/// Record work exhaustion with the retained axis and the known degree bound before
/// publishing any coefficients.
fn exhausted_resultant_report(
    retained_parameter: CurveResultantParameter,
    degree_bound: usize,
) -> CurveIntersectionResultantReport {
    curve_resultant_report(
        CurveIntersectionResultantStatus::BudgetExhausted,
        retained_parameter,
        opposite_parameter(retained_parameter),
        degree_bound,
        Vec::new(),
        None,
    )
}

/// Package the exact projected coefficients or the construction diagnosis with the axis
/// order and degree bound supplied by the solver. A late work denial
/// discards the coefficients but preserves any sampled error.
fn curve_resultant_report(
    status: CurveIntersectionResultantStatus,
    retained_parameter: CurveResultantParameter,
    eliminated_parameter: CurveResultantParameter,
    degree_bound: usize,
    resultant_coefficients: Vec<Real>,
    resultant_error: Option<UnivariateResultantError>,
) -> CurveIntersectionResultantReport {
    let (status, resultant_coefficients) = if check_grid_work().is_err() {
        (
            CurveIntersectionResultantStatus::BudgetExhausted,
            Vec::new(),
        )
    } else {
        (status, resultant_coefficients)
    };
    CurveIntersectionResultantReport {
        status,
        retained_parameter,
        eliminated_parameter,
        degree_bound,
        resultant_coefficients,
        resultant_error,
    }
}

/// Keep the cofactor maps with their projection direction, degree bound, and any
/// underlying determinant failure. Discard the entire map list if
/// work stopped, even during validation of the final denominator.
fn parameter_lift_report(
    status: CurveIntersectionParameterLiftStatus,
    retained_parameter: CurveResultantParameter,
    lifted_parameter: CurveResultantParameter,
    degree_bound: usize,
    maps: Vec<CurveIntersectionParameterLiftMap>,
    determinant_error: Option<BareissError>,
) -> CurveIntersectionParameterLiftReport {
    let (status, maps) = if check_grid_work().is_err() {
        (
            CurveIntersectionParameterLiftStatus::BudgetExhausted,
            Vec::new(),
        )
    } else {
        (status, maps)
    };
    CurveIntersectionParameterLiftReport {
        status,
        retained_parameter,
        lifted_parameter,
        degree_bound,
        maps,
        determinant_error,
    }
}

/// Assemble the rational-map, no-component, or failure outcome with the selected
/// projection direction and optional exact quotients.
#[allow(clippy::too_many_arguments)]
fn component_report(
    status: BivariatePolynomialComponentStatus,
    retained_parameter: CurveResultantParameter,
    lifted_parameter: CurveResultantParameter,
    degree_bound: usize,
    numerator_coefficients: Vec<Real>,
    denominator_coefficients: Vec<Real>,
    reduced_equations: Option<[BivariatePolynomial; 2]>,
    determinant_error: Option<BareissError>,
) -> BivariatePolynomialComponentReport {
    BivariatePolynomialComponentReport {
        status,
        retained_parameter,
        lifted_parameter,
        degree_bound,
        numerator_coefficients,
        denominator_coefficients,
        implicit_component: None,
        reduced_equations,
        determinant_error,
    }
}

/// Publish a verified bivariate common factor with both quotients and the axes used in
/// its construction.
fn implicit_component_report(
    retained_parameter: CurveResultantParameter,
    lifted_parameter: CurveResultantParameter,
    degree_bound: usize,
    implicit_component: BivariatePolynomial,
    reduced_equations: [BivariatePolynomial; 2],
) -> BivariatePolynomialComponentReport {
    BivariatePolynomialComponentReport {
        status: BivariatePolynomialComponentStatus::Implicit,
        retained_parameter,
        lifted_parameter,
        degree_bound,
        numerator_coefficients: Vec::new(),
        denominator_coefficients: Vec::new(),
        implicit_component: Some(implicit_component),
        reduced_equations: Some(reduced_equations),
        determinant_error: None,
    }
}

/// Fill a rectangular coefficient table by cloning one exact zero.
/// Keep the same scalar construction as the dense nested vector
/// initialization and check every row independently.
pub(crate) fn zero_grid(rows: usize, columns: usize) -> Result<Vec<Vec<Real>>, TryReserveError> {
    crate::bareiss::filled_grid(rows, columns, Real::zero())
}

/// Regroup a ragged bivariate power basis by fiber power. Missing coefficients on transposition are exact zeros.
/// Retaining the second axis keeps the original ragged lengths.
/// Check the outer table and each owned row before specialization.
pub(crate) fn fiber_coefficient_polynomials(
    polynomial: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
) -> Result<Vec<Vec<Real>>, TryReserveError> {
    let coefficients = &polynomial.coefficients;
    match retained_parameter {
        CurveResultantParameter::First => {
            let fiber_count = coefficients.iter().map(Vec::len).max().unwrap_or(0);
            let mut rows = reserved_row(fiber_count)?;
            for power in 0..fiber_count {
                let mut column = reserved_row(coefficients.len())?;
                column.extend(
                    coefficients
                        .iter()
                        .map(|row| row.get(power).cloned().unwrap_or_else(Real::zero)),
                );
                rows.push(column);
            }
            Ok(rows)
        }
        CurveResultantParameter::Second => polynomial.copy_coefficients(),
    }
}

/// Remove common univariate content in the retained parameter under `STRICT`.
///
/// Group coefficients by powers of the other parameter, treating missing
/// entries as zero. Divide nonzero rows by their common factor, restore
/// the original axes and normalize the leading term to one. Away from
/// zeros of the removed content the two equations define the same fiber
/// roots. A whole fiber supplied by that content can disappear.
///
/// The leading term uses lexicographic order with the first exponent
/// compared first, regardless of which parameter is retained. Keep the
/// source equation for multiplicities and whole fibers. For a system
/// requiring the removed factors and residual equations together, use
/// [`extract_bivariate_polynomial_system_axis_factors`].
///
/// A zero equation or an unproved GCD, quotient or normalization gives
/// `Ok(None)`. A refused coefficient buffer gives
/// [`PolynomialProofError::StorageUnavailable`]. Poll the shared work
/// scope before regrouping, between row proofs and before returning.
/// [`PolynomialProofError::BudgetExceeded`] preserves the first denial,
/// including cancellation. These polls charge no promotions and do
/// not bound work within one row proof.
pub fn primitive_bivariate_fiber_component_exact(
    polynomial: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
) -> Result<Option<BivariatePolynomial>, PolynomialProofError> {
    checked_polynomial_proof(|| {
        primitive_common_fiber_component(
            fiber_coefficient_polynomials(polynomial, retained_parameter)?,
            retained_parameter,
        )
    })
}

/// Resource failure during a polynomial proof, including Bernstein sign
/// subdivision, exact division, GCD and factor discovery.
/// Exact division can reject a candidate without failing the search.
#[derive(Debug, Clone, Copy, Eq, PartialEq)]
pub enum PolynomialProofError {
    /// A shared work scope declined the attempt. Preserve its original receipt.
    BudgetExceeded(
        /// First denied work or growth request in the enclosing operation.
        crate::work_budget::BudgetExceeded,
    ),
    /// A checked coefficient, subdivision or proof buffer was refused.
    StorageUnavailable,
}

impl From<TryReserveError> for PolynomialProofError {
    /// Preserve a refused buffer across the polynomial proof.
    fn from(_: TryReserveError) -> Self {
        Self::StorageUnavailable
    }
}

impl From<crate::work_budget::BudgetExceeded> for PolynomialProofError {
    /// Preserve the first refusal from the enclosing work scope.
    fn from(receipt: crate::work_budget::BudgetExceeded) -> Self {
        Self::BudgetExceeded(receipt)
    }
}

impl PolynomialProofError {
    /// Classify a blocked polynomial proof without permitting geometric fallback.
    pub const fn reason(self) -> UncertaintyReason {
        match self {
            PolynomialProofError::BudgetExceeded(_) => UncertaintyReason::BudgetExhausted,
            PolynomialProofError::StorageUnavailable => UncertaintyReason::StorageUnavailable,
        }
    }
}

/// Poll before touching the coefficients and after the final proof step.
/// A recorded denial takes precedence even if the proposal was declined
/// or a scratch reservation failed before the next poll.
pub(crate) fn checked_polynomial_proof<T>(
    propose: impl FnOnce() -> Result<Option<T>, PolynomialProofError>,
) -> Result<Option<T>, PolynomialProofError> {
    crate::work_budget::check_work()?;
    let result = propose();
    crate::work_budget::check_work()?;
    result
}

/// Keep an unavailable division or GCD row distinct from a declined
/// arithmetic proof. Neither can certify a new factor.
pub(crate) fn factor_row(
    proof: Result<Vec<Real>, SturmError>,
) -> Result<Option<Vec<Real>>, PolynomialProofError> {
    crate::work_budget::check_work()?;
    match proof {
        Ok(row) => Ok(Some(row)),
        Err(SturmError::StorageUnavailable) => Err(PolynomialProofError::StorageUnavailable),
        Err(
            SturmError::Undecided
            | SturmError::ZeroPolynomial
            | SturmError::EmptyPolynomial
            | SturmError::ReversedInterval,
        ) => Ok(None),
    }
}

/// Find a monic common divisor of greatest degree under `STRICT`.
///
/// Inputs use ascending powers. Empty rows denote zero. Two zeros
/// give the single coefficient zero. Try a primitive rational GCD
/// before field division and normalize the surviving factor. An
/// unresolved degree or inverse gives `Ok(None)`. A refused row or
/// work denial stops the proof. Scalar arithmetic can still allocate.
pub fn greatest_common_divisor_univariate_polynomials_exact(
    left: &[Real],
    right: &[Real],
) -> Result<Option<Vec<Real>>, PolynomialProofError> {
    crate::work_budget::check_work()?;
    factor_row(gcd_for_proof(
        crate::root_isolation::copy_row(left)?,
        crate::root_isolation::copy_row(right)?,
        hyperlimit::PredicatePolicy::STRICT,
    ))
}

/// Return an exact quotient of ascending coefficients under `STRICT`.
///
/// Empty input denotes zero. Require a nonzero divisor and a proof
/// that every remainder coefficient vanishes. A zero divisor, nonzero
/// remainder or undecided proof gives `Ok(None)`. An unavailable
/// coefficient row or denied work returns an error without a partial
/// quotient. Scalar payloads have separate allocation costs.
pub fn divide_univariate_polynomial_exact(
    dividend: &[Real],
    divisor: &[Real],
) -> Result<Option<Vec<Real>>, PolynomialProofError> {
    crate::work_budget::check_work()?;
    factor_row(divide_polynomial_for_proof(
        crate::root_isolation::copy_row(dividend)?,
        divisor,
    ))
}

/// Keep resource refusal distinct from absence of a divisibility
/// certificate. Poll work before trying the proof and before publication.
fn division_evidence<T>(
    proof: impl FnOnce() -> Result<Option<T>, TryReserveError>,
) -> Classification<T> {
    if crate::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    let result = proof();
    if crate::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    match result {
        Ok(Some(value)) => Classification::Decided(value),
        Ok(None) => Classification::Uncertain(UncertaintyReason::Predicate),
        Err(_) => Classification::Uncertain(UncertaintyReason::StorageUnavailable),
    }
}

/// Collect the exact quotient only on a complete division. An absent
/// quotient declines divisibility. A refused row stops the caller.
pub(crate) fn divide_bivariate_for_proof(
    dividend: &BivariatePolynomial,
    divisor: &BivariatePolynomial,
) -> Result<Option<BivariatePolynomial>, TryReserveError> {
    let mut quotient = Vec::new();
    if !divide_bivariate_into(dividend, divisor, Some(&mut quotient))? {
        return Ok(None);
    }
    finish_bivariate(quotient).map(Some)
}

/// Trim certified zero tails and store one scalar for the zero
/// polynomial. Reserve the replacement row before returning it.
fn finish_bivariate(mut rows: Vec<Vec<Real>>) -> Result<BivariatePolynomial, TryReserveError> {
    trim_bivariate_rows(&mut rows);
    if rows.is_empty() {
        rows.try_reserve_exact(1)?;
        rows.push(crate::root_isolation::copy_row(&[Real::zero()])?);
    }
    Ok(BivariatePolynomial::new(rows))
}

/// Cancel leading terms in lexicographic order. Store their scales
/// only for a requested quotient. A false result declines the proof,
/// including when the leading inverse cannot be certified. The caller
/// discards the partial quotient on every unsuccessful exit.
fn divide_bivariate_into(
    dividend: &BivariatePolynomial,
    divisor: &BivariatePolynomial,
    mut quotient: Option<&mut Vec<Vec<Real>>>,
) -> Result<bool, TryReserveError> {
    let mut divisor = divisor.copy_coefficients()?;
    trim_bivariate_rows(&mut divisor);
    let Some((divisor_first_power, divisor_second_power, divisor_leading)) =
        leading_bivariate_term(&divisor)
    else {
        return Ok(false);
    };
    let Some(divisor_leading_reciprocal) = strict_reciprocal(&divisor_leading) else {
        return Ok(false);
    };
    let mut remainder = dividend.copy_coefficients()?;
    trim_bivariate_rows(&mut remainder);
    while let Some((first_power, second_power, leading)) = leading_bivariate_term(&remainder) {
        if first_power < divisor_first_power || second_power < divisor_second_power {
            return Ok(false);
        }
        let quotient_first_power = first_power - divisor_first_power;
        let quotient_second_power = second_power - divisor_second_power;
        let scale = leading * &divisor_leading_reciprocal;
        if let Some(quotient) = quotient.as_deref_mut() {
            if quotient.len() <= quotient_first_power {
                quotient.try_reserve(quotient_first_power + 1 - quotient.len())?;
                quotient.resize_with(quotient_first_power + 1, Vec::new);
            }
            let row = &mut quotient[quotient_first_power];
            if row.len() <= quotient_second_power {
                row.try_reserve(quotient_second_power + 1 - row.len())?;
                row.resize_with(quotient_second_power + 1, Real::zero);
            }
            row[quotient_second_power] += &scale;
        }
        for (divisor_first, row) in divisor.iter().enumerate() {
            // A trailing row may have acquired a zero proof since trimming.
            let target_first = quotient_first_power + divisor_first;
            if remainder.len() <= target_first {
                remainder.try_reserve(target_first + 1 - remainder.len())?;
                remainder.resize_with(target_first + 1, Vec::new);
            }
            let target = &mut remainder[target_first];
            for (divisor_second, coefficient) in row.iter().enumerate() {
                if (divisor_first, divisor_second) == (divisor_first_power, divisor_second_power)
                    || exact_real_is_zero(coefficient)
                {
                    continue;
                }
                let target_second = quotient_second_power + divisor_second;
                if target.len() <= target_second {
                    target.try_reserve(target_second + 1 - target.len())?;
                    target.resize_with(target_second + 1, Real::zero);
                }
                target[target_second] -= &scale * coefficient;
            }
        }
        // This coefficient cancels by construction. Publishing that identity
        // avoids re-proving `(a / b) * b == a` from an expanded exact DAG.
        remainder[first_power][second_power] = Real::zero();
    }
    Ok(true)
}

/// Find the greatest exponent pair in lexicographic order whose coefficient has no zero
/// proof. Callers performing division must still establish invertibility.
fn leading_bivariate_term(coefficients: &[Vec<Real>]) -> Option<(usize, usize, Real)> {
    coefficients
        .iter()
        .enumerate()
        .rev()
        .find_map(|(first_power, row)| {
            row.iter()
                .enumerate()
                .rev()
                .find(|(_, coefficient)| !exact_real_is_zero(coefficient))
                .map(|(second_power, coefficient)| (first_power, second_power, coefficient.clone()))
        })
}

/// Add like powers with zero padding and drop trailing certified zeros while retaining a
/// scalar coefficient for a nonempty zero sum.
fn add_exact_polynomials(first: &[Real], second: &[Real]) -> Result<Vec<Real>, TryReserveError> {
    let mut sum = reserved_row(first.len().max(second.len()))?;
    sum.resize(first.len().max(second.len()), Real::zero());
    for (target, coefficient) in sum.iter_mut().zip(first) {
        *target += coefficient;
    }
    for (target, coefficient) in sum.iter_mut().zip(second) {
        *target += coefficient;
    }
    while sum.len() > 1 && sum.last().is_some_and(exact_real_is_zero) {
        sum.pop();
    }
    Ok(sum)
}

/// Convolve the two power-basis sequences and trim provably zero leading terms. An empty
/// operand produces the zero polynomial.
fn multiply_exact_polynomials(
    first: &[Real],
    second: &[Real],
) -> Result<Vec<Real>, TryReserveError> {
    let length = if first.is_empty() || second.is_empty() {
        1
    } else {
        first.len().saturating_add(second.len() - 1)
    };
    let mut product = reserved_row(length)?;
    product.resize(length, Real::zero());
    if first.is_empty() || second.is_empty() {
        return Ok(product);
    }
    for (first_power, first_coefficient) in first.iter().enumerate() {
        for (second_power, second_coefficient) in second.iter().enumerate() {
            product[first_power + second_power] += first_coefficient * second_coefficient;
        }
    }
    while product.len() > 1 && product.last().is_some_and(exact_real_is_zero) {
        product.pop();
    }
    Ok(product)
}

/// Reserve the node values of each coefficient before evaluating any
/// minors. The lengths start at zero and grow together as nodes pass.
fn sample_rows(height: usize, width: usize) -> Result<Vec<Vec<Real>>, TryReserveError> {
    let mut rows = reserved_row(height)?;
    for _ in 0..height {
        rows.push(reserved_row(width)?);
    }
    Ok(rows)
}

/// Keep a failed matrix reservation distinct from a determinant failure.
enum MinorFailure {
    /// Unable to reserve the table or one of its coefficient rows.
    StorageUnavailable,
    /// The determinant solver returned a diagnostic.
    Determinant(#[doc = "Underlying failure of the scalar determinant."] BareissError),
}
impl From<TryReserveError> for MinorFailure {
    /// Stop before using an incomplete minor or coefficient table.
    fn from(_: TryReserveError) -> Self {
        Self::StorageUnavailable
    }
}

/// Compute each coefficient of a positive, nonterminal subresultant as a Bareiss
/// determinant of the corresponding shifted Sylvester minor.
fn subresultant_coefficients(
    first: &[Real],
    second: &[Real],
    order: usize,
    min_precision: i32,
) -> Result<Vec<Real>, MinorFailure> {
    let first_degree = first.len() - 1;
    let second_degree = second.len() - 1;
    debug_assert!(order > 0);
    debug_assert!(first_degree > order && second_degree > order);
    let row_count = first_degree + second_degree - 2 * order;
    let column_count = first_degree + second_degree - order;
    let first_row_count = second_degree - order;
    let second_row_count = first_degree - order;
    let mut matrix = zero_grid(row_count, column_count)?;
    for (row, matrix_row) in matrix.iter_mut().take(first_row_count).enumerate() {
        for (power, coefficient) in first.iter().enumerate() {
            matrix_row[row + first_degree - power] = coefficient.clone();
        }
    }
    for (row, matrix_row) in matrix
        .iter_mut()
        .skip(first_row_count)
        .take(second_row_count)
        .enumerate()
    {
        for (power, coefficient) in second.iter().enumerate() {
            matrix_row[row + second_degree - power] = coefficient.clone();
        }
    }

    let mut coefficients = reserved_row(order + 1)?;
    coefficients.resize(order + 1, Real::zero());
    for (power, coefficient) in coefficients.iter_mut().enumerate() {
        let last_column = column_count - 1 - power;
        let mut minor = reserved_row(row_count)?;
        for row in &matrix {
            let mut entries = reserved_row(row_count)?;
            entries.extend_from_slice(&row[..row_count - 1]);
            entries.push(row[last_column].clone());
            minor.push(entries);
        }
        *coefficient = determinant_bareiss(&minor, min_precision)
            .map_err(|error| match error {
                BareissError::StorageUnavailable => MinorFailure::StorageUnavailable,
                error => MinorFailure::Determinant(error),
            })?
            .determinant;
    }
    Ok(coefficients)
}

/// Delete one indexed row and column from a square matrix and apply the cofactor parity
/// to the exact Bareiss determinant.
fn signed_cofactor(
    matrix: &[Vec<Real>],
    removed_row: usize,
    removed_column: usize,
    min_precision: i32,
) -> Result<Real, BareissError> {
    let size = matrix.len() - 1;
    let mut minor = reserved_row(size)?;
    for (index, row) in matrix.iter().enumerate() {
        if index == removed_row {
            continue;
        }
        let mut entries = reserved_row(size)?;
        entries.extend_from_slice(&row[..removed_column]);
        entries.extend_from_slice(&row[removed_column + 1..]);
        minor.push(entries);
    }
    let determinant = determinant_bareiss(&minor, min_precision)?.determinant;
    Ok(if (removed_row + removed_column).is_multiple_of(2) {
        determinant
    } else {
        -determinant
    })
}

/// Record an unresolved coefficient before a projected degree or polynomial could be
/// certified.
fn undecided_report(
    retained_parameter: CurveResultantParameter,
    eliminated_parameter: CurveResultantParameter,
) -> CurveIntersectionResultantReport {
    curve_resultant_report(
        CurveIntersectionResultantStatus::UndecidedCoefficient,
        retained_parameter,
        eliminated_parameter,
        0,
        Vec::new(),
        None,
    )
}

/// Certified coordinatewise degree of a nonzero polynomial. Different monomials can
/// witness its two maxima.
#[derive(Clone, Copy)]
struct BivariateDegree {
    /// Highest first-parameter power with a nonzero coefficient polynomial.
    first: usize,
    /// Highest second-parameter power with a nonzero coefficient polynomial.
    second: usize,
}

/// Select the axis that is eliminated when the other parameter is retained.
const fn opposite_parameter(parameter: CurveResultantParameter) -> CurveResultantParameter {
    match parameter {
        CurveResultantParameter::First => CurveResultantParameter::Second,
        CurveResultantParameter::Second => CurveResultantParameter::First,
    }
}

/// Return the two degree bounds in retained-then-eliminated order for the chosen
/// projection.
const fn oriented_bidegree(
    degree: BivariateDegree,
    retained_parameter: CurveResultantParameter,
) -> (usize, usize) {
    match retained_parameter {
        CurveResultantParameter::First => (degree.first, degree.second),
        CurveResultantParameter::Second => (degree.second, degree.first),
    }
}

/// Build a status-only axis-factor report with empty factors and no quotients.
fn axis_factor_failure(
    status: BivariatePolynomialAxisFactorStatus,
) -> BivariatePolynomialAxisFactorReport {
    BivariatePolynomialAxisFactorReport {
        status,
        first_parameter_factor: Vec::new(),
        second_parameter_factor: Vec::new(),
        reduced_equations: None,
    }
}

/// Keep resource failures distinct from unsuccessful arithmetic so
/// neither a scaled retry nor a partial axis report can consume them.
fn axis_resource_status(error: PolynomialProofError) -> BivariatePolynomialAxisFactorStatus {
    match error {
        PolynomialProofError::BudgetExceeded(_) => {
            BivariatePolynomialAxisFactorStatus::BudgetExhausted
        }
        PolynomialProofError::StorageUnavailable => {
            BivariatePolynomialAxisFactorStatus::StorageUnavailable
        }
    }
}

/// Take the GCD across every row or column of both equations on one axis. A unit proves
/// the remaining fibers cannot add common content. A declined row
/// proof gives no factor. A resource failure stops before another row.
fn common_axis_factor(
    equations: &[&BivariatePolynomial; 2],
    parameter: CurveResultantParameter,
) -> Result<Option<Vec<Real>>, PolynomialProofError> {
    crate::work_budget::check_work()?;
    let mut factor = reserved_row(1)?;
    factor.push(Real::zero());
    for equation in equations {
        match parameter {
            CurveResultantParameter::First => {
                let column_count = equation
                    .coefficients
                    .iter()
                    .map(Vec::len)
                    .max()
                    .unwrap_or(0);
                for second_power in 0..column_count {
                    let mut column = reserved_row(equation.coefficients.len())?;
                    column.extend(
                        equation
                            .coefficients
                            .iter()
                            .map(|row| row.get(second_power).cloned().unwrap_or_else(Real::zero)),
                    );
                    let Some(gcd) = factor_row(exact_polynomial_gcd(&factor, &column))? else {
                        return Ok(None);
                    };
                    factor = gcd;
                    if exact_unit_polynomial(&factor) {
                        return Ok(Some(factor));
                    }
                }
            }
            CurveResultantParameter::Second => {
                for row in &equation.coefficients {
                    let Some(gcd) = factor_row(exact_polynomial_gcd(&factor, row))? else {
                        return Ok(None);
                    };
                    factor = gcd;
                    if exact_unit_polynomial(&factor) {
                        return Ok(Some(factor));
                    }
                }
            }
        }
    }
    Ok(Some(factor))
}

/// Prefer a primitive integer GCD for rational inputs, then try the strict field GCD.
/// Propagate failure to certify the required arithmetic.
fn exact_polynomial_gcd(left: &[Real], right: &[Real]) -> Result<Vec<Real>, SturmError> {
    if let Some(gcd) = primitive_gcd_rows(left, right)? {
        return Ok(gcd);
    }
    let mut a = reserved_row(left.len().max(1))?;
    let mut b = reserved_row(right.len().max(1))?;
    a.extend_from_slice(left);
    b.extend_from_slice(right);
    gcd_for_proof(a, b, hyperlimit::PredicatePolicy::STRICT)
}

/// Try both equations in order. Ordinary arithmetic declines retain the
/// second proof attempt. A refused row stops immediately and prevents
/// a projectively scaled retry even if the other equation was undecided.
fn divide_axis_pair(
    equations: [&BivariatePolynomial; 2],
    factor: &[Real],
    parameter: CurveResultantParameter,
) -> Result<[BivariatePolynomial; 2], BivariatePolynomialAxisFactorStatus> {
    let divide = |equation| {
        divide_bivariate_by_axis(equation, factor, parameter).map_err(axis_resource_status)
    };
    match (divide(equations[0])?, divide(equations[1])?) {
        (Some(first), Some(second)) => Ok([first, second]),
        _ => Err(BivariatePolynomialAxisFactorStatus::DivisionFailed),
    }
}

/// Divide every column or row by the indicated axis factor. Restore
/// the original order and canonical zero only after all proofs succeed.
/// An unproved division gives no quotient. A work stop or refused
/// transpose, division or result row discards all quotients.
fn divide_bivariate_by_axis(
    polynomial: &BivariatePolynomial,
    factor: &[Real],
    parameter: CurveResultantParameter,
) -> Result<Option<BivariatePolynomial>, PolynomialProofError> {
    crate::work_budget::check_work()?;
    let coefficients = match parameter {
        CurveResultantParameter::First => {
            let column_count = polynomial
                .coefficients
                .iter()
                .map(Vec::len)
                .max()
                .unwrap_or(0);
            let mut quotient_columns = reserved_row(column_count)?;
            let mut row_count = 0;
            for second_power in 0..column_count {
                let column = collect_row(
                    polynomial
                        .coefficients
                        .iter()
                        .map(|row| row.get(second_power).cloned().unwrap_or_else(Real::zero)),
                )?;
                let Some(quotient) = factor_row(divide_polynomial_for_proof(column, factor))?
                else {
                    return Ok(None);
                };
                row_count = row_count.max(quotient.len());
                quotient_columns.push(quotient);
            }
            let mut coefficients = zero_grid(row_count, column_count)?;
            for (second_power, column) in quotient_columns.into_iter().enumerate() {
                for (first_power, coefficient) in column.into_iter().enumerate() {
                    coefficients[first_power][second_power] = coefficient;
                }
            }
            coefficients
        }
        CurveResultantParameter::Second => {
            let mut rows = reserved_row(polynomial.coefficients.len())?;
            for row in &polynomial.coefficients {
                let Some(quotient) = factor_row(divide_polynomial_for_proof(
                    crate::root_isolation::copy_row(row)?,
                    factor,
                ))?
                else {
                    return Ok(None);
                };
                rows.push(quotient);
            }
            rows
        }
    };
    let quotient = finish_bivariate(coefficients)?;
    crate::work_budget::check_work()?;
    Ok(Some(quotient))
}

/// Divide in ascending powers, preserving a refused quotient row for
/// callers that must stop before fallback. An unproved or nonzero
/// remainder declines the exact quotient.
pub(crate) fn divide_polynomial_for_proof(
    dividend: Vec<Real>,
    divisor: &[Real],
) -> Result<Vec<Real>, SturmError> {
    let (quotient, remainder) = polynomial_div_rem_borrowed_divisor(
        dividend,
        divisor,
        hyperlimit::PredicatePolicy::STRICT,
    )?;
    exact_polynomial_is_zero(&remainder)
        .then_some(quotient)
        .ok_or(SturmError::Undecided)
}

/// Remove proved zero tails in both variables. An empty vector
/// denotes zero during long division and needs no replacement row.
fn trim_bivariate_rows(coefficients: &mut Vec<Vec<Real>>) {
    for row in coefficients.iter_mut() {
        while row.last().is_some_and(exact_real_is_zero) {
            row.pop();
        }
    }
    while coefficients.last().is_some_and(Vec::is_empty) {
        coefficients.pop();
    }
}

/// Remove only proved zero tails from each axis of an owned tensor.
fn trim_trivariate_planes(coefficients: &mut Vec<Vec<Vec<Real>>>) {
    for plane in coefficients.iter_mut() {
        for row in plane.iter_mut() {
            while row.last().is_some_and(exact_real_is_zero) {
                row.pop();
            }
        }
        while plane.last().is_some_and(Vec::is_empty) {
            plane.pop();
        }
    }
    while coefficients.last().is_some_and(Vec::is_empty) {
        coefficients.pop();
    }
}

/// Recognize a zero grid when every stored entry has a zero proof, including the empty
/// grid.
fn exact_bivariate_is_zero(polynomial: &BivariatePolynomial) -> bool {
    polynomial
        .coefficients
        .iter()
        .flatten()
        .all(exact_real_is_zero)
}

/// Convert a zero-based tensor dimension in 0..3 to the corresponding trivariate axis.
const fn trivariate_axis_from_index(index: usize) -> TrivariatePolynomialAxis {
    match index {
        0 => TrivariatePolynomialAxis::First,
        1 => TrivariatePolynomialAxis::Second,
        2 => TrivariatePolynomialAxis::Third,
        _ => unreachable!(),
    }
}

/// Detect a tensor containing no scalar entries, including nested empty rows. Explicit
/// scalar zeros count as entries.
fn trivariate_polynomial_is_empty(polynomial: &TrivariatePolynomial) -> bool {
    polynomial.coefficients.is_empty()
        || polynomial
            .coefficients
            .iter()
            .all(|rows| rows.iter().all(Vec::is_empty))
}

/// Detect the absence of scalar entries at every fourth-axis row, before interpreting the
/// tensor as an input equation.
fn quadrivariate_polynomial_is_empty(polynomial: &QuadrivariatePolynomial) -> bool {
    polynomial.coefficients.is_empty()
        || polynomial
            .coefficients
            .iter()
            .all(|cubes| cubes.iter().all(|planes| planes.iter().all(Vec::is_empty)))
}

/// Copy a nonempty constraint before trimming. Keep its original scale
/// until the caller has completed the required input degree decisions.
/// A refused copy or unresolved leading coefficient terminates admission.
fn trimmed_constraint(
    constraint: &[Real],
    min_precision: i32,
) -> Result<Vec<Real>, InterpolationFailure> {
    let row = crate::root_isolation::copy_row(constraint)?;
    check_grid_work()?;
    trim_trailing_zeroes(row, min_precision).map_err(|_| InterpolationFailure::UndecidedCoefficient)
}

/// Make a certified nonconstant constraint monic in its owned row. All
/// samples must use the same scale even when a fiber drops degree.
fn make_monic(constraint: &mut [Real]) -> Result<(), InterpolationFailure> {
    let leading = constraint
        .last()
        .expect("a nonconstant constraint has a leading coefficient");
    let reciprocal = crate::policy_division::reciprocal_after_certified_nonzero(leading)
        .map_err(|_| InterpolationFailure::Division)?;
    for coefficient in constraint {
        *coefficient = &*coefficient * &reciprocal;
    }
    check_grid_work()
}

/// Build consecutive powers from one through exponent `count - 1`.
/// Reserve the whole row before multiplying at the sample value.
fn parameter_powers(value: &Real, count: usize) -> Result<Vec<Real>, TryReserveError> {
    let mut powers = reserved_row(count)?;
    let mut power = Real::one();
    for _ in 0..count {
        powers.push(power.clone());
        power *= value;
    }
    Ok(powers)
}

/// Bound one retained degree by adding the maximum contribution of each determinant row.
/// Saturation signals that even the inclusive sample count cannot fit in `usize`.
fn minor_degree_bound(
    first_rows: usize,
    first_degree: usize,
    second_rows: usize,
    second_degree: usize,
) -> usize {
    first_rows
        .saturating_mul(first_degree)
        .saturating_add(second_rows.saturating_mul(second_degree))
}

/// Check each axis degree cap and whether the product of inclusive node counts fits in usize.
fn interpolation_grid_exceeds_budget<const N: usize>(
    degree_bounds: [usize; N],
    maximum_degree: usize,
) -> bool {
    degree_bounds
        .into_iter()
        .any(|degree| degree > maximum_degree)
        || degree_bounds
            .into_iter()
            .try_fold(1_usize, |count, degree| {
                count.checked_mul(degree.checked_add(1)?)
            })
            .is_none()
}

/// Axis maxima of monomials whose coefficients are proved nonzero or still unresolved.
/// Separate monomials may witness the degree on each axis.
#[derive(Default)]
struct TensorDegrees<const N: usize> {
    /// Maximum powers among certified nonzero terms, absent for empty support.
    nonzero: Option<[usize; N]>,
    /// Maximum powers that the remaining undecided terms could contribute.
    unresolved: Option<[usize; N]>,
}

impl<const N: usize> TensorDegrees<N> {
    /// Fold one stored monomial into the relevant maxima after exact sign refinement.
    fn observe(&mut self, powers: [usize; N], coefficient: &Real, min_precision: i32) {
        let bounds = match crate::policy_division::strict_sign_after_refinement(
            coefficient,
            min_precision,
        ) {
            Some(RealSign::Zero) => return,
            Some(RealSign::Negative | RealSign::Positive) => &mut self.nonzero,
            None => &mut self.unresolved,
        };
        let maxima = bounds.get_or_insert(powers);
        for (maximum, power) in maxima.iter_mut().zip(powers) {
            *maximum = (*maximum).max(power);
        }
    }

    /// Return the degrees if every possible nonzero term falls inside the proven bounds.
    /// An empty support with all coefficients certified zero has no degree.
    fn certified(self) -> Result<Option<[usize; N]>, ()> {
        if let Some(possible) = self.unresolved
            && self.nonzero.is_none_or(|known| {
                possible
                    .iter()
                    .zip(known)
                    .any(|(&power, limit)| power > limit)
            })
        {
            return Err(());
        }
        Ok(self.nonzero)
    }
}

/// Accumulate exact power maxima for four axes across ragged coefficient rows. An
/// unresolved term blocks only when it can change a maximum or the zero status.
#[inline]
fn certified_quadrivariate_degree(
    polynomial: &QuadrivariatePolynomial,
    min_precision: i32,
) -> Result<Option<[usize; 4]>, ()> {
    let mut evidence = TensorDegrees::default();
    for (first, cubes) in polynomial.coefficients.iter().enumerate() {
        for (second, planes) in cubes.iter().enumerate() {
            for (third, row) in planes.iter().enumerate() {
                for (fourth, coefficient) in row.iter().enumerate() {
                    evidence.observe([first, second, third, fourth], coefficient, min_precision);
                }
            }
        }
    }
    evidence.certified()
}

/// Extract a fixed fourth-axis power as a canonical polynomial in the first three axes,
/// using zero where ragged rows omit that power.
fn quadrivariate_fourth_axis_coefficient(
    polynomial: &QuadrivariatePolynomial,
    power: usize,
) -> Result<TrivariatePolynomial, InterpolationFailure> {
    let coefficients = grid_rows(polynomial.coefficients.iter().map(|cubes| {
        grid_rows(cubes.iter().map(|planes| {
            Ok(collect_row(planes.iter().map(|row| {
                row.get(power).cloned().unwrap_or_else(Real::zero)
            }))?)
        }))
    }))?;
    interpolation::finish_trivariate(coefficients)
}

/// Specialize the first three axes using shared exact powers. Keep
/// the original maximum fourth-axis width. A refused power or fiber
/// row leaves no sample.
fn evaluate_quadrivariate_at_first_three_parameters(
    polynomial: &QuadrivariatePolynomial,
    first_value: &Real,
    second_value: &Real,
    third_value: &Real,
) -> Result<Vec<Real>, TryReserveError> {
    let dimensions = [
        polynomial.coefficients.len(),
        polynomial
            .coefficients
            .iter()
            .map(Vec::len)
            .max()
            .unwrap_or(0),
        polynomial
            .coefficients
            .iter()
            .flat_map(|cubes| cubes.iter())
            .map(Vec::len)
            .max()
            .unwrap_or(0),
        polynomial
            .coefficients
            .iter()
            .flat_map(|cubes| cubes.iter())
            .flat_map(|planes| planes.iter())
            .map(Vec::len)
            .max()
            .unwrap_or(0),
    ];
    let first_powers = parameter_powers(first_value, dimensions[0])?;
    let second_powers = parameter_powers(second_value, dimensions[1])?;
    let third_powers = parameter_powers(third_value, dimensions[2])?;
    let mut fiber = crate::bivariate_arithmetic::zero_power_row(dimensions[3])?;
    for (first, cubes) in polynomial.coefficients.iter().enumerate() {
        for (second, planes) in cubes.iter().enumerate() {
            for (third, row) in planes.iter().enumerate() {
                let scale = &first_powers[first] * &second_powers[second] * &third_powers[third];
                for (fourth, coefficient) in row.iter().enumerate() {
                    fiber[fourth] += coefficient * &scale;
                }
            }
        }
    }
    Ok(fiber)
}

/// Determine the three independent degrees from certified nonzero support and the
/// possible contributions of unresolved coefficients.
#[inline]
fn certified_trivariate_degree(
    polynomial: &TrivariatePolynomial,
    min_precision: i32,
) -> Result<Option<[usize; 3]>, ()> {
    let mut evidence = TensorDegrees::default();
    for (first, rows) in polynomial.coefficients.iter().enumerate() {
        for (second, row) in rows.iter().enumerate() {
            for (third, coefficient) in row.iter().enumerate() {
                evidence.observe([first, second, third], coefficient, min_precision);
            }
        }
    }
    evidence.certified()
}

/// Substitute exact values for the two retained axes in their original order, leaving a
/// univariate fiber indexed by the eliminated power. A refused power
/// or fiber row leaves no sample.
fn evaluate_trivariate_at_retained_parameters(
    polynomial: &TrivariatePolynomial,
    eliminated_axis: TrivariatePolynomialAxis,
    first_retained_value: &Real,
    second_retained_value: &Real,
) -> Result<Vec<Real>, TryReserveError> {
    let dimensions = [
        polynomial.coefficients.len(),
        polynomial
            .coefficients
            .iter()
            .map(Vec::len)
            .max()
            .unwrap_or(0),
        polynomial
            .coefficients
            .iter()
            .flat_map(|rows| rows.iter())
            .map(Vec::len)
            .max()
            .unwrap_or(0),
    ];
    let eliminated_axis = eliminated_axis.index();
    let retained_axes = match eliminated_axis {
        0 => [1, 2],
        1 => [0, 2],
        2 => [0, 1],
        _ => unreachable!(),
    };
    let first_powers = parameter_powers(first_retained_value, dimensions[retained_axes[0]])?;
    let second_powers = parameter_powers(second_retained_value, dimensions[retained_axes[1]])?;
    let mut fiber = crate::bivariate_arithmetic::zero_power_row(dimensions[eliminated_axis])?;
    for (first, rows) in polynomial.coefficients.iter().enumerate() {
        for (second, row) in rows.iter().enumerate() {
            for (third, coefficient) in row.iter().enumerate() {
                let exponents = [first, second, third];
                fiber[exponents[eliminated_axis]] += coefficient
                    * &first_powers[exponents[retained_axes[0]]]
                    * &second_powers[exponents[retained_axes[1]]];
            }
        }
    }
    Ok(fiber)
}

/// Require a zero proof for every stored coefficient. An empty sequence satisfies this
/// test.
fn exact_polynomial_is_zero(polynomial: &[Real]) -> bool {
    polynomial.iter().all(exact_real_is_zero)
}

/// Recognize a single coefficient stored as the exact rational one, for early termination
/// of content extraction.
fn exact_unit_polynomial(polynomial: &[Real]) -> bool {
    polynomial.len() == 1
        && polynomial[0]
            .exact_rational_ref()
            .is_some_and(|coefficient| coefficient.is_one())
}

/// Try structural inversion and then the strict predicate policy. Return None if the
/// inverse cannot be certified.
fn strict_reciprocal(value: &Real) -> Option<Real> {
    crate::policy_division::reciprocal_with_policy(value, hyperlimit::PredicatePolicy::STRICT)
}

/// Request an inverse under the strict policy after ordinary scalar division has failed,
/// propagating an unresolved or invalid denominator.
fn strict_reciprocal_after_inverse_failure(value: &Real) -> Option<Real> {
    hyperlimit::reciprocal_real(value, hyperlimit::PredicatePolicy::STRICT)
        .value()?
        .ok()
}

/// Try stored rational zero, certified sign refinement, then rational normal form. False
/// also covers expressions whose zero status these methods cannot prove.
fn exact_real_is_zero(value: &Real) -> bool {
    if let Some(coefficient) = value.exact_rational_ref() {
        return coefficient.is_zero();
    }
    match value.certified_sign_until(hyperlimit::PredicatePolicy::MAX_REFINEMENT_PRECISION) {
        CertifiedRealSign::Known {
            sign: RealSign::Zero,
            ..
        } => true,
        CertifiedRealSign::Known { .. } => false,
        CertifiedRealSign::Unknown { .. } => value
            .exact_rational_normal_form()
            .is_some_and(|value| value.is_zero()),
    }
}

/// Detect an input grid without any scalar entry, including a list of empty rows.
pub(crate) fn bivariate_polynomial_is_empty(polynomial: &BivariatePolynomial) -> bool {
    polynomial.coefficients.is_empty() || polynomial.coefficients.iter().all(Vec::is_empty)
}

/// Combine the two certified axis maxima. A polynomial whose coefficients all vanish has
/// no axis degree.
fn certified_bivariate_degree(
    polynomial: &BivariatePolynomial,
    min_precision: i32,
) -> Result<Option<BivariateDegree>, ()> {
    let first = certified_first_parameter_degree(polynomial, min_precision)?;
    let second = certified_second_parameter_degree(polynomial, min_precision)?;
    match (first, second) {
        (Some(first), Some(second)) => Ok(Some(BivariateDegree { first, second })),
        (None, None) => Ok(None),
        _ => unreachable!("a nonzero bivariate polynomial has both axis degrees"),
    }
}

/// Search rows from highest power downward. Any nonzero term witnesses its row even if
/// another term in that row remains undecided.
#[inline]
fn certified_first_parameter_degree(
    polynomial: &BivariatePolynomial,
    min_precision: i32,
) -> Result<Option<usize>, ()> {
    for (index, row) in polynomial.coefficients.iter().enumerate().rev() {
        let mut unknown = false;
        for coefficient in row {
            match coefficient.certified_sign_until(min_precision) {
                CertifiedRealSign::Known {
                    sign: RealSign::Zero,
                    ..
                } => {}
                CertifiedRealSign::Known { .. } => return Ok(Some(index)),
                CertifiedRealSign::Unknown { .. } => {
                    match crate::policy_division::strict_sign_after_refinement_failure(coefficient)
                    {
                        Some(RealSign::Zero) => {}
                        Some(RealSign::Negative | RealSign::Positive) => return Ok(Some(index)),
                        None => unknown = true,
                    }
                }
            }
        }
        if unknown {
            return Err(());
        }
    }
    Ok(None)
}

/// Search columns in descending power with implicit zero padding. Fail if an unresolved
/// highest column could change the result.
#[inline]
fn certified_second_parameter_degree(
    polynomial: &BivariatePolynomial,
    min_precision: i32,
) -> Result<Option<usize>, ()> {
    let coefficient_count = polynomial
        .coefficients
        .iter()
        .map(Vec::len)
        .max()
        .unwrap_or(0);
    for index in (0..coefficient_count).rev() {
        let mut unknown = false;
        for row in &polynomial.coefficients {
            let Some(coefficient) = row.get(index) else {
                continue;
            };
            match coefficient.certified_sign_until(min_precision) {
                CertifiedRealSign::Known {
                    sign: RealSign::Zero,
                    ..
                } => {}
                CertifiedRealSign::Known { .. } => return Ok(Some(index)),
                CertifiedRealSign::Unknown { .. } => {
                    match crate::policy_division::strict_sign_after_refinement_failure(coefficient)
                    {
                        Some(RealSign::Zero) => {}
                        Some(RealSign::Negative | RealSign::Positive) => return Ok(Some(index)),
                        None => unknown = true,
                    }
                }
            }
        }
        if unknown {
            return Err(());
        }
    }
    Ok(None)
}

/// Find the highest certified nonzero power or establish that all coefficients vanish. An
/// unresolved higher term prevents a degree decision.
#[inline]
fn certified_nonzero_degree(
    coefficients: &[Real],
    min_precision: i32,
) -> Result<Option<usize>, ()> {
    for (index, coefficient) in coefficients.iter().enumerate().rev() {
        match coefficient.certified_sign_until(min_precision) {
            CertifiedRealSign::Known {
                sign: RealSign::Zero,
                ..
            } => {}
            CertifiedRealSign::Known { .. } => return Ok(Some(index)),
            CertifiedRealSign::Unknown { .. } => {
                match crate::policy_division::strict_sign_after_refinement_failure(coefficient) {
                    Some(RealSign::Zero) => {}
                    Some(RealSign::Negative | RealSign::Positive) => return Ok(Some(index)),
                    None => return Err(()),
                }
            }
        }
    }
    Ok(None)
}

/// Keep coefficients through the highest certified nonzero power. Canonicalize all-zero
/// input to a single zero and fail if its degree is undecidable.
/// Reuse the owned row when a nonzero leading term already fixes the
/// length. In particular, a complete symbolic determinant needs no copy.
#[inline]
fn trim_trailing_zeroes(mut coefficients: Vec<Real>, min_precision: i32) -> Result<Vec<Real>, ()> {
    let mut strict = false;
    for index in (0..coefficients.len()).rev() {
        let coefficient = &coefficients[index];
        if !strict {
            match coefficient.certified_sign_until(min_precision) {
                CertifiedRealSign::Known {
                    sign: RealSign::Zero,
                    ..
                } => continue,
                CertifiedRealSign::Known { .. } => {
                    coefficients.truncate(index + 1);
                    return Ok(coefficients);
                }
                CertifiedRealSign::Unknown { .. } => strict = true,
            }
        }
        match crate::policy_division::strict_sign_after_refinement(coefficient, min_precision) {
            Some(RealSign::Zero) => {}
            Some(_) => {
                coefficients.truncate(index + 1);
                return Ok(coefficients);
            }
            None => return Err(()),
        }
    }
    coefficients.clear();
    coefficients.push(Real::zero());
    Ok(coefficients)
}

/// Require at least one stored coefficient for each homogeneous numerator and the weight
/// before cross multiplication.
fn rational_curve_has_empty_polynomial(curve: &RationalParametricCurve2) -> bool {
    curve.x_numerator.is_empty() || curve.y_numerator.is_empty() || curve.weight.is_empty()
}

/// Form P(t) − Q(u) on the two grid axes for nonempty coordinate polynomials, combining
/// both constant terms at the origin. Reserve the grid before arithmetic.
fn parametric_coordinate_difference(
    first: &[Real],
    second: &[Real],
) -> Result<BivariatePolynomial, PolynomialProofError> {
    let mut coefficients = zero_grid(first.len(), second.len())?;
    crate::work_budget::check_work()?;
    for (index, coefficient) in first.iter().enumerate() {
        coefficients[index][0] += coefficient;
    }
    crate::work_budget::check_work()?;
    for (index, coefficient) in second.iter().enumerate() {
        coefficients[0][index] -= coefficient;
    }
    crate::work_budget::check_work()?;
    Ok(BivariatePolynomial::new(coefficients))
}

/// Form N₁(t)W₂(u) − W₁(t)N₂(u) by two exact outer products. The source weights still
/// guard evaluation of the affine images. Poll work between product rows.
fn rational_cross_equation(
    first_coordinate: &[Real],
    first_weight: &[Real],
    second_coordinate: &[Real],
    second_weight: &[Real],
) -> Result<BivariatePolynomial, PolynomialProofError> {
    let first_count = first_coordinate.len().max(first_weight.len());
    let second_count = second_coordinate.len().max(second_weight.len());
    let mut coefficients = zero_grid(first_count, second_count)?;
    for (first_index, first_coordinate) in first_coordinate.iter().enumerate() {
        crate::work_budget::check_work()?;
        for (second_index, second_weight) in second_weight.iter().enumerate() {
            coefficients[first_index][second_index] += first_coordinate * second_weight;
        }
    }
    for (first_index, first_weight) in first_weight.iter().enumerate() {
        crate::work_budget::check_work()?;
        for (second_index, second_coordinate) in second_coordinate.iter().enumerate() {
            coefficients[first_index][second_index] -= first_weight * second_coordinate;
        }
    }
    crate::work_budget::check_work()?;
    Ok(BivariatePolynomial::new(coefficients))
}

/// Evaluate one axis by Horner substitution and return the untrimmed polynomial in the
/// other axis, treating missing ragged entries as zero. Refuse the
/// output row before evaluating any coefficient.
fn evaluate_bivariate_at_retained_parameter(
    polynomial: &BivariatePolynomial,
    parameter: &Real,
    retained_parameter: CurveResultantParameter,
) -> Result<Vec<Real>, TryReserveError> {
    match retained_parameter {
        CurveResultantParameter::First => {
            let count = polynomial
                .coefficients
                .iter()
                .map(Vec::len)
                .max()
                .unwrap_or(0);
            collect_row((0..count).map(|power| {
                polynomial
                    .coefficients
                    .iter()
                    .rev()
                    .fold(Real::zero(), |value, row| {
                        value * parameter + row.get(power).cloned().unwrap_or_else(Real::zero)
                    })
            }))
        }
        CurveResultantParameter::Second => collect_row(
            polynomial
                .coefficients
                .iter()
                .map(|row| eval_univariate(row, parameter)),
        ),
    }
}

/// Evaluate ascending coefficients by Horner arithmetic. An empty sequence evaluates to
/// zero.
fn eval_univariate(coefficients: &[Real], value: &Real) -> Real {
    let mut result = Real::zero();
    for coefficient in coefficients.iter().rev() {
        result = result * value.clone() + coefficient.clone();
    }
    result
}

/// Interpolates exact values at the nodes `0, 1, ..., n - 1` by divided
/// differences, keeping all `n` coefficients including trailing zeros.
/// An empty sequence yields an empty row. A refused sample, difference
/// or coefficient row reports storage uncertainty. An unproved divided
/// difference reports predicate uncertainty and supplies no partial row.
/// A stopped scope reports budget exhaustion, even for an empty input.
pub fn interpolate_integer_node_samples(values: &[Real]) -> Classification<Vec<Real>> {
    if crate::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    let samples = crate::decided!(crate::classification::coefficient_storage(collect_row(
        values
            .iter()
            .enumerate()
            .map(|(node, value)| PolynomialSample {
                parameter_value: Real::from(node as u64),
                value: value.clone(),
            }),
    )));
    match interpolate_samples_untrimmed(&samples) {
        Ok(row) => Classification::Decided(row),
        Err(InterpolationFailure::StorageUnavailable) => {
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        }
        Err(InterpolationFailure::BudgetExhausted) => {
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        }
        Err(InterpolationFailure::Division | InterpolationFailure::UndecidedCoefficient) => {
            Classification::Uncertain(UncertaintyReason::Predicate)
        }
    }
}

/// Keeps a bounded resultant as the hot schedule while removing its degree
/// limit as a mathematical boundary. The continuation changes only resource
/// scheduling: coefficient certification and every later candidate replay
/// retain their requested exact predicate policy.
#[inline]
pub fn continue_resultant_after_degree_bound(
    report: CurveIntersectionResultantReport,
    config: CurveIntersectionResultantConfig,
    continuation: impl FnOnce(CurveIntersectionResultantConfig) -> CurveIntersectionResultantReport,
) -> CurveIntersectionResultantReport {
    if report.status != CurveIntersectionResultantStatus::DegreeBoundExceeded
        || config.max_resultant_degree == usize::MAX
    {
        return report;
    }
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::record(
        "hypersolve",
        "bivariate-resultant",
        "unbounded-cold-continuation",
    );
    continuation(CurveIntersectionResultantConfig {
        max_resultant_degree: usize::MAX,
        ..config
    })
}

/// Keeps the bounded bivariate system resultant as the hot schedule while
/// retrying past its degree budget, which is never a mathematical boundary.
pub fn resultant_bivariate_polynomial_system_complete(
    first_equation: &BivariatePolynomial,
    second_equation: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    config: CurveIntersectionResultantConfig,
) -> CurveIntersectionResultantReport {
    let report = resultant_bivariate_polynomial_system(
        first_equation,
        second_equation,
        retained_parameter,
        config,
    );
    continue_resultant_after_degree_bound(report, config, |config| {
        resultant_bivariate_polynomial_system(
            first_equation,
            second_equation,
            retained_parameter,
            config,
        )
    })
}

/// Keeps bounded cofactor interpolation on the hot path while ensuring that
/// its degree budget cannot discard an otherwise exact parameter pairing.
#[inline]
pub fn linear_parameter_lifts_bivariate_polynomial_system_complete(
    first_equation: &BivariatePolynomial,
    second_equation: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    config: CurveIntersectionResultantConfig,
) -> CurveIntersectionParameterLiftReport {
    let report = linear_parameter_lifts_bivariate_polynomial_system(
        first_equation,
        second_equation,
        retained_parameter,
        config,
    );
    if report.status != CurveIntersectionParameterLiftStatus::DegreeBoundExceeded
        || config.max_resultant_degree == usize::MAX
    {
        return report;
    }
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::record(
        "hypersolve",
        "bivariate-parameter-lift",
        "unbounded-cold-continuation",
    );
    linear_parameter_lifts_bivariate_polynomial_system(
        first_equation,
        second_equation,
        retained_parameter,
        CurveIntersectionResultantConfig {
            max_resultant_degree: usize::MAX,
            ..config
        },
    )
}

#[cfg(test)]
mod tests;
