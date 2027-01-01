//! Exact curve-substitution carriers for resultant-based handoffs.
//!
//! Bernstein control points and B-spline blossoms supply coefficients for exact
//! polynomial elimination. Rational curves retain their homogeneous numerators
//! and weight so downstream consumers can check denominator guards and replay
//! selected contacts against the original curve. A Bézier net uses its authored
//! parameter on `[0, 1]`. Knot-span reports also carry the original knot endpoints
//! so callers can map the normalized parameter back to the spline. In contrast,
//! [`bspline_span_basis_power_basis`] expands in the original knot coordinate.
//!
//! Degree limits control admission. Knot precision limits individual sign
//! decisions. The four substitution reports check their control, scratch and
//! coefficient buffers and poll the enclosing work scope. A stopped scope
//! retains the first denial in [`crate::work_budget::exhaustion`]. These
//! conversions charge no refinement or promotion units. Scalar arithmetic
//! can still allocate. No limit here bounds total work or coefficient growth.

use hyperreal::{CertifiedRealSign, Real, RealSign};

use crate::bivariate_arithmetic::zero_power_row;
use crate::curve_resultant::{PolynomialParametricCurve2, PolynomialProofError};
use crate::integer_interpolation::{collect_row, reserved_row};
use crate::root_isolation::copy_row;
use crate::work_budget::check_work;

/// Largest degree on the native path with fixed-width binomial products.
const NATIVE_BERNSTEIN_MAX_DEGREE: usize = 32;

/// Exact 2D control point used by curve substitution helpers.
#[derive(Clone, Debug, PartialEq)]
pub struct PolynomialCurvePoint2 {
    /// x-coordinate.
    pub x: Real,
    /// y-coordinate.
    pub y: Real,
}

impl PolynomialCurvePoint2 {
    /// Construct an exact 2D curve point.
    pub const fn new(x: Real, y: Real) -> Self {
        Self { x, y }
    }
}

/// Exact weighted 2D control point for homogeneous rational Bezier curves.
#[derive(Clone, Debug, PartialEq)]
pub struct RationalCurveControlPoint2 {
    /// Affine x-coordinate before homogeneous weighting.
    pub x: Real,
    /// Affine y-coordinate before homogeneous weighting.
    pub y: Real,
    /// Homogeneous Bernstein weight.
    pub weight: Real,
}

/// Homogeneous 2D control point with numerator coordinates and weight.
#[derive(Clone, Debug, PartialEq)]
pub struct HomogeneousCurveControlPoint2 {
    /// Weighted x-coordinate numerator.
    pub x_numerator: Real,
    /// Weighted y-coordinate numerator.
    pub y_numerator: Real,
    /// Homogeneous weight.
    pub weight: Real,
}

impl HomogeneousCurveControlPoint2 {
    /// Store the supplied numerators and weight verbatim. A zero weight is valid
    /// homogeneous input and supplies no affine point by division.
    pub const fn new(x_numerator: Real, y_numerator: Real, weight: Real) -> Self {
        Self {
            x_numerator,
            y_numerator,
            weight,
        }
    }
}

impl RationalCurveControlPoint2 {
    /// Store the affine coordinates and weight separately. Homogeneous substitution
    /// multiplies each coordinate by this weight, which may be zero or negative.
    pub const fn new(x: Real, y: Real, weight: Real) -> Self {
        Self { x, y, weight }
    }
}

/// Homogeneous rational 2D parametric curve in power basis.
///
/// The represented affine curve is
/// `(x_numerator(t) / weight(t), y_numerator(t) / weight(t))` when the weight
/// is nonzero. Resultant construction consumes the homogeneous equations
/// directly, so this carrier deliberately does not divide by `weight`.
#[derive(Clone, Debug, PartialEq)]
pub struct RationalParametricCurve2 {
    /// Power-basis numerator for the x-coordinate.
    pub x_numerator: Vec<Real>,
    /// Power-basis numerator for the y-coordinate.
    pub y_numerator: Vec<Real>,
    /// Power-basis homogeneous weight.
    pub weight: Vec<Real>,
}

impl RationalParametricCurve2 {
    /// Store all three ascending-power sequences as supplied, including trailing
    /// zeros. This constructor accepts empty sequences and does no reduction or
    /// denominator validation. Keep the original parameter domain for replay.
    pub const fn new(x_numerator: Vec<Real>, y_numerator: Vec<Real>, weight: Vec<Real>) -> Self {
        Self {
            x_numerator,
            y_numerator,
            weight,
        }
    }

    /// Copy both coefficient rows and supply unit weight. This convenience
    /// allocates all three rows infallibly and does not validate the input.
    pub fn from_polynomial(curve: &PolynomialParametricCurve2) -> Self {
        Self {
            x_numerator: curve.x_coefficients.clone(),
            y_numerator: curve.y_coefficients.clone(),
            weight: vec![Real::one()],
        }
    }
}

/// Configuration for Bernstein-to-power-basis substitution.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct BezierPowerBasisSubstitutionConfig {
    /// Largest admitted degree. Above 32 the expansion uses exact forward differences.
    pub max_degree: usize,
}

/// Configuration for bounded exact B-spline knot-span substitution.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct BsplineKnotSpanSubstitutionConfig {
    /// Precision bound used when knot ordering and zero denominators are certified.
    pub min_precision: i32,
    /// Largest admitted degree. Span extraction evaluates a separate blossom for each Bézier control.
    pub max_degree: usize,
}

impl Default for BsplineKnotSpanSubstitutionConfig {
    /// Admit degrees through eight and use the predicate refinement limit for knot decisions.
    fn default() -> Self {
        Self {
            min_precision: hyperlimit::PredicatePolicy::MAX_REFINEMENT_PRECISION,
            max_degree: 8,
        }
    }
}

impl Default for BezierPowerBasisSubstitutionConfig {
    /// Admit Bernstein nets through degree eight.
    fn default() -> Self {
        Self { max_degree: 8 }
    }
}

/// Outcome of expanding an affine or weighted Bézier net into ascending powers.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum BezierPowerBasisSubstitutionStatus {
    /// The control net was expanded exactly.
    Constructed,
    /// The control net was empty.
    EmptyControlNet,
    /// The requested degree exceeds the configured bounded package.
    DegreeExceeded,
    /// A source copy, coordinate row or coefficient buffer was refused.
    StorageUnavailable,
    /// Cancellation or a previous work denial stopped the conversion.
    BudgetExhausted,
}

/// Report for exact Bernstein-to-power-basis substitution.
#[derive(Clone, Debug, PartialEq)]
pub struct BezierPowerBasisSubstitutionReport {
    /// Final substitution status.
    pub status: BezierPowerBasisSubstitutionStatus,
    /// Bernstein degree when known.
    pub degree: Option<usize>,
    /// Source controls retained for replay, including on degree refusal.
    /// Empty if the copy could not be made or work stopped before it.
    pub control_points: Vec<PolynomialCurvePoint2>,
    /// Exact power-basis curve when construction succeeds.
    pub power_basis: Option<PolynomialParametricCurve2>,
}

/// Report for exact rational Bezier homogeneous power-basis substitution.
#[derive(Clone, Debug, PartialEq)]
pub struct RationalBezierPowerBasisSubstitutionReport {
    /// Final substitution status.
    pub status: BezierPowerBasisSubstitutionStatus,
    /// Bernstein degree when known.
    pub degree: Option<usize>,
    /// Source controls with their original weights, including on degree refusal.
    /// Empty if the copy could not be made or work stopped before it.
    pub control_points: Vec<RationalCurveControlPoint2>,
    /// Exact homogeneous power-basis curve when construction succeeds.
    pub homogeneous_power_basis: Option<RationalParametricCurve2>,
}

/// Final status for exact B-spline knot-span extraction.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum BsplineKnotSpanSubstitutionStatus {
    /// The knot span was extracted and expanded exactly.
    Constructed,
    /// The control net or knot vector was empty.
    EmptyInput,
    /// The degree is zero or beyond the configured limit. The standalone
    /// basis expansion also rejects a degree at least the control count.
    InvalidDegree,
    /// The required knot count `control_count + degree + 1` overflows or differs from the supplied length.
    InvalidKnotVectorLength,
    /// Knot vector order could not be certified as nondecreasing.
    UndecidedKnotOrder,
    /// Knot vector order is certified decreasing somewhere.
    DecreasingKnotVector,
    /// The index is outside `degree..control_count`. No such span exists
    /// when the net has at most `degree` controls.
    SpanOutOfRange,
    /// The requested knot span has certified zero length.
    ZeroLengthSpan,
    /// A de Boor/blossom denominator was certified zero.
    DivisionByZero,
    /// A blossom denominator sign remained undecided or exact knot division failed.
    DivisionFailed,
    /// A basis, control, blossom or coefficient buffer could not be reserved.
    StorageUnavailable,
    /// A span extraction observed cancellation or a prior work denial.
    BudgetExhausted,
}

/// Exact report for converting one B-spline knot span to Bezier/power basis.
#[derive(Clone, Debug, PartialEq)]
pub struct BsplineKnotSpanSubstitutionReport {
    /// Final substitution status.
    pub status: BsplineKnotSpanSubstitutionStatus,
    /// B-spline degree requested by the caller.
    pub degree: usize,
    /// Knot span index `k`, representing `[knots[k], knots[k + 1]]`.
    pub span_index: usize,
    /// Certified nonzero knot span domain when available.
    pub span_domain: Option<(Real, Real)>,
    /// Completed Bézier controls in normalized parameter order. A blossom failure
    /// retains the prefix computed before that failure. A later power
    /// expansion failure retains all controls without coefficients.
    pub bezier_control_points: Vec<PolynomialCurvePoint2>,
    /// Exact normalized-span power-basis curve when construction succeeds.
    pub power_basis: Option<PolynomialParametricCurve2>,
}

/// Exact report for converting one NURBS knot span to homogeneous Bezier/power basis.
#[derive(Clone, Debug, PartialEq)]
pub struct NurbsKnotSpanSubstitutionReport {
    /// Final substitution status.
    pub status: BsplineKnotSpanSubstitutionStatus,
    /// NURBS degree requested by the caller.
    pub degree: usize,
    /// Knot span index `k`, representing `[knots[k], knots[k + 1]]`.
    pub span_index: usize,
    /// Certified nonzero knot span domain when available.
    pub span_domain: Option<(Real, Real)>,
    /// Completed homogeneous controls in normalized parameter order. Polynomial
    /// validation failures leave this empty. A later blossom failure retains its
    /// prefix and a failed power expansion retains all homogeneous controls.
    pub homogeneous_bezier_control_points: Vec<HomogeneousCurveControlPoint2>,
    /// Exact normalized-span homogeneous power-basis curve when construction succeeds.
    pub homogeneous_power_basis: Option<RationalParametricCurve2>,
}

/// Convert a polynomial Bezier control net to exact power basis.
///
/// For degree `n`, the coefficient of `t^k` is
/// `sum_{i=0..k} P_i * binom(n, i) * binom(n-i, k-i) * (-1)^(k-i)`.
/// A singleton therefore gives a constant curve. An empty net has no degree.
/// Above the configured maximum the report tries to retain the net and its degree
/// without expanding it. Both expansion paths preserve trailing zero coefficients.
pub fn substitute_bezier_power_basis(
    control_points: &[PolynomialCurvePoint2],
    config: BezierPowerBasisSubstitutionConfig,
) -> BezierPowerBasisSubstitutionReport {
    let (status, source, power_basis) = convert_net(control_points, config, polynomial_power_basis);
    BezierPowerBasisSubstitutionReport {
        status,
        degree: control_points.len().checked_sub(1),
        control_points: source,
        power_basis,
    }
}

/// Copy the source once for replay. Only an admitted nonempty net can
/// reach the expansion. Recheck the scope before publishing any result,
/// including a refusal while copying an over-degree net.
fn convert_net<T: Clone, C>(
    controls: &[T],
    config: BezierPowerBasisSubstitutionConfig,
    expand: impl FnOnce(&[T]) -> Result<C, PolynomialProofError>,
) -> (BezierPowerBasisSubstitutionStatus, Vec<T>, Option<C>) {
    use BezierPowerBasisSubstitutionStatus as Status;
    let mut source = Vec::new();
    let result = (|| {
        check_work()?;
        let Some(degree) = controls.len().checked_sub(1) else {
            return Ok((Status::EmptyControlNet, None));
        };
        source = copy_row(controls)?;
        check_work()?;
        if degree > config.max_degree {
            return Ok((Status::DegreeExceeded, None));
        }
        Ok((Status::Constructed, Some(expand(controls)?)))
    })();
    match check_work().map_err(PolynomialProofError::from).and(result) {
        Ok((status, curve)) => (status, source, curve),
        Err(PolynomialProofError::StorageUnavailable) => (Status::StorageUnavailable, source, None),
        Err(PolynomialProofError::BudgetExceeded(_)) => (Status::BudgetExhausted, source, None),
    }
}

/// Expand one owned coordinate. The native sum needs a separate output.
/// Forward differences reuse the coordinate row, keeping the replay copy
/// and two coordinate rows within the original high-degree workspace.
fn coordinate(mut values: Vec<Real>) -> Result<Vec<Real>, PolynomialProofError> {
    check_work()?;
    if values.len() > NATIVE_BERNSTEIN_MAX_DEGREE + 1 {
        basis::expand_differences(&mut values);
        return Ok(values);
    }
    let mut output = Vec::new();
    write_bernstein_power_basis(&values, &mut output)?;
    Ok(output)
}

/// Expand a nonempty admitted net. Span extraction already owns the
/// controls, so it can use this path without a second replay copy.
fn polynomial_power_basis(
    control_points: &[PolynomialCurvePoint2],
) -> Result<PolynomialParametricCurve2, PolynomialProofError> {
    let degree = control_points.len() - 1;
    let (x_coefficients, y_coefficients) = if degree <= NATIVE_BERNSTEIN_MAX_DEGREE {
        let mut x_coefficients = zero_power_row(degree + 1)?;
        let mut y_coefficients = zero_power_row(degree + 1)?;
        for power in 0..=degree {
            check_work()?;
            for (basis_index, point) in control_points.iter().enumerate().take(power + 1) {
                let mut scale = Real::from(
                    (binomial(degree, basis_index)
                        * binomial(degree - basis_index, power - basis_index))
                        as i64,
                );
                if (power - basis_index) % 2 == 1 {
                    scale = -scale;
                }
                x_coefficients[power] += point.x.clone() * scale.clone();
                y_coefficients[power] += point.y.clone() * scale;
            }
        }
        (x_coefficients, y_coefficients)
    } else {
        let x = collect_row(control_points.iter().map(|p| p.x.clone()))?;
        let y = collect_row(control_points.iter().map(|p| p.y.clone()))?;
        (coordinate(x)?, coordinate(y)?)
    };
    Ok(PolynomialParametricCurve2::new(
        x_coefficients,
        y_coefficients,
    ))
}

/// Convert a rational Bezier control net to homogeneous exact power basis.
///
/// A rational Bezier curve is represented as
/// `sum_i w_i P_i B_i^n(t) / sum_i w_i B_i^n(t)`. This function expands the
/// three Bernstein polynomials `w_i*x_i`, `w_i*y_i`, and `w_i` into power
/// basis and returns a [`RationalParametricCurve2`] without ever dividing by
/// the weight. Consumers must check the weight on the selected domain, including
/// common numerator and denominator zeros. For example, opposite weights on
/// two copies of the same point leave the midpoint excluded:
///
/// ```
/// use hyperreal::Real;
/// use hypersolve::{RationalCurveControlPoint2, substitute_rational_bezier_power_basis};
///
/// let control = |w: i64| RationalCurveControlPoint2::new(Real::from(3), Real::from(0), Real::from(w));
/// let report = substitute_rational_bezier_power_basis(&[control(1), control(-1)], Default::default());
/// let curve = report.homogeneous_power_basis.unwrap();
/// assert_eq!(curve.x_numerator, vec![Real::from(3), Real::from(-6)]);
/// assert_eq!(curve.weight, vec![Real::from(1), Real::from(-2)]);
/// ```
pub fn substitute_rational_bezier_power_basis(
    control_points: &[RationalCurveControlPoint2],
    config: BezierPowerBasisSubstitutionConfig,
) -> RationalBezierPowerBasisSubstitutionReport {
    let (status, source, homogeneous_power_basis) =
        convert_net(control_points, config, |controls| {
            let weighted_x = collect_row(controls.iter().map(|p| p.x.clone() * p.weight.clone()))?;
            check_work()?;
            let weighted_y = collect_row(controls.iter().map(|p| p.y.clone() * p.weight.clone()))?;
            let weights = collect_row(controls.iter().map(|p| p.weight.clone()))?;
            Ok(RationalParametricCurve2::new(
                coordinate(weighted_x)?,
                coordinate(weighted_y)?,
                coordinate(weights)?,
            ))
        });
    RationalBezierPowerBasisSubstitutionReport {
        status,
        degree: control_points.len().checked_sub(1),
        control_points: source,
        homogeneous_power_basis,
    }
}

/// Extract one polynomial B-spline knot span as exact Bezier/power basis.
///
/// The returned Bezier controls use the normalized local parameter
/// `s = (t - knots[span_index]) / (knots[span_index + 1] - knots[span_index])`.
/// Control extraction evaluates the B-spline blossom at
/// `a^(p-j), b^j`, where `a` and `b` are the span endpoints and `p` is the
/// degree. Require `0 < p <= config.max_degree`, a nondecreasing vector
/// of `control_count + p + 1` knots, and `p <= span_index < control_count`.
/// The active span must have positive length. A failed blossom can retain
/// its domain and already extracted controls. Only success publishes coefficients.
pub fn substitute_bspline_knot_span_power_basis(
    control_points: &[PolynomialCurvePoint2],
    knots: &[Real],
    degree: usize,
    span_index: usize,
    config: BsplineKnotSpanSubstitutionConfig,
) -> BsplineKnotSpanSubstitutionReport {
    let selected = span_domain(control_points.len(), knots, degree, span_index, config);
    let domain = match span_work().and(selected) {
        Ok(domain) => domain,
        Err(status) => {
            return bspline_span_report(status, degree, span_index, None, Vec::new(), None);
        }
    };
    let mut controls = Vec::new();
    let result = extract_controls(&domain, degree, &mut controls, |parameters| {
        bspline_blossom_point(
            control_points,
            knots,
            degree,
            span_index,
            parameters,
            config.min_precision,
        )
    })
    .and_then(|()| polynomial_power_basis(&controls).map_err(span_failure));
    let (status, power_basis) = finish_span(result);
    bspline_span_report(
        status,
        degree,
        span_index,
        Some(domain),
        controls,
        power_basis,
    )
}

/// Observe the first work denial, leaving its receipt in the active scope.
fn span_work() -> Result<(), BsplineKnotSpanSubstitutionStatus> {
    check_work().map_err(|_| BsplineKnotSpanSubstitutionStatus::BudgetExhausted)
}

/// Validate dimensions before indexing knots or lifting weighted controls.
/// A checked length overflow is a knot-vector error even at a large degree cap.
fn span_dimensions(
    count: usize,
    knots: &[Real],
    degree: usize,
    config: BsplineKnotSpanSubstitutionConfig,
) -> Result<(), BsplineKnotSpanSubstitutionStatus> {
    use BsplineKnotSpanSubstitutionStatus as Status;
    span_work()?;
    if count == 0 || knots.is_empty() {
        return Err(Status::EmptyInput);
    }
    if degree == 0 || degree > config.max_degree {
        return Err(Status::InvalidDegree);
    }
    if count.checked_add(degree).and_then(|n| n.checked_add(1)) != Some(knots.len()) {
        return Err(Status::InvalidKnotVectorLength);
    }
    Ok(())
}

/// Certify order across the complete knot vector before selecting a
/// positive span. The two endpoints stay in the original knot coordinate.
fn span_domain(
    count: usize,
    knots: &[Real],
    degree: usize,
    span_index: usize,
    config: BsplineKnotSpanSubstitutionConfig,
) -> Result<(Real, Real), BsplineKnotSpanSubstitutionStatus> {
    use BsplineKnotSpanSubstitutionStatus as Status;
    span_dimensions(count, knots, degree, config)?;
    for pair in knots.windows(2) {
        span_work()?;
        let difference = pair[1].clone() - pair[0].clone();
        match difference.certified_sign_until(config.min_precision) {
            CertifiedRealSign::Known {
                sign: RealSign::Negative,
                ..
            } => return Err(Status::DecreasingKnotVector),
            CertifiedRealSign::Known { .. } => {}
            CertifiedRealSign::Unknown { .. } => return Err(Status::UndecidedKnotOrder),
        }
    }
    if span_index < degree || span_index >= count {
        return Err(Status::SpanOutOfRange);
    }
    let start = knots[span_index].clone();
    let end = knots[span_index + 1].clone();
    match (end.clone() - start.clone()).certified_sign_until(config.min_precision) {
        CertifiedRealSign::Known {
            sign: RealSign::Zero,
            ..
        } => Err(Status::ZeroLengthSpan),
        CertifiedRealSign::Known {
            sign: RealSign::Positive,
            ..
        } => Ok((start, end)),
        CertifiedRealSign::Known { .. } => Err(Status::DecreasingKnotVector),
        CertifiedRealSign::Unknown { .. } => Err(Status::UndecidedKnotOrder),
    }
}

/// Evaluate the blossom at each successive endpoint tuple. Turn one
/// more trailing start into an end each time. The caller retains only
/// the controls completed before a failed blossom.
fn extract_controls<T>(
    domain: &(Real, Real),
    degree: usize,
    controls: &mut Vec<T>,
    mut blossom: impl FnMut(&[Real]) -> Result<T, BsplineKnotSpanSubstitutionStatus>,
) -> Result<(), BsplineKnotSpanSubstitutionStatus> {
    use BsplineKnotSpanSubstitutionStatus as Status;
    controls
        .try_reserve_exact(degree + 1)
        .map_err(|_| Status::StorageUnavailable)?;
    let mut parameters = reserved_row(degree).map_err(|_| Status::StorageUnavailable)?;
    parameters.resize(degree, domain.0.clone());
    for index in 0..=degree {
        span_work()?;
        if index > 0 {
            parameters[degree - index] = domain.1.clone();
        }
        controls.push(blossom(&parameters)?);
    }
    span_work()
}

/// Preserve the resource class through the span report. The enclosing
/// work scope keeps the full denial receipt.
fn span_failure(error: PolynomialProofError) -> BsplineKnotSpanSubstitutionStatus {
    match error {
        PolynomialProofError::StorageUnavailable => {
            BsplineKnotSpanSubstitutionStatus::StorageUnavailable
        }
        PolynomialProofError::BudgetExceeded(_) => {
            BsplineKnotSpanSubstitutionStatus::BudgetExhausted
        }
    }
}

/// Suppress even a completed expansion if work stopped in its final row.
fn finish_span<T>(
    result: Result<T, BsplineKnotSpanSubstitutionStatus>,
) -> (BsplineKnotSpanSubstitutionStatus, Option<T>) {
    use BsplineKnotSpanSubstitutionStatus as Status;
    match span_work().and(result) {
        Ok(value) => (Status::Constructed, Some(value)),
        Err(status) => (status, None),
    }
}

/// Extract one NURBS knot span as homogeneous exact Bezier/power basis.
///
/// The input controls are affine weighted controls `(P_i, w_i)`. This function
/// lifts them to homogeneous coordinates `(w_i*x_i, w_i*y_i, w_i)` and applies
/// the same blossom/de Boor span extraction used by
/// [`substitute_bspline_knot_span_power_basis`]. The returned curve is a
/// [`RationalParametricCurve2`] over the normalized local span parameter.
/// Its weight retains the denominator guard for replay on that domain. Polynomial
/// span validation runs on the weighted numerators first. Successful homogeneous
/// extraction evaluates all three coordinates and leaves weight zeros intact.
pub fn substitute_nurbs_knot_span_power_basis(
    control_points: &[RationalCurveControlPoint2],
    knots: &[Real],
    degree: usize,
    span_index: usize,
    config: BsplineKnotSpanSubstitutionConfig,
) -> NurbsKnotSpanSubstitutionReport {
    if let Err(status) = span_dimensions(control_points.len(), knots, degree, config) {
        return nurbs_span_report(status, degree, span_index, None, Vec::new(), None);
    }
    let lifted = collect_row(control_points.iter().map(|point| {
        PolynomialCurvePoint2::new(
            point.x.clone() * point.weight.clone(),
            point.y.clone() * point.weight.clone(),
        )
    }))
    .map_err(|_| BsplineKnotSpanSubstitutionStatus::StorageUnavailable);
    let polynomial_controls = match span_work().and(lifted) {
        Ok(controls) => controls,
        Err(status) => {
            return nurbs_span_report(status, degree, span_index, None, Vec::new(), None);
        }
    };
    let polynomial_validation = substitute_bspline_knot_span_power_basis(
        &polynomial_controls,
        knots,
        degree,
        span_index,
        config,
    );
    if polynomial_validation.status != BsplineKnotSpanSubstitutionStatus::Constructed {
        return nurbs_span_report(
            polynomial_validation.status,
            degree,
            span_index,
            polynomial_validation.span_domain,
            Vec::new(),
            None,
        );
    }

    let domain = polynomial_validation
        .span_domain
        .expect("constructed B-spline span carries a domain");
    let mut controls = Vec::new();
    let result = extract_controls(&domain, degree, &mut controls, |parameters| {
        bspline_blossom_homogeneous_point(
            control_points,
            knots,
            degree,
            span_index,
            parameters,
            config.min_precision,
        )
    })
    .and_then(|()| homogeneous_power_basis(&controls).map_err(span_failure));
    let (status, power_basis) = finish_span(result);
    nurbs_span_report(
        status,
        degree,
        span_index,
        Some(domain),
        controls,
        power_basis,
    )
}

/// Expand each already weighted coordinate separately. Keep the original
/// weight polynomial even if all three rows have a common factor.
fn homogeneous_power_basis(
    controls: &[HomogeneousCurveControlPoint2],
) -> Result<RationalParametricCurve2, PolynomialProofError> {
    let expand = |select: fn(&HomogeneousCurveControlPoint2) -> &Real| {
        coordinate(collect_row(controls.iter().map(|p| select(p).clone()))?)
    };
    Ok(RationalParametricCurve2::new(
        expand(|p| &p.x_numerator)?,
        expand(|p| &p.y_numerator)?,
        expand(|p| &p.weight)?,
    ))
}

/// Collect the requested span, its known domain and any extracted controls, publishing power coefficients only on success.
fn bspline_span_report(
    status: BsplineKnotSpanSubstitutionStatus,
    degree: usize,
    span_index: usize,
    span_domain: Option<(Real, Real)>,
    bezier_control_points: Vec<PolynomialCurvePoint2>,
    power_basis: Option<PolynomialParametricCurve2>,
) -> BsplineKnotSpanSubstitutionReport {
    BsplineKnotSpanSubstitutionReport {
        status,
        degree,
        span_index,
        span_domain,
        bezier_control_points,
        power_basis,
    }
}

/// Collect the homogeneous controls reached before completion or failure and the optional normalized-span power basis.
fn nurbs_span_report(
    status: BsplineKnotSpanSubstitutionStatus,
    degree: usize,
    span_index: usize,
    span_domain: Option<(Real, Real)>,
    homogeneous_bezier_control_points: Vec<HomogeneousCurveControlPoint2>,
    homogeneous_power_basis: Option<RationalParametricCurve2>,
) -> NurbsKnotSpanSubstitutionReport {
    NurbsKnotSpanSubstitutionReport {
        status,
        degree,
        span_index,
        span_domain,
        homogeneous_bezier_control_points,
        homogeneous_power_basis,
    }
}

/// Evaluate one polar-form value on a validated span by de Boor interpolation. Separate zero knot differences from failed sign or division decisions.
fn bspline_blossom_point(
    control_points: &[PolynomialCurvePoint2],
    knots: &[Real],
    degree: usize,
    span_index: usize,
    parameters: &[Real],
    min_precision: i32,
) -> Result<PolynomialCurvePoint2, BsplineKnotSpanSubstitutionStatus> {
    let mut work = copy_row(&control_points[span_index - degree..=span_index])
        .map_err(|_| BsplineKnotSpanSubstitutionStatus::StorageUnavailable)?;
    for step in 1..=degree {
        span_work()?;
        let parameter = &parameters[step - 1];
        for index in (step..=degree).rev() {
            let left_knot = knots[span_index - degree + index].clone();
            let right_knot = knots[span_index + index + 1 - step].clone();
            let denominator = right_knot - left_knot.clone();
            match denominator.certified_sign_until(min_precision) {
                CertifiedRealSign::Known {
                    sign: RealSign::Zero,
                    ..
                } => return Err(BsplineKnotSpanSubstitutionStatus::DivisionByZero),
                CertifiedRealSign::Unknown { .. } => {
                    return Err(BsplineKnotSpanSubstitutionStatus::DivisionFailed);
                }
                CertifiedRealSign::Known { .. } => {}
            }
            let alpha = ((parameter.clone() - left_knot) / denominator)
                .map_err(|_| BsplineKnotSpanSubstitutionStatus::DivisionFailed)?;
            let one_minus_alpha = Real::one() - alpha.clone();
            work[index] = PolynomialCurvePoint2 {
                x: work[index - 1].x.clone() * one_minus_alpha.clone()
                    + work[index].x.clone() * alpha.clone(),
                y: work[index - 1].y.clone() * one_minus_alpha + work[index].y.clone() * alpha,
            };
        }
    }
    Ok(work[degree].clone())
}

/// Apply the validated de Boor steps to (wx, wy, w), preserving zero weights and reporting failed knot divisions.
fn bspline_blossom_homogeneous_point(
    control_points: &[RationalCurveControlPoint2],
    knots: &[Real],
    degree: usize,
    span_index: usize,
    parameters: &[Real],
    min_precision: i32,
) -> Result<HomogeneousCurveControlPoint2, BsplineKnotSpanSubstitutionStatus> {
    let mut work = collect_row(control_points[span_index - degree..=span_index].iter().map(
        |point| {
            HomogeneousCurveControlPoint2::new(
                point.x.clone() * point.weight.clone(),
                point.y.clone() * point.weight.clone(),
                point.weight.clone(),
            )
        },
    ))
    .map_err(|_| BsplineKnotSpanSubstitutionStatus::StorageUnavailable)?;
    for step in 1..=degree {
        span_work()?;
        let parameter = &parameters[step - 1];
        for index in (step..=degree).rev() {
            let left_knot = knots[span_index - degree + index].clone();
            let right_knot = knots[span_index + index + 1 - step].clone();
            let denominator = right_knot - left_knot.clone();
            match denominator.certified_sign_until(min_precision) {
                CertifiedRealSign::Known {
                    sign: RealSign::Zero,
                    ..
                } => return Err(BsplineKnotSpanSubstitutionStatus::DivisionByZero),
                CertifiedRealSign::Unknown { .. } => {
                    return Err(BsplineKnotSpanSubstitutionStatus::DivisionFailed);
                }
                CertifiedRealSign::Known { .. } => {}
            }
            let alpha = ((parameter.clone() - left_knot) / denominator)
                .map_err(|_| BsplineKnotSpanSubstitutionStatus::DivisionFailed)?;
            let one_minus_alpha = Real::one() - alpha.clone();
            work[index] = HomogeneousCurveControlPoint2 {
                x_numerator: work[index - 1].x_numerator.clone() * one_minus_alpha.clone()
                    + work[index].x_numerator.clone() * alpha.clone(),
                y_numerator: work[index - 1].y_numerator.clone() * one_minus_alpha.clone()
                    + work[index].y_numerator.clone() * alpha.clone(),
                weight: work[index - 1].weight.clone() * one_minus_alpha
                    + work[index].weight.clone() * alpha,
            };
        }
    }
    Ok(work[degree].clone())
}

mod basis;
/// Rewrites scalar Bernstein data in ascending powers while preserving the coefficient count.
///
pub use basis::bernstein_scalar_power_basis;
/// Expands active basis functions in the original knot coordinate on a positive-length span.
///
pub use basis::bspline_span_basis_power_basis;
/// Write scalar power coefficients into reusable storage, preserving the output on refusal.
///
pub use basis::write_bernstein_power_basis;

/// Accumulate a nonempty native-degree expansion into one zero per
/// control. Up to degree 32 the binomial products fit signed words.
fn bernstein_scalars_to_power_basis(values: &[Real], coefficients: &mut [Real]) {
    let degree = values.len() - 1;
    for (power, coefficient) in coefficients.iter_mut().enumerate() {
        for (basis_index, value) in values.iter().enumerate().take(power + 1) {
            let mut scale = Real::from(
                (binomial(degree, basis_index)
                    * binomial(degree - basis_index, power - basis_index)) as i64,
            );
            if (power - basis_index) % 2 == 1 {
                scale = -scale;
            }
            *coefficient += value.clone() * scale;
        }
    }
}

/// Compute a binomial coefficient for the native degree range, returning zero for k greater than n.
fn binomial(n: usize, k: usize) -> u64 {
    if k > n {
        return 0;
    }
    let k = k.min(n - k);
    let mut result = 1u64;
    for index in 1..=k {
        result = result * (n - k + index) as u64 / index as u64;
    }
    result
}

/// Exact coefficient, domain and downstream elimination checks for polynomial and rational spans.
#[cfg(test)]
mod tests {
    use proptest::prelude::*;

    use super::*;

    /// Embed a fixture integer exactly.
    fn real(value: i64) -> Real {
        Real::from(value)
    }

    /// Construct a planar control with exact integer coordinates.
    fn point(x: i64, y: i64) -> PolynomialCurvePoint2 {
        PolynomialCurvePoint2::new(real(x), real(y))
    }

    /// Pair integer control coordinates with the original homogeneous weight.
    fn weighted(x: i64, y: i64, weight: i64) -> RationalCurveControlPoint2 {
        RationalCurveControlPoint2::new(real(x), real(y), real(weight))
    }

    /// The last Bernstein basis function is t⁴⁸. Alternating controls give (1−2t)⁴⁸.
    /// Check both identities on the whole polynomial and on a clamped spline span.
    #[test]
    fn configured_high_degree_substitution_preserves_homogeneous_weights() {
        use crate::{
            CurveIntersectionResultantConfig, CurveIntersectionResultantStatus,
            CurveResultantParameter, resultant_parametric_curve_intersection,
            resultant_rational_parametric_curve_intersection,
        };
        let degree = 48;
        let projection = CurveIntersectionResultantConfig {
            max_resultant_degree: degree,
            ..Default::default()
        };
        let axis = CurveResultantParameter::First;
        let line = PolynomialParametricCurve2::new(vec![real(0), real(1)], vec![real(0)]);

        let controls = (0..=degree)
            .map(|i| point(i64::from(i == degree), if i % 2 == 0 { 1 } else { -1 }))
            .collect::<Vec<_>>();
        let weighted = controls
            .iter()
            .map(|p| RationalCurveControlPoint2::new(p.x.clone(), p.y.clone(), p.y.clone()))
            .collect::<Vec<_>>();
        let bezier = BezierPowerBasisSubstitutionConfig { max_degree: degree };
        let span = BsplineKnotSpanSubstitutionConfig {
            max_degree: degree,
            ..Default::default()
        };
        let knots = [vec![real(-3); degree + 1], vec![real(2); degree + 1]].concat();
        let mut monomial = vec![Real::zero(); degree + 1];
        monomial[degree] = Real::one();
        let mut alternating = vec![Real::one()];
        for _ in 0..degree {
            let mut next = vec![Real::zero(); alternating.len() + 1];
            for (i, c) in alternating.iter().enumerate() {
                next[i] += c;
                next[i + 1] -= c * real(2);
            }
            alternating = next;
        }
        let curve = substitute_bezier_power_basis(&controls, bezier);
        assert_eq!(
            curve.status,
            BezierPowerBasisSubstitutionStatus::Constructed
        );
        let spline =
            substitute_bspline_knot_span_power_basis(&controls, &knots, degree, degree, span);
        assert_eq!(spline.span_domain, Some((real(-3), real(2))));
        for curve in [curve.power_basis.unwrap(), spline.power_basis.unwrap()] {
            assert_eq!(curve.x_coefficients, monomial);
            assert_eq!(curve.y_coefficients, alternating);
            let report = resultant_parametric_curve_intersection(&curve, &line, axis, projection);
            assert_eq!(report.status, CurveIntersectionResultantStatus::Constructed);
            assert_eq!(report.resultant_coefficients, alternating);
        }
        let rational = substitute_rational_bezier_power_basis(&weighted, bezier);
        let nurbs = substitute_nurbs_knot_span_power_basis(&weighted, &knots, degree, degree, span);
        assert_eq!(nurbs.span_domain, Some((real(-3), real(2))));
        let mut one = vec![Real::zero(); degree + 1];
        one[0] = Real::one();
        for curve in [
            rational.homogeneous_power_basis.unwrap(),
            nurbs.homogeneous_power_basis.unwrap(),
        ] {
            assert_eq!(curve.x_numerator, monomial);
            assert_eq!(curve.y_numerator, one);
            assert_eq!(curve.weight, alternating);
            // Its affine ordinate is 1/W, so the y=0 section eliminates to one.
            let report = resultant_rational_parametric_curve_intersection(
                &curve,
                &RationalParametricCurve2::from_polynomial(&line),
                axis,
                projection,
            );
            assert_eq!(report.status, CurveIntersectionResultantStatus::Constructed);
            assert_eq!(report.resultant_coefficients, [Real::one()]);
        }
    }

    /// An unrepresentable control-count plus knot order is a dimension failure before blossom indexing.
    #[test]
    fn knot_count_overflow_is_an_invalid_knot_vector() {
        let config = BsplineKnotSpanSubstitutionConfig {
            max_degree: usize::MAX,
            ..Default::default()
        };
        let knots = [real(0), real(1)];
        let polynomial =
            substitute_bspline_knot_span_power_basis(&[point(0, 0)], &knots, usize::MAX, 0, config);
        let rational = substitute_nurbs_knot_span_power_basis(
            &[weighted(0, 0, 1)],
            &knots,
            usize::MAX,
            0,
            config,
        );
        assert_eq!(
            polynomial.status,
            BsplineKnotSpanSubstitutionStatus::InvalidKnotVectorLength
        );
        assert_eq!(rational.status, polynomial.status);
        assert!(polynomial.power_basis.is_none());
        assert!(rational.homogeneous_power_basis.is_none());
    }

    /// Check the complete ascending coefficient vectors of a quadratic control net.
    #[test]
    fn quadratic_bezier_substitution_expands_exact_power_basis() {
        let report = substitute_bezier_power_basis(
            &[point(0, 0), point(1, 2), point(2, 0)],
            BezierPowerBasisSubstitutionConfig::default(),
        );

        assert_eq!(
            report.status,
            BezierPowerBasisSubstitutionStatus::Constructed
        );
        let curve = report.power_basis.unwrap();
        assert_eq!(curve.x_coefficients, vec![real(0), real(2), real(0)]);
        assert_eq!(curve.y_coefficients, vec![real(0), real(4), real(-4)]);
    }

    /// Separate an empty net from refusal at the configured degree.
    #[test]
    fn bezier_substitution_reports_empty_and_degree_limit() {
        let empty =
            substitute_bezier_power_basis(&[], BezierPowerBasisSubstitutionConfig::default());
        assert_eq!(
            empty.status,
            BezierPowerBasisSubstitutionStatus::EmptyControlNet
        );

        let too_large = substitute_bezier_power_basis(
            &[point(0, 0), point(1, 1), point(2, 2)],
            BezierPowerBasisSubstitutionConfig { max_degree: 1 },
        );
        assert_eq!(
            too_large.status,
            BezierPowerBasisSubstitutionStatus::DegreeExceeded
        );
        assert!(too_large.power_basis.is_none());
    }

    /// Expand a nonunit middle weight and check both numerators and denominator.
    #[test]
    fn rational_quadratic_bezier_substitution_expands_homogeneous_power_basis() {
        let report = substitute_rational_bezier_power_basis(
            &[weighted(0, 0, 1), weighted(1, 2, 2), weighted(2, 0, 1)],
            BezierPowerBasisSubstitutionConfig::default(),
        );

        assert_eq!(
            report.status,
            BezierPowerBasisSubstitutionStatus::Constructed
        );
        let curve = report.homogeneous_power_basis.unwrap();
        assert_eq!(curve.x_numerator, vec![real(0), real(4), real(-2)]);
        assert_eq!(curve.y_numerator, vec![real(0), real(8), real(-8)]);
        assert_eq!(curve.weight, vec![real(1), real(2), real(-2)]);
    }

    /// Check the empty and degree-limit outcomes before publishing a homogeneous curve.
    #[test]
    fn rational_bezier_substitution_reports_empty_and_degree_limit() {
        let empty = substitute_rational_bezier_power_basis(
            &[],
            BezierPowerBasisSubstitutionConfig::default(),
        );
        assert_eq!(
            empty.status,
            BezierPowerBasisSubstitutionStatus::EmptyControlNet
        );

        let too_large = substitute_rational_bezier_power_basis(
            &[weighted(0, 0, 1), weighted(1, 1, 1), weighted(2, 2, 1)],
            BezierPowerBasisSubstitutionConfig { max_degree: 1 },
        );
        assert_eq!(
            too_large.status,
            BezierPowerBasisSubstitutionStatus::DegreeExceeded
        );
        assert!(too_large.homogeneous_power_basis.is_none());
    }

    /// Recover the middle span and check its normalized Bézier controls and power coefficients.
    #[test]
    fn quadratic_bspline_span_extracts_middle_bezier_segment_exactly() {
        let controls = [point(0, 0), point(1, 2), point(3, 2), point(4, 0)];
        let knots = [
            real(0),
            real(0),
            real(0),
            real(1),
            real(2),
            real(2),
            real(2),
        ];

        let report = substitute_bspline_knot_span_power_basis(
            &controls,
            &knots,
            2,
            2,
            BsplineKnotSpanSubstitutionConfig::default(),
        );

        assert_eq!(
            report.status,
            BsplineKnotSpanSubstitutionStatus::Constructed
        );
        assert_eq!(report.span_domain, Some((real(0), real(1))));
        assert_eq!(
            report.bezier_control_points,
            vec![point(0, 0), point(1, 2), point(2, 2)]
        );
        let curve = report.power_basis.unwrap();
        assert_eq!(curve.x_coefficients, vec![real(0), real(2), real(0)]);
        assert_eq!(curve.y_coefficients, vec![real(0), real(4), real(-2)]);
    }

    /// Check invalid knot length, knot order, span indices and a repeated active span.
    #[test]
    fn bspline_span_reports_bad_knots_ranges_and_zero_spans() {
        let controls = [point(0, 0), point(1, 0), point(2, 0)];
        let good_knots = [real(0), real(0), real(1), real(2), real(2)];
        let bad_len = substitute_bspline_knot_span_power_basis(
            &controls,
            &good_knots[..4],
            1,
            1,
            BsplineKnotSpanSubstitutionConfig::default(),
        );
        assert_eq!(
            bad_len.status,
            BsplineKnotSpanSubstitutionStatus::InvalidKnotVectorLength
        );

        let decreasing = [real(0), real(0), real(2), real(1), real(2)];
        let bad_order = substitute_bspline_knot_span_power_basis(
            &controls,
            &decreasing,
            1,
            1,
            BsplineKnotSpanSubstitutionConfig::default(),
        );
        assert_eq!(
            bad_order.status,
            BsplineKnotSpanSubstitutionStatus::DecreasingKnotVector
        );

        let out_of_range = substitute_bspline_knot_span_power_basis(
            &controls,
            &good_knots,
            1,
            0,
            BsplineKnotSpanSubstitutionConfig::default(),
        );
        assert_eq!(
            out_of_range.status,
            BsplineKnotSpanSubstitutionStatus::SpanOutOfRange
        );

        let repeated_controls = [point(0, 0), point(1, 0), point(2, 0), point(3, 0)];
        let repeated_span = substitute_bspline_knot_span_power_basis(
            &repeated_controls,
            &[
                real(0),
                real(0),
                real(0),
                real(1),
                real(1),
                real(2),
                real(2),
            ],
            2,
            3,
            BsplineKnotSpanSubstitutionConfig::default(),
        );
        assert_eq!(
            repeated_span.status,
            BsplineKnotSpanSubstitutionStatus::ZeroLengthSpan
        );
    }

    /// Check all three homogeneous coordinates of an extracted weighted span.
    #[test]
    fn quadratic_nurbs_span_extracts_homogeneous_bezier_segment_exactly() {
        let controls = [
            weighted(0, 0, 1),
            weighted(1, 2, 2),
            weighted(3, 2, 2),
            weighted(4, 0, 1),
        ];
        let knots = [
            real(0),
            real(0),
            real(0),
            real(1),
            real(2),
            real(2),
            real(2),
        ];

        let report = substitute_nurbs_knot_span_power_basis(
            &controls,
            &knots,
            2,
            2,
            BsplineKnotSpanSubstitutionConfig::default(),
        );

        assert_eq!(
            report.status,
            BsplineKnotSpanSubstitutionStatus::Constructed
        );
        assert_eq!(report.span_domain, Some((real(0), real(1))));
        assert_eq!(
            report.homogeneous_bezier_control_points,
            vec![
                HomogeneousCurveControlPoint2::new(real(0), real(0), real(1)),
                HomogeneousCurveControlPoint2::new(real(2), real(4), real(2)),
                HomogeneousCurveControlPoint2::new(real(4), real(4), real(2)),
            ]
        );
        let curve = report.homogeneous_power_basis.unwrap();
        assert_eq!(curve.x_numerator, vec![real(0), real(4), real(0)]);
        assert_eq!(curve.y_numerator, vec![real(0), real(8), real(-4)]);
        assert_eq!(curve.weight, vec![real(1), real(2), real(-1)]);
    }

    /// Exercise the knot preconditions shared with polynomial span extraction.
    #[test]
    fn nurbs_span_reuses_bspline_validation_statuses() {
        let controls = [weighted(0, 0, 1), weighted(1, 0, 1)];
        let bad_len = substitute_nurbs_knot_span_power_basis(
            &controls,
            &[real(0), real(0), real(1)],
            1,
            1,
            BsplineKnotSpanSubstitutionConfig::default(),
        );
        assert_eq!(
            bad_len.status,
            BsplineKnotSpanSubstitutionStatus::InvalidKnotVectorLength
        );

        let out_of_range = substitute_nurbs_knot_span_power_basis(
            &controls,
            &[real(0), real(0), real(1), real(1)],
            1,
            0,
            BsplineKnotSpanSubstitutionConfig::default(),
        );
        assert_eq!(
            out_of_range.status,
            BsplineKnotSpanSubstitutionStatus::SpanOutOfRange
        );
    }

    proptest! {
        /// Compare linear polynomial coefficients with the exact start point and endpoint differences.
        #[test]
        fn generated_linear_bezier_substitution_matches_endpoint_delta(
            x0 in -32_i16..=32,
            y0 in -32_i16..=32,
            x1 in -32_i16..=32,
            y1 in -32_i16..=32,
        ) {
            let (x0, y0, x1, y1) = (
                i64::from(x0),
                i64::from(y0),
                i64::from(x1),
                i64::from(y1),
            );
            let report = substitute_bezier_power_basis(
                &[point(x0, y0), point(x1, y1)],
                BezierPowerBasisSubstitutionConfig::default(),
            );

            prop_assert_eq!(report.status, BezierPowerBasisSubstitutionStatus::Constructed);
            let curve = report.power_basis.unwrap();
            prop_assert_eq!(curve.x_coefficients, vec![real(x0), real(x1 - x0)]);
            prop_assert_eq!(curve.y_coefficients, vec![real(y0), real(y1 - y0)]);
        }

        /// Check numerator endpoint differences after weighting and the unreduced linear denominator.
        #[test]
        fn generated_linear_rational_bezier_substitution_keeps_homogeneous_weights(
            x0 in -16_i16..=16,
            y0 in -16_i16..=16,
            x1 in -16_i16..=16,
            y1 in -16_i16..=16,
            w0 in 1_i16..=8,
            w1 in 1_i16..=8,
        ) {
            let (x0, y0, x1, y1, w0, w1) = (
                i64::from(x0),
                i64::from(y0),
                i64::from(x1),
                i64::from(y1),
                i64::from(w0),
                i64::from(w1),
            );
            let report = substitute_rational_bezier_power_basis(
                &[weighted(x0, y0, w0), weighted(x1, y1, w1)],
                BezierPowerBasisSubstitutionConfig::default(),
            );

            prop_assert_eq!(
                report.status,
                BezierPowerBasisSubstitutionStatus::Constructed
            );
            let curve = report.homogeneous_power_basis.unwrap();
            prop_assert_eq!(curve.x_numerator, vec![real(x0 * w0), real(x1 * w1 - x0 * w0)]);
            prop_assert_eq!(curve.y_numerator, vec![real(y0 * w0), real(y1 * w1 - y0 * w0)]);
            prop_assert_eq!(curve.weight, vec![real(w0), real(w1 - w0)]);
        }

        /// Check controls and power coefficients for a clamped linear segment.
        #[test]
        fn generated_linear_bspline_span_matches_segment_endpoints(
            x0 in -32_i16..=32,
            y0 in -32_i16..=32,
            x1 in -32_i16..=32,
            y1 in -32_i16..=32,
        ) {
            let (x0, y0, x1, y1) = (
                i64::from(x0),
                i64::from(y0),
                i64::from(x1),
                i64::from(y1),
            );
            let controls = [point(x0, y0), point(x1, y1)];
            let knots = [real(0), real(0), real(1), real(1)];
            let report = substitute_bspline_knot_span_power_basis(
                &controls,
                &knots,
                1,
                1,
                BsplineKnotSpanSubstitutionConfig::default(),
            );

            prop_assert_eq!(report.status, BsplineKnotSpanSubstitutionStatus::Constructed);
            prop_assert_eq!(report.bezier_control_points, vec![point(x0, y0), point(x1, y1)]);
            let curve = report.power_basis.unwrap();
            prop_assert_eq!(curve.x_coefficients, vec![real(x0), real(x1 - x0)]);
            prop_assert_eq!(curve.y_coefficients, vec![real(y0), real(y1 - y0)]);
        }

        /// Compare the weighted linear span with explicit homogeneous endpoint differences.
        #[test]
        fn generated_linear_nurbs_span_matches_homogeneous_segment(
            x0 in -16_i16..=16,
            y0 in -16_i16..=16,
            x1 in -16_i16..=16,
            y1 in -16_i16..=16,
            w0 in 1_i16..=8,
            w1 in 1_i16..=8,
        ) {
            let (x0, y0, x1, y1, w0, w1) = (
                i64::from(x0),
                i64::from(y0),
                i64::from(x1),
                i64::from(y1),
                i64::from(w0),
                i64::from(w1),
            );
            let controls = [weighted(x0, y0, w0), weighted(x1, y1, w1)];
            let knots = [real(0), real(0), real(1), real(1)];
            let report = substitute_nurbs_knot_span_power_basis(
                &controls,
                &knots,
                1,
                1,
                BsplineKnotSpanSubstitutionConfig::default(),
            );

            prop_assert_eq!(report.status, BsplineKnotSpanSubstitutionStatus::Constructed);
            prop_assert_eq!(
                report.homogeneous_bezier_control_points,
                vec![
                    HomogeneousCurveControlPoint2::new(real(x0 * w0), real(y0 * w0), real(w0)),
                    HomogeneousCurveControlPoint2::new(real(x1 * w1), real(y1 * w1), real(w1)),
                ]
            );
            let curve = report.homogeneous_power_basis.unwrap();
            prop_assert_eq!(curve.x_numerator, vec![real(x0 * w0), real(x1 * w1 - x0 * w0)]);
            prop_assert_eq!(curve.y_numerator, vec![real(y0 * w0), real(y1 * w1 - y0 * w0)]);
            prop_assert_eq!(curve.weight, vec![real(w0), real(w1 - w0)]);
        }
    }
}
