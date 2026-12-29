//! Signed area and first moments of oriented Bézier segments.
//!
//! Integrate the Green forms on the unit parameter interval. The area-only
//! path uses direct control determinants for polynomial quadratics and cubics.
//! Other polynomial integrals use ascending powers. For homogeneous coordinates
//! `(Nx, Ny, W)`, the area integrand is `(Nx Ny′ − Ny Nx′)/(2 W²)`. The first
//! moments use fourth powers of W. Equal weights cancel only with a nonzero
//! witness. No method closes an open segment or chooses a region fill rule.
//!
//! Nonuniform rational nets first try a materialized conic, including inverse
//! degree elevation. The general reduction needs a nonvanishing denominator,
//! a decided weight degree and a supported symbolic primitive. Cubic weights
//! can use Cardano or three real trigonometric roots. Higher degrees require
//! successful factor recognition. An unavailable reduction gives `Ok(None)`.
//! Arithmetic and resource errors can also propagate through `CurveResult`.
//!
//! Large Bernstein and shift coefficients use exact arithmetic. Work can still
//! grow with the degree, the scalar expressions and coefficient sizes. Partial
//! fractions build a dense system, and some exponents must fit i32. Checking
//! an enclosing work refusal does not bound the cost of every integral.

use std::borrow::Borrow;
use std::ops::Range;

use crate::bezier_metric::subdivide_controls_at;
use crate::policy::{
    classify_result_with_work, curve_result_with_work, optional_predicate, optional_specialization,
    require_projection,
};
use crate::rational_bezier_general::exact_binomial;
use hyperreal::Real;
use hypersolve::bivariate_arithmetic::{polynomial_multiply, polynomial_power};
use hypersolve::exact_factor::{checked_binomial, exact_rational_polynomial_root};

use crate::classify::{compare_reals, in_closed_unit_interval, is_zero};
use crate::{
    Classification, CubicBezier2, CurveContext, CurveError, CurveResult, Point2, QuadraticBezier2,
    RationalBezier2, RationalQuadraticBezier2, UncertaintyReason,
};

/// Reuse unit-interval integrals when several boundary contributions have
/// the same quadratic denominator. Keys compare the three coefficients in
/// ascending power order. The caller supplies a consistent discriminant and
/// predicate context throughout the cache's lifetime.
#[derive(Default)]
pub(crate) struct RationalQuadraticAreaIntegralCache {
    /// One successfully reduced integral of `1/Q` per stored denominator.
    inverse_quadratic_integrals: Vec<([Real; 3], Real)>,
    /// For each requested denominator, slot `k − 1` holds the integral of
    /// `1/Q^k`. The first slot reuses the base integral.
    inverse_quadratic_power_integrals: Vec<([Real; 3], Vec<Real>)>,
}

impl RationalQuadraticAreaIntegralCache {
    /// Look up or integrate the reciprocal of `Q(t) = c + bt + at²` on
    /// `[0,1]`. The caller excludes poles and supplies `delta = 4ac − b²`.
    /// An unavailable reduction returns `None` without adding an entry.
    fn inverse_quadratic_integral(
        &mut self,
        denominator: &[Real; 3],
        delta: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Option<Real>> {
        if let Some((_, integral)) = self
            .inverse_quadratic_integrals
            .iter()
            .find(|(cached_denominator, _)| cached_denominator == denominator)
        {
            return Ok(Some(integral.clone()));
        }
        let Some(integral) =
            integrate_inverse_quadratic(&denominator[2], &denominator[1], delta, policy)?
        else {
            return Ok(None);
        };
        self.inverse_quadratic_integrals
            .push((denominator.clone(), integral.clone()));
        Ok(Some(integral))
    }

    /// Extend the sequence for an irreducible quadratic with `delta = 4ac − b² > 0`
    /// through the requested positive power. Each step uses the preceding integral
    /// and the two endpoint values. Zero power or an unrepresentable exponent is
    /// invalid. An unavailable base integral yields `None` and arithmetic errors
    /// propagate without appending the failed step.
    fn inverse_quadratic_power_integral(
        &mut self,
        denominator: &[Real; 3],
        delta: &Real,
        power: usize,
        policy: &CurveContext,
    ) -> CurveResult<Option<Real>> {
        if power == 0 {
            return Err(CurveError::InvalidBezierPolynomial);
        }
        let index = if let Some(index) = self
            .inverse_quadratic_power_integrals
            .iter()
            .position(|(cached_denominator, _)| cached_denominator == denominator)
        {
            index
        } else {
            let Some(first) = self.inverse_quadratic_integral(denominator, delta, policy)? else {
                return Ok(None);
            };
            self.inverse_quadratic_power_integrals
                .push((denominator.clone(), vec![first]));
            self.inverse_quadratic_power_integrals.len() - 1
        };
        let (_, integrals) = &mut self.inverse_quadratic_power_integrals[index];
        while integrals.len() < power {
            let current_power = integrals.len() + 1;
            let previous = integrals[current_power - 2].clone();
            let exponent = 1_i32
                .checked_sub(
                    i32::try_from(current_power)
                        .map_err(|_| CurveError::InvalidBezierPolynomial)?,
                )
                .ok_or(CurveError::InvalidBezierPolynomial)?;
            let q0 = denominator[0].clone();
            let q1 = &denominator[0] + &denominator[1] + &denominator[2];
            let endpoint = ((Real::from(2_i8) * &denominator[2] + &denominator[1])
                * integer_power(&q1, exponent)?
                - &denominator[1] * integer_power(&q0, exponent)?)
                / &(Real::from(
                    i32::try_from(current_power - 1)
                        .map_err(|_| CurveError::InvalidBezierPolynomial)?,
                ) * delta);
            let recurrence = (Real::from(2_i8)
                * &denominator[2]
                * Real::from(
                    i32::try_from(2 * current_power - 3)
                        .map_err(|_| CurveError::InvalidBezierPolynomial)?,
                )
                * previous)
                / &(Real::from(
                    i32::try_from(current_power - 1)
                        .map_err(|_| CurveError::InvalidBezierPolynomial)?,
                ) * delta);
            integrals.push(endpoint? + recurrence?);
        }
        Ok(Some(integrals[power - 1].clone()))
    }

    /// Count stored base integrals. Reusing a denominator or extending its power
    /// sequence leaves this count unchanged.
    #[cfg(test)]
    pub(crate) fn retained_integral_count(&self) -> usize {
        self.inverse_quadratic_integrals.len()
    }
}

/// Three oriented boundary integrals from Green’s theorem.
///
/// For a closed, positively oriented boundary the components sum to area,
/// the integral of x over the region and the integral of y over the region.
/// Reversing traversal negates all three. A single segment contributes
/// `∫(x dy − y dx)/2`, `∫x² dy/2` and `−∫y² dx/2` even when it is open.
/// These are unnormalized moments. Computing a centroid additionally
/// requires a nonzero total area.
#[derive(Clone, Debug, PartialEq)]
pub struct BezierAreaMoments2 {
    /// Half the oriented integral of `x dy − y dx`.
    signed_area: Real,
    /// Half the integral of `x² dy`. On a closed boundary this sums to the integral of x
    /// over the signed region.
    x_moment: Real,
    /// Minus half the integral of `y² dx`. The minus sign makes both first moments follow
    /// the area orientation.
    y_moment: Real,
}

impl BezierAreaMoments2 {
    /// Returns a zero contribution.
    pub fn zero() -> Self {
        Self {
            signed_area: Real::zero(),
            x_moment: Real::zero(),
            y_moment: Real::zero(),
        }
    }

    /// Returns the exact Green-theorem contribution of one oriented line
    /// segment.
    ///
    /// This is image geometry, independent of any nonuniform rational
    /// parameterization that may retain the same finite line.
    pub fn line_contribution(start: &Point2, end: &Point2) -> CurveResult<Self> {
        curve_result_with_work(|| area_moments_for_controls(&[start, end]))
    }

    /// Returns the exact signed-area boundary contribution.
    pub fn signed_area(&self) -> &Real {
        &self.signed_area
    }

    /// Returns the exact `integral integral x dA` boundary contribution.
    pub fn x_moment(&self) -> &Real {
        &self.x_moment
    }

    /// Returns the exact `integral integral y dA` boundary contribution.
    pub fn y_moment(&self) -> &Real {
        &self.y_moment
    }

    /// Sum the three integrals componentwise. The caller supplies the traversal and any
    /// required boundary connectivity.
    pub(crate) fn plus(&self, other: &Self) -> Self {
        Self {
            signed_area: &self.signed_area + &other.signed_area,
            x_moment: &self.x_moment + &other.x_moment,
            y_moment: &self.y_moment + &other.y_moment,
        }
    }

    /// Subtract a preceding cumulative measurement to isolate the contribution between
    /// two cuts.
    fn minus(&self, other: &Self) -> Self {
        Self {
            signed_area: &self.signed_area - &other.signed_area,
            x_moment: &self.x_moment - &other.x_moment,
            y_moment: &self.y_moment - &other.y_moment,
        }
    }
}

/// Exact prefix sums of Bezier signed-area boundary contributions.
#[derive(Clone, Debug, PartialEq)]
pub struct BezierAreaPrefixSums2 {
    /// Entry `k` sums the first `k` segments. The initial zero makes an empty path and
    /// empty subranges well-defined.
    prefixes: Vec<Real>,
}

impl BezierAreaPrefixSums2 {
    /// Builds prefix sums from exact per-segment signed-area contributions.
    pub fn from_contributions(contributions: impl IntoIterator<Item = Real>) -> Self {
        let mut prefixes = vec![Real::zero()];
        for contribution in contributions {
            let next = prefixes.last().expect("prefix list always contains zero") + &contribution;
            prefixes.push(next);
        }
        Self { prefixes }
    }

    /// Builds prefix sums from polynomial quadratic Bezier segments.
    pub fn from_quadratics<'a>(
        curves: impl IntoIterator<Item = &'a QuadraticBezier2>,
    ) -> CurveResult<Self> {
        curves
            .into_iter()
            .map(QuadraticBezier2::signed_area_contribution)
            .collect::<CurveResult<Vec<_>>>()
            .map(Self::from_contributions)
    }

    /// Builds prefix sums from polynomial cubic Bezier segments.
    pub fn from_cubics<'a>(
        curves: impl IntoIterator<Item = &'a CubicBezier2>,
    ) -> CurveResult<Self> {
        curves
            .into_iter()
            .map(CubicBezier2::signed_area_contribution)
            .collect::<CurveResult<Vec<_>>>()
            .map(Self::from_contributions)
    }

    /// Returns the number of segment contributions represented by this table.
    pub fn segment_count(&self) -> usize {
        self.prefixes.len().saturating_sub(1)
    }

    /// Returns the total signed-area contribution of all stored segments.
    pub fn total(&self) -> &Real {
        self.prefixes
            .last()
            .expect("prefix list always contains zero")
    }

    /// Returns all exact prefix sums, including the initial zero.
    pub fn prefixes(&self) -> &[Real] {
        &self.prefixes
    }

    /// Subtract the two prefixes for the half-open segment range. Equal endpoints
    /// give zero. A reversed range or an end beyond the segment count returns
    /// `CurveError::InvalidBezierRange`.
    pub fn range_contribution(&self, range: Range<usize>) -> CurveResult<Real> {
        if range.start > range.end || range.end > self.segment_count() {
            return Err(CurveError::InvalidBezierRange);
        }
        Ok(&self.prefixes[range.end] - &self.prefixes[range.start])
    }
}

/// Exact prefix sums of Bezier area and first-moment boundary contributions.
#[derive(Clone, Debug, PartialEq)]
pub struct BezierAreaMomentPrefixSums2 {
    /// Cumulative triples in traversal order, beginning with the zero triple even when
    /// the input iterator is empty.
    prefixes: Vec<BezierAreaMoments2>,
}

impl BezierAreaMomentPrefixSums2 {
    /// Builds prefix sums from exact per-segment area/moment contributions.
    pub fn from_contributions(contributions: impl IntoIterator<Item = BezierAreaMoments2>) -> Self {
        let mut prefixes = vec![BezierAreaMoments2::zero()];
        for contribution in contributions {
            let next = prefixes
                .last()
                .expect("prefix list always contains zero")
                .plus(&contribution);
            prefixes.push(next);
        }
        Self { prefixes }
    }

    /// Builds area/moment prefix sums from polynomial quadratic Bezier segments.
    pub fn from_quadratics<'a>(
        curves: impl IntoIterator<Item = &'a QuadraticBezier2>,
    ) -> CurveResult<Self> {
        curves
            .into_iter()
            .map(QuadraticBezier2::area_moments_contribution)
            .collect::<CurveResult<Vec<_>>>()
            .map(Self::from_contributions)
    }

    /// Builds area/moment prefix sums from polynomial cubic Bezier segments.
    pub fn from_cubics<'a>(
        curves: impl IntoIterator<Item = &'a CubicBezier2>,
    ) -> CurveResult<Self> {
        curves
            .into_iter()
            .map(CubicBezier2::area_moments_contribution)
            .collect::<CurveResult<Vec<_>>>()
            .map(Self::from_contributions)
    }

    /// Returns the number of segment contributions represented by this table.
    pub fn segment_count(&self) -> usize {
        self.prefixes.len().saturating_sub(1)
    }

    /// Returns the total area/moment contribution of all stored segments.
    pub fn total(&self) -> &BezierAreaMoments2 {
        self.prefixes
            .last()
            .expect("prefix list always contains zero")
    }

    /// Returns all exact prefix sums, including the initial zero.
    pub fn prefixes(&self) -> &[BezierAreaMoments2] {
        &self.prefixes
    }

    /// Subtract the cumulative triples at the ends of a half-open segment range.
    /// Equal endpoints give a zero triple. A reversed range or an end beyond the
    /// segment count returns `CurveError::InvalidBezierRange`.
    pub fn range_contribution(&self, range: Range<usize>) -> CurveResult<BezierAreaMoments2> {
        if range.start > range.end || range.end > self.segment_count() {
            return Err(CurveError::InvalidBezierRange);
        }
        Ok(self.prefixes[range.end].minus(&self.prefixes[range.start]))
    }
}

impl QuadraticBezier2 {
    /// Returns this quadratic's exact signed area boundary contribution.
    ///
    /// Use a weighted sum of the three control-point determinants.
    pub fn signed_area_contribution(&self) -> CurveResult<Real> {
        curve_result_with_work(|| signed_area_for_controls(&self.control_points()))
    }

    /// Integrate this oriented quadratic’s area and first moments in the power basis.
    pub fn area_moments_contribution(&self) -> CurveResult<BezierAreaMoments2> {
        curve_result_with_work(|| area_moments_for_controls(&self.control_points()))
    }

    /// Integrate over `[0,t]` after checking t under the active predicate policy. An
    /// exterior parameter is invalid. Unresolved ordering or denied work blocks
    /// evaluation. Use [`crate::evaluate_under`] to observe any approximate decision.
    pub fn prefix_signed_area_contribution(&self, t: Real) -> crate::ExactCurveResult<Real> {
        self.prefix_signed_area_contribution_with_policy(t, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Evaluation,
                    crate::CurveFamily2::QuadraticBezier,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Evaluation,
                    crate::CurveFamily2::QuadraticBezier,
                    value,
                )
            })
    }

    /// [`Self::prefix_signed_area_contribution`] under an explicit predicate policy.
    pub(crate) fn prefix_signed_area_contribution_with_policy(
        &self,
        t: Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Real>> {
        prefix_signed_area_for_controls(
            self.control_points().into_iter().cloned().collect(),
            t,
            policy,
        )
    }

    /// Integrate the left de Casteljau subcurve on `[0,t]`, with the same parameter
    /// validation and blockers as [prefix area](Self::prefix_signed_area_contribution).
    pub fn prefix_area_moments_contribution(
        &self,
        t: Real,
    ) -> crate::ExactCurveResult<BezierAreaMoments2> {
        self.prefix_area_moments_contribution_with_policy(t, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Evaluation,
                    crate::CurveFamily2::QuadraticBezier,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Evaluation,
                    crate::CurveFamily2::QuadraticBezier,
                    value,
                )
            })
    }

    /// [`Self::prefix_area_moments_contribution`] under an explicit predicate policy.
    pub(crate) fn prefix_area_moments_contribution_with_policy(
        &self,
        t: Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAreaMoments2>> {
        prefix_area_moments_for_controls(
            self.control_points().into_iter().cloned().collect(),
            t,
            policy,
        )
    }
}

impl CubicBezier2 {
    /// Use six control-point determinants for this cubic’s signed area contribution.
    pub fn signed_area_contribution(&self) -> CurveResult<Real> {
        curve_result_with_work(|| signed_area_for_controls(&self.control_points()))
    }

    /// Integrate the cubic’s signed area and first moments in the power basis.
    pub fn area_moments_contribution(&self) -> CurveResult<BezierAreaMoments2> {
        curve_result_with_work(|| area_moments_for_controls(&self.control_points()))
    }

    /// Integrate over `[0,t]` under the active predicate policy. An exterior t is
    /// invalid. Unresolved ordering or denied work blocks evaluation. Use
    /// [`crate::evaluate_under`] to observe any approximate decision.
    pub fn prefix_signed_area_contribution(&self, t: Real) -> crate::ExactCurveResult<Real> {
        self.prefix_signed_area_contribution_with_policy(t, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Evaluation,
                    crate::CurveFamily2::CubicBezier,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Evaluation,
                    crate::CurveFamily2::CubicBezier,
                    value,
                )
            })
    }

    /// [`Self::prefix_signed_area_contribution`] under an explicit predicate policy.
    pub(crate) fn prefix_signed_area_contribution_with_policy(
        &self,
        t: Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Real>> {
        prefix_signed_area_for_controls(
            self.control_points().into_iter().cloned().collect(),
            t,
            policy,
        )
    }

    /// Integrate the left de Casteljau subcurve on `[0,t]`, with the same parameter
    /// validation and blockers as [prefix area](Self::prefix_signed_area_contribution).
    pub fn prefix_area_moments_contribution(
        &self,
        t: Real,
    ) -> crate::ExactCurveResult<BezierAreaMoments2> {
        self.prefix_area_moments_contribution_with_policy(t, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Evaluation,
                    crate::CurveFamily2::CubicBezier,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Evaluation,
                    crate::CurveFamily2::CubicBezier,
                    value,
                )
            })
    }

    /// [`Self::prefix_area_moments_contribution`] under an explicit predicate policy.
    pub(crate) fn prefix_area_moments_contribution_with_policy(
        &self,
        t: Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAreaMoments2>> {
        prefix_area_moments_for_controls(
            self.control_points().into_iter().cloned().collect(),
            t,
            policy,
        )
    }
}

impl RationalQuadraticBezier2 {
    /// Integrate the homogeneous area form over the conic. Require a common nonzero weight
    /// sign under strict predicates. Mixed signs can prevent this proof even for a finite
    /// image. Return `Ok(None)` if the sign or symbolic primitive is unavailable.
    pub fn signed_area_contribution(&self) -> CurveResult<Option<Real>> {
        curve_result_with_work(|| rational_quadratic_signed_area_contribution(self, None))
    }

    /// Cancel equal weights with a nonzero witness. For other conics require a common
    /// nonzero weight sign and reduce the first moments over `W⁴` to endpoint expressions
    /// and a reciprocal integral. A missing proof or primitive yields `Ok(None)` for the
    /// whole triple.
    pub fn area_moments_contribution(&self) -> CurveResult<Option<BezierAreaMoments2>> {
        curve_result_with_work(|| {
            let weights = self.weights();
            let policy = CurveContext::STRICT;
            if weights.iter().all(|weight| *weight == weights[0]) {
                if is_zero(weights[0], &policy) != Some(false)
                    && self.common_nonzero_weight_sign(&policy).is_none()
                {
                    return Ok(None);
                }
                return area_moments_for_controls(&self.control_points()).map(Some);
            }
            if self.common_nonzero_weight_sign(&policy).is_none() {
                return Ok(None);
            }
            let controls = self.control_points();
            let weighted_coordinate = |coordinate: fn(&Point2) -> &Real| {
                quadratic_bernstein_power_coefficients([
                    weights[0] * coordinate(controls[0]),
                    weights[1] * coordinate(controls[1]),
                    weights[2] * coordinate(controls[2]),
                ])
            };
            let nx = weighted_coordinate(Point2::x);
            let ny = weighted_coordinate(Point2::y);
            let w = quadratic_bernstein_power_coefficients([
                weights[0].clone(),
                weights[1].clone(),
                weights[2].clone(),
            ]);
            let dnx = derivative_coefficients(&nx)?;
            let dny = derivative_coefficients(&ny)?;
            let dw = derivative_coefficients(&w)?;
            let dx_numerator = polynomial_difference(
                &polynomial_multiply(&dnx, &w),
                &polynomial_multiply(&nx, &dw),
            );
            let dy_numerator = polynomial_difference(
                &polynomial_multiply(&dny, &w),
                &polynomial_multiply(&ny, &dw),
            );
            let x_numerator = polynomial_multiply(&polynomial_multiply(&nx, &nx), &dy_numerator);
            let y_numerator = polynomial_multiply(&polynomial_multiply(&ny, &ny), &dx_numerator);
            let mut cache = RationalQuadraticAreaIntegralCache::default();
            let Some(signed_area) =
                rational_quadratic_signed_area_contribution(self, Some(&mut cache))?
            else {
                return Ok(None);
            };
            let Some(x_integral) =
                integrate_polynomial_over_quadratic_fourth(&x_numerator, &w, &policy, &mut cache)?
            else {
                return Ok(None);
            };
            let Some(y_integral) =
                integrate_polynomial_over_quadratic_fourth(&y_numerator, &w, &policy, &mut cache)?
            else {
                return Ok(None);
            };
            Ok(Some(BezierAreaMoments2 {
                signed_area,
                x_moment: (x_integral / Real::from(2_i8))?,
                y_moment: (Real::zero() - (y_integral / Real::from(2_i8))?),
            }))
        })
    }

    /// Evaluate the same strict conic area while sharing reciprocal integrals across
    /// edges. Only denominators with equal coefficient triples share entries.
    pub(crate) fn signed_area_contribution_with_cache(
        &self,
        cache: &mut RationalQuadraticAreaIntegralCache,
    ) -> CurveResult<Option<Real>> {
        curve_result_with_work(|| rational_quadratic_signed_area_contribution(self, Some(cache)))
    }
}

impl RationalBezier2 {
    /// Integrate the oriented span using its exact polynomial or rational representation.
    /// Equal nonzero weights admit polynomial integration. A recovered conic uses the
    /// stricter conic sign check. Other nets require a certified finite unit chart and a
    /// supported reduction of the weight. Missing evidence or unsupported factors yield
    /// `Ok(None)`, which does not imply zero area. Refusal of the affine net or
    /// a power or derivative row propagates as an error and permits retry.
    pub fn signed_area_contribution(&self) -> CurveResult<Option<Real>> {
        self.measure_span(
            signed_area_for_controls,
            || match rational_quadratic_specialization(self)? {
                Some(curve) => curve.signed_area_contribution(),
                None => rational_bezier_weighted_signed_area(self),
            },
        )
    }

    /// Require all three oriented integrals under the domain and resource checks of
    /// [signed area](Self::signed_area_contribution). Higher-degree weights need a
    /// verified decomposition into linear and irreducible quadratic factors. The
    /// bounded search may miss such a decomposition. An unavailable first moment
    /// gives `Ok(None)` even if area alone can be computed.
    pub fn area_moments_contribution(&self) -> CurveResult<Option<BezierAreaMoments2>> {
        self.measure_span(
            area_moments_for_controls,
            || match rational_quadratic_specialization(self)? {
                Some(curve) => curve.area_moments_contribution(),
                None => rational_bezier_weighted_area_moments(self),
            },
        )
    }

    /// Cancel a common weight only after proving it nonzero. Borrow the strict
    /// affine net for the polynomial integral without copying points or weights.
    /// A geometric decline leaves the integral unavailable. A resource stop
    /// withholds the result even if the controls were already cached.
    fn measure_span<T>(
        &self,
        polynomial: impl FnOnce(&[Point2]) -> CurveResult<T>,
        weighted: impl FnOnce() -> CurveResult<Option<T>>,
    ) -> CurveResult<Option<T>> {
        curve_result_with_work(|| {
            let controls = self.homogeneous_controls();
            let first = controls
                .first()
                .ok_or(CurveError::InvalidRationalBezier)?
                .weight();
            if !controls.iter().all(|control| control.weight() == first) {
                return weighted();
            }
            if is_zero(first, &CurveContext::STRICT) != Some(false) {
                return Ok(None);
            }
            let points = require_projection(optional_predicate(self.project_affine_controls()))?;
            points.map(polynomial).transpose()
        })
    }
}

/// Try to recover a materialized conic under strict predicates. Ordinary uncertainty or
/// absence lets the caller try the general homogeneous reduction.
fn rational_quadratic_specialization(
    curve: &RationalBezier2,
) -> CurveResult<Option<RationalQuadraticBezier2>> {
    require_projection(optional_specialization(
        curve.materialized_quadratic_representative(&CurveContext::STRICT)?,
    ))
}

/// Integrate `(Nx Ny′ − Ny Nx′)/(2 W²)` after checking the unit denominator. A missing
/// domain proof or symbolic reduction yields `None`.
fn rational_bezier_weighted_signed_area(curve: &RationalBezier2) -> CurveResult<Option<Real>> {
    let policy = CurveContext::STRICT;
    let Some((nx, ny, w)) = rational_bezier_supported_weight_power_coordinates(curve, &policy)?
    else {
        return Ok(None);
    };
    let dnx = derivative_coefficients(&nx)?;
    let dny = derivative_coefficients(&ny)?;
    let numerator = polynomial_difference(
        &polynomial_multiply(&nx, &dny),
        &polynomial_multiply(&ny, &dnx),
    );
    let mut cache = RationalQuadraticAreaIntegralCache::default();
    let Some(integral) =
        integrate_polynomial_over_weight_power(&numerator, &w, 2, &policy, &mut cache)?
    else {
        return Ok(None);
    };
    Ok(Some((integral / Real::from(2_i8))?))
}

/// Reduce area over `W²` and both first moments over `W⁴` with one local cache. Return a
/// complete triple only if all three integrals are available.
fn rational_bezier_weighted_area_moments(
    curve: &RationalBezier2,
) -> CurveResult<Option<BezierAreaMoments2>> {
    let policy = CurveContext::STRICT;
    let Some((nx, ny, w)) = rational_bezier_supported_weight_power_coordinates(curve, &policy)?
    else {
        return Ok(None);
    };
    let dnx = derivative_coefficients(&nx)?;
    let dny = derivative_coefficients(&ny)?;
    let dw = derivative_coefficients(&w)?;
    let dx_numerator = polynomial_difference(
        &polynomial_multiply(&dnx, &w),
        &polynomial_multiply(&nx, &dw),
    );
    let dy_numerator = polynomial_difference(
        &polynomial_multiply(&dny, &w),
        &polynomial_multiply(&ny, &dw),
    );
    let area_numerator = polynomial_difference(
        &polynomial_multiply(&nx, &dny),
        &polynomial_multiply(&ny, &dnx),
    );
    let x_numerator = polynomial_multiply(&polynomial_multiply(&nx, &nx), &dy_numerator);
    let y_numerator = polynomial_multiply(&polynomial_multiply(&ny, &ny), &dx_numerator);
    let mut cache = RationalQuadraticAreaIntegralCache::default();
    let Some(area_integral) =
        integrate_polynomial_over_weight_power(&area_numerator, &w, 2, &policy, &mut cache)?
    else {
        return Ok(None);
    };
    let Some(x_integral) =
        integrate_polynomial_over_weight_power(&x_numerator, &w, 4, &policy, &mut cache)?
    else {
        return Ok(None);
    };
    let Some(y_integral) =
        integrate_polynomial_over_weight_power(&y_numerator, &w, 4, &policy, &mut cache)?
    else {
        return Ok(None);
    };
    Ok(Some(BezierAreaMoments2 {
        signed_area: (area_integral / Real::from(2_i8))?,
        x_moment: (x_integral / Real::from(2_i8))?,
        y_moment: (Real::zero() - (y_integral / Real::from(2_i8))?),
    }))
}

/// Require a certified nonvanishing unit denominator. Convert the three homogeneous
/// coordinates to ascending powers, removing only proved leading zeros of W. An undecided
/// degree prevents dispatch.
fn rational_bezier_supported_weight_power_coordinates(
    curve: &RationalBezier2,
    policy: &CurveContext,
) -> CurveResult<Option<(Vec<Real>, Vec<Real>, Vec<Real>)>> {
    if require_projection(optional_predicate(
        curve.denominator_sign(&crate::CurveParameterRange2::unit()),
    ))?
    .is_none()
    {
        return Ok(None);
    }
    let controls = curve.homogeneous_controls();
    let nx = bernstein_to_power(controls.iter().map(|control| control.x().clone()))?;
    let ny = bernstein_to_power(controls.iter().map(|control| control.y().clone()))?;
    let mut weight_power =
        bernstein_to_power(controls.iter().map(|control| control.weight().clone()))?;
    while weight_power.len() > 1 {
        let leading = weight_power
            .last()
            .expect("nonempty Bernstein conversion has a leading coefficient");
        match compare_reals(leading, &Real::zero(), policy) {
            Some(std::cmp::Ordering::Equal) => {
                weight_power.pop();
            }
            Some(_) => break,
            None => return Ok(None),
        }
    }
    Ok(Some((nx, ny, weight_power)))
}

/// Validate the unit parameter before subdivision and integrate the left control net. An
/// exterior cut is invalid. Unresolved membership retains an ordering blocker.
fn prefix_signed_area_for_controls(
    controls: Vec<Point2>,
    t: Real,
    policy: &CurveContext,
) -> CurveResult<Classification<Real>> {
    classify_result_with_work(|| {
        match in_closed_unit_interval(&t, policy) {
            Some(true) => {}
            Some(false) => return Err(CurveError::InvalidBezierParameter),
            None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
        }
        let (prefix, _) = subdivide_controls_at(&controls, t)?;
        signed_area_for_controls(&prefix).map(Classification::Decided)
    })
}

/// Integrate the three Green contributions on the left de Casteljau subcurve after
/// checking the cut. Preserve invalid parameters, undecided ordering and work refusal
/// separately.
fn prefix_area_moments_for_controls(
    controls: Vec<Point2>,
    t: Real,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierAreaMoments2>> {
    classify_result_with_work(|| {
        match in_closed_unit_interval(&t, policy) {
            Some(true) => {}
            Some(false) => return Err(CurveError::InvalidBezierParameter),
            None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
        }
        let (prefix, _) = subdivide_controls_at(&controls, t)?;
        area_moments_for_controls(&prefix).map(Classification::Decided)
    })
}

/// Integrate the polynomial Green forms for a nonempty control net. A single point has
/// zero derivative and contributes zero to all three integrals.
fn area_moments_for_controls(controls: &[impl Borrow<Point2>]) -> CurveResult<BezierAreaMoments2> {
    let (x, y, dx, dy) = coordinate_power_derivatives(controls)?;
    let signed_area = signed_area_for_power_coordinates(&x, &y, &dx, &dy)?;
    let x_squared = polynomial_multiply(&x, &x);
    let y_squared = polynomial_multiply(&y, &y);
    let x_moment_integral = integrate_polynomial(&polynomial_multiply(&x_squared, &dy))?;
    let y_moment_integral = integrate_polynomial(&polynomial_multiply(&y_squared, &dx))?;

    Ok(BezierAreaMoments2 {
        signed_area,
        x_moment: (x_moment_integral / Real::from(2_i8))?,
        y_moment: (Real::zero() - (y_moment_integral / Real::from(2_i8))?),
    })
}

/// Use direct weighted sums of control-point determinants for quadratic and cubic spans.
/// Other nonempty nets use the coordinate power polynomials.
fn signed_area_for_controls(controls: &[impl Borrow<Point2>]) -> CurveResult<Real> {
    match controls {
        [first, middle, last] => {
            let adjacent = point_cross_product(first, middle) + point_cross_product(middle, last);
            let numerator = Real::from(2_i8) * adjacent + point_cross_product(first, last);
            return Ok((numerator / Real::from(6_i8))?);
        }
        [first, first_middle, second_middle, last] => {
            let outer =
                point_cross_product(first, first_middle) + point_cross_product(second_middle, last);
            let inner = point_cross_product(first, second_middle)
                + point_cross_product(first_middle, second_middle)
                + point_cross_product(first_middle, last);
            let numerator = Real::from(6_i8) * outer
                + Real::from(3_i8) * inner
                + point_cross_product(first, last);
            return Ok((numerator / Real::from(20_i8))?);
        }
        _ => {}
    }
    let (x, y, dx, dy) = coordinate_power_derivatives(controls)?;
    signed_area_for_power_coordinates(&x, &y, &dx, &dy)
}

/// Oriented determinant of two position vectors. Swapping the controls reverses its area
/// contribution.
fn point_cross_product(first: &impl Borrow<Point2>, second: &impl Borrow<Point2>) -> Real {
    first.borrow().cross_product(second.borrow())
}

/// Return `x, y, dx/dt, dy/dt` in ascending powers of the same parameter. Reject an empty
/// control net.
fn coordinate_power_derivatives(
    controls: &[impl Borrow<Point2>],
) -> CurveResult<(Vec<Real>, Vec<Real>, Vec<Real>, Vec<Real>)> {
    let x = bernstein_to_power(controls.iter().map(|point| point.borrow().x().clone()))?;
    let y = bernstein_to_power(controls.iter().map(|point| point.borrow().y().clone()))?;
    let dx = derivative_coefficients(&x)?;
    let dy = derivative_coefficients(&y)?;
    Ok((x, y, dx, dy))
}

/// Integrate `x y′ − y x′` coefficient by coefficient over `[0,1]` and halve the result.
/// Both derivatives must correspond to the supplied coordinates.
fn signed_area_for_power_coordinates(
    x: &[Real],
    y: &[Real],
    dx: &[Real],
    dy: &[Real],
) -> CurveResult<Real> {
    let first = polynomial_multiply(x, dy);
    let second = polynomial_multiply(y, dx);
    let signed_area_integral = integrate_polynomial_difference(&first, &second)?;
    Ok((signed_area_integral / Real::from(2_i8))?)
}

/// Require a common nonzero control-weight sign. Form the three numerator coefficients
/// from weighted control determinants, with the area factor already included. A missing
/// sign or reduction gives `None`.
fn rational_quadratic_signed_area_contribution(
    curve: &RationalQuadraticBezier2,
    cache: Option<&mut RationalQuadraticAreaIntegralCache>,
) -> CurveResult<Option<Real>> {
    let policy = CurveContext::STRICT;
    if curve.common_nonzero_weight_sign(&policy).is_none() {
        return Ok(None);
    }

    let weights = curve.weights();
    let controls = curve.control_points();
    // After cancelling the Green integral's factor one half against the
    // homogeneous cross product's factor two, the numerator has these
    // quadratic Bernstein controls. Forming them directly avoids expanding
    // two weighted coordinates, differentiating both, and cancelling the
    // resulting cubic terms.
    let a = weights[0] * weights[1] * point_cross_product(controls[0], controls[1]);
    let b = weights[0] * weights[2] * point_cross_product(controls[0], controls[2]);
    let c = weights[1] * weights[2] * point_cross_product(controls[1], controls[2]);
    let numerator = [a.clone(), &b - &(Real::from(2_i8) * &a), &a - &b + c];
    let w = quadratic_bernstein_power_coefficients([
        weights[0].clone(),
        weights[1].clone(),
        weights[2].clone(),
    ]);

    let Some(integral) = integrate_quadratic_over_quadratic_square(&numerator, &w, &policy, cache)?
    else {
        return Ok(None);
    };
    Ok(Some(integral))
}

/// Map the three quadratic Bernstein coefficients to constant, linear and quadratic
/// powers without dropping zero terms.
fn quadratic_bernstein_power_coefficients(values: [Real; 3]) -> [Real; 3] {
    let two = Real::from(2_i8);
    let c = values[0].clone();
    let b = &two * &(&values[1] - &values[0]);
    let a = &values[0] - &(&two * &values[1]) + &values[2];
    [c, b, a]
}

/// Integrate a numerator of degree at most two over `Q²` on a pole-free unit span.
/// Separate linear and repeated-root denominators. Otherwise subtract the derivative of
/// `(ut+v)/Q` and integrate the remaining `k/Q`. Failed reductions can yield `None`.
fn integrate_quadratic_over_quadratic_square(
    numerator: &[Real],
    denominator: &[Real; 3],
    policy: &CurveContext,
    cache: Option<&mut RationalQuadraticAreaIntegralCache>,
) -> CurveResult<Option<Real>> {
    let m0 = coefficient(numerator, 0);
    let m1 = coefficient(numerator, 1);
    let m2 = coefficient(numerator, 2);
    let c = &denominator[0];
    let b = &denominator[1];
    let a = &denominator[2];

    if compare_reals(a, &Real::zero(), policy) == Some(std::cmp::Ordering::Equal) {
        return integrate_quadratic_over_linear_square(&m0, &m1, &m2, b, c, policy);
    }

    let four = Real::from(4_i8);
    let two = Real::from(2_i8);
    let delta = &(&four * a * c) - &(b * b);
    if compare_reals(&delta, &Real::zero(), policy) == Some(std::cmp::Ordering::Equal) {
        return integrate_quadratic_over_repeated_quadratic_square(&m0, &m1, &m2, a, b);
    }

    let m2_over_a = match m2.clone() / a {
        Ok(value) => value,
        Err(_) => return Ok(None),
    };
    let two_a = &two * a;
    let b_m1_over_two_a = match (b * &m1) / &two_a {
        Ok(value) => value,
        Err(_) => return Ok(None),
    };
    let c_m2_over_a = c * &m2_over_a;
    let k_numerator = &m0 + &c_m2_over_a - &b_m1_over_two_a;
    let k_denominator = &(&two * c) - &((b * b) / &two_a)?;
    let k = match k_numerator / k_denominator {
        Ok(value) => value,
        Err(_) => return Ok(None),
    };
    let u = &k - &m2_over_a;
    let v = match (&(&k * b) - &m1) / &two_a {
        Ok(value) => value,
        Err(_) => return Ok(None),
    };
    let derivative_part = rational_linear_over_quadratic_at(&u, &v, a, b, c, &Real::one())?
        - rational_linear_over_quadratic_at(&u, &v, a, b, c, &Real::zero())?;
    let inverse_integral = if let Some(cache) = cache {
        cache.inverse_quadratic_integral(denominator, &delta, policy)?
    } else {
        integrate_inverse_quadratic(a, b, &delta, policy)?
    };
    let Some(inverse_integral) = inverse_integral else {
        return Ok(None);
    };
    Ok(Some(derivative_part + k * inverse_integral))
}

/// Substitute `u = bt+c` in a quadratic divided by `(bt+c)²`. Integrate the constant,
/// logarithmic and reciprocal terms between the transformed endpoints. A constant
/// denominator uses direct division. Failed divisions or logarithms yield `None`.
fn integrate_quadratic_over_linear_square(
    m0: &Real,
    m1: &Real,
    m2: &Real,
    b: &Real,
    c: &Real,
    policy: &CurveContext,
) -> CurveResult<Option<Real>> {
    if compare_reals(b, &Real::zero(), policy) == Some(std::cmp::Ordering::Equal) {
        let denominator = c * c;
        let polynomial_integral = integrate_polynomial(&[m0.clone(), m1.clone(), m2.clone()])?;
        return match polynomial_integral / denominator {
            Ok(value) => Ok(Some(value)),
            Err(_) => Ok(None),
        };
    }

    let b2 = b * b;
    let b3 = &b2 * b;
    let a_term = match m2.clone() / &b3 {
        Ok(value) => value,
        Err(_) => return Ok(None),
    };
    let m1_over_b2 = match m1.clone() / &b2 {
        Ok(value) => value,
        Err(_) => return Ok(None),
    };
    let two_c_m2_over_b3 = match (Real::from(2_i8) * c * m2) / &b3 {
        Ok(value) => value,
        Err(_) => return Ok(None),
    };
    let b_term = m1_over_b2 - two_c_m2_over_b3;
    let c2_m2_over_b3 = match (c * c * m2) / &b3 {
        Ok(value) => value,
        Err(_) => return Ok(None),
    };
    let c_m1_over_b2 = match (c * m1) / &b2 {
        Ok(value) => value,
        Err(_) => return Ok(None),
    };
    let m0_over_b = match m0.clone() / b {
        Ok(value) => value,
        Err(_) => return Ok(None),
    };
    let c_term = c2_m2_over_b3 - c_m1_over_b2 + m0_over_b;
    let u0 = c.clone();
    let u1 = b + c;
    let log_ratio = match (u1.clone() / &u0).and_then(Real::ln) {
        Ok(value) => value,
        Err(_) => return Ok(None),
    };
    let reciprocal_delta = match (Real::one() / &u1, Real::one() / &u0) {
        (Ok(upper), Ok(lower)) => upper - lower,
        _ => return Ok(None),
    };
    Ok(Some(
        a_term * (&u1 - &u0) + b_term * log_ratio - c_term * reciprocal_delta,
    ))
}

/// For `Q = a(t−r)²`, shift the numerator to `t−r` and evaluate a primitive with powers
/// −1 through −3 at the unit endpoints. Failed divisions yield `None`.
fn integrate_quadratic_over_repeated_quadratic_square(
    m0: &Real,
    m1: &Real,
    m2: &Real,
    a: &Real,
    b: &Real,
) -> CurveResult<Option<Real>> {
    let two = Real::from(2_i8);
    let three = Real::from(3_i8);
    let r = match (Real::zero() - b) / &(two.clone() * a) {
        Ok(value) => value,
        Err(_) => return Ok(None),
    };
    let a2 = a * a;
    let shifted_b = &(two * &r * m2) + m1;
    let shifted_c = &(m2 * &r * &r) + &(m1 * &r) + m0;
    let primitive = |t: Real| -> CurveResult<Option<Real>> {
        let u = t - &r;
        let u2 = &u * &u;
        let u3 = &u2 * &u;
        let first = match (Real::zero() - m2) / &u {
            Ok(value) => value,
            Err(_) => return Ok(None),
        };
        let second = match (Real::zero() - &shifted_b) / &(Real::from(2_i8) * &u2) {
            Ok(value) => value,
            Err(_) => return Ok(None),
        };
        let third = match (Real::zero() - &shifted_c) / &(three.clone() * &u3) {
            Ok(value) => value,
            Err(_) => return Ok(None),
        };
        match (first + second + third) / &a2 {
            Ok(value) => Ok(Some(value)),
            Err(_) => Ok(None),
        }
    };
    let Some(upper) = primitive(Real::one())? else {
        return Ok(None);
    };
    let Some(lower) = primitive(Real::zero())? else {
        return Ok(None);
    };
    Ok(Some(upper - lower))
}

/// Dispatch a trimmed, pole-free weight raised to power two or four by its actual degree.
/// Higher degrees require a verified factorization. Return `None` when no supported
/// reduction succeeds.
fn integrate_polynomial_over_weight_power(
    numerator: &[Real],
    denominator: &[Real],
    power: usize,
    policy: &CurveContext,
    cache: &mut RationalQuadraticAreaIntegralCache,
) -> CurveResult<Option<Real>> {
    match denominator.len() {
        0 => Err(CurveError::InvalidBezierPolynomial),
        1..=3 => {
            let quadratic = [
                coefficient(denominator, 0),
                coefficient(denominator, 1),
                coefficient(denominator, 2),
            ];
            match power {
                2 => {
                    integrate_polynomial_over_quadratic_square(numerator, &quadratic, policy, cache)
                }
                4 => {
                    integrate_polynomial_over_quadratic_fourth(numerator, &quadratic, policy, cache)
                }
                _ => Err(CurveError::InvalidBezierPolynomial),
            }
        }
        4 => integrate_polynomial_over_cubic_power(numerator, denominator, power, policy, cache),
        5.. => {
            let Some(factors) = exact_rational_polynomial_factors(denominator, policy)? else {
                return Ok(None);
            };
            integrate_polynomial_over_factored_power(
                numerator,
                denominator,
                power,
                &factors,
                policy,
                cache,
            )
        }
    }
}

/// Reduce a general polynomial over `Q²` by degree and the sign of `4ac−b²` for `Q =
/// c+bt+at²`. An undecided branch gives `None`.
fn integrate_polynomial_over_quadratic_square(
    numerator: &[Real],
    denominator: &[Real; 3],
    policy: &CurveContext,
    cache: &mut RationalQuadraticAreaIntegralCache,
) -> CurveResult<Option<Real>> {
    let c = &denominator[0];
    let b = &denominator[1];
    let a = &denominator[2];
    match compare_reals(a, &Real::zero(), policy) {
        Some(std::cmp::Ordering::Equal) => {
            return integrate_polynomial_over_linear_power(numerator, b, c, 2, policy);
        }
        Some(_) => {}
        None => return Ok(None),
    }
    let delta = Real::from(4_i8) * a * c - b * b;
    match compare_reals(&delta, &Real::zero(), policy) {
        Some(std::cmp::Ordering::Equal) => {
            integrate_polynomial_over_repeated_quadratic_power(numerator, a, b, 2, policy)
        }
        Some(_) => integrate_polynomial_over_square_free_quadratic_square(
            numerator,
            denominator,
            &delta,
            policy,
            cache,
        ),
        None => Ok(None),
    }
}

/// Divide by `Q²` and match the proper remainder to `(L/Q)′ + M/Q` with linear L and M.
/// Solve four coefficient equations, then combine endpoint, logarithmic and reciprocal
/// terms. A failed solve or unavailable primitive yields `None`.
fn integrate_polynomial_over_square_free_quadratic_square(
    numerator: &[Real],
    denominator: &[Real; 3],
    delta: &Real,
    policy: &CurveContext,
    cache: &mut RationalQuadraticAreaIntegralCache,
) -> CurveResult<Option<Real>> {
    let q = denominator.to_vec();
    let dq = vec![q[1].clone(), Real::from(2_i8) * &q[2]];
    let q2 = polynomial_multiply(&q, &q);
    let Some((quotient, remainder)) = polynomial_division(numerator, &q2, policy)? else {
        return Ok(None);
    };
    let polynomial_integral = integrate_polynomial(&quotient)?;
    let linear_basis = [vec![Real::one()], vec![Real::zero(), Real::one()]];
    let mut basis = Vec::with_capacity(4);
    for linear in &linear_basis {
        basis.push(polynomial_difference(
            &polynomial_multiply(&derivative_coefficients(linear)?, &q),
            &polynomial_multiply(linear, &dq),
        ));
    }
    for linear in &linear_basis {
        basis.push(polynomial_multiply(linear, &q));
    }
    let mut augmented = vec![vec![Real::zero(); 5]; 4];
    for (row, values) in augmented.iter_mut().enumerate() {
        for (column, polynomial) in basis.iter().enumerate() {
            values[column] = coefficient(polynomial, row);
        }
        values[4] = coefficient(&remainder, row);
    }
    let Some(solution) = solve_exact_linear_system(augmented, policy)? else {
        return Ok(None);
    };
    let rational_at = |t: &Real| -> CurveResult<Option<Real>> {
        let q_at = Real::eval_poly(&q, t);
        match evaluate_linear(&solution[0], &solution[1], t) / q_at {
            Ok(value) => Ok(Some(value)),
            Err(_) => Ok(None),
        }
    };
    let Some(upper_rational) = rational_at(&Real::one())? else {
        return Ok(None);
    };
    let Some(lower_rational) = rational_at(&Real::zero())? else {
        return Ok(None);
    };
    let two_a = Real::from(2_i8) * &q[2];
    let alpha = match solution[3].clone() / &two_a {
        Ok(value) => value,
        Err(_) => return Ok(None),
    };
    let beta = &solution[2] - &(&alpha * &q[1]);
    let q0 = q[0].clone();
    let q1 = &q[0] + &q[1] + &q[2];
    let log_ratio = match (q1 / q0).and_then(Real::ln) {
        Ok(value) => value,
        Err(_) => return Ok(None),
    };
    let Some(inverse_integral) = cache.inverse_quadratic_integral(denominator, delta, policy)?
    else {
        return Ok(None);
    };
    Ok(Some(
        polynomial_integral + upper_rational - lower_rational
            + alpha * log_ratio
            + beta * inverse_integral,
    ))
}

/// Reduce a first-moment numerator over `Q⁴`. A vanished quadratic coefficient selects
/// the linear substitution and a double root selects the shifted power integral.
/// Unresolved degree or multiplicity yields `None`.
fn integrate_polynomial_over_quadratic_fourth(
    numerator: &[Real],
    denominator: &[Real; 3],
    policy: &CurveContext,
    cache: &mut RationalQuadraticAreaIntegralCache,
) -> CurveResult<Option<Real>> {
    let c = &denominator[0];
    let b = &denominator[1];
    let a = &denominator[2];
    match compare_reals(a, &Real::zero(), policy) {
        Some(std::cmp::Ordering::Equal) => {
            return integrate_polynomial_over_linear_power(numerator, b, c, 4, policy);
        }
        Some(_) => {}
        None => return Ok(None),
    }
    let delta = Real::from(4_i8) * a * c - b * b;
    match compare_reals(&delta, &Real::zero(), policy) {
        Some(std::cmp::Ordering::Equal) => {
            integrate_polynomial_over_repeated_quadratic_power(numerator, a, b, 4, policy)
        }
        Some(_) => integrate_polynomial_over_square_free_quadratic_fourth(
            numerator,
            denominator,
            &delta,
            policy,
            cache,
        ),
        None => Ok(None),
    }
}

/// Fit the proper fraction to derivatives of linear numerators over `Q³`, `Q²` and `Q`,
/// plus a linear residual over Q. The eight equations require a square-free quadratic.
/// Return `None` on an unavailable solve or endpoint reduction.
fn integrate_polynomial_over_square_free_quadratic_fourth(
    numerator: &[Real],
    denominator: &[Real; 3],
    delta: &Real,
    policy: &CurveContext,
    cache: &mut RationalQuadraticAreaIntegralCache,
) -> CurveResult<Option<Real>> {
    let q = denominator.to_vec();
    let dq = vec![q[1].clone(), Real::from(2_i8) * &q[2]];
    let q2 = polynomial_multiply(&q, &q);
    let q3 = polynomial_multiply(&q2, &q);
    let q4 = polynomial_multiply(&q3, &q);
    let Some((quotient, remainder)) = polynomial_division(numerator, &q4, policy)? else {
        return Ok(None);
    };
    let polynomial_integral = integrate_polynomial(&quotient)?;
    let linear_basis = [vec![Real::one()], vec![Real::zero(), Real::one()]];
    let mut basis = Vec::with_capacity(8);
    for linear in &linear_basis {
        basis.push(polynomial_difference(
            &polynomial_multiply(&derivative_coefficients(linear)?, &q),
            &polynomial_scaled(&polynomial_multiply(linear, &dq), &Real::from(3_i8)),
        ));
    }
    for linear in &linear_basis {
        basis.push(polynomial_multiply(
            &polynomial_difference(
                &polynomial_multiply(&derivative_coefficients(linear)?, &q),
                &polynomial_scaled(&polynomial_multiply(linear, &dq), &Real::from(2_i8)),
            ),
            &q,
        ));
    }
    for linear in &linear_basis {
        basis.push(polynomial_multiply(
            &polynomial_difference(
                &polynomial_multiply(&derivative_coefficients(linear)?, &q),
                &polynomial_multiply(linear, &dq),
            ),
            &q2,
        ));
    }
    for linear in &linear_basis {
        basis.push(polynomial_multiply(linear, &q3));
    }

    let mut augmented = vec![vec![Real::zero(); 9]; 8];
    for (row, values) in augmented.iter_mut().enumerate() {
        for (column, polynomial) in basis.iter().enumerate() {
            values[column] = coefficient(polynomial, row);
        }
        values[8] = coefficient(&remainder, row);
    }
    let Some(solution) = solve_exact_linear_system(augmented, policy)? else {
        return Ok(None);
    };
    let rational_at = |t: &Real| -> CurveResult<Option<Real>> {
        let q_at = Real::eval_poly(&q, t);
        let a_term = evaluate_linear(&solution[0], &solution[1], t);
        let b_term = evaluate_linear(&solution[2], &solution[3], t);
        let c_term = evaluate_linear(&solution[4], &solution[5], t);
        let q2_at = &q_at * &q_at;
        let q3_at = &q2_at * &q_at;
        match (a_term / q3_at, b_term / q2_at, c_term / q_at) {
            (Ok(first), Ok(second), Ok(third)) => Ok(Some(first + second + third)),
            _ => Ok(None),
        }
    };
    let Some(upper_rational) = rational_at(&Real::one())? else {
        return Ok(None);
    };
    let Some(lower_rational) = rational_at(&Real::zero())? else {
        return Ok(None);
    };

    let two_a = Real::from(2_i8) * &q[2];
    let alpha = match solution[7].clone() / &two_a {
        Ok(value) => value,
        Err(_) => return Ok(None),
    };
    let beta = &solution[6] - &(&alpha * &q[1]);
    let q0 = q[0].clone();
    let q1 = &q[0] + &q[1] + &q[2];
    let log_ratio = match (q1 / q0).and_then(Real::ln) {
        Ok(value) => value,
        Err(_) => return Ok(None),
    };
    let Some(inverse_integral) = cache.inverse_quadratic_integral(denominator, delta, policy)?
    else {
        return Ok(None);
    };
    Ok(Some(
        polynomial_integral + upper_rational - lower_rational
            + alpha * log_ratio
            + beta * inverse_integral,
    ))
}

/// Integrate over a cubic squared or raised to the fourth power. Try verified factors
/// first, then classify repeated roots. A square-free residual uses a Hermite system of
/// dimension three times the power. An unresolved branch or solve gives `None`.
fn integrate_polynomial_over_cubic_power(
    numerator: &[Real],
    denominator: &[Real],
    power: usize,
    policy: &CurveContext,
    cache: &mut RationalQuadraticAreaIntegralCache,
) -> CurveResult<Option<Real>> {
    if denominator.len() != 4 || !matches!(power, 2 | 4) {
        return Err(CurveError::InvalidBezierPolynomial);
    }
    match compare_reals(&denominator[3], &Real::zero(), policy) {
        Some(std::cmp::Ordering::Equal) => {
            return Err(CurveError::InvalidBezierPolynomial);
        }
        Some(_) => {}
        None => return Ok(None),
    }
    if let Some(factors) = exact_rational_polynomial_factors(denominator, policy)? {
        return integrate_polynomial_over_factored_power(
            numerator,
            denominator,
            power,
            &factors,
            policy,
            cache,
        );
    }
    let (_, _, cardano_discriminant) = cubic_cardano_data(denominator)?;
    match compare_reals(&cardano_discriminant, &Real::zero(), policy) {
        Some(std::cmp::Ordering::Equal) => {
            return integrate_polynomial_over_repeated_cubic_power(
                numerator,
                denominator,
                power,
                policy,
                cache,
            );
        }
        Some(_) => {}
        None => return Ok(None),
    }
    let denominator_power = polynomial_power(denominator, power);
    let Some((quotient, remainder)) = polynomial_division(numerator, &denominator_power, policy)?
    else {
        return Ok(None);
    };
    let polynomial_integral = integrate_polynomial(&quotient)?;
    let derivative = derivative_coefficients(denominator)?;
    let monomials = [
        vec![Real::one()],
        vec![Real::zero(), Real::one()],
        vec![Real::zero(), Real::zero(), Real::one()],
    ];
    let dimension = 3 * power;
    let mut basis = Vec::with_capacity(dimension);
    for denominator_exponent in (1..power).rev() {
        let multiplier = polynomial_power(denominator, power - denominator_exponent - 1);
        for polynomial in &monomials {
            let derivative_numerator = polynomial_difference(
                &polynomial_multiply(&derivative_coefficients(polynomial)?, denominator),
                &polynomial_scaled(
                    &polynomial_multiply(polynomial, &derivative),
                    &Real::from(
                        i32::try_from(denominator_exponent)
                            .map_err(|_| CurveError::InvalidBezierPolynomial)?,
                    ),
                ),
            );
            basis.push(polynomial_multiply(&derivative_numerator, &multiplier));
        }
    }
    let final_multiplier = polynomial_power(denominator, power - 1);
    for polynomial in &monomials {
        basis.push(polynomial_multiply(polynomial, &final_multiplier));
    }
    let mut augmented = vec![vec![Real::zero(); dimension + 1]; dimension];
    for (row, values) in augmented.iter_mut().enumerate() {
        for (column, polynomial) in basis.iter().enumerate() {
            values[column] = coefficient(polynomial, row);
        }
        values[dimension] = coefficient(&remainder, row);
    }
    let Some(solution) = solve_exact_linear_system(augmented, policy)? else {
        return Ok(None);
    };
    let rational_at = |t: &Real| -> CurveResult<Option<Real>> {
        let denominator_at = Real::eval_poly(denominator, t);
        let mut total = Real::zero();
        let mut offset = 0;
        for denominator_exponent in (1..power).rev() {
            let polynomial_at = Real::eval_poly(&solution[offset..offset + 3], t);
            let denominator_power = integer_power(
                &denominator_at,
                i32::try_from(denominator_exponent)
                    .map_err(|_| CurveError::InvalidBezierPolynomial)?,
            )?;
            total = match polynomial_at / denominator_power {
                Ok(value) => total + value,
                Err(_) => return Ok(None),
            };
            offset += 3;
        }
        Ok(Some(total))
    };
    let Some(upper_rational) = rational_at(&Real::one())? else {
        return Ok(None);
    };
    let Some(lower_rational) = rational_at(&Real::zero())? else {
        return Ok(None);
    };
    let residual_offset = 3 * (power - 1);
    let Some(residual_integral) = integrate_quadratic_over_cubic(
        &solution[residual_offset..residual_offset + 3],
        denominator,
        policy,
        cache,
    )?
    else {
        return Ok(None);
    };
    Ok(Some(
        polynomial_integral + upper_rational - lower_rational + residual_integral,
    ))
}

/// Integrate a proper fraction over a square-free cubic. Split off the sole real root by
/// rational search or Cardano, or sum three logarithmic residues at the trigonometric
/// roots. An undecided or zero discriminant gives `None`. A refused
/// rational search table stops integration before Cardano's formula.
fn integrate_quadratic_over_cubic(
    numerator: &[Real],
    denominator: &[Real],
    policy: &CurveContext,
    cache: &mut RationalQuadraticAreaIntegralCache,
) -> CurveResult<Option<Real>> {
    let c = &denominator[1];
    let b = &denominator[2];
    let a = &denominator[3];
    let (p, depressed_q, cardano_discriminant) = cubic_cardano_data(denominator)?;
    let half_q = (depressed_q.clone() / Real::from(2_i8))?;
    match compare_reals(&cardano_discriminant, &Real::zero(), policy) {
        Some(std::cmp::Ordering::Greater) => {
            let root = if let Some(root) = exact_rational_polynomial_root(denominator)? {
                root
            } else {
                let square_root = cardano_discriminant.sqrt()?;
                (Real::zero() - &half_q + &square_root).cbrt()?
                    + (Real::zero() - &half_q - &square_root).cbrt()?
                    - (b.clone() / &(Real::from(3_i8) * a))?
            };
            integrate_quadratic_over_linear_quadratic_factor(
                numerator,
                denominator,
                &root,
                policy,
                cache,
            )
        }
        Some(std::cmp::Ordering::Less) => {
            let argument_scale = (Real::from(3_i8) * &depressed_q / &(Real::from(2_i8) * &p))?;
            let argument_radical = (Real::from(-3_i8) / &p)?.sqrt()?;
            let argument = argument_scale * argument_radical;
            let theta = argument.acos()?;
            let radius =
                Real::from(2_i8) * ((Real::from(-1_i8) * &p / Real::from(3_i8))?).sqrt()?;
            let shift = (b.clone() / &(Real::from(3_i8) * a))?;
            let mut total = Real::zero();
            for index in 0..3_i8 {
                let angle = ((&theta + Real::from(2_i8 * index) * Real::pi()) / Real::from(3_i8))?;
                let root = &radius * angle.cos() - &shift;
                let derivative_at =
                    Real::from(3_i8) * a * &root * &root + Real::from(2_i8) * b * &root + c;
                let coefficient = (Real::eval_poly(numerator, &root) / derivative_at)?;
                let log_ratio = ((Real::one() - &root) / (Real::zero() - &root))?.ln()?;
                total += coefficient * log_ratio;
            }
            Ok(Some(total))
        }
        Some(std::cmp::Ordering::Equal) | None => Ok(None),
    }
}

/// For ascending cubic coefficients with nonzero leading term, return the depressed
/// cubic’s p and q and `(q/2)² + (p/3)³`. A negative value selects three distinct real
/// roots.
fn cubic_cardano_data(denominator: &[Real]) -> CurveResult<(Real, Real, Real)> {
    if denominator.len() != 4 {
        return Err(CurveError::InvalidBezierPolynomial);
    }
    let d = &denominator[0];
    let c = &denominator[1];
    let b = &denominator[2];
    let a = &denominator[3];
    let a2 = a * a;
    let a3 = &a2 * a;
    let p = ((Real::from(3_i8) * a * c - b * b) / &(Real::from(3_i8) * &a2))?;
    let depressed_q = ((Real::from(2_i8) * b * b * b - Real::from(9_i8) * a * b * c
        + Real::from(27_i8) * &a2 * d)
        / &(Real::from(27_i8) * &a3))?;
    let half_q = (depressed_q.clone() / Real::from(2_i8))?;
    let third_p = (p.clone() / Real::from(3_i8))?;
    let cardano_discriminant = &half_q * &half_q + &third_p * &third_p * &third_p;
    Ok((p, depressed_q, cardano_discriminant))
}

/// Use the multiplicities of a double and simple root or one triple root to integrate a
/// repeated cubic by partial fractions. Unconfirmed factors yield `None`.
fn integrate_polynomial_over_repeated_cubic_power(
    numerator: &[Real],
    denominator: &[Real],
    power: usize,
    policy: &CurveContext,
    cache: &mut RationalQuadraticAreaIntegralCache,
) -> CurveResult<Option<Real>> {
    let Some(factors) = repeated_cubic_linear_factors(denominator, policy)? else {
        return Ok(None);
    };
    let factors = factors
        .into_iter()
        .map(|(root, multiplicity)| ExactPolynomialFactor::Linear { root, multiplicity })
        .collect::<Vec<_>>();
    integrate_polynomial_over_factored_power(numerator, denominator, power, &factors, policy, cache)
}

/// A real monic factor and its multiplicity in the original weight. The division step
/// retains the weight’s leading scalar.
#[derive(Clone)]
enum ExactPolynomialFactor {
    /// A power of `t − root`.
    Linear {
        /// Selected real zero outside the integration interval for a finite span.
        root: Real,
        /// Number of copies before raising the weight to the requested power.
        multiplicity: usize,
    },
    /// A power of a real quadratic with negative discriminant.
    IrreducibleQuadratic {
        /// Constant, linear and unit leading coefficients of the factor.
        denominator: [Real; 3],
        /// Number of copies of this quadratic in the unpowered weight.
        multiplicity: usize,
    },
}

impl ExactPolynomialFactor {
    /// Count coefficient equations contributed by this factor before applying the
    /// denominator power.
    fn degree_with_multiplicity(&self) -> usize {
        match self {
            Self::Linear { multiplicity, .. } => *multiplicity,
            Self::IrreducibleQuadratic { multiplicity, .. } => 2 * multiplicity,
        }
    }
}

/// One unit-numerator or linear-numerator basis integral in the partial fraction system.
/// Its solved coefficient is applied after integration.
enum PartialFractionIntegral {
    /// Integrate `1/(t−root)^power`.
    Linear {
        /// Real root of the linear factor.
        root: Real,
        /// Positive exponent up to the factor’s total multiplicity.
        power: usize,
    },
    /// Integrate `1/Q^power`.
    QuadraticConstant {
        /// Ascending coefficients of the irreducible quadratic Q.
        denominator: [Real; 3],
        /// Positive exponent in the expanded denominator.
        power: usize,
    },
    /// Integrate `t/Q^power`.
    QuadraticLinear {
        /// Ascending coefficients shared with the constant-numerator term.
        denominator: [Real; 3],
        /// Exponent paired with the constant-numerator basis at this order.
        power: usize,
    },
}

/// Divide out the polynomial part, verify each factor power divides the denominator power
/// and solve for the proper fraction. The dense system has dimension `degree × power`.
/// Inconsistent dimensions are invalid. Unproved division or unavailable integrals give
/// `None`.
fn integrate_polynomial_over_factored_power(
    numerator: &[Real],
    denominator: &[Real],
    power: usize,
    factors: &[ExactPolynomialFactor],
    policy: &CurveContext,
    cache: &mut RationalQuadraticAreaIntegralCache,
) -> CurveResult<Option<Real>> {
    let denominator_degree = denominator
        .len()
        .checked_sub(1)
        .ok_or(CurveError::InvalidBezierPolynomial)?;
    if factors.iter().try_fold(0_usize, |total, factor| {
        total.checked_add(factor.degree_with_multiplicity())
    }) != Some(denominator_degree)
    {
        return Err(CurveError::InvalidBezierPolynomial);
    }
    let denominator_power = polynomial_power(denominator, power);
    let Some((quotient, remainder)) = polynomial_division(numerator, &denominator_power, policy)?
    else {
        return Ok(None);
    };
    let dimension = denominator_degree
        .checked_mul(power)
        .ok_or(CurveError::InvalidBezierPolynomial)?;
    let mut entries = Vec::with_capacity(dimension);
    for factor in factors {
        match factor {
            ExactPolynomialFactor::Linear { root, multiplicity } => {
                let maximum_exponent = multiplicity
                    .checked_mul(power)
                    .ok_or(CurveError::InvalidBezierPolynomial)?;
                for exponent in 1..=maximum_exponent {
                    let factor = [Real::zero() - root, Real::one()];
                    let factor_power = polynomial_power(&factor, exponent);
                    let Some((basis, factor_remainder)) =
                        polynomial_division(&denominator_power, &factor_power, policy)?
                    else {
                        return Ok(None);
                    };
                    if !polynomial_is_certified_zero(&factor_remainder, policy) {
                        return Ok(None);
                    }
                    entries.push((
                        PartialFractionIntegral::Linear {
                            root: root.clone(),
                            power: exponent,
                        },
                        basis,
                    ));
                }
            }
            ExactPolynomialFactor::IrreducibleQuadratic {
                denominator,
                multiplicity,
                ..
            } => {
                let maximum_exponent = multiplicity
                    .checked_mul(power)
                    .ok_or(CurveError::InvalidBezierPolynomial)?;
                for exponent in 1..=maximum_exponent {
                    let factor_power = polynomial_power(denominator, exponent);
                    let Some((basis, factor_remainder)) =
                        polynomial_division(&denominator_power, &factor_power, policy)?
                    else {
                        return Ok(None);
                    };
                    if !polynomial_is_certified_zero(&factor_remainder, policy) {
                        return Ok(None);
                    }
                    entries.push((
                        PartialFractionIntegral::QuadraticConstant {
                            denominator: denominator.clone(),
                            power: exponent,
                        },
                        basis.clone(),
                    ));
                    entries.push((
                        PartialFractionIntegral::QuadraticLinear {
                            denominator: denominator.clone(),
                            power: exponent,
                        },
                        polynomial_multiply(&basis, &[Real::zero(), Real::one()]),
                    ));
                }
            }
        }
    }
    if entries.len() != dimension {
        return Err(CurveError::InvalidBezierPolynomial);
    }
    let mut augmented = vec![vec![Real::zero(); dimension + 1]; dimension];
    for (row, values) in augmented.iter_mut().enumerate() {
        for (column, (_, basis)) in entries.iter().enumerate() {
            values[column] = coefficient(basis, row);
        }
        values[dimension] = coefficient(&remainder, row);
    }
    let Some(solution) = solve_exact_linear_system(augmented, policy)? else {
        return Ok(None);
    };
    let mut integral = integrate_polynomial(&quotient)?;
    for (coefficient, (term, _)) in solution.into_iter().zip(entries) {
        let factor_integral = match term {
            PartialFractionIntegral::Linear { root, power } => {
                integrate_inverse_linear_factor(&root, power, policy)?
            }
            PartialFractionIntegral::QuadraticConstant { denominator, power } => {
                integrate_linear_over_irreducible_quadratic_power(
                    &Real::one(),
                    &Real::zero(),
                    &denominator,
                    power,
                    policy,
                    cache,
                )?
            }
            PartialFractionIntegral::QuadraticLinear { denominator, power } => {
                integrate_linear_over_irreducible_quadratic_power(
                    &Real::zero(),
                    &Real::one(),
                    &denominator,
                    power,
                    policy,
                    cache,
                )?
            }
        };
        let Some(factor_integral) = factor_integral else {
            return Ok(None);
        };
        integral += coefficient * factor_integral;
    }
    Ok(Some(integral))
}

/// Require every coefficient to compare equal to zero under the supplied policy. A failed
/// comparison declines the proof. Factor recognition calls this under strict predicates.
fn polynomial_is_certified_zero(polynomial: &[Real], policy: &CurveContext) -> bool {
    polynomial.iter().all(|coefficient| {
        compare_reals(coefficient, &Real::zero(), policy) == Some(std::cmp::Ordering::Equal)
    })
}

/// Recover the distinct real roots of a cubic with zero Cardano discriminant. Return one
/// triple root or a double and a simple root after undoing the translation. Inconclusive
/// multiplicities yield `None`.
fn repeated_cubic_linear_factors(
    denominator: &[Real],
    policy: &CurveContext,
) -> CurveResult<Option<Vec<(Real, usize)>>> {
    let (p, depressed_q, discriminant) = cubic_cardano_data(denominator)?;
    if compare_reals(&discriminant, &Real::zero(), policy) != Some(std::cmp::Ordering::Equal) {
        return Ok(None);
    }
    let a = &denominator[3];
    let b = &denominator[2];
    let shift = (b.clone() / &(Real::from(3_i8) * a))?;
    match compare_reals(&p, &Real::zero(), policy) {
        Some(std::cmp::Ordering::Equal) => {
            if compare_reals(&depressed_q, &Real::zero(), policy) != Some(std::cmp::Ordering::Equal)
            {
                return Ok(None);
            }
            Ok(Some(vec![(Real::zero() - shift, 3)]))
        }
        Some(_) => {
            let double_root =
                (Real::from(-3_i8) * &depressed_q / &(Real::from(2_i8) * &p))? - &shift;
            let simple_root = (Real::from(3_i8) * &depressed_q / &p)? - &shift;
            Ok(Some(vec![(double_root, 2), (simple_root, 1)]))
        }
        None => Ok(None),
    }
}

/// Integrate `(t−root)^(-power)` for a positive power and a root outside `[0,1]`. Use a
/// log ratio for a simple pole. Reject detected endpoint poles and unresolved positivity
/// of the log argument.
fn integrate_inverse_linear_factor(
    root: &Real,
    power: usize,
    policy: &CurveContext,
) -> CurveResult<Option<Real>> {
    let lower = Real::zero() - root;
    let upper = Real::one() - root;
    if compare_reals(&lower, &Real::zero(), policy) == Some(std::cmp::Ordering::Equal)
        || compare_reals(&upper, &Real::zero(), policy) == Some(std::cmp::Ordering::Equal)
    {
        return Ok(None);
    }
    if power == 1 {
        let ratio = (upper / lower)?;
        if compare_reals(&ratio, &Real::zero(), policy) != Some(std::cmp::Ordering::Greater) {
            return Ok(None);
        }
        return Ok(Some(ratio.ln()?));
    }
    let exponent = 1_i32
        .checked_sub(i32::try_from(power).map_err(|_| CurveError::InvalidBezierPolynomial)?)
        .ok_or(CurveError::InvalidBezierPolynomial)?;
    let integral = ((integer_power(&upper, exponent)? - integer_power(&lower, exponent)?)
        / Real::from(exponent))?;
    Ok(Some(integral))
}

/// Express the linear numerator as `α Q′ + β` for an irreducible quadratic. Combine the
/// log or power difference with the cached reciprocal integral. Require a strictly
/// positive `4ac−b²`.
fn integrate_linear_over_irreducible_quadratic_power(
    constant: &Real,
    linear: &Real,
    denominator: &[Real; 3],
    power: usize,
    policy: &CurveContext,
    cache: &mut RationalQuadraticAreaIntegralCache,
) -> CurveResult<Option<Real>> {
    let delta =
        Real::from(4_i8) * &denominator[2] * &denominator[0] - &denominator[1] * &denominator[1];
    if compare_reals(&delta, &Real::zero(), policy) != Some(std::cmp::Ordering::Greater) {
        return Ok(None);
    }
    let alpha = (linear.clone() / &(Real::from(2_i8) * &denominator[2]))?;
    let beta = constant - &(&alpha * &denominator[1]);
    let q0 = denominator[0].clone();
    let q1 = &denominator[0] + &denominator[1] + &denominator[2];
    let derivative_integral = if power == 1 {
        let ratio = (q1 / q0)?;
        if compare_reals(&ratio, &Real::zero(), policy) != Some(std::cmp::Ordering::Greater) {
            return Ok(None);
        }
        ratio.ln()?
    } else {
        let exponent = 1_i32
            .checked_sub(i32::try_from(power).map_err(|_| CurveError::InvalidBezierPolynomial)?)
            .ok_or(CurveError::InvalidBezierPolynomial)?;
        ((integer_power(&q1, exponent)? - integer_power(&q0, exponent)?) / Real::from(exponent))?
    };
    let Some(inverse_integral) =
        cache.inverse_quadratic_power_integral(denominator, &delta, power, policy)?
    else {
        return Ok(None);
    };
    Ok(Some(alpha * derivative_integral + beta * inverse_integral))
}

/// Deflate each available exact rational root with its multiplicity. Accept the remainder
/// only as a verified quadratic power or pair. The bounded rational-root search can miss
/// factors, so `None` leaves reducibility open. A refused coefficient,
/// factor or rational search table discards the entire decomposition.
fn exact_rational_polynomial_factors(
    polynomial: &[Real],
    policy: &CurveContext,
) -> CurveResult<Option<Vec<ExactPolynomialFactor>>> {
    if polynomial.len() < 2 {
        return Err(CurveError::InvalidBezierPolynomial);
    }
    let mut remaining = require_projection(crate::storage::copy(polynomial))?;
    let mut factors = require_projection(crate::storage::workspace(polynomial.len() - 1))?;
    while remaining.len() > 1 {
        let Some(root) = exact_rational_polynomial_root(&remaining)? else {
            if let Some(factor) = exact_repeated_irreducible_quadratic_factor(&remaining, policy)? {
                factors.push(factor);
                return Ok(Some(factors));
            }
            if let Some(quadratics) = exact_irreducible_quadratic_pair_factors(&remaining, policy)?
            {
                factors.extend(quadratics);
                return Ok(Some(factors));
            }
            return Ok(None);
        };
        let factor = [Real::zero() - &root, Real::one()];
        let mut multiplicity = 0_usize;
        loop {
            let Some((quotient, factor_remainder)) =
                polynomial_division(&remaining, &factor, policy)?
            else {
                return Ok(None);
            };
            if factor_remainder.iter().any(|coefficient| {
                compare_reals(coefficient, &Real::zero(), policy) != Some(std::cmp::Ordering::Equal)
            }) {
                break;
            }
            remaining = quotient;
            multiplicity = multiplicity
                .checked_add(1)
                .ok_or(CurveError::InvalidBezierPolynomial)?;
            if remaining.len() <= 1
                || compare_reals(&Real::eval_poly(&remaining, &root), &Real::zero(), policy)
                    != Some(std::cmp::Ordering::Equal)
            {
                break;
            }
        }
        if multiplicity == 0 {
            return Ok(None);
        }
        factors.push(ExactPolynomialFactor::Linear { root, multiplicity });
    }
    Ok(Some(factors))
}

/// Infer a monic quadratic from the two coefficients below the leading term of a degree
/// `2m` weight. Verify its scaled m-th power coefficientwise and require negative
/// discriminant. Return `None` on insufficient evidence.
fn exact_repeated_irreducible_quadratic_factor(
    polynomial: &[Real],
    policy: &CurveContext,
) -> CurveResult<Option<ExactPolynomialFactor>> {
    let degree = polynomial
        .len()
        .checked_sub(1)
        .ok_or(CurveError::InvalidBezierPolynomial)?;
    if degree < 2 || !degree.is_multiple_of(2) {
        return Ok(None);
    }
    let multiplicity = degree / 2;
    let leading = &polynomial[degree];
    match compare_reals(leading, &Real::zero(), policy) {
        Some(std::cmp::Ordering::Equal) => {
            return Err(CurveError::InvalidBezierPolynomial);
        }
        Some(_) => {}
        None => return Ok(None),
    }
    let multiplicity_real =
        Real::from(i32::try_from(multiplicity).map_err(|_| CurveError::InvalidBezierPolynomial)?);
    let linear = (polynomial[degree - 1].clone() / &(&multiplicity_real * leading))?;
    let normalized_next = (polynomial[degree - 2].clone() / leading)?;
    let pair_count = if multiplicity == 1 {
        Real::zero()
    } else {
        exact_binomial(multiplicity, 2).ok_or(CurveError::InvalidBezierPolynomial)?
    };
    let constant = ((normalized_next - pair_count * &linear * &linear) / &multiplicity_real)?;
    let denominator = [constant, linear, Real::one()];
    let reconstructed = polynomial_scaled(&polynomial_power(&denominator, multiplicity), leading);
    if !polynomial_is_certified_zero(&polynomial_difference(polynomial, &reconstructed), policy) {
        return Ok(None);
    }
    let delta = Real::from(4_i8) * &denominator[0] - &denominator[1] * &denominator[1];
    if compare_reals(&delta, &Real::zero(), policy) != Some(std::cmp::Ordering::Greater) {
        return Ok(None);
    }
    Ok(Some(ExactPolynomialFactor::IrreducibleQuadratic {
        denominator,
        multiplicity,
    }))
}

/// Try rational roots of the monic quartic’s cubic resolvent as sums of the two constant
/// terms. Deflate each rejected candidate only after a zero remainder check. Failure to
/// find a pair yields `None`. A refused rational search table stops
/// the resolvent search before a different candidate can be tried.
fn exact_irreducible_quadratic_pair_factors(
    polynomial: &[Real],
    policy: &CurveContext,
) -> CurveResult<Option<Vec<ExactPolynomialFactor>>> {
    if polynomial.len() != 5 {
        return Ok(None);
    }
    let leading = &polynomial[4];
    match compare_reals(leading, &Real::zero(), policy) {
        Some(std::cmp::Ordering::Equal) => {
            return Err(CurveError::InvalidBezierPolynomial);
        }
        Some(_) => {}
        None => return Ok(None),
    }
    let a = (polynomial[3].clone() / leading)?;
    let b = (polynomial[2].clone() / leading)?;
    let c = (polynomial[1].clone() / leading)?;
    let d = (polynomial[0].clone() / leading)?;
    let normalized = [a, b, c, d];
    let mut resolvent = vec![
        &normalized[3] * &(Real::from(4_i8) * &normalized[1] - &normalized[0] * &normalized[0])
            - &normalized[2] * &normalized[2],
        &normalized[0] * &normalized[2] - Real::from(4_i8) * &normalized[3],
        Real::zero() - &normalized[1],
        Real::one(),
    ];
    while resolvent.len() > 1 {
        let Some(sum) = exact_rational_polynomial_root(&resolvent)? else {
            return Ok(None);
        };
        if let Some(factors) = irreducible_quadratic_pair_from_resolvent_root(
            polynomial,
            leading,
            &normalized,
            &sum,
            policy,
        )? {
            return Ok(Some(factors));
        }
        let factor = [Real::zero() - &sum, Real::one()];
        let Some((quotient, remainder)) = polynomial_division(&resolvent, &factor, policy)? else {
            return Ok(None);
        };
        if !polynomial_is_certified_zero(&remainder, policy) {
            return Ok(None);
        }
        resolvent = quotient;
    }
    Ok(None)
}

/// Recover the differences of the two linear and constant coefficients from a resolvent
/// root. Handle equal linear terms separately. Require both factors to have negative
/// discriminant and their scaled product to recover the original polynomial.
fn irreducible_quadratic_pair_from_resolvent_root(
    polynomial: &[Real],
    leading: &Real,
    normalized: &[Real; 4],
    sum: &Real,
    policy: &CurveContext,
) -> CurveResult<Option<Vec<ExactPolynomialFactor>>> {
    let [a, b, c, d] = normalized;
    let difference_squared = a * a - Real::from(4_i8) * b + Real::from(4_i8) * sum;
    let product = a * sum - Real::from(2_i8) * c;
    let difference = match compare_reals(&difference_squared, &Real::zero(), policy) {
        Some(std::cmp::Ordering::Greater) => difference_squared.sqrt()?,
        Some(std::cmp::Ordering::Equal) => Real::zero(),
        Some(std::cmp::Ordering::Less) | None => return Ok(None),
    };
    let constant_difference = match compare_reals(&difference, &Real::zero(), policy) {
        Some(std::cmp::Ordering::Equal) => {
            if compare_reals(&product, &Real::zero(), policy) != Some(std::cmp::Ordering::Equal) {
                return Ok(None);
            }
            let squared = sum * sum - Real::from(4_i8) * d;
            match compare_reals(&squared, &Real::zero(), policy) {
                Some(std::cmp::Ordering::Greater) => squared.sqrt()?,
                Some(std::cmp::Ordering::Equal) => Real::zero(),
                Some(std::cmp::Ordering::Less) | None => return Ok(None),
            }
        }
        Some(_) => (product / &difference)?,
        None => return Ok(None),
    };
    let two = Real::from(2_i8);
    let first = [
        ((sum + &constant_difference) / &two)?,
        ((a + &difference) / &two)?,
        Real::one(),
    ];
    let second = [
        ((sum - &constant_difference) / &two)?,
        ((a - &difference) / &two)?,
        Real::one(),
    ];
    for denominator in [&first, &second] {
        let delta = Real::from(4_i8) * &denominator[0] - &denominator[1] * &denominator[1];
        if compare_reals(&delta, &Real::zero(), policy) != Some(std::cmp::Ordering::Greater) {
            return Ok(None);
        }
    }
    let reconstructed = polynomial_scaled(&polynomial_multiply(&first, &second), leading);
    if !polynomial_is_certified_zero(&polynomial_difference(polynomial, &reconstructed), policy) {
        return Ok(None);
    }
    Ok(Some(vec![
        ExactPolynomialFactor::IrreducibleQuadratic {
            denominator: first,
            multiplicity: 1,
        },
        ExactPolynomialFactor::IrreducibleQuadratic {
            denominator: second,
            multiplicity: 1,
        },
    ]))
}

/// Divide the cubic by its sole real linear factor and split the numerator into a simple
/// residue and a linear term over the quadratic. Combine two endpoint log ratios with the
/// reciprocal integral. Require the quadratic to be irreducible.
fn integrate_quadratic_over_linear_quadratic_factor(
    numerator: &[Real],
    denominator: &[Real],
    root: &Real,
    policy: &CurveContext,
    cache: &mut RationalQuadraticAreaIntegralCache,
) -> CurveResult<Option<Real>> {
    let quadratic = [
        &denominator[1] + &(&denominator[2] * root) + &(&denominator[3] * root * root),
        &denominator[2] + &(&denominator[3] * root),
        denominator[3].clone(),
    ];
    let quadratic_at_root = Real::eval_poly(&quadratic, root);
    let linear_coefficient = (Real::eval_poly(numerator, root) / quadratic_at_root)?;
    let remainder = polynomial_difference(
        numerator,
        &polynomial_scaled(&quadratic, &linear_coefficient),
    );
    let b = coefficient(&remainder, 2);
    let c = coefficient(&remainder, 1) + &b * root;
    let linear_log = ((Real::one() - root) / (Real::zero() - root))?.ln()?;
    let two_a = Real::from(2_i8) * &quadratic[2];
    let alpha = (b / &two_a)?;
    let beta = &c - &(&alpha * &quadratic[1]);
    let q0 = quadratic[0].clone();
    let q1 = &quadratic[0] + &quadratic[1] + &quadratic[2];
    let quadratic_log = (q1 / q0)?.ln()?;
    let delta = Real::from(4_i8) * &quadratic[2] * &quadratic[0] - &quadratic[1] * &quadratic[1];
    if compare_reals(&delta, &Real::zero(), policy) != Some(std::cmp::Ordering::Greater) {
        return Ok(None);
    }
    let Some(inverse_integral) = cache.inverse_quadratic_integral(&quadratic, &delta, policy)?
    else {
        return Ok(None);
    };
    Ok(Some(
        linear_coefficient * linear_log + alpha * quadratic_log + beta * inverse_integral,
    ))
}

/// Integrate over `(bt+c)^power` for powers two and four. Substitute `u = bt+c` and
/// include the Jacobian in each transformed coefficient. A constant denominator uses
/// direct polynomial integration. Unresolved degree gives `None`.
fn integrate_polynomial_over_linear_power(
    numerator: &[Real],
    b: &Real,
    c: &Real,
    power: usize,
    policy: &CurveContext,
) -> CurveResult<Option<Real>> {
    match compare_reals(b, &Real::zero(), policy) {
        Some(std::cmp::Ordering::Equal) => {
            let denominator = integer_power(c, i32::try_from(power).unwrap())?;
            return match integrate_polynomial(numerator)? / denominator {
                Ok(value) => Ok(Some(value)),
                Err(_) => Ok(None),
            };
        }
        Some(_) => {}
        None => return Ok(None),
    }
    let mut transformed = vec![Real::zero(); numerator.len()];
    for (degree, source) in numerator.iter().enumerate() {
        for (target_degree, target) in transformed.iter_mut().enumerate().take(degree + 1) {
            let binomial =
                exact_binomial(degree, target_degree).ok_or(CurveError::InvalidBezierPolynomial)?;
            let c_power = integer_power(
                &(Real::zero() - c),
                i32::try_from(degree - target_degree)
                    .map_err(|_| CurveError::InvalidBezierPolynomial)?,
            )?;
            let b_power = integer_power(
                b,
                i32::try_from(degree + 1).map_err(|_| CurveError::InvalidBezierPolynomial)?,
            )?;
            *target = &*target + &((source * binomial * c_power) / b_power)?;
        }
    }
    integrate_laurent_polynomial(
        &transformed,
        c,
        &(b + c),
        -i32::try_from(power).map_err(|_| CurveError::InvalidBezierPolynomial)?,
    )
}

/// Shift the numerator by the double root r of `a(t−r)²`, integrate with exponent offset
/// `−2 power` and divide by `a^power`. Detected endpoint poles or failed reduction yield
/// `None`.
fn integrate_polynomial_over_repeated_quadratic_power(
    numerator: &[Real],
    a: &Real,
    b: &Real,
    power: usize,
    policy: &CurveContext,
) -> CurveResult<Option<Real>> {
    let r = match (Real::zero() - b) / &(Real::from(2_i8) * a) {
        Ok(value) => value,
        Err(_) => return Ok(None),
    };
    let lower = Real::zero() - &r;
    let upper = Real::one() - &r;
    if compare_reals(&lower, &Real::zero(), policy) == Some(std::cmp::Ordering::Equal)
        || compare_reals(&upper, &Real::zero(), policy) == Some(std::cmp::Ordering::Equal)
    {
        return Ok(None);
    }
    let mut shifted = vec![Real::zero(); numerator.len()];
    for (degree, source) in numerator.iter().enumerate() {
        for (target_degree, target) in shifted.iter_mut().enumerate().take(degree + 1) {
            let binomial =
                exact_binomial(degree, target_degree).ok_or(CurveError::InvalidBezierPolynomial)?;
            let shift_power = integer_power(
                &r,
                i32::try_from(degree - target_degree)
                    .map_err(|_| CurveError::InvalidBezierPolynomial)?,
            )?;
            *target = &*target + &(source * binomial * shift_power);
        }
    }
    let exponent_offset = i32::try_from(power)
        .map_err(|_| CurveError::InvalidBezierPolynomial)?
        .checked_mul(-2)
        .ok_or(CurveError::InvalidBezierPolynomial)?;
    let Some(integral) = integrate_laurent_polynomial(&shifted, &lower, &upper, exponent_offset)?
    else {
        return Ok(None);
    };
    match integral
        / integer_power(
            a,
            i32::try_from(power).map_err(|_| CurveError::InvalidBezierPolynomial)?,
        )? {
        Ok(value) => Ok(Some(value)),
        Err(_) => Ok(None),
    }
}

/// Integrate a Laurent polynomial between ordered traversal endpoints on one pole-free
/// branch. Entry k has exponent `k + exponent_offset`. The inverse term uses the log of
/// the endpoint ratio. Invalid log arguments yield `None`.
fn integrate_laurent_polynomial(
    coefficients: &[Real],
    lower: &Real,
    upper: &Real,
    exponent_offset: i32,
) -> CurveResult<Option<Real>> {
    let mut total = Real::zero();
    for (degree, coefficient) in coefficients.iter().enumerate() {
        let exponent = i32::try_from(degree).map_err(|_| CurveError::InvalidBezierPolynomial)?
            + exponent_offset;
        let contribution = if exponent == -1 {
            match (upper.clone() / lower).and_then(Real::ln) {
                Ok(log_ratio) => coefficient * log_ratio,
                Err(_) => return Ok(None),
            }
        } else {
            let primitive_exponent = exponent + 1;
            let upper_power = integer_power(upper, primitive_exponent)?;
            let lower_power = integer_power(lower, primitive_exponent)?;
            match coefficient * (upper_power - lower_power) / Real::from(primitive_exponent) {
                Ok(value) => value,
                Err(_) => return Ok(None),
            }
        };
        total += contribution;
    }
    Ok(Some(total))
}

/// Solve a square system stored with one appended right-hand side by Gauss–Jordan
/// elimination. Use the first proved nonzero pivot in each column. Stop on an undecided
/// pivot, singular column or failed normalization and return `None`.
fn solve_exact_linear_system(
    mut augmented: Vec<Vec<Real>>,
    policy: &CurveContext,
) -> CurveResult<Option<Vec<Real>>> {
    let dimension = augmented.len();
    for column in 0..dimension {
        let mut pivot = None;
        for (row, values) in augmented.iter().enumerate().skip(column) {
            match compare_reals(&values[column], &Real::zero(), policy) {
                Some(std::cmp::Ordering::Equal) => {}
                Some(_) => {
                    pivot = Some(row);
                    break;
                }
                None => return Ok(None),
            }
        }
        let Some(pivot) = pivot else {
            return Ok(None);
        };
        augmented.swap(column, pivot);
        let pivot_value = augmented[column][column].clone();
        for entry in &mut augmented[column][column..=dimension] {
            *entry = match entry.clone() / &pivot_value {
                Ok(value) => value,
                Err(_) => return Ok(None),
            };
        }
        let pivot_row = augmented[column].clone();
        for (row, values) in augmented.iter_mut().enumerate() {
            if row == column {
                continue;
            }
            let factor = values[column].clone();
            for entry_column in column..=dimension {
                values[entry_column] =
                    &values[entry_column] - &(&factor * &pivot_row[entry_column]);
            }
        }
    }
    Ok(Some(
        augmented
            .into_iter()
            .map(|values| values[dimension].clone())
            .collect(),
    ))
}

/// Scale each coefficient of an ascending power polynomial, preserving the full stored
/// length even for a zero scale.
fn polynomial_scaled(coefficients: &[Real], scale: &Real) -> Vec<Real> {
    coefficients
        .iter()
        .map(|coefficient| coefficient * scale)
        .collect()
}

/// Subtract ascending powers with implicit zero padding to the longer input length. Keep
/// trailing zeros for coefficient matching.
fn polynomial_difference(first: &[Real], second: &[Real]) -> Vec<Real> {
    (0..first.len().max(second.len()))
        .map(|degree| coefficient(first, degree) - coefficient(second, degree))
        .collect()
}

/// Return ascending quotient and remainder by long division. The divisor must have a
/// nonzero last coefficient. Empty or zero-leading divisors are invalid. An unresolved
/// leading sign or failed division gives `None`.
fn polynomial_division(
    numerator: &[Real],
    divisor: &[Real],
    policy: &CurveContext,
) -> CurveResult<Option<(Vec<Real>, Vec<Real>)>> {
    let Some(leading) = divisor.last() else {
        return Err(CurveError::InvalidBezierPolynomial);
    };
    match compare_reals(leading, &Real::zero(), policy) {
        Some(std::cmp::Ordering::Equal) => {
            return Err(CurveError::InvalidBezierPolynomial);
        }
        Some(_) => {}
        None => return Ok(None),
    }
    if numerator.len() < divisor.len() {
        return Ok(Some((Vec::new(), numerator.to_vec())));
    }
    let divisor_degree = divisor.len() - 1;
    let mut remainder = numerator.to_vec();
    let mut quotient = vec![Real::zero(); numerator.len() - divisor_degree];
    for degree in (divisor_degree..remainder.len()).rev() {
        let factor = match remainder[degree].clone() / leading {
            Ok(value) => value,
            Err(_) => return Ok(None),
        };
        let quotient_degree = degree - divisor_degree;
        quotient[quotient_degree] = factor.clone();
        for (divisor_degree, divisor_coefficient) in divisor.iter().enumerate() {
            let target_degree = quotient_degree + divisor_degree;
            remainder[target_degree] = &remainder[target_degree] - &(&factor * divisor_coefficient);
        }
    }
    remainder.truncate(divisor_degree);
    Ok(Some((quotient, remainder)))
}

/// Evaluate the linear numerator in a rational primitive at a chosen endpoint.
fn evaluate_linear(constant: &Real, linear: &Real, parameter: &Real) -> Real {
    constant + linear * parameter
}

/// Form an integer power by repeated multiplication and invert once for negative
/// exponents. Exponent zero returns one. Failed inversion propagates.
fn integer_power(base: &Real, exponent: i32) -> CurveResult<Real> {
    let magnitude = exponent.unsigned_abs();
    let mut value = Real::one();
    for _ in 0..magnitude {
        value *= base;
    }
    if exponent < 0 {
        (Real::one() / value).map_err(CurveError::from)
    } else {
        Ok(value)
    }
}

/// Integrate `1/(at²+bt+c)` over a pole-free unit domain given `delta = 4ac−b²`.
/// Positive, negative and zero values select arctangent, log ratio and rational
/// primitives respectively. An unknown sign or unavailable endpoint expression yields
/// `None`.
fn integrate_inverse_quadratic(
    a: &Real,
    b: &Real,
    delta: &Real,
    policy: &CurveContext,
) -> CurveResult<Option<Real>> {
    match compare_reals(delta, &Real::zero(), policy) {
        Some(std::cmp::Ordering::Greater) => {
            let sqrt_delta = match delta.clone().sqrt() {
                Ok(value) => value,
                Err(_) => return Ok(None),
            };
            let upper = match ((Real::from(2_i8) * a + b) / &sqrt_delta).and_then(Real::atan) {
                Ok(value) => value,
                Err(_) => return Ok(None),
            };
            let lower = match (b.clone() / &sqrt_delta).and_then(Real::atan) {
                Ok(value) => value,
                Err(_) => return Ok(None),
            };
            Ok(Some((Real::from(2_i8) * (upper - lower) / sqrt_delta)?))
        }
        Some(std::cmp::Ordering::Less) => {
            let discriminant = Real::zero() - delta;
            let sqrt_discriminant = match discriminant.sqrt() {
                Ok(value) => value,
                Err(_) => return Ok(None),
            };
            let ratio_at = |t: Real| -> CurveResult<Option<Real>> {
                let u = Real::from(2_i8) * a * &t + b;
                let numerator = &u - &sqrt_discriminant;
                let denominator = &u + &sqrt_discriminant;
                match numerator / denominator {
                    Ok(value) => Ok(Some(value)),
                    Err(_) => Ok(None),
                }
            };
            let Some(upper_ratio) = ratio_at(Real::one())? else {
                return Ok(None);
            };
            let Some(lower_ratio) = ratio_at(Real::zero())? else {
                return Ok(None);
            };
            let log_ratio = match (upper_ratio / lower_ratio).and_then(Real::ln) {
                Ok(value) => value,
                Err(_) => return Ok(None),
            };
            Ok(Some((log_ratio / sqrt_discriminant)?))
        }
        Some(std::cmp::Ordering::Equal) => {
            let upper = match Real::from(-2_i8) / &(Real::from(2_i8) * a + b) {
                Ok(value) => value,
                Err(_) => return Ok(None),
            };
            let lower = match Real::from(-2_i8) / b {
                Ok(value) => value,
                Err(_) => return Ok(None),
            };
            Ok(Some(upper - lower))
        }
        None => Ok(None),
    }
}

/// Evaluate `(ut+v)/(at²+bt+c)` at an integration limit and propagate division errors.
fn rational_linear_over_quadratic_at(
    u: &Real,
    v: &Real,
    a: &Real,
    b: &Real,
    c: &Real,
    t: &Real,
) -> CurveResult<Real> {
    let numerator = u * t + v;
    let denominator = a * t * t + b * t + c;
    (numerator / denominator).map_err(CurveError::from)
}

/// Read a power coefficient, supplying zero beyond the stored degree for basis matching.
fn coefficient(coefficients: &[Real], degree: usize) -> Real {
    coefficients.get(degree).cloned().unwrap_or_else(Real::zero)
}

/// Integrate the difference of two ascending power polynomials over `[0,1]` directly,
/// treating absent high powers as zero.
fn integrate_polynomial_difference(first: &[Real], second: &[Real]) -> CurveResult<Real> {
    let mut integral = Real::zero();
    for degree in 0..first.len().max(second.len()) {
        let value = first.get(degree).cloned().unwrap_or_else(Real::zero)
            - second.get(degree).cloned().unwrap_or_else(Real::zero);
        integral = &integral + (value / positive_degree_denominator(degree)?)?;
    }
    Ok(integral)
}

/// Sum `c[k]/(k+1)` for the unit integral of an ascending power polynomial. The empty sum
/// contributes zero.
fn integrate_polynomial(coefficients: &[Real]) -> CurveResult<Real> {
    let mut integral = Real::zero();
    for (degree, coefficient) in coefficients.iter().enumerate() {
        integral = &integral + (coefficient.clone() / positive_degree_denominator(degree)?)?;
    }
    Ok(integral)
}

/// Convert a zero-based exponent to the positive divisor of its primitive. Overflow or a
/// divisor outside i32 gives `InvalidBezierPolynomial`.
fn positive_degree_denominator(zero_based_degree: usize) -> CurveResult<Real> {
    let denominator = zero_based_degree
        .checked_add(1)
        .ok_or(CurveError::InvalidBezierPolynomial)?;
    let denominator =
        i32::try_from(denominator).map_err(|_| CurveError::InvalidBezierPolynomial)?;
    Ok(Real::from(denominator))
}

/// Convert a nonempty control row to ascending powers without trimming.
/// Accumulate directly into checked output storage through degree 22.
/// Larger degrees require a separate row for exact forward differences.
fn bernstein_to_power(
    values: impl IntoIterator<Item = Real, IntoIter: ExactSizeIterator>,
) -> CurveResult<Vec<Real>> {
    let values = values.into_iter();
    let Some(degree) = values.len().checked_sub(1) else {
        return Err(CurveError::InvalidBezierRange);
    };
    // The largest multiplier is a balanced trinomial coefficient. At degree 22
    // it is 1,097,450,640, and at degree 23 it reaches 3,155,170,590. Keep the
    // existing expression order for every net the signed-i32 path admitted.
    if degree >= 23 {
        let mut row = require_projection(crate::storage::workspace(values.len()))?;
        row.extend(values);
        return crate::bezier_parameter::bernstein_to_power_coefficients(row);
    }
    let mut coeffs = require_projection(crate::storage::workspace(values.len()))?;
    coeffs.resize(values.len(), Real::zero());
    for (i, value) in values.enumerate() {
        for (k, coefficient) in coeffs.iter_mut().enumerate().take(degree + 1).skip(i) {
            let magnitude = binomial(degree, i)?
                .checked_mul(binomial(degree - i, k - i)?)
                .ok_or(CurveError::InvalidBezierPolynomial)?;
            let magnitude =
                i32::try_from(magnitude).map_err(|_| CurveError::InvalidBezierPolynomial)?;
            let signed = if (k - i) % 2 == 0 {
                magnitude
            } else {
                magnitude
                    .checked_neg()
                    .ok_or(CurveError::InvalidBezierPolynomial)?
            };
            *coefficient = &*coefficient + (&value * &Real::from(signed));
        }
    }
    Ok(coeffs)
}

/// Differentiate ascending powers, dropping the constant term. A constant or empty input
/// gives an empty derivative. Exponents must fit i32. A refused row yields no prefix.
fn derivative_coefficients(coefficients: &[Real]) -> CurveResult<Vec<Real>> {
    let terms = coefficients
        .iter()
        .enumerate()
        .skip(1)
        .map(|(degree, coefficient)| {
            let degree = i32::try_from(degree).map_err(|_| CurveError::InvalidBezierPolynomial)?;
            Ok::<_, CurveError>(coefficient * &Real::from(degree))
        });
    require_projection(crate::storage::collect_exact(terms)?)
}

/// Return the binomial weight in the native index range, with zero outside the row.
/// A weight too large for this representation yields the moment path's polynomial error.
fn binomial(n: usize, k: usize) -> CurveResult<usize> {
    if k > n {
        return Ok(0);
    }

    checked_binomial(n, k)
        .and_then(|value| usize::try_from(value).ok())
        .ok_or(CurveError::InvalidBezierPolynomial)
}

/// Check closed polynomial formulas and symbolic rational moments against splits and
/// independent integrals.
#[cfg(test)]
mod tests {
    use super::*;

    use crate::test_support::point;

    /// Allow the approximate terminal when comparing independently reduced expressions.
    /// Equality here carries no strict proof.
    fn assert_approximate_equality(actual: &Real, expected: &Real) {
        let ordering = compare_reals(actual, expected, &CurveContext::APPROXIMATE_512);
        assert_eq!(ordering, Some(std::cmp::Ordering::Equal));
    }

    /// Require strict agreement with signed area and an exact midpoint split. Compare the
    /// sum of symbolic moments under the approximate policy.
    fn assert_rational_moment_split_agreement(
        curve: &RationalBezier2,
    ) -> (BezierAreaMoments2, BezierAreaMoments2) {
        let whole = curve
            .area_moments_contribution()
            .unwrap()
            .expect("the rational moments have an exact symbolic reduction");
        let signed_area = curve
            .signed_area_contribution()
            .unwrap()
            .expect("the rational signed area has an exact symbolic reduction");
        assert_eq!(
            compare_reals(&signed_area, whole.signed_area(), &CurveContext::STRICT),
            Some(std::cmp::Ordering::Equal)
        );
        let Classification::Decided((left, right)) = curve
            .split_at_exact_with_policy(&(r!(1 / 2)), &CurveContext::STRICT)
            .unwrap()
        else {
            panic!("represented midpoint split is exact");
        };
        let parts = left
            .area_moments_contribution()
            .unwrap()
            .expect("left rational moment is exact")
            .plus(
                &right
                    .area_moments_contribution()
                    .unwrap()
                    .expect("right rational moment is exact"),
            );
        for (actual, expected) in [
            (parts.signed_area(), whole.signed_area()),
            (parts.x_moment(), whole.x_moment()),
            (parts.y_moment(), whole.y_moment()),
        ] {
            // Integration and subdivision produce distinct symbolic forms.
            // This assertion explicitly permits Hyperlimit's terminal
            // approximate-512 equality; topology above remains strict.
            assert_approximate_equality(actual, expected);
        }
        (whole, parts)
    }

    /// Weights 2ⁱ give the polynomial net with parameter `2t/(1+t)`.
    /// Independent integration of Bernstein products supplies the expected
    /// rational triple. Check both the whole span and the sum after subdivision.
    fn assert_polynomial_image_moments(curve: &RationalBezier2, expected: [Real; 3]) {
        let (whole, parts) = assert_rational_moment_split_agreement(curve);
        let [signed_area, x_moment, y_moment] = expected;
        let expected = BezierAreaMoments2 {
            signed_area,
            x_moment,
            y_moment,
        };
        assert_eq!(whole, expected);
        assert_eq!(parts, expected);
    }

    /// Neither cubic has a rational root. Their Cardano discriminants have
    /// opposite signs and both increase from 1 to 3 on the unit interval.
    /// Integrating W′/W gives ln(3) in the radical and trigonometric branches.
    #[test]
    fn irreducible_cubic_log_derivatives_match_endpoint_ratio() {
        let policy = &CurveContext::STRICT;
        let expected = r!(3).ln().unwrap();
        for (weight, derivative, sign) in [
            (
                [r!(1), r!(1), r!(0), r!(1)],
                [r!(1), r!(0), r!(3)],
                std::cmp::Ordering::Greater,
            ),
            (
                [r!(1), r!(3), r!(0), r!(-1)],
                [r!(3), r!(0), r!(-3)],
                std::cmp::Ordering::Less,
            ),
        ] {
            assert!(
                exact_rational_polynomial_factors(&weight, policy)
                    .unwrap()
                    .is_none()
            );
            assert_eq!(
                compare_reals(
                    &cubic_cardano_data(&weight).unwrap().2,
                    &Real::zero(),
                    policy
                ),
                Some(sign)
            );
            let actual = integrate_quadratic_over_cubic(
                &derivative,
                &weight,
                policy,
                &mut RationalQuadraticAreaIntegralCache::default(),
            )
            .unwrap()
            .expect("the square-free cubic has no unit pole");
            assert_approximate_equality(&actual, &expected);
        }
    }

    /// The common weight is an angle-addition identity equal to zero. Affine controls
    /// alone cannot justify cancelling it, even when the surrounding policy is provisional.
    #[test]
    fn uniform_weight_measurements_require_a_nonzero_denominator() {
        let zero = crate::test_support::terminally_unresolved_zero();
        let [a, b, c] = [point(1, 0), point(1, 2), point(3, 1)];
        let quadratic = RationalQuadraticBezier2::try_new(
            a.clone(),
            b.clone(),
            c.clone(),
            zero.clone(),
            zero.clone(),
            zero.clone(),
        )
        .unwrap();
        let general = RationalBezier2::try_new(vec![a, b, c], vec![zero; 3]).unwrap();
        for policy in [
            crate::PredicatePolicy::STRICT,
            crate::PredicatePolicy::APPROXIMATE_512,
        ] {
            let outcome = crate::evaluate_under(policy, || {
                (
                    quadratic.signed_area_contribution(),
                    quadratic.area_moments_contribution(),
                    general.signed_area_contribution(),
                    general.area_moments_contribution(),
                )
            });
            assert_eq!(
                outcome.certified(),
                Some((Ok(None), Ok(None), Ok(None), Ok(None)))
            );
        }
    }

    /// For (t,tⁿ) the three Green integrands reduce to monomials. Check the first
    /// overflowing signed Bernstein multiplier and a degree beyond u64 binomials.
    #[test]
    fn monomial_moments_survive_large_bernstein_coefficients() {
        use crate::test_support::ratio;
        for n in [23, 72] {
            let controls = (0..=n)
                .map(|i| Point2::new(ratio(i, n), Real::from(i32::from(i == n))))
                .collect();
            let curve =
                RationalBezier2::try_new(controls, vec![Real::one(); n as usize + 1]).unwrap();
            let expected = BezierAreaMoments2 {
                signed_area: ratio(n - 1, 2 * (n + 1)),
                x_moment: ratio(n, 2 * (n + 2)),
                y_moment: ratio(-1, 2 * (2 * n + 1)),
            };
            assert_eq!(
                curve.signed_area_contribution(),
                Ok(Some(expected.signed_area.clone()))
            );
            assert_eq!(curve.area_moments_contribution(), Ok(Some(expected)));
        }
    }

    /// The two degree-14 nets have W proportional to 1+t or (1+t)². Both trace
    /// the segment (0,1) to (1,1). Shifting the moment numerator needs binomial
    /// coefficients beyond i32 even though the source net fits.
    #[test]
    fn line_moments_survive_large_laurent_shift_coefficients() {
        let n = 14;
        for squared in [false, true] {
            let mut controls = vec![point(0, 1); n as usize];
            controls.push(point(1, 1));
            let weights = (0..=n)
                .map(|i| {
                    Real::from(if squared {
                        n * (n - 1) + 2 * i * (n - 1) + i * (i - 1)
                    } else {
                        n + i
                    })
                })
                .collect();
            let curve = RationalBezier2::try_new(controls, weights).unwrap();
            let expected = BezierAreaMoments2 {
                signed_area: -r!(1 / 2),
                x_moment: Real::zero(),
                y_moment: -r!(1 / 2),
            };
            assert_eq!(
                curve.signed_area_contribution(),
                Ok(Some(expected.signed_area.clone()))
            );
            assert_eq!(curve.area_moments_contribution(), Ok(Some(expected)));
        }
    }

    /// An exhausted callback must not return a certified prefix, even at an
    /// endpoint. A fresh evaluation still recovers the complete contribution.
    #[test]
    fn prefix_moments_preserve_work_refusal_and_retry() {
        let quadratic = QuadraticBezier2::new(point(1, 0), point(1, 1), point(0, 1));
        let cubic = CubicBezier2::new(point(1, 0), point(2, 0), point(2, 1), point(0, 1));
        crate::test_support::after_denial(|| {
            for result in [
                quadratic.prefix_signed_area_contribution(Real::one()),
                cubic.prefix_signed_area_contribution(Real::one()),
                quadratic
                    .prefix_area_moments_contribution(Real::one())
                    .map(|m| m.signed_area),
                cubic
                    .prefix_area_moments_contribution(Real::one())
                    .map(|m| m.signed_area),
            ] {
                assert!(
                    matches!(result, Err(crate::ExactCurveError::Blocked(blocker))
                    if blocker.reason() == UncertaintyReason::BudgetExhausted)
                );
            }
        });
        assert_eq!(
            quadratic
                .prefix_area_moments_contribution(Real::one())
                .unwrap(),
            quadratic.area_moments_contribution().unwrap()
        );
        assert_eq!(
            cubic.prefix_area_moments_contribution(Real::one()).unwrap(),
            cubic.area_moments_contribution().unwrap()
        );
    }

    /// A failed scope cannot publish even a cached or uniform-weight result.
    /// Reuse the same curves outside the scope to check recovery.
    #[test]
    fn full_measurements_preserve_work_refusal_and_retry() {
        let [a, b, c] = [point(1, 0), point(1, 1), point(0, 1)];
        let quadratic = QuadraticBezier2::new(a.clone(), b.clone(), c.clone());
        let conic =
            RationalQuadraticBezier2::try_new(a.clone(), b.clone(), c.clone(), r!(1), r!(2), r!(1))
                .unwrap();
        let general =
            RationalBezier2::try_new(vec![a.clone(), b, c.clone()], vec![r!(-2); 3]).unwrap();
        let moments = conic.area_moments_contribution().unwrap().unwrap();
        let expected = quadratic.area_moments_contribution().unwrap();
        crate::test_support::after_denial(|| {
            let denied = CurveError::UncertainFiniteCurveProjection {
                reason: UncertaintyReason::BudgetExhausted,
            };
            assert_eq!(
                BezierAreaMoments2::line_contribution(&a, &c),
                Err(denied.clone())
            );
            assert_eq!(quadratic.signed_area_contribution(), Err(denied.clone()));
            assert_eq!(quadratic.area_moments_contribution(), Err(denied.clone()));
            assert_eq!(conic.signed_area_contribution(), Err(denied.clone()));
            assert_eq!(conic.area_moments_contribution(), Err(denied.clone()));
            assert_eq!(general.signed_area_contribution(), Err(denied.clone()));
            assert_eq!(general.area_moments_contribution(), Err(denied));
        });
        assert_eq!(conic.area_moments_contribution(), Ok(Some(moments)));
        assert_eq!(general.area_moments_contribution(), Ok(Some(expected)));
    }

    /// An empty net has no prefix to integrate, including at the lower endpoint.
    #[test]
    fn moment_subdivision_rejects_empty_controls() {
        assert_eq!(
            subdivide_controls_at(&[], Real::zero()),
            Err(CurveError::InvalidBezierRange)
        );
    }

    /// Reject an absent control net before forming either derivative.
    #[test]
    fn area_moments_reject_empty_controls() {
        let controls = Vec::<&Point2>::new();
        assert_eq!(
            area_moments_for_controls(&controls),
            Err(CurveError::InvalidBezierRange)
        );
    }

    /// Convert the final quartic Bernstein basis function to t⁴. Native binomial
    /// weights retain every fitting quotient and reject an oversized result.
    #[test]
    fn bernstein_to_power_handles_supported_higher_degree() {
        let coefficients = bernstein_to_power(vec![
            Real::zero(),
            Real::zero(),
            Real::zero(),
            Real::zero(),
            Real::one(),
        ])
        .unwrap();

        assert_eq!(
            coefficients,
            vec![
                Real::zero(),
                Real::zero(),
                Real::zero(),
                Real::zero(),
                Real::one()
            ]
        );
        assert_eq!(binomial(4, 2), Ok(6));
        assert_eq!(binomial(4, 5), Ok(0));
        assert_eq!(binomial(34, 17), Ok(2_333_606_220));
        assert_eq!(binomial(usize::MAX, 1), Ok(usize::MAX));
        assert_eq!(binomial(100, 50), Err(CurveError::InvalidBezierPolynomial));
    }

    /// A single control defines a constant path with zero signed area and zero first
    /// moments.
    #[test]
    fn area_moments_accept_constant_control() {
        let control = point(3, 5);
        let controls = vec![&control];
        assert_eq!(
            area_moments_for_controls(&controls).unwrap(),
            BezierAreaMoments2::zero()
        );
    }

    /// Cross-check the quadratic and cubic determinant formulas against integration in
    /// the power basis on asymmetric integer controls.
    #[test]
    fn specialized_signed_area_matches_full_moment_evaluation() {
        let quadratic = [point(-2, 3), point(5, 11), point(13, -7)];
        let cubic = [point(-2, 3), point(5, 11), point(13, -7), point(17, 2)];

        for controls in [&quadratic[..], &cubic[..]] {
            let controls = controls.iter().collect::<Vec<_>>();
            assert_eq!(
                signed_area_for_controls(&controls).unwrap(),
                area_moments_for_controls(&controls).unwrap().signed_area
            );
        }
    }

    /// Check equal-weight cancellation, strict area agreement for a linear weight and
    /// explicit unavailability for a quartic outside the supported reduction.
    #[test]
    fn general_rational_bezier_uses_exact_polynomial_and_low_degree_weight_moments() {
        let controls = vec![point(-2, 3), point(5, 11), point(13, -7), point(17, 2)];
        let polynomial = CubicBezier2::new(
            controls[0].clone(),
            controls[1].clone(),
            controls[2].clone(),
            controls[3].clone(),
        );
        let rational = RationalBezier2::try_new(controls.clone(), vec![Real::from(3_i8); 4])
            .expect("uniform nonzero weights are valid");
        assert_eq!(
            rational.signed_area_contribution().unwrap(),
            Some(polynomial.signed_area_contribution().unwrap())
        );

        let nonuniform = RationalBezier2::try_new(
            controls.clone(),
            vec![Real::one(), 2.into(), 3.into(), 4.into()],
        )
        .expect("positive nonuniform weights are valid");
        let signed_area = nonuniform
            .signed_area_contribution()
            .unwrap()
            .expect("linear weight denominator is symbolically integrable");
        let moments = nonuniform
            .area_moments_contribution()
            .unwrap()
            .expect("linear weight denominator first moments are symbolically integrable");
        assert_eq!(
            compare_reals(&signed_area, moments.signed_area(), &CurveContext::STRICT),
            Some(std::cmp::Ordering::Equal)
        );

        let quartic_weight = RationalBezier2::try_new(
            vec![
                controls[0].clone(),
                controls[1].clone(),
                controls[2].clone(),
                controls[3].clone(),
                point(19, -3),
            ],
            vec![Real::one(), 2.into(), 3.into(), 5.into(), 10.into()],
        )
        .expect("positive quartic weight function is valid");
        assert_eq!(quartic_weight.signed_area_contribution().unwrap(), None);
        assert_eq!(quartic_weight.area_moments_contribution().unwrap(), None);
    }

    /// Recover the multiplicity of the sole root of (1+t)¹². Neither
    /// policy may try a quadratic decomposition on a refused root table.
    #[test]
    fn bilinear_storage_weight_factor_retry() {
        use crate::bezier_offset::refuse_matching_row;
        let weight = [1, 12, 66, 220, 495, 792, 924, 792, 495, 220, 66, 12, 1].map(Real::from);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let factor = || exact_rational_polynomial_factors(&weight, &policy);
            assert!(matches!(
                refuse_matching_row::<hyperreal::Rational, _>(13, 0, factor),
                Err(CurveError::StorageUnavailable)
            ));
            let factors = factor().unwrap().unwrap();
            assert!(
                matches!(factors.as_slice(), [ExactPolynomialFactor::Linear {root, multiplicity:12}] if *root == Real::from(-1))
            );
        }
    }

    /// Use the rational root −1 and irreducible factor `t²+1` of the cubic weight.
    /// Compare the midpoint pieces under the approximate policy.
    #[test]
    fn cubic_weight_moments_with_one_real_root_agree_after_midpoint_split() {
        assert_eq!(
            exact_rational_polynomial_root(&[Real::one(), Real::one(), Real::one(), Real::one(),])
                .unwrap(),
            Some(Real::from(-1_i8))
        );
        let one_third = r!(1 / 3);
        let curve = RationalBezier2::try_new(
            vec![point(4, 0), point(6, 0), point(6, 2), point(4, 2)],
            vec![
                Real::one(),
                Real::one() + &one_third,
                Real::from(2_i8),
                Real::from(4_i8),
            ],
        )
        .unwrap();
        assert_rational_moment_split_agreement(&curve);
    }

    /// Use the split weight `(t+1)(t+2)(t+3)`. All roots lie outside the span. Compare
    /// the midpoint pieces under the approximate policy.
    #[test]
    fn cubic_weight_moments_with_three_real_roots_agree_after_midpoint_split() {
        let one_third = r!(1 / 3);
        let curve = RationalBezier2::try_new(
            vec![point(4, 0), point(6, 0), point(6, 2), point(4, 2)],
            vec![
                Real::from(6_i8),
                Real::from(9_i8) + &(Real::from(2_i8) * &one_third),
                Real::from(15_i8) + &one_third,
                Real::from(24_i8),
            ],
        )
        .unwrap();
        assert_rational_moment_split_agreement(&curve);
    }

    /// Exercise the double root of `(1+t)²(2+t)` and compare the two-piece sum under the
    /// approximate policy.
    #[test]
    fn repeated_root_cubic_weight_moments_agree_after_midpoint_split() {
        let one_third = r!(1 / 3);
        let curve = RationalBezier2::try_new(
            vec![point(4, 0), point(6, 0), point(6, 2), point(4, 2)],
            vec![
                Real::from(2_i8),
                Real::from(3_i8) + &(Real::from(2_i8) * &one_third),
                Real::from(6_i8) + &(Real::from(2_i8) * &one_third),
                Real::from(12_i8),
            ],
        )
        .unwrap();

        assert_rational_moment_split_agreement(&curve);
    }

    /// The weights give `(1+t)³`. Verify the exact rational integrals using the
    /// polynomial image under `u = 2t/(1+t)`.
    #[test]
    fn triple_root_cubic_weight_moments_are_exactly_additive() {
        let curve = RationalBezier2::try_new(
            vec![point(4, 0), point(6, 0), point(6, 2), point(4, 2)],
            vec![
                Real::one(),
                Real::from(2_i8),
                Real::from(4_i8),
                Real::from(8_i8),
            ],
        )
        .unwrap();

        assert_polynomial_image_moments(&curve, [r!(32 / 5), r!(190 / 7), r!(12 / 5)]);
    }

    /// The quartic weight has a single root of multiplicity four. Check the exact
    /// integrals of the regular polynomial reparameterization.
    #[test]
    fn fully_split_quartic_weight_moments_are_exactly_additive() {
        let curve = RationalBezier2::try_new(
            vec![
                point(4, 0),
                point(6, 0),
                point(6, 1),
                point(6, 2),
                point(4, 2),
            ],
            vec![
                Real::one(),
                Real::from(2_i8),
                Real::from(4_i8),
                Real::from(8_i8),
                Real::from(16_i8),
            ],
        )
        .unwrap();

        assert_polynomial_image_moments(&curve, [r!(48 / 7), r!(34184 / 1155), r!(20 / 7)]);
    }

    /// Check a degree-nine denominator with one root of multiplicity nine. Compare the
    /// full span and its two halves with independent rational expectations.
    #[test]
    fn degree_nine_split_weight_moments_are_exactly_additive() {
        let curve = RationalBezier2::try_new(
            vec![
                point(4, 0),
                point(5, 0),
                point(6, 0),
                point(6, 1),
                point(6, 2),
                point(5, 3),
                point(4, 3),
                point(3, 2),
                point(3, 1),
                point(4, 0),
            ],
            vec![
                Real::one(),
                Real::from(2_i16),
                Real::from(4_i16),
                Real::from(8_i16),
                Real::from(16_i16),
                Real::from(32_i16),
                Real::from(64_i16),
                Real::from(128_i16),
                Real::from(256_i16),
                Real::from(512_i16),
            ],
        )
        .unwrap();

        assert_polynomial_image_moments(
            &curve,
            [
                r!(11637 / 2860),
                r!(1948814937 / 106234700),
                r!(122215851 / 26558675),
            ],
        );
    }

    /// Deflate the linear factors of `(1+t)²(1+t²)` before reducing the irreducible
    /// quadratic. Compare split values under the approximate policy.
    #[test]
    fn mixed_linear_quadratic_quartic_weight_moments_agree_after_midpoint_split() {
        let curve = RationalBezier2::try_new(
            vec![
                point(4, 0),
                point(6, 0),
                point(6, 1),
                point(6, 2),
                point(4, 2),
            ],
            vec![
                Real::one(),
                r!(3 / 2),
                r!(7 / 3),
                Real::from(4_i8),
                Real::from(8_i8),
            ],
        )
        .unwrap();

        assert_rational_moment_split_agreement(&curve);
    }

    /// Exercise the repeated factor `(1+t²)²` and the higher reciprocal powers in the
    /// first moments. Compare split values under the approximate policy.
    #[test]
    fn repeated_irreducible_quadratic_weight_moments_agree_after_midpoint_split() {
        let curve = RationalBezier2::try_new(
            vec![
                point(4, 0),
                point(6, 0),
                point(6, 1),
                point(6, 2),
                point(4, 2),
            ],
            vec![
                Real::one(),
                Real::one(),
                r!(4 / 3),
                Real::from(2_i8),
                Real::from(4_i8),
            ],
        )
        .unwrap();

        assert_rational_moment_split_agreement(&curve);
    }

    /// Use two distinct irreducible quadratics and compare the symbolic results of
    /// splitting under the approximate policy.
    #[test]
    fn distinct_irreducible_quadratic_weight_moments_agree_after_midpoint_split() {
        let curve = RationalBezier2::try_new(
            vec![
                point(4, 0),
                point(6, 0),
                point(6, 1),
                point(6, 2),
                point(4, 2),
            ],
            vec![
                Real::from(2_i8),
                r!(3 / 2),
                r!(3 / 2),
                r!(3 / 2),
                Real::from(2_i8),
            ],
        )
        .unwrap();

        assert_rational_moment_split_agreement(&curve);
    }

    /// Retain cubic coordinate numerators over `1−t+t²`. Require strict agreement of the
    /// two area paths and compare split values under the approximate policy.
    #[test]
    fn genuinely_cubic_rational_quadratic_weight_moments_agree_after_midpoint_split() {
        let two_thirds = r!(2 / 3);
        let curve = RationalBezier2::try_new(
            vec![point(4, 0), point(6, 0), point(6, 2), point(4, 2)],
            vec![Real::one(), two_thirds.clone(), two_thirds, Real::one()],
        )
        .unwrap();
        assert_rational_moment_split_agreement(&curve);
    }

    /// Check positive and negative uniform weights against polynomial moments and require
    /// a reduction for a nonuniform positive conic.
    #[test]
    fn uniform_weight_rational_beziers_use_exact_polynomial_moments() {
        let quadratic_controls = [point(1, 0), point(3, 4), point(5, 0)];
        let quadratic = QuadraticBezier2::new(
            quadratic_controls[0].clone(),
            quadratic_controls[1].clone(),
            quadratic_controls[2].clone(),
        );
        let rational_quadratic = RationalQuadraticBezier2::try_new(
            quadratic_controls[0].clone(),
            quadratic_controls[1].clone(),
            quadratic_controls[2].clone(),
            Real::from(7_i8),
            Real::from(7_i8),
            Real::from(7_i8),
        )
        .unwrap();
        assert_eq!(
            rational_quadratic.area_moments_contribution().unwrap(),
            Some(quadratic.area_moments_contribution().unwrap())
        );

        let cubic_controls = vec![point(1, 0), point(2, 4), point(4, 4), point(5, 0)];
        let cubic = CubicBezier2::new(
            cubic_controls[0].clone(),
            cubic_controls[1].clone(),
            cubic_controls[2].clone(),
            cubic_controls[3].clone(),
        );
        let rational =
            RationalBezier2::try_new(cubic_controls, vec![Real::from(-3_i8); 4]).unwrap();
        assert_eq!(
            rational.area_moments_contribution().unwrap(),
            Some(cubic.area_moments_contribution().unwrap())
        );

        let nonuniform = RationalQuadraticBezier2::try_new(
            point(1, 0),
            point(3, 4),
            point(5, 0),
            Real::one(),
            Real::from(2_i8),
            Real::one(),
        )
        .unwrap();
        assert!(nonuniform.area_moments_contribution().unwrap().is_some());
    }

    /// Compare a unit quarter circle with `π/4, 1/3, 1/3` under the approximate policy.
    /// Check the same expression after elevation and compare again after rebuilding the
    /// homogeneous net.
    #[test]
    fn quarter_circle_moments_agree_after_elevation_and_reconstruction() {
        let half = r!(1 / 2);
        let diagonal_weight = half.sqrt().unwrap();
        let quarter_circle = RationalQuadraticBezier2::try_new(
            point(1, 0),
            point(1, 1),
            point(0, 1),
            Real::one(),
            diagonal_weight,
            Real::one(),
        )
        .unwrap();
        let moments = quarter_circle
            .area_moments_contribution()
            .unwrap()
            .expect("finite positive-weight conic moments are exact");

        assert_approximate_equality(
            moments.signed_area(),
            &((Real::pi() / Real::from(4_i8)).unwrap()),
        );
        assert_approximate_equality(moments.x_moment(), &(r!(1 / 3)));
        assert_approximate_equality(moments.y_moment(), &(r!(1 / 3)));

        let general = RationalBezier2::try_new(
            quarter_circle
                .control_points()
                .into_iter()
                .cloned()
                .collect(),
            quarter_circle.weights().into_iter().cloned().collect(),
        )
        .unwrap();
        assert_eq!(
            general.area_moments_contribution().unwrap(),
            Some(moments.clone())
        );

        let elevated = general.elevated_to_degree(7).unwrap();
        assert_eq!(elevated.degree(), 7);
        assert_eq!(
            elevated.area_moments_contribution().unwrap(),
            Some(moments.clone())
        );
        assert_eq!(
            elevated.signed_area_contribution().unwrap(),
            Some(moments.signed_area().clone())
        );

        let Classification::Decided(reconstructed) =
            RationalBezier2::from_homogeneous_controls_with_policy(
                elevated.homogeneous_controls().to_vec(),
                &CurveContext::STRICT,
            )
            .unwrap()
        else {
            panic!("the reconstructed homogeneous conic has finite endpoints");
        };
        let reconstructed_moments = reconstructed
            .area_moments_contribution()
            .unwrap()
            .expect("exact inverse degree elevation recovers the conic kernel");
        for (actual, expected) in [
            (reconstructed_moments.signed_area(), moments.signed_area()),
            (reconstructed_moments.x_moment(), moments.x_moment()),
            (reconstructed_moments.y_moment(), moments.y_moment()),
        ] {
            assert_approximate_equality(actual, expected);
        }
    }

    /// Linear weights change the speed along a straight segment. Its oriented moments
    /// must equal those of the endpoint chord.
    #[test]
    fn rational_quadratic_linear_weight_denominator_keeps_geometric_line_moments() {
        let half = r!(1 / 2);
        let curve = RationalQuadraticBezier2::try_new(
            point(1, 2),
            point(3, 4),
            point(5, 6),
            Real::one(),
            Real::one() + half,
            Real::from(2_i8),
        )
        .unwrap();
        assert_eq!(
            curve.area_moments_contribution().unwrap(),
            Some(BezierAreaMoments2::line_contribution(curve.start(), curve.end()).unwrap())
        );
    }

    /// Reverse the controls and weights of a conic with a double denominator root.
    /// Require strict cancellation of all three contributions.
    #[test]
    fn repeated_quadratic_weight_denominator_moments_reverse_exactly() {
        let curve = RationalQuadraticBezier2::try_new(
            point(1, 0),
            point(4, 5),
            point(6, 1),
            Real::one(),
            Real::from(2_i8),
            Real::from(4_i8),
        )
        .unwrap();
        let reversed = RationalQuadraticBezier2::try_new(
            curve.end().clone(),
            curve.control().clone(),
            curve.start().clone(),
            curve.end_weight().clone(),
            curve.control_weight().clone(),
            curve.start_weight().clone(),
        )
        .unwrap();
        let forward = curve
            .area_moments_contribution()
            .unwrap()
            .expect("positive repeated-quadratic denominator is finite");
        let backward = reversed
            .area_moments_contribution()
            .unwrap()
            .expect("reversed positive denominator is finite");
        for sum in [
            forward.signed_area() + backward.signed_area(),
            forward.x_moment() + backward.x_moment(),
            forward.y_moment() + backward.y_moment(),
        ] {
            assert_eq!(
                compare_reals(&sum, &Real::zero(), &CurveContext::STRICT),
                Some(std::cmp::Ordering::Equal)
            );
        }
    }

    /// Split conics with three different denominator discriminants exactly at the
    /// midpoint. Compare the sums of the two symbolic readings under the approximate
    /// policy.
    #[test]
    fn rational_quadratic_moments_agree_after_midpoint_split() {
        let half = r!(1 / 2);
        for weights in [
            [Real::one(), Real::from(2_i8), Real::one()],
            [Real::one(), half.clone(), Real::one()],
            [Real::one(), Real::from(2_i8), Real::from(4_i8)],
        ] {
            let curve = RationalQuadraticBezier2::try_new(
                point(1, 0),
                point(4, 5),
                point(6, 1),
                weights[0].clone(),
                weights[1].clone(),
                weights[2].clone(),
            )
            .unwrap();
            let Classification::Decided((
                crate::BezierSubcurve2::RationalQuadratic(left),
                crate::BezierSubcurve2::RationalQuadratic(right),
            )) = curve
                .split_at_exact_native(half.clone(), &CurveContext::STRICT)
                .unwrap()
            else {
                panic!("positive-weight conic cuts retain finite affine controls");
            };
            let whole = curve
                .area_moments_contribution()
                .unwrap()
                .expect("positive rational quadratic is finite");
            let parts = left
                .area_moments_contribution()
                .unwrap()
                .expect("left subcurve is finite")
                .plus(
                    &right
                        .area_moments_contribution()
                        .unwrap()
                        .expect("right subcurve is finite"),
                );
            for (actual, expected) in [
                (parts.signed_area(), whole.signed_area()),
                (parts.x_moment(), whole.x_moment()),
                (parts.y_moment(), whole.y_moment()),
            ] {
                assert_approximate_equality(actual, expected);
            }
        }
    }

    /// The antiderivative of `1/(t+k)²` is `−1/(t+k)`. Repeated queries for
    /// k = 1 and 2 must recover the respective exact integrals from two entries.
    #[test]
    fn integral_cache_counts_denominators_across_repeated_requests() {
        let policy = &CurveContext::STRICT;
        let mut cache = RationalQuadraticAreaIntegralCache::default();
        let first = [r!(1), r!(2), r!(1)];
        let second = [r!(4), r!(4), r!(1)];
        assert_eq!(cache.retained_integral_count(), 0);
        for (denominator, expected, count) in [
            (&first, r!(1 / 2), 1),
            (&first, r!(1 / 2), 1),
            (&second, r!(1 / 6), 2),
            (&first, r!(1 / 2), 2),
        ] {
            assert_eq!(
                cache
                    .inverse_quadratic_integral(denominator, &Real::zero(), policy)
                    .unwrap(),
                Some(expected)
            );
            assert_eq!(cache.retained_integral_count(), count);
        }
    }

    /// Two arcs with different control points share one weight polynomial.
    /// Compare each cached area with its independent uncached evaluation.
    #[test]
    fn rational_quadratic_area_cache_reuses_equal_weight_integrals() {
        let half = r!(1 / 2);
        let first = RationalQuadraticBezier2::try_new(
            point(0, 0),
            point(1, 2),
            point(3, 0),
            Real::one(),
            half.clone(),
            Real::one(),
        )
        .unwrap();
        let second = RationalQuadraticBezier2::try_new(
            point(3, 0),
            point(5, -4),
            point(8, 1),
            Real::one(),
            half,
            Real::one(),
        )
        .unwrap();
        let expected = [
            first.signed_area_contribution().unwrap(),
            second.signed_area_contribution().unwrap(),
        ];
        let mut cache = RationalQuadraticAreaIntegralCache::default();

        assert_eq!(
            first
                .signed_area_contribution_with_cache(&mut cache)
                .unwrap(),
            expected[0]
        );
        assert_eq!(cache.inverse_quadratic_integrals.len(), 1);
        assert_eq!(
            second
                .signed_area_contribution_with_cache(&mut cache)
                .unwrap(),
            expected[1]
        );
        assert_eq!(cache.inverse_quadratic_integrals.len(), 1);
    }

    /// On (2t,t²) the three Green integrands are t², 4t³ and −t⁴.
    /// Refused projection is an error even when the symbolic reduction
    /// exists. Retry and reversal must give all three signed integrals.
    #[test]
    fn uniform_measurement_storage() {
        use crate::PredicatePolicy;
        use crate::bezier_offset::refuse_matching_row;
        use crate::storage::with_refused_workspace;
        use crate::test_support::homogeneous_parabola;

        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            crate::evaluate_under(policy, || {
                let area = homogeneous_parabola();
                let full = homogeneous_parabola();
                let measure = || full.area_moments_contribution();
                let refused = CurveError::UncertainFiniteCurveProjection {
                    reason: UncertaintyReason::StorageUnavailable,
                };
                assert_eq!(
                    with_refused_workspace(3, 0, || area.signed_area_contribution()),
                    Err(refused.clone())
                );
                assert_eq!(with_refused_workspace(3, 0, measure), Err(refused.clone()));
                for skip in 0..3 {
                    assert_eq!(
                        refuse_matching_row::<(usize, [Real; 2]), _>(1, skip, measure),
                        Err(refused.clone())
                    );
                }
                assert_eq!(area.signed_area_contribution(), Ok(Some(r!(1 / 3))));
                let moments = measure().unwrap().unwrap();
                assert_eq!(moments.signed_area(), &r!(1 / 3));
                assert_eq!(moments.x_moment(), &r!(1));
                assert_eq!(moments.y_moment(), &r!(-1 / 5));
                // The cold projection has succeeded. Reject each of the two
                // power rows and both derivative rows independently.
                for len in [3, 2] {
                    for skip in 0..2 {
                        assert_eq!(
                            with_refused_workspace(len, skip, measure),
                            Err(refused.clone())
                        );
                    }
                }
                assert_eq!(measure(), Ok(Some(moments)));
                let reverse = full
                    .reversed()
                    .unwrap()
                    .area_moments_contribution()
                    .unwrap()
                    .unwrap();
                assert_eq!(reverse.signed_area(), &r!(-1 / 3));
                assert_eq!(reverse.x_moment(), &r!(-1));
                assert_eq!(reverse.y_moment(), &r!(1 / 5));
            })
            .certified()
            .unwrap();
        }
    }

    /// A degree-23 net needs a differences row and a separate result.
    /// Only the last Bernstein basis function contributes to t²³.
    #[test]
    fn moment_power_storage() {
        let mut controls = vec![Real::zero(); 24];
        controls[23] = Real::one();
        let convert = || bernstein_to_power(controls.iter().cloned());
        for skip in 0..2 {
            assert_eq!(
                crate::storage::with_refused_workspace(24, skip, convert),
                Err(CurveError::UncertainFiniteCurveProjection {
                    reason: UncertaintyReason::StorageUnavailable
                })
            );
        }
        assert_eq!(convert().unwrap(), controls);
    }
}
