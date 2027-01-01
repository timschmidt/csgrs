//! Exact circular-arc decomposition into rational quadratic Bezier spans.

use std::cmp::Ordering;
use triomphe::Arc as Shared;

use hyperreal::RealSign;

use crate::policy::{resolve_cached_evaluation, resolve_certified_operation};
use crate::rational_bezier::RationalQuadraticCircle2;
use crate::{
    CircularArc2, Classification, CurveContext, CurveError, CurveFamily2, CurveOperation2,
    CurveOutcome, CurveResult, ExactCurveError, ExactCurveResult, Point2, RationalBezier2,
    RationalQuadraticBezier2, Real, UncertaintyReason,
};

/// Exact rational quadratic span from one circular-arc decomposition.
#[derive(Clone, Debug, PartialEq)]
pub struct CircularArcBezierSpan2 {
    /// Rational chart with the supporting circle retained as conic provenance.
    curve: RationalQuadraticBezier2,
    /// Included lower bound in the whole arc’s piecewise-rational parameterization.
    parameter_start: Real,
    /// Included upper bound, shared with the next chart when one follows.
    parameter_end: Real,
}

/// Exact piecewise-rational representation of one directed circular arc.
///
/// Each of the `n` charts occupies `1/n` of the global parameter interval,
/// even when their angular sweeps differ. Equal parameter increments need
/// not trace equal angles or arc lengths.
#[derive(Clone, Debug, PartialEq)]
pub struct CircularArcBezierDecomposition2 {
    /// Ordered charts with adjacent closed parameter intervals covering the unit interval.
    spans: Vec<CircularArcBezierSpan2>,
}

/// Extent of the directed circular sweep used to choose its rational charts.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum ArcSweepKind {
    /// Sweep shorter than half a turn.
    Minor,
    /// Antipodal endpoints define a half turn.
    Semicircle,
    /// Sweep longer than half a turn and shorter than a full turn.
    Major,
    /// Coincident endpoints select a complete traversal.
    FullCircle,
}

impl CircularArc2 {
    /// Decomposes this arc into exact rational quadratic Bezier spans.
    ///
    /// Minor sweeps use one span, semicircles use two, major sweeps use three,
    /// and a full circle uses four quarter-circle spans. Major sweeps start
    /// with two exact quarter turns; their last span covers the remainder.
    /// This avoids introducing a square root merely to partition the circle.
    /// The returned parameter intervals partition `[0, 1]`; each interval uses
    /// the native rational Bezier parameter locally. A stored radius inconsistent
    /// with either endpoint gives [`CurveError::RadiusMismatch`]. Unresolved radial
    /// incidence or sweep classification can block decomposition.
    ///
    /// The first complete set of charts is shared with clones of this arc.
    /// Refusal of the chart buffers, generated points or conic owners returns
    /// [`UncertaintyReason::StorageUnavailable`] and leaves decomposition
    /// retryable. Scalar arithmetic may allocate separately.
    #[inline(always)]
    pub fn rational_bezier_decomposition(
        &self,
    ) -> crate::ExactCurveResult<&CircularArcBezierDecomposition2> {
        self.rational_bezier_decomposition_with_policy(&crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::rational_bezier_decomposition`] under an explicit predicate policy.
    pub(crate) fn rational_bezier_decomposition_with_policy(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<&CircularArcBezierDecomposition2>> {
        resolve_certified_operation(policy, |attempt| {
            match self.rational_bezier_decomposition_raw(attempt)? {
                Classification::Decided(decomposition) => Ok(decomposition),
                Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
                    CurveOperation2::BezierDecomposition,
                    CurveFamily2::CircularArc,
                    reason,
                )),
            }
        })
    }

    /// Borrow the directed arc’s cached rational decomposition or its policy-specific
    /// blocker.
    #[inline]
    pub(crate) fn rational_bezier_decomposition_raw(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<&CircularArcBezierDecomposition2>> {
        resolve_cached_evaluation(
            &self.retained_facts.bezier_decomposition,
            policy,
            |attempt| build_arc_charts(self, attempt, false),
        )
    }
}

impl CircularArcBezierDecomposition2 {
    /// Borrows the charts in traversal order. Consecutive charts share
    /// the point at their common parameter bound.
    pub fn spans(&self) -> &[CircularArcBezierSpan2] {
        &self.spans
    }

    /// Evaluates the piecewise-rational arc parameterization on `[0, 1]`.
    ///
    /// Within a chart covering `[a, b]`, the local parameter is
    /// `(parameter - a) / (b - a)`. At a bound the stored endpoint is reused.
    ///
    /// # Errors
    ///
    /// A parameter proved outside the unit interval gives
    /// [`CurveError::InvalidCurveParameter`]. An unresolved comparison or
    /// local evaluation blocks the query. Work exhaustion or cancellation
    /// also blocks evaluation, including at an already stored endpoint.
    #[inline(always)]
    pub fn point_at(&self, parameter: &Real) -> crate::ExactCurveResult<Point2> {
        self.point_at_with_policy(parameter, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::point_at`] under an explicit predicate policy.
    pub(crate) fn point_at_with_policy(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Point2>> {
        resolve_certified_operation(policy, |attempt| {
            evaluate_decomposition(self, parameter, attempt)
        })
    }

    /// Evaluate the current chart under the supplied policy without opening a new
    /// operation.
    pub(crate) fn point_at_raw(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<Point2> {
        evaluate_decomposition(self, parameter, policy)
    }
}

impl CircularArcBezierSpan2 {
    /// Borrows the rational chart with its supporting circle retained.
    /// Its local unit interval runs from this span’s start to its end.
    pub const fn curve(&self) -> &RationalQuadraticBezier2 {
        &self.curve
    }

    /// Returns the included global bounds corresponding to local zero and one.
    pub fn parameter_range(&self) -> (&Real, &Real) {
        (&self.parameter_start, &self.parameter_end)
    }
}

/// Build rational charts for finite subdivision. A proved obtuse final minor
/// arc is split at a quarter turn to avoid an ill-conditioned half-angle chart.
pub(crate) fn display_charts(
    arc: &CircularArc2,
    policy: &CurveContext,
) -> ExactCurveResult<Classification<CircularArcBezierDecomposition2>> {
    crate::policy::classify_result_with_work(|| build_arc_charts(arc, policy, true))
}

/// Use the native chart partition unless display subdivision needs to split its
/// last minor arc. Each chart retains the same circle and traverses its source once.
fn build_arc_charts(
    arc: &CircularArc2,
    policy: &CurveContext,
    split_obtuse: bool,
) -> ExactCurveResult<Classification<CircularArcBezierDecomposition2>> {
    if let Classification::Uncertain(reason) = validate_radius(arc, policy)? {
        return Ok(Classification::Uncertain(reason));
    }
    let kind = decided!(classify_sweep_with_policy(arc, policy)?, Ok);
    let chart_error = |cause| arc_error(CurveOperation2::BezierDecomposition, cause);
    let point_count = match kind {
        ArcSweepKind::Minor => 2,
        ArcSweepKind::Semicircle => 3,
        ArcSweepKind::Major => 4,
        ArcSweepKind::FullCircle => 5,
    };
    let mut points = decided!(crate::storage::workspace(point_count), Ok);
    points.push(arc.start().clone());
    match kind {
        ArcSweepKind::Minor => {}
        ArcSweepKind::Semicircle => points.push(perpendicular_midpoint(arc).map_err(chart_error)?),
        ArcSweepKind::Major => {
            let radius = arc.start().delta_from(arc.center());
            points.push(perpendicular_midpoint(arc).map_err(chart_error)?);
            points.push(
                Point2::try_new(arc.center().x() - radius.0, arc.center().y() - radius.1)
                    .map_err(chart_error)?,
            );
        }
        ArcSweepKind::FullCircle => {
            points.extend(full_circle_quarter_points(arc).map_err(chart_error)?)
        }
    }
    points.push(arc.end().clone());
    if split_obtuse && matches!(kind, ArcSweepKind::Minor | ArcSweepKind::Major) {
        let index = points.len() - 1;
        let start = points[index - 1].delta_from(arc.center());
        let end = arc.end().delta_from(arc.center());
        let dot = &start.0 * &end.0 + &start.1 * &end.1;
        if crate::classify::real_sign(&dot, &policy.strict_counterpart())
            == Some(RealSign::Negative)
        {
            decided!(crate::storage::reserve_for_append(&mut points, 1), Ok);
            points.insert(index, quarter_turn(arc, start).map_err(chart_error)?);
        }
    }
    let span_count = points.len() - 1;
    let denominator = Real::from(span_count as u8);
    let (implicit_quadratic_conic, circular_conic) =
        circular_conic_provenance(arc).map_err(chart_error)?;
    let mut spans = decided!(crate::storage::workspace(span_count), Ok);
    for (span_index, endpoints) in points.windows(2).enumerate() {
        decided!(crate::policy::poll_work(), Ok);
        let parameter_start = (Real::from(span_index as u8) / &denominator)
            .map_err(|cause| arc_error(CurveOperation2::BezierDecomposition, cause.into()))?;
        let parameter_end = (Real::from((span_index + 1) as u8) / &denominator)
            .map_err(|cause| arc_error(CurveOperation2::BezierDecomposition, cause.into()))?;
        spans.push(CircularArcBezierSpan2 {
            curve: rational_minor_arc_span(&implicit_quadratic_conic, &circular_conic, endpoints)
                .map_err(chart_error)?,
            parameter_start,
            parameter_end,
        });
    }
    Ok(Classification::Decided(CircularArcBezierDecomposition2 {
        spans,
    }))
}

/// Split a major or full sweep into two sweeps of at most π for
/// horizontal ray crossings. Native charts for both start with two
/// directed quarter turns, so their second seam is the antipode.
/// Half the global chart parameter need not bisect the angle.
/// Shorter sweeps need no chart construction. Keep refusal distinct
/// from an arc that needs no split.
pub(crate) fn winding_split<'a>(
    arc: &'a CircularArc2,
    policy: &CurveContext,
) -> ExactCurveResult<Classification<Option<&'a Point2>>> {
    match decided!(classify_sweep_with_policy(arc, policy)?, Ok) {
        ArcSweepKind::Minor | ArcSweepKind::Semicircle => Ok(Classification::Decided(None)),
        ArcSweepKind::Major | ArcSweepKind::FullCircle => {
            let charts = decided!(arc.rational_bezier_decomposition_raw(policy)?, Ok);
            Ok(Classification::Decided(Some(charts.spans[1].curve.end())))
        }
    }
}

/// Find the containing closed chart interval and evaluate its local rational parameter.
/// Reuse endpoint coordinates at seams and propagate undecided ordering.
pub(crate) fn evaluate_decomposition(
    decomposition: &CircularArcBezierDecomposition2,
    parameter: &Real,
    policy: &CurveContext,
) -> ExactCurveResult<Point2> {
    let check_work = || {
        crate::policy::check_curve_work()
            .map_err(|cause| arc_error(CurveOperation2::Evaluation, cause))
    };
    check_work()?;
    for span in &decomposition.spans {
        let lower = crate::classify::compare_reals(&span.parameter_start, parameter, policy);
        let upper = crate::classify::compare_reals(parameter, &span.parameter_end, policy);
        check_work()?;
        match (lower, upper) {
            (Some(Ordering::Less | Ordering::Equal), Some(Ordering::Less | Ordering::Equal)) => {
                if lower == Some(Ordering::Equal) {
                    return Ok(span.curve.start().clone());
                }
                if upper == Some(Ordering::Equal) {
                    return Ok(span.curve.end().clone());
                }
                let width = &span.parameter_end - &span.parameter_start;
                let local = ((parameter - &span.parameter_start) / width)
                    .map_err(|cause| arc_error(CurveOperation2::Evaluation, cause.into()))?;
                let point = span.curve.point_at_with_policy(local, policy);
                return match crate::policy::classification_after_work(point) {
                    Classification::Decided(point) => Ok(point),
                    Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
                        CurveOperation2::Evaluation,
                        CurveFamily2::CircularArc,
                        reason,
                    )),
                };
            }
            (Some(_), Some(_)) => {}
            _ => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Evaluation,
                    CurveFamily2::CircularArc,
                    UncertaintyReason::Ordering,
                ));
            }
        }
    }
    Err(arc_error(
        CurveOperation2::Evaluation,
        CurveError::InvalidCurveParameter,
    ))
}

/// Require a nonzero radius and both endpoint incidences before attaching
/// the stored circle as provenance to any rational quadratic span.
fn validate_radius(
    arc: &CircularArc2,
    policy: &CurveContext,
) -> ExactCurveResult<Classification<()>> {
    match crate::classify::is_zero(arc.radius_squared_ref(), policy) {
        Some(false) => {}
        Some(true) => {
            return Err(arc_error(
                CurveOperation2::BezierDecomposition,
                CurveError::ZeroRadiusArc,
            ));
        }
        None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    }
    match arc.endpoints_match_stored_circle(policy) {
        Some(true) => Ok(Classification::Decided(())),
        Some(false) => Err(arc_error(
            CurveOperation2::BezierDecomposition,
            CurveError::RadiusMismatch,
        )),
        None => Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    }
}

/// Resolve the sweep with strict predicates, attributing uncertainty to circular-arc
/// decomposition.
pub(crate) fn classify_sweep(arc: &CircularArc2) -> ExactCurveResult<ArcSweepKind> {
    match classify_sweep_with_policy(arc, &CurveContext::STRICT)? {
        Classification::Decided(kind) => Ok(kind),
        Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
            CurveOperation2::BezierDecomposition,
            CurveFamily2::CircularArc,
            reason,
        )),
    }
}

/// Reuse the directed sweep classification allowed by this policy or evaluate the
/// endpoint radii.
pub(crate) fn classify_sweep_with_policy(
    arc: &CircularArc2,
    policy: &CurveContext,
) -> ExactCurveResult<Classification<ArcSweepKind>> {
    resolve_cached_evaluation(&arc.retained_facts.sweep_kind, policy, |attempt| {
        classify_sweep_uncached(arc, attempt)
    })
    .map(|classification| classification.map(|kind| *kind))
}

/// Detect a full turn from coincident endpoints. Otherwise the oriented cross product
/// selects the side of a half turn, with the dot product resolving antipodal radii.
fn classify_sweep_uncached(
    arc: &CircularArc2,
    policy: &CurveContext,
) -> ExactCurveResult<Classification<ArcSweepKind>> {
    let endpoint_distance = arc.start().distance_squared(arc.end());
    match crate::classify::is_zero(&endpoint_distance, policy) {
        Some(true) => return Ok(Classification::Decided(ArcSweepKind::FullCircle)),
        Some(false) => {}
        None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    }

    let start = arc.start().delta_from(arc.center());
    let end = arc.end().delta_from(arc.center());
    let cross = (&start.0 * &end.1) - (&start.1 * &end.0);
    let Some(sign) = crate::classify::real_sign(&cross, policy) else {
        return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
    };
    match sign {
        RealSign::Positive => Ok(Classification::Decided(if arc.is_clockwise() {
            ArcSweepKind::Major
        } else {
            ArcSweepKind::Minor
        })),
        RealSign::Negative => Ok(Classification::Decided(if arc.is_clockwise() {
            ArcSweepKind::Minor
        } else {
            ArcSweepKind::Major
        })),
        RealSign::Zero => {
            let dot = (&start.0 * &end.0) + (&start.1 * &end.1);
            match crate::classify::real_sign(&dot, policy) {
                Some(RealSign::Negative) => Ok(Classification::Decided(ArcSweepKind::Semicircle)),
                Some(_) => Err(arc_error(
                    CurveOperation2::BezierDecomposition,
                    CurveError::InvalidArcSweep,
                )),
                None => Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            }
        }
    }
}

/// Rotate the start radius a quarter turn in traversal order. This is the angular
/// midpoint of a semicircle.
fn perpendicular_midpoint(arc: &CircularArc2) -> CurveResult<Point2> {
    quarter_turn(arc, arc.start().delta_from(arc.center()))
}

/// Rotate a radius vector by a directed quarter turn and translate it to the center.
fn quarter_turn(arc: &CircularArc2, radius: (Real, Real)) -> CurveResult<Point2> {
    let (x, y) = if arc.is_clockwise() {
        (radius.1, -radius.0)
    } else {
        (-radius.1, radius.0)
    };
    Point2::try_new(arc.center().x() + x, arc.center().y() + y)
}

/// Return the three interior quarter turns in traversal order. The
/// caller supplies the stored endpoints on either side of this array.
fn full_circle_quarter_points(arc: &CircularArc2) -> CurveResult<[Point2; 3]> {
    let radius = arc.start().delta_from(arc.center());
    let first_quarter = if arc.is_clockwise() {
        (radius.1.clone(), -radius.0.clone())
    } else {
        (-radius.1.clone(), radius.0.clone())
    };
    let opposite = (-radius.0.clone(), -radius.1.clone());
    let third_quarter = (-first_quarter.0.clone(), -first_quarter.1.clone());
    let point = |vector: (Real, Real)| {
        Point2::try_new(arc.center().x() + vector.0, arc.center().y() + vector.1)
    };
    Ok([
        point(first_quarter)?,
        point(opposite)?,
        point(third_quarter)?,
    ])
}

/// Builds the normalized implicit and metric certificates for one exact circle.
///
/// Recognition, decomposition, and retained-curve admission all use this one
/// representation so a circle does not acquire operation-specific provenance.
pub(crate) fn circular_conic_provenance(
    arc: &CircularArc2,
) -> CurveResult<crate::rational_bezier::CircularConic> {
    match arc.retained_circular_conic() {
        Some(circle) => Ok((circle.implicit_coefficients()?, circle.clone())),
        None => RationalQuadraticCircle2::support(
            arc.center().clone(),
            arc.radius_squared_ref().clone(),
        ),
    }
}

/// Scale the supported radius about its center. The caller proves a
/// nonzero scale. Transport any tangent witnesses through the source
/// circle. A bare arc needs only the scaled support. Neither case needs
/// the implicit coefficients of the original circle.
pub(crate) fn concentric_image(
    arc: &CircularArc2,
    scale: &Real,
) -> CurveResult<Shared<RationalQuadraticCircle2>> {
    if let Some(circle) = arc.retained_circular_conic() {
        RationalQuadraticCircle2::concentric_image(circle, scale)
    } else {
        RationalQuadraticCircle2::without_contacts(
            arc.center().clone(),
            arc.radius_squared_ref() * scale * scale,
        )
    }
}

/// Recover a directed arc from an admissible rational chart. A retained circle needs a
/// pole-free domain and a quadratic chart or certified injectivity. Otherwise try exact
/// quadratic reduction. A work or storage refusal in the injectivity
/// or denominator proof precludes a second reduction attempt.
pub(crate) fn rational_bezier_circular_arc(
    curve: &RationalBezier2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<CircularArc2>>> {
    // Degree elevation and exact subdivision retain the authoritative circle
    // even when reconstructing a quadratic representative would do needless
    // projective work. A higher-degree circle equation alone does not exclude
    // repeated traversal; require a quadratic chart or an injectivity proof.
    // The ordered homogeneous controls determine its traversal orientation.
    if let Some(circle) = curve.retained_circular_conic()
        && (curve.degree() == 2
            || decided!(
                crate::policy::optional_coordinate_proof(
                    crate::BezierSubcurve2::Rational(curve.clone())
                        .certified_injective_image(&policy.strict_counterpart())
                ),
                Ok
            ) == Some(true))
        && matches!(
            decided!(
                crate::policy::optional_predicate(
                    curve.denominator_sign(&crate::CurveParameterRange2::unit())
                ),
                Ok
            ),
            Some(RealSign::Positive | RealSign::Negative)
        )
    {
        let clockwise = match decided!(retained_chart_orientation(curve, circle, policy), Ok) {
            RealSign::Positive => false,
            RealSign::Negative => true,
            RealSign::Zero => return Ok(Classification::Decided(None)),
        };
        return Ok(Classification::Decided(Some(
            CircularArc2::new_with_certified_radius(
                curve.start().clone(),
                curve.end().clone(),
                circle.center.clone(),
                circle.radius_squared.clone(),
                clockwise,
                None,
            )?
            .with_retained_circular_conic(Some(Shared::clone(circle))),
        )));
    }
    let controls = match curve.quadratic_homogeneous_controls(policy)? {
        Classification::Decided(Some(controls)) => controls,
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    homogeneous_quadratic_circular_arc(curve, controls, policy)
}

/// Determine traversal on a pole-free, single-traversal circle chart. A line
/// tangent to the supporting circle carries incidence at its contact point.
/// The sign used here belongs to the ordered chart itself.
fn retained_chart_orientation(
    curve: &RationalBezier2,
    circle: &RationalQuadraticCircle2,
    policy: &CurveContext,
) -> Classification<RealSign> {
    let controls = curve.homogeneous_controls();
    let last = controls.len() - 1;
    let start_sign = |attempt| {
        endpoint_angular_sign(
            curve.start().delta_from(&circle.center),
            &controls[0],
            controls[1..].iter(),
            attempt,
        )
    };
    let strict = policy.strict_counterpart();
    match start_sign(&strict) {
        Classification::Uncertain(UncertaintyReason::RealSign) => {}
        result => return result,
    }
    // Reading the controls backward reverses the displacement. Negating the
    // radial vector restores the sign for increasing chart parameter.
    match endpoint_angular_sign(
        circle.center.delta_from(curve.end()),
        &controls[last],
        controls[..last].iter().rev(),
        &strict,
    ) {
        Classification::Uncertain(UncertaintyReason::RealSign)
            if policy.permits_approximate_512() =>
        {
            start_sign(policy)
        }
        result => result,
    }
}

/// Sign of the first nonzero angular displacement near a chart endpoint.
/// For homogeneous endpoint (X₀, W₀), the displacement numerator is
/// W₀ X(t) − W(t) X₀ and its denominator W₀ W(t) is locally positive.
/// The first nonzero Bernstein coefficient of its radial cross product
/// sets the sign even when the first derivative vanishes. An undecided
/// coefficient blocks this side. If all vanish the chart lies on a diameter,
/// so its connected image on the circle is a single point.
fn endpoint_angular_sign<'a>(
    (rx, ry): (Real, Real),
    endpoint: &crate::HomogeneousControl2,
    controls: impl Iterator<Item = &'a crate::HomogeneousControl2>,
    policy: &CurveContext,
) -> Classification<RealSign> {
    endpoint
        .endpoint_displacement_order((&rx, &ry), controls, policy)
        .map(|contact| contact.map_or(RealSign::Zero, |(_, sign)| sign))
}

/// Promote the weighted controls with their conic evidence and run the
/// general circle recognizer. A refused control or weight row blocks
/// recognition before any geometric fallback.
pub(crate) fn rational_quadratic_circular_arc(
    curve: &RationalQuadraticBezier2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<CircularArc2>>> {
    let promoted = match RationalBezier2::try_from(curve) {
        Ok(promoted) => promoted,
        Err(CurveError::StorageUnavailable) => {
            return Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable,
            ));
        }
        Err(error) => return Err(error),
    };
    rational_bezier_circular_arc(&promoted, policy)
}

/// Check the pole-free chart, reuse its retained circle or recognize circular implicit
/// coefficients, and determine traversal from the first endpoint tangent.
fn homogeneous_quadratic_circular_arc(
    curve: &RationalBezier2,
    [first, control, last]: [[Real; 3]; 3],
    policy: &CurveContext,
) -> CurveResult<Classification<Option<CircularArc2>>> {
    match crate::rational_bezier::pole_free_quadratic_weight_signs(
        [&first[2], &control[2], &last[2]],
        policy,
    ) {
        Classification::Decided(Some(_)) => {}
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    }
    let start_tangent = (
        &control[0] * &first[2] - &first[0] * &control[2],
        &control[1] * &first[2] - &first[1] * &control[2],
    );
    let end_tangent = (
        &last[0] * &control[2] - &control[0] * &last[2],
        &last[1] * &control[2] - &control[1] * &last[2],
    );
    if let Some(circle) = curve.retained_circular_conic() {
        let (radial_x, radial_y) = curve.start().delta_from(&circle.center);
        let (tangent_x, tangent_y) = &start_tangent;
        let tangent_cross = &radial_x * tangent_y - &radial_y * tangent_x;
        let clockwise = match crate::classify::real_sign(&tangent_cross, policy) {
            Some(RealSign::Positive) => false,
            Some(RealSign::Negative) => true,
            Some(RealSign::Zero) => return Ok(Classification::Decided(None)),
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        };
        return Ok(Classification::Decided(Some(
            CircularArc2::new_with_certified_radius(
                curve.start().clone(),
                curve.end().clone(),
                circle.center.clone(),
                circle.radius_squared.clone(),
                clockwise,
                None,
            )?
            .with_retained_circular_conic(Some(Shared::clone(circle))),
        )));
    }

    let cross = |left: &[Real; 3], right: &[Real; 3]| {
        [
            &left[1] * &right[2] - &left[2] * &right[1],
            &left[2] * &right[0] - &left[0] * &right[2],
            &left[0] * &right[1] - &left[1] * &right[0],
        ]
    };
    let lambda0 = cross(&control, &last);
    let lambda1 = cross(&last, &first);
    let lambda2 = cross(&first, &control);
    let four = Real::from(4_i8);
    let two = Real::from(2_i8);
    let xx = &lambda1[0] * &lambda1[0] - &four * &lambda0[0] * &lambda2[0];
    let xy = &two * &lambda1[0] * &lambda1[1]
        - &four * (&lambda0[0] * &lambda2[1] + &lambda0[1] * &lambda2[0]);
    let yy = &lambda1[1] * &lambda1[1] - &four * &lambda0[1] * &lambda2[1];
    let x = &two * &lambda1[0] * &lambda1[2]
        - &four * (&lambda0[0] * &lambda2[2] + &lambda0[2] * &lambda2[0]);
    let y = &two * &lambda1[1] * &lambda1[2]
        - &four * (&lambda0[1] * &lambda2[2] + &lambda0[2] * &lambda2[1]);
    let constant = &lambda1[2] * &lambda1[2] - &four * &lambda0[2] * &lambda2[2];
    match (
        crate::classify::real_sign(&xx, policy),
        crate::classify::real_sign(&(&xx - &yy), policy),
        crate::classify::real_sign(&xy, policy),
    ) {
        (
            Some(RealSign::Positive | RealSign::Negative),
            Some(RealSign::Zero),
            Some(RealSign::Zero),
        ) => {}
        (Some(_), Some(_), Some(_)) => return Ok(Classification::Decided(None)),
        _ => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    }
    let start_normal = (-&start_tangent.1, start_tangent.0.clone());
    let end_normal = (-&end_tangent.1, end_tangent.0.clone());
    let normal_cross = &start_normal.0 * &end_normal.1 - &start_normal.1 * &end_normal.0;
    let center = if matches!(
        crate::classify::real_sign(&normal_cross, policy),
        Some(RealSign::Positive | RealSign::Negative)
    ) {
        let chord = curve.end().delta_from(curve.start());
        let scale = ((&chord.0 * &end_normal.1 - &chord.1 * &end_normal.0) / normal_cross)?;
        Point2::new(
            curve.start().x() + &scale * &start_normal.0,
            curve.start().y() + scale * &start_normal.1,
        )
    } else {
        let denominator = &two * &xx;
        Point2::new(((-x) / &denominator)?, ((-y) / denominator)?)
    };
    let radius_squared = curve.start().distance_squared(&center);
    let implicit_radius_squared =
        center.x() * center.x() + center.y() * center.y() - ((constant / &xx)?);
    match crate::classify::real_sign(&(radius_squared - implicit_radius_squared), policy) {
        Some(RealSign::Zero) => {}
        Some(RealSign::Positive | RealSign::Negative) => {
            return Ok(Classification::Decided(None));
        }
        None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    }
    let (radial_x, radial_y) = curve.start().delta_from(&center);
    let (tangent_x, tangent_y) = &start_tangent;
    // The homogeneous endpoint derivative has denominator w0 squared.
    // Its numerator fixes traversal even when the middle control is infinite.
    let tangent_cross = &radial_x * tangent_y - &radial_y * tangent_x;
    let clockwise = match crate::classify::real_sign(&tangent_cross, policy) {
        Some(RealSign::Positive) => false,
        Some(RealSign::Negative) => true,
        Some(RealSign::Zero) => return Ok(Classification::Decided(None)),
        None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    };
    Ok(Classification::Decided(Some(
        CircularArc2::try_from_center(
            curve.start().clone(),
            curve.end().clone(),
            center,
            clockwise,
        )?,
    )))
}

/// Build the tangent-half-angle rational quadratic between two ordered points on the
/// supplied circle. The caller supplies a minor sweep with nonzero half-angle
/// denominator.
pub(crate) fn rational_minor_arc_span(
    implicit_quadratic_conic: &Shared<[Real; 6]>,
    circular_conic: &Shared<RationalQuadraticCircle2>,
    endpoints: &[Point2],
) -> CurveResult<RationalQuadraticBezier2> {
    let center = &circular_conic.center;
    let radius_squared = &circular_conic.radius_squared;
    let start = endpoints[0].delta_from(center);
    let end = endpoints[1].delta_from(center);
    let dot = (&start.0 * &end.0) + (&start.1 * &end.1);
    let cross = (&start.0 * &end.1) - (&start.1 * &end.0);
    let tangent_half = (cross / (radius_squared + dot))?;
    let control = Point2::try_new(
        center.x() + &start.0 - &tangent_half * &start.1,
        center.y() + &start.1 + &tangent_half * &start.0,
    )?;
    let end_weight = Real::one() + &tangent_half * &tangent_half;
    RationalQuadraticBezier2::try_new_with_common_weight_sign_and_implicit_conic(
        endpoints[0].clone(),
        control,
        endpoints[1].clone(),
        Real::one(),
        Real::one(),
        end_weight,
        None,
        Some(Shared::clone(implicit_quadratic_conic)),
        Some(Shared::clone(circular_conic)),
    )
}

/// Attribute a scalar or curve construction failure to this circular-arc operation.
fn arc_error(operation: CurveOperation2, cause: CurveError) -> ExactCurveError {
    ExactCurveError::invalid(operation, CurveFamily2::CircularArc, cause)
}

/// Regression coverage for exact recognition, traversal and reuse of circle
/// certificates.
#[cfg(test)]
mod tests {
    use triomphe::Arc;

    use super::{CircularArc2, rational_quadratic_circular_arc};
    use crate::{Classification, CurveContext, Point2, RationalQuadraticBezier2, Real};

    /// Lift signed integer coordinates to an exact planar fixture.
    fn point(x: i8, y: i8) -> Point2 {
        Point2::new(Real::from(x), Real::from(y))
    }

    /// Construct an exact rational fixture with a nonzero denominator.
    fn fraction(n: i8, d: i8) -> Real {
        (Real::from(n) / Real::from(d)).unwrap()
    }

    /// Check that a retained circle does not erase retracing in a higher-degree
    /// parameterization.
    #[test]
    fn circular_support_does_not_promote_a_retraced_chart_to_one_arc() {
        use crate::{BezierSubcurve2, RationalBezier2};

        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for translated in [false, true] {
                let center = if translated {
                    Point2::new(Real::pi(), Real::e())
                } else {
                    point(0, 0)
                };
                let shifted = |x: Real, y: Real| Point2::new(center.x() + x, center.y() + y);
                let source_arc = CircularArc2::try_from_center(
                    shifted(Real::one(), Real::zero()),
                    shifted(Real::zero(), Real::one()),
                    center.clone(),
                    false,
                )
                .unwrap();
                for weight_sign in [-1, 1] {
                    // s=4t(1-t), C(s)=((1-s²)/(1+s²),2s/(1+s²)).
                    // The genuine circle certificate permits repeated traversal.
                    let (implicit, circle) = super::circular_conic_provenance(&source_arc).unwrap();
                    let curve = RationalBezier2::try_new(
                        vec![
                            shifted(Real::one(), Real::zero()),
                            shifted(Real::one(), Real::from(2)),
                            shifted(fraction(-5, 11), fraction(8, 11)),
                            shifted(Real::one(), Real::from(2)),
                            shifted(Real::one(), Real::zero()),
                        ],
                        [
                            Real::one(),
                            Real::one(),
                            fraction(11, 3),
                            Real::one(),
                            Real::one(),
                        ]
                        .into_iter()
                        .map(|weight| weight * Real::from(weight_sign))
                        .collect(),
                    )
                    .unwrap()
                    .with_implicit_quadratic_conic(implicit, Some(circle));
                    for degree in [4, 6] {
                        let elevated = curve.elevated_to_degree(degree).unwrap();
                        for reversed in [false, true] {
                            let curve = if reversed {
                                elevated.reversed().unwrap()
                            } else {
                                elevated.clone()
                            };
                            assert_eq!(curve.degree(), degree);
                            assert!(curve.retained_circular_conic().is_some());
                            assert!(
                                !BezierSubcurve2::Rational(curve.clone())
                                    .has_certified_injective_image(&policy)
                            );
                            // Independent exact samples expose the out-and-back
                            // trajectory, rather than a complete circular traversal.
                            for (t, x, y) in [
                                (Real::zero(), Real::one(), Real::zero()),
                                (fraction(1, 4), fraction(7, 25), fraction(24, 25)),
                                (fraction(1, 2), Real::zero(), Real::one()),
                                (fraction(3, 4), fraction(7, 25), fraction(24, 25)),
                                (Real::one(), Real::one(), Real::zero()),
                            ] {
                                let actual = curve.point_at(&t).unwrap();
                                let expected = shifted(x, y);
                                assert_eq!(
                                    crate::classify::is_zero(
                                        &actual.distance_squared(&expected),
                                        &policy
                                    ),
                                    Some(true)
                                );
                            }
                            let denied = crate::storage::with_refused_workspace(
                                curve.degree() + 1,
                                0,
                                || super::rational_bezier_circular_arc(&curve, &policy),
                            );
                            assert!(
                                matches!(
                                    denied,
                                    Ok(Classification::Uncertain(
                                        crate::UncertaintyReason::StorageUnavailable
                                    ))
                                ),
                                "lost arc recovery storage refusal"
                            );
                            assert!(matches!(
                                super::rational_bezier_circular_arc(&curve, &policy).unwrap(),
                                Classification::Decided(None)
                            ));
                            // A strictly monotone restriction can recover a
                            // native arc even when its root curve retraces.
                            for (start, end, clockwise) in [
                                (Real::zero(), fraction(1, 4), false),
                                (fraction(3, 4), Real::one(), true),
                            ] {
                                let Classification::Decided(restricted) = curve
                                    .subcurve_between_exact_with_policy(&start, &end, &policy)
                                    .unwrap()
                                else {
                                    panic!("exact restriction must decide")
                                };
                                let Classification::Decided(Some(arc)) =
                                    super::rational_bezier_circular_arc(&restricted, &policy)
                                        .unwrap()
                                else {
                                    panic!("the monotone restriction is a regular arc")
                                };
                                assert_eq!(arc.is_clockwise(), clockwise);
                                assert_eq!(arc.start(), restricted.start());
                                assert_eq!(arc.end(), restricted.end());
                            }
                        }
                    }
                }
            }
        }
    }

    /// Check recognition after degree elevation and the outcome when no directed tangent
    /// survives.
    #[test]
    fn circular_support_preserves_elevated_arcs_and_rejects_collapsed_charts() {
        use crate::RationalBezier2;

        let arc =
            CircularArc2::try_from_center(point(1, 0), point(0, 1), point(0, 0), false).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let decomposition = arc
                .rational_bezier_decomposition_with_policy(&policy)
                .unwrap()
                .into_value();
            let source = RationalBezier2::try_from(decomposition.spans()[0].curve()).unwrap();
            for degree in [2, 3, 5] {
                let elevated = source.elevated_to_degree(degree).unwrap();
                for reversed in [false, true] {
                    let curve = if reversed {
                        elevated.reversed().unwrap()
                    } else {
                        elevated.clone()
                    };
                    let Classification::Decided(Some(recovered)) =
                        super::rational_bezier_circular_arc(&curve, &policy).unwrap()
                    else {
                        panic!("degree elevation preserves a proper circular chart")
                    };
                    assert_eq!(recovered.is_clockwise(), reversed);
                    assert_eq!(recovered.start(), curve.start());
                    assert_eq!(recovered.end(), curve.end());
                }
                let Classification::Decided(collapsed) = elevated
                    .subcurve_between_exact_with_policy(&fraction(1, 2), &fraction(1, 2), &policy)
                    .unwrap()
                else {
                    panic!("a point restriction is exact")
                };
                assert!(matches!(
                    super::rational_bezier_circular_arc(&collapsed, &policy).unwrap(),
                    Classification::Decided(None)
                ));
            }
        }
    }

    /// The northern tangent at the positive x intercept remains incident
    /// after chart reversal. Its direction agrees only with the forward chart.
    #[test]
    fn reversed_quarter_circle_does_not_inherit_line_contact_traversal() {
        use crate::rational_bezier::{
            RationalQuadraticCircle2, RationalQuadraticCircleTangentContact2,
        };
        let radius = Real::from(2).powi_i64(-3000).unwrap();
        let start = Point2::new(radius.clone(), Real::zero());
        let end = Point2::new(Real::zero(), radius.clone());
        let circle = triomphe::Arc::new(RationalQuadraticCircle2 {
            center: point(0, 0),
            radius_squared: &radius * &radius,
            tangent_contacts: Some(crate::test_support::decided(crate::storage::share_slice([
                RationalQuadraticCircleTangentContact2::Line {
                    line: crate::LineSeg2::try_new(
                        start.clone(),
                        Point2::new(radius.clone(), Real::one()),
                    )
                    .unwrap(),
                    point: start.clone(),
                },
            ]))),
        });
        // This is the ordinary quarter-circle control (r, r), with one
        // coordinate represented by a sum outside the strict sign frontier.
        let control_x = &radius + crate::test_support::terminally_unresolved_zero();
        assert_eq!(
            crate::classify::real_sign(&control_x, &CurveContext::STRICT),
            None
        );
        let chart = crate::RationalBezier2::try_new(
            vec![start, Point2::new(control_x, radius), end],
            vec![Real::one(), Real::one(), Real::from(2)],
        )
        .unwrap()
        .with_implicit_quadratic_conic(circle.implicit_coefficients().unwrap(), Some(circle));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (chart, clockwise) in [(chart.clone(), false), (chart.reversed().unwrap(), true)] {
                let outcome = crate::evaluate_under(policy.predicate_policy(), || {
                    super::rational_bezier_circular_arc(&chart, &policy)
                });
                let Classification::Decided(Some(arc)) = outcome.certified().unwrap().unwrap()
                else {
                    panic!("the quarter circle has a decidable tangent at its positive x intercept")
                };
                assert_eq!(arc.is_clockwise(), clockwise);
                assert_eq!(arc.start(), chart.start());
                assert_eq!(arc.end(), chart.end());
                assert_eq!(
                    arc.contains_sweep_point_with_policy(&point(1, 1), &policy),
                    Classification::Decided(true)
                );
                assert_eq!(
                    arc.contains_sweep_point_with_policy(&point(-1, -1), &policy),
                    Classification::Decided(false)
                );
            }
        }
    }

    /// C(t²) traverses the first quadrant once and starts at rest. Its
    /// increasing y coordinate certifies injectivity. The first nonzero
    /// displacement at the start is quadratic in t.
    #[test]
    fn stationary_endpoint_recovers_the_oriented_quarter_circle() {
        let arc =
            CircularArc2::try_from_center(point(1, 0), point(0, 1), point(0, 0), false).unwrap();
        let (implicit, circle) = super::circular_conic_provenance(&arc).unwrap();
        // W=1+t⁴, X=1−t⁴, Y=2t² in the degree-four Bernstein basis.
        let chart = crate::RationalBezier2::try_new(
            vec![
                point(1, 0),
                point(1, 0),
                Point2::new(Real::one(), fraction(1, 3)),
                point(1, 1),
                point(0, 1),
            ],
            vec![
                Real::one(),
                Real::one(),
                Real::one(),
                Real::one(),
                Real::from(2),
            ],
        )
        .unwrap()
        .with_implicit_quadratic_conic(implicit, Some(circle));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (chart, clockwise) in [(chart.clone(), false), (chart.reversed().unwrap(), true)] {
                let Classification::Decided(Some(arc)) =
                    super::rational_bezier_circular_arc(&chart, &policy).unwrap()
                else {
                    panic!("the quarter-circle chart is pole-free and injective")
                };
                assert_eq!(arc.is_clockwise(), clockwise);
                assert_eq!(
                    arc.contains_sweep_point_with_policy(&point(15, 8), &policy),
                    Classification::Decided(true)
                );
            }
        }
    }

    /// An obtuse minor sweep needs a display-only quarter turn. Deny the
    /// additional point slot, then the span list. The native partition must
    /// remain one span even after a successful display retry.
    #[test]
    fn obtuse_display_chart_refusal_keeps_the_native_partition() {
        let arc =
            CircularArc2::try_from_center(point(5, 0), point(-3, 4), point(0, 0), false).unwrap();
        let display = || super::display_charts(&arc, &CurveContext::STRICT).unwrap();
        for (len, skip) in [(1, 0), (2, 1)] {
            assert!(matches!(
                crate::storage::with_refused_workspace(len, skip, display),
                Classification::Uncertain(crate::UncertaintyReason::StorageUnavailable)
            ));
            assert!(arc.retained_facts.bezier_decomposition.is_empty());
        }
        let Classification::Decided(charts) = display() else {
            panic!("display retry failed")
        };
        let [first, second] = charts.spans() else {
            panic!("expected two display charts")
        };
        assert_eq!(first.curve().end(), &point(0, 5));
        assert_eq!(first.curve().end(), second.curve().start());
        assert_eq!(second.curve().end(), arc.end());
        let native = arc.rational_bezier_decomposition().unwrap();
        assert_eq!(native.spans().len(), 1);
        assert_eq!(native.spans()[0].curve().end(), arc.end());
    }

    /// Verify that cloning an arc reuses its retained sweep and chart evaluations.
    #[test]
    fn arc_clones_share_sweep_and_decomposition_caches() {
        let arc =
            CircularArc2::try_from_center(point(5, 0), point(0, 5), point(0, 0), false).unwrap();
        let clone = arc.clone();

        assert!(arc.retained_facts.sweep_kind.is_empty());
        assert!(arc.retained_facts.bezier_decomposition.is_empty());
        arc.rational_bezier_decomposition_with_policy(&CurveContext::STRICT)
            .unwrap();

        assert!(Arc::ptr_eq(&arc.retained_facts, &clone.retained_facts));
        assert!(!clone.retained_facts.sweep_kind.is_empty());
        assert!(!clone.retained_facts.bezier_decomposition.is_empty());
    }

    /// Require the rational charts of one decomposition to retain the same circle and
    /// implicit coefficients.
    #[test]
    fn one_arc_decomposition_shares_exact_conic_provenance() {
        let arc =
            CircularArc2::try_from_center(point(2, 0), point(2, 0), point(0, 0), false).unwrap();
        let decomposition = arc
            .rational_bezier_decomposition_with_policy(&CurveContext::STRICT)
            .unwrap()
            .into_value();
        let [first, second, third, fourth] = decomposition.spans() else {
            panic!("a full circle must retain four spans")
        };
        for span in [second, third, fourth] {
            assert!(triomphe::Arc::ptr_eq(
                first.curve().retained_circular_conic().unwrap(),
                span.curve().retained_circular_conic().unwrap(),
            ));
            assert!(triomphe::Arc::ptr_eq(
                first.curve().retained_implicit_quadratic_conic().unwrap(),
                span.curve().retained_implicit_quadratic_conic().unwrap(),
            ));
        }
    }

    /// Recover the supporting center of an independently constructed quarter arc with
    /// algebraic data.
    #[test]
    fn independent_algebraic_quarter_circle_recovers_minimal_center() {
        let half_sqrt_two = (Real::from(2_i8).sqrt().unwrap() / Real::from(2_i8)).unwrap();
        let curve = RationalQuadraticBezier2::try_unit_end_weights(
            point(1, 0),
            point(1, 1),
            point(0, 1),
            half_sqrt_two,
        )
        .unwrap();

        let Classification::Decided(Some(arc)) =
            rational_quadratic_circular_arc(&curve, &CurveContext::STRICT).unwrap()
        else {
            panic!("the canonical algebraic quarter circle must be recognized strictly")
        };
        assert_eq!(arc.center(), &point(0, 0));
        assert_eq!(arc.radius_squared_ref(), &Real::one());
        assert!(!arc.is_clockwise());
    }

    /// Confirm that mixed homogeneous weights can describe a regular major arc.
    #[test]
    fn mixed_weight_major_circle_is_recognized_without_a_projective_pole() {
        let half_sqrt_two = (Real::from(2_i8).sqrt().unwrap() / Real::from(2_i8)).unwrap();
        let curve = RationalQuadraticBezier2::try_unit_end_weights(
            point(1, 0),
            point(1, 1),
            point(0, 1),
            -half_sqrt_two,
        )
        .unwrap();

        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let Classification::Decided(Some(arc)) =
                rational_quadratic_circular_arc(&curve, &policy).unwrap()
            else {
                panic!("the pole-free mixed-weight major circle must be recognized")
            };
            assert_eq!(arc.center(), &point(0, 0));
            assert_eq!(arc.radius_squared_ref(), &Real::one());
            assert!(arc.is_clockwise());
            assert_eq!(
                arc.rational_bezier_decomposition_with_policy(&policy)
                    .unwrap()
                    .into_value()
                    .spans()
                    .len(),
                3,
            );
        }
    }

    /// Reject a single-arc interpretation when the quadratic denominator vanishes on the
    /// chart.
    #[test]
    fn mixed_weight_conic_with_a_projective_pole_is_not_a_regular_arc() {
        for middle_weight in [-Real::one(), -Real::from(2_i8)] {
            let curve = RationalQuadraticBezier2::try_unit_end_weights(
                point(1, 0),
                point(1, 1),
                point(0, 1),
                middle_weight,
            )
            .unwrap();
            for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                assert!(matches!(
                    rational_quadratic_circular_arc(&curve, &policy).unwrap(),
                    Classification::Decided(None)
                ));
            }
        }
    }

    /// The upper semicircle has a shared seam at 1/2. Neither a stored
    /// endpoint nor an interior chart value can bypass a denied query.
    /// At 1/4 the first chart has local parameter 1/2 and point (3/5,4/5).
    #[test]
    fn chart_query_denial() {
        let arc =
            CircularArc2::try_from_center(point(1, 0), point(-1, 0), point(0, 0), false).unwrap();
        let charts = arc.rational_bezier_decomposition().unwrap();
        for (parameter, expected) in [
            (Real::zero(), point(1, 0)),
            (fraction(1, 4), Point2::new(fraction(3, 5), fraction(4, 5))),
            (fraction(1, 2), point(0, 1)),
            (Real::one(), point(-1, 0)),
        ] {
            crate::test_support::after_denial(|| {
                assert!(
                    matches!(charts.point_at(&parameter),Err(crate::ExactCurveError::Blocked(reason))
                    if reason.operation()==crate::CurveOperation2::Evaluation && reason.reason()==crate::UncertaintyReason::BudgetExhausted)
                );
            });
            assert_eq!(charts.point_at(&parameter), Ok(expected));
        }
        assert!(matches!(
            charts.point_at(&Real::from(2)),
            Err(crate::ExactCurveError::Invalid {
                cause: crate::CurveError::InvalidCurveParameter,
                ..
            })
        ));
    }

    /// A cancelled display partition cannot become a completed subdivision
    /// or affect the independent native charts of the same semicircle.
    #[test]
    fn chart_display_cancel() {
        use hypersolve::work_budget::{
            CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
        };
        let arc =
            CircularArc2::try_from_center(point(1, 0), point(-1, 0), point(0, 0), false).unwrap();
        let query = || super::display_charts(&arc, &CurveContext::STRICT);
        let token = CancellationToken::new();
        let stopped =
            with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                let attempt = crate::storage::interrupt_workspace_for::<
                    super::CircularArcBezierSpan2,
                    _,
                >(2, 0, Some(token.clone()), query);
                assert!(
                    matches!(
                        attempt,
                        Ok(Classification::Uncertain(
                            crate::UncertaintyReason::BudgetExhausted
                        ))
                    ),
                    "{attempt:?}"
                );
            });
        assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert!(arc.retained_facts.bezier_decomposition.is_empty());
        let display = crate::test_support::decided(query().unwrap());
        assert_eq!(display.spans().len(), 2);
        assert_eq!(&display, arc.rational_bezier_decomposition().unwrap());
    }
}
