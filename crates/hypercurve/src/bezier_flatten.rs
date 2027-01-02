//! Piecewise-linear approximations of Bézier spans with exact-scalar vertices.
//!
//! The control hull must fit in the closed tolerance neighborhood of the
//! finite chord. Rational spans first require a denominator of constant
//! nonzero sign on the unit interval. Output records the requested distance,
//! number of edges and deepest subdivision used. Predicate decisions follow
//! the active policy. The certificate describes curve-to-chord distance and
//! carries no topology or binary64 rounding guarantee.
//!
//! An unavailable hull can justify subdivision. Refused storage for
//! projected controls or output vertices stops the operation. No prefix
//! is returned. The depth limit does not bound total work or memory.

use std::cmp::Ordering;

use hyperreal::{Real, RealSign};

use crate::classify::{compare_reals, is_zero, orient2_real_expr, real_sign};
use crate::policy::{decided_after_work, optional_predicate, projection_failure};
use crate::{
    BezierSubcurve2, Classification, CubicBezier2, Curve2, CurveContext, CurveError, CurvePath2,
    CurveResult, ExactCurveResult, Point2, QuadraticBezier2, UncertaintyReason,
};

/// Options for certified Bezier-to-polyline flattening.
#[derive(Clone, Debug, PartialEq)]
pub struct BezierFlatteningOptions {
    /// Positive curve-to-chord tolerance in model units.
    max_error: Real,
    /// Largest subdivision depth permitted for each source span.
    max_depth: usize,
}

impl BezierFlatteningOptions {
    /// Requires a nonzero depth limit and a positive error tolerance under
    /// the active predicate policy. An unresolved tolerance sign also fails
    /// construction. Depth zero denotes the unsplit span during traversal.
    pub fn try_new(max_error: Real, max_depth: usize) -> crate::ExactCurveResult<Self> {
        Self::try_new_with_policy(max_error, max_depth, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Construction,
                    cause,
                )
            })
    }

    /// [`Self::try_new`] under an explicit predicate policy.
    pub(crate) fn try_new_with_policy(
        max_error: Real,
        max_depth: usize,
        policy: &CurveContext,
    ) -> CurveResult<Self> {
        if max_depth == 0 {
            return Err(CurveError::InvalidFlatteningOptions);
        }
        match real_sign(&max_error, policy) {
            Some(RealSign::Positive) => Ok(Self {
                max_error,
                max_depth,
            }),
            Some(RealSign::Zero | RealSign::Negative) | None => {
                Err(CurveError::InvalidFlatteningOptions)
            }
        }
    }

    /// Returns the requested upper bound on curve-to-chord distance.
    pub const fn max_error(&self) -> &Real {
        &self.max_error
    }

    /// Returns the maximum recursive subdivision depth.
    pub const fn max_depth(&self) -> usize {
        self.max_depth
    }
}

/// Distance tolerance and subdivision statistics for an accepted polyline.
/// Each point of a span lies within the tolerance of its finite chord.
/// The closest chord point can have a different parameter. For example,
/// the cubic `(t³, 0)` lies on its unit chord but at `t = 1/2` its
/// abscissa differs from the linear interpolation by `3/8`.
///
/// The surrounding policy evaluation records whether any approximate terminal
/// was consumed. These fields alone cannot recover that certainty receipt.
#[derive(Clone, Debug, PartialEq)]
pub struct BezierFlatteningCertificate {
    /// Distance tolerance used by the accepted hull tests.
    max_error: Real,
    /// Number of successive edges in the returned vertex sequence.
    segment_count: usize,
    /// Greatest bisection level visited among the accepted spans.
    max_depth: usize,
}

impl BezierFlatteningCertificate {
    /// Returns the requested maximum curve-to-chord distance.
    pub const fn max_error(&self) -> &Real {
        &self.max_error
    }

    /// Returns the number of certified chord segments.
    pub const fn segment_count(&self) -> usize {
        self.segment_count
    }

    /// Returns the maximum recursive subdivision depth used by flattening.
    pub const fn max_depth(&self) -> usize {
        self.max_depth
    }
}

/// A flattened Bézier span with one initial point and one endpoint per
/// accepted chord. A chord with coincident ends retains both entries.
#[derive(Clone, Debug, PartialEq)]
pub struct CertifiedBezierPolyline2 {
    /// Exact-scalar vertices in traversal order.
    points: Vec<Point2>,
    /// Error tolerance and subdivision statistics for this output.
    certificate: BezierFlatteningCertificate,
}

/// A flattened curve or path with exact-scalar vertices. Consecutive
/// vertices that compare equal share one entry, including both ends of
/// a collapsed chord. Source fragments are counted before this step.
#[derive(Clone, Debug, PartialEq)]
pub struct CertifiedCurvePolyline2 {
    /// Exact-scalar vertices in traversal order.
    points: Vec<Point2>,
    /// Error tolerance and subdivision statistics for this output.
    certificate: BezierFlatteningCertificate,
    /// Number of native source spans or directly consumed chord fragments.
    source_fragment_count: usize,
}

impl CertifiedBezierPolyline2 {
    /// Returns the emitted polyline vertices.
    pub fn points(&self) -> &[Point2] {
        &self.points
    }

    /// Returns the flattening certificate.
    pub const fn certificate(&self) -> &BezierFlatteningCertificate {
        &self.certificate
    }
}

impl CertifiedCurvePolyline2 {
    /// Borrow the traversal vertices in their original `Real` coordinates.
    pub fn points(&self) -> &[Point2] {
        &self.points
    }

    /// Returns the aggregate certified chord-error bound and subdivision depth.
    pub const fn certificate(&self) -> &BezierFlatteningCertificate {
        &self.certificate
    }

    /// Count each native Bézier span and each retained chord consumed
    /// directly as an exact line, regardless of subdivision depth.
    pub const fn source_fragment_count(&self) -> usize {
        self.source_fragment_count
    }
}

impl QuadraticBezier2 {
    /// Tests each quadratic control hull under the active policy. On success the
    /// polyline carries exact-scalar vertices. Reaching the depth limit blocks subdivision.
    pub fn flatten_certified(
        &self,
        options: &BezierFlatteningOptions,
    ) -> crate::ExactCurveResult<CertifiedBezierPolyline2> {
        crate::ExactCurveError::decided_for(
            crate::CurveOperation2::Subdivision,
            crate::CurveFamily2::QuadraticBezier,
            self.flatten_certified_with_policy(options, &crate::policy::principal_context()),
        )
    }

    /// [`Self::flatten_certified`] under an explicit predicate policy.
    pub(crate) fn flatten_certified_with_policy(
        &self,
        options: &BezierFlatteningOptions,
        policy: &CurveContext,
    ) -> Classification<CertifiedBezierPolyline2> {
        flatten_curve(self.clone(), options, policy)
    }
}

impl CubicBezier2 {
    /// Tests each cubic control hull under the active policy. On success the
    /// polyline carries exact-scalar vertices. Reaching the depth limit blocks subdivision.
    pub fn flatten_certified(
        &self,
        options: &BezierFlatteningOptions,
    ) -> crate::ExactCurveResult<CertifiedBezierPolyline2> {
        crate::ExactCurveError::decided_for(
            crate::CurveOperation2::Subdivision,
            crate::CurveFamily2::CubicBezier,
            self.flatten_certified_with_policy(options, &crate::policy::principal_context()),
        )
    }

    /// [`Self::flatten_certified`] under an explicit predicate policy.
    pub(crate) fn flatten_certified_with_policy(
        &self,
        options: &BezierFlatteningOptions,
        policy: &CurveContext,
    ) -> Classification<CertifiedBezierPolyline2> {
        flatten_curve(self.clone(), options, policy)
    }
}

impl BezierSubcurve2 {
    /// Flattens any materialized polynomial or rational Bezier span to exact-scalar chords.
    ///
    /// Rational spans must have a certified nonzero denominator. Subdivision
    /// establishes a finite control hull separately for each emitted chord.
    pub(crate) fn flatten_certified_with_policy(
        &self,
        options: &BezierFlatteningOptions,
        policy: &CurveContext,
    ) -> Classification<CertifiedBezierPolyline2> {
        flatten_curve(self.clone(), options, policy)
    }
}

impl Curve2 {
    /// Flatten the curve's native Bézier spans in traversal order. A
    /// retained chord with an exact line image can contribute its ends
    /// directly after its policy check. Failed promotion, unresolved
    /// hull tests or exhausted subdivision return no partial polyline.
    pub fn segment_certified(
        &self,
        options: &BezierFlatteningOptions,
    ) -> crate::ExactCurveResult<CertifiedCurvePolyline2> {
        self.segment_certified_with_policy(options, &crate::policy::principal_context())
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Subdivision, value)
            })
    }

    /// [`Self::segment_certified`] under an explicit predicate policy.
    pub(crate) fn segment_certified_with_policy(
        &self,
        options: &BezierFlatteningOptions,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<CertifiedCurvePolyline2>> {
        segment_curves(std::slice::from_ref(self), options, policy)
    }
}

impl CurvePath2 {
    /// Apply [`Curve2::segment_certified`] across the path and coalesce
    /// adjacent equal vertices, including shared joins. The certificate
    /// records the greatest depth used by any span. Failure on any curve
    /// withholds the entire output.
    pub fn segment_certified(
        &self,
        options: &BezierFlatteningOptions,
    ) -> crate::ExactCurveResult<CertifiedCurvePolyline2> {
        self.segment_certified_with_policy(options, &crate::policy::principal_context())
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Subdivision, value)
            })
    }

    /// [`Self::segment_certified`] under an explicit predicate policy.
    pub(crate) fn segment_certified_with_policy(
        &self,
        options: &BezierFlatteningOptions,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<CertifiedCurvePolyline2>> {
        segment_curves(self.curves(), options, policy)
    }
}

/// Control vertices in parameter order. Fixed-degree spans lend their
/// fields directly. General rational spans lend a complete projected net.
pub(crate) enum HullControls<'a> {
    /// Endpoints and middle control of a polynomial or rational quadratic.
    Quadratic(
        /// The middle entry can lie off the curve. It must still fit inside the chord capsule.
        [&'a Point2; 3],
    ),
    /// Endpoints and two interior controls of a polynomial cubic.
    Cubic(
        /// Both interior points constrain the chord even when the endpoints coincide.
        [&'a Point2; 4],
    ),
    /// Finite affine controls in the order of the homogeneous coefficients.
    Projected(
        /// The full net shares a nonzero weight sign so the rational span lies in its convex hull.
        &'a [Point2],
    ),
}

impl HullControls<'_> {
    /// Visit the borrowed vertices from either end without a temporary vector.
    pub(crate) fn iter(&self) -> impl DoubleEndedIterator<Item = &Point2> {
        let (fixed, projected): (&[&Point2], &[Point2]) = match self {
            Self::Quadratic(points) => (points, &[]),
            Self::Cubic(points) => (points, &[]),
            Self::Projected(points) => (&[], points),
        };
        fixed.iter().copied().chain(projected)
    }
}

/// Operations needed to prove a finite control hull and bisect its unit chart.
trait FlattenableBezier: Clone {
    /// Start of the oriented chord in model coordinates.
    fn start(&self) -> &Point2;
    /// End of the oriented chord in model coordinates.
    fn end(&self) -> &Point2;
    /// Ordered affine control vertices if their convex hull encloses the span.
    fn controls(&self, policy: &CurveContext) -> Classification<Option<HullControls<'_>>>;
    /// Restricts the chart to its two halves in traversal order.
    fn split_half(&self, policy: &CurveContext) -> Result<(Self, Self), UncertaintyReason>;
    /// Polynomial spans are finite throughout. Rational spans override the domain check.
    fn certify_finite_domain(&self) -> Result<(), UncertaintyReason> {
        Ok(())
    }
}

impl FlattenableBezier for QuadraticBezier2 {
    /// First endpoint of the represented span.
    fn start(&self) -> &Point2 {
        self.start()
    }

    /// Last endpoint of the represented span.
    fn end(&self) -> &Point2 {
        self.end()
    }

    /// Returns the three polynomial controls in traversal order.
    fn controls(&self, _policy: &CurveContext) -> Classification<Option<HullControls<'_>>> {
        Classification::Decided(Some(HullControls::Quadratic(self.control_points())))
    }

    /// Bisect by de Casteljau and preserve any interrupted line proof.
    fn split_half(&self, _policy: &CurveContext) -> Result<(Self, Self), UncertaintyReason> {
        self.split_at_exact(half()?)
            .map_err(crate::policy::projection_reason)
    }
}

impl FlattenableBezier for CubicBezier2 {
    /// First endpoint of the represented span.
    fn start(&self) -> &Point2 {
        self.start()
    }

    /// Last endpoint of the represented span.
    fn end(&self) -> &Point2 {
        self.end()
    }

    /// Returns the four polynomial controls in traversal order.
    fn controls(&self, _policy: &CurveContext) -> Classification<Option<HullControls<'_>>> {
        Classification::Decided(Some(HullControls::Cubic(self.control_points())))
    }

    /// Uses exact de Casteljau interpolation at one half.
    fn split_half(&self, _policy: &CurveContext) -> Result<(Self, Self), UncertaintyReason> {
        self.split_at_exact(half()?)
            .map_err(crate::policy::projection_reason)
    }
}

impl BezierSubcurve2 {
    /// Borrow a control hull covering the finite unit span. Rational controls
    /// require weights of one nonzero sign. A geometric decline allows
    /// subdivision, while work or storage refusal must reach the caller.
    pub(crate) fn convex_hull_controls(
        &self,
        policy: &CurveContext,
    ) -> Classification<Option<HullControls<'_>>> {
        decided!(decided_after_work(()));
        let hull = match self {
            Self::Quadratic(curve) => HullControls::Quadratic(curve.control_points()),
            Self::Cubic(curve) => HullControls::Cubic(curve.control_points()),
            Self::RationalQuadratic(curve) => {
                if crate::bezier_fit::weights_known_same_nonzero_sign(curve.weights(), policy)
                    != Some(true)
                {
                    return decided_after_work(None);
                }
                HullControls::Quadratic(curve.control_points())
            }
            Self::Rational(curve) => {
                if decided!(optional_predicate(curve.control_weight_sign())).is_none() {
                    return Classification::Decided(None);
                }
                return optional_predicate(curve.project_affine_controls())
                    .map(|points| points.map(HullControls::Projected));
            }
        };
        decided_after_work(Some(hull))
    }
}

impl FlattenableBezier for BezierSubcurve2 {
    /// First endpoint of the represented span.
    fn start(&self) -> &Point2 {
        self.start()
    }

    /// Last endpoint of the represented span.
    fn end(&self) -> &Point2 {
        self.end()
    }

    /// Uses the finite affine hull for the selected materialized family.
    fn controls(&self, policy: &CurveContext) -> Classification<Option<HullControls<'_>>> {
        self.convex_hull_controls(policy)
    }

    /// Restrict both halves in traversal order. Preserve resource and
    /// projection failures. Other restriction errors leave the split unsupported.
    fn split_half(&self, policy: &CurveContext) -> Result<(Self, Self), UncertaintyReason> {
        let half = half()?;
        let restrict = |start, end| match self
            .subcurve_between_exact(start, end, policy)
            .unwrap_or_else(projection_failure)
        {
            Classification::Decided(curve) => Ok(curve),
            Classification::Uncertain(reason) => Err(reason),
        };
        Ok((
            restrict(&Real::zero(), &half)?,
            restrict(&half, &Real::one())?,
        ))
    }

    /// Require a strictly signed denominator throughout each rational unit span.
    /// A failed promotion blocks flattening before the first vertex is emitted.
    fn certify_finite_domain(&self) -> Result<(), UncertaintyReason> {
        let sign = match self {
            Self::Quadratic(_) | Self::Cubic(_) => return Ok(()),
            Self::RationalQuadratic(curve) => crate::RationalBezier2::try_from(curve)
                .map(|span| span.denominator_sign(&crate::CurveParameterRange2::unit()))
                .unwrap_or_else(projection_failure),
            Self::Rational(curve) => curve.denominator_sign(&crate::CurveParameterRange2::unit()),
        };
        match sign {
            Classification::Decided(RealSign::Positive | RealSign::Negative) => Ok(()),
            Classification::Decided(RealSign::Zero) => Err(UncertaintyReason::Boundary),
            Classification::Uncertain(reason) => Err(reason),
        }
    }
}

/// Checks the full parameter domain, then publishes vertices and statistics after every leaf succeeds.
fn flatten_curve<C>(
    curve: C,
    options: &BezierFlatteningOptions,
    policy: &CurveContext,
) -> Classification<CertifiedBezierPolyline2>
where
    C: FlattenableBezier,
{
    decided!(decided_after_work(()));
    if let Err(reason) = curve.certify_finite_domain() {
        return Classification::Uncertain(reason);
    }
    let mut points = decided!(crate::storage::singleton(curve.start().clone()));
    let max_error_squared = options.max_error() * options.max_error();
    let mut max_depth_used = 0_usize;
    if let Err(reason) = flatten_recursive(
        curve,
        &max_error_squared,
        options.max_depth(),
        0,
        policy,
        &mut points,
        &mut max_depth_used,
    ) {
        return Classification::Uncertain(reason);
    }
    let segment_count = points.len().saturating_sub(1);
    decided_after_work(CertifiedBezierPolyline2 {
        points,
        certificate: BezierFlatteningCertificate {
            max_error: options.max_error().clone(),
            segment_count,
            max_depth: max_depth_used,
        },
    })
}

/// Consumes exact-line chords directly or lowers curves to native spans, deduplicating consecutive equal vertices.
fn segment_curves(
    curves: &[Curve2],
    options: &BezierFlatteningOptions,
    policy: &CurveContext,
) -> ExactCurveResult<Classification<CertifiedCurvePolyline2>> {
    decided!(decided_after_work(()), Ok);
    let mut points = Vec::new();
    let mut max_depth = 0_usize;
    let mut source_fragment_count = 0;
    let mut append = |point: &Point2| {
        if points.last() == Some(point) {
            return Classification::Decided(());
        }
        crate::storage::push(&mut points, point.clone())
    };
    for curve in curves {
        // The line image is sufficient for segmentation. Keep the retained
        // chord's parameter chart on the curve; no native parameter map is
        // invented for this output adapter.
        if let Some(crate::BezierSplitFragment2::AlgebraicChord(chord)) = curve.retained_fragment()
        {
            chord.validate_policy(policy).map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Subdivision,
                    curve.family(),
                    cause,
                )
            })?;
            if let Some(line) = chord.exact_line() {
                decided!(append(line.start()), Ok);
                decided!(append(line.end()), Ok);
                source_fragment_count += 1;
                continue;
            }
        }
        let fragments = decided!(curve.native_bezier_fragments_raw(policy)?, Ok);
        source_fragment_count += fragments.len();
        for fragment in fragments {
            let polyline = decided!(
                fragment
                    .native_curve()
                    .flatten_certified_with_policy(options, policy),
                Ok
            );
            max_depth = max_depth.max(polyline.certificate().max_depth());
            for point in polyline.points() {
                decided!(append(point), Ok);
            }
        }
    }
    let segment_count = points.len().saturating_sub(1);
    Ok(decided_after_work(CertifiedCurvePolyline2 {
        points,
        certificate: BezierFlatteningCertificate {
            max_error: options.max_error().clone(),
            segment_count,
            max_depth,
        },
        source_fragment_count,
    }))
}

/// Visits the left half first and appends accepted endpoints. Failure discards the enclosing result.
fn flatten_recursive<C>(
    curve: C,
    max_error_squared: &Real,
    max_depth: usize,
    depth: usize,
    policy: &CurveContext,
    points: &mut Vec<Point2>,
    max_depth_used: &mut usize,
) -> Result<(), UncertaintyReason>
where
    C: FlattenableBezier,
{
    *max_depth_used = (*max_depth_used).max(depth);
    if curve_is_flat(&curve, max_error_squared, policy)? {
        return match crate::storage::push(points, curve.end().clone()) {
            Classification::Decided(()) => Ok(()),
            Classification::Uncertain(reason) => Err(reason),
        };
    }
    if depth >= max_depth {
        return Err(UncertaintyReason::BudgetExhausted);
    }
    let (left, right) = curve.split_half(policy)?;
    flatten_recursive(
        left,
        max_error_squared,
        max_depth,
        depth + 1,
        policy,
        points,
        max_depth_used,
    )?;
    flatten_recursive(
        right,
        max_error_squared,
        max_depth,
        depth + 1,
        policy,
        points,
        max_depth_used,
    )
}

/// The closed tolerance neighborhood of a segment is convex, so testing
/// all controls suffices. For coincident ends use one disk. Otherwise the
/// dot product selects the nearer endpoint outside the chord or the
/// perpendicular distance inside it. Compare squared quantities to avoid
/// a square root. An unavailable hull requests subdivision.
fn curve_is_flat<C>(
    curve: &C,
    max_error_squared: &Real,
    policy: &CurveContext,
) -> Result<bool, UncertaintyReason>
where
    C: FlattenableBezier,
{
    let controls = match crate::policy::classification_after_work(curve.controls(policy)) {
        Classification::Decided(Some(controls)) => controls,
        Classification::Decided(None) => return Ok(false),
        Classification::Uncertain(reason) => return Err(reason),
    };
    if is_zero(&curve.start().distance_squared(curve.end()), policy) == Some(true) {
        for point in controls.iter() {
            if !squared_distance_within(point, curve.start(), max_error_squared, policy)? {
                return Ok(false);
            }
        }
        return Ok(true);
    }

    let chord_length_squared = curve.start().distance_squared(curve.end());
    let threshold = max_error_squared * &chord_length_squared;
    let dx = curve.end().x() - curve.start().x();
    let dy = curve.end().y() - curve.start().y();
    let mut interior = controls.iter();
    interior.next();
    interior.next_back();
    for point in interior.rev() {
        // Distance to the supporting line alone misses collinear overshoot.
        // The convex capsule around the finite chord must contain each control.
        let along = (point.x() - curve.start().x()) * &dx + (point.y() - curve.start().y()) * &dy;
        let endpoint = match compare_reals(&along, &Real::zero(), policy) {
            Some(Ordering::Less) => Some(curve.start()),
            Some(_) => match compare_reals(&along, &chord_length_squared, policy) {
                Some(Ordering::Greater) => Some(curve.end()),
                Some(_) => None,
                None => return Err(UncertaintyReason::Ordering),
            },
            None => return Err(UncertaintyReason::Ordering),
        };
        if let Some(endpoint) = endpoint {
            if !squared_distance_within(point, endpoint, max_error_squared, policy)? {
                return Ok(false);
            }
            continue;
        }
        let signed_area = orient2_real_expr(curve.start(), curve.end(), point);
        let area_squared = &signed_area * &signed_area;
        match compare_reals(&area_squared, &threshold, policy) {
            Some(Ordering::Less | Ordering::Equal) => {}
            Some(Ordering::Greater) => return Ok(false),
            None => return Err(UncertaintyReason::Ordering),
        }
    }
    Ok(true)
}

/// Compares squared model-space distance to the squared closed-disk radius under the supplied policy.
fn squared_distance_within(
    point: &Point2,
    center: &Point2,
    max_error_squared: &Real,
    policy: &CurveContext,
) -> Result<bool, UncertaintyReason> {
    match compare_reals(&point.distance_squared(center), max_error_squared, policy) {
        Some(Ordering::Less | Ordering::Equal) => Ok(true),
        Some(Ordering::Greater) => Ok(false),
        None => Err(UncertaintyReason::Ordering),
    }
}

/// Builds the exact rational midpoint parameter for bisection.
fn half() -> Result<Real, UncertaintyReason> {
    (Real::one() / Real::from(2_i8)).map_err(|_| UncertaintyReason::Unsupported)
}

/// Hull and subdivision witnesses for polynomial and homogeneous controls.
#[cfg(test)]
mod tests {
    use super::*;

    use crate::test_support::point;

    #[test]
    /// Checks all eight controls of the two halves of an evenly spaced cubic.
    fn cubic_half_split_keeps_exact_de_casteljau_values() {
        let curve = CubicBezier2::new(point(0, 0), point(2, 0), point(4, 0), point(6, 0));
        let (left, right) = curve.split_half(&CurveContext::STRICT).unwrap();

        let left_controls = left
            .control_points()
            .into_iter()
            .cloned()
            .collect::<Vec<_>>();
        let right_controls = right
            .control_points()
            .into_iter()
            .cloned()
            .collect::<Vec<_>>();
        assert_eq!(
            left_controls,
            vec![point(0, 0), point(1, 0), point(2, 0), point(3, 0)]
        );
        assert_eq!(
            right_controls,
            vec![point(3, 0), point(4, 0), point(5, 0), point(6, 0)]
        );
    }

    #[test]
    /// An already flat span uses the root depth and emits one edge.
    fn flatten_certificate_evidence_actual_depth_used() {
        let policy = CurveContext::STRICT;
        let options =
            BezierFlatteningOptions::try_new_with_policy(Real::one(), 8, &policy).unwrap();
        let curve = QuadraticBezier2::new(point(0, 0), point(1, 0), point(2, 0));

        let Classification::Decided(polyline) =
            curve.flatten_certified_with_policy(&options, &policy)
        else {
            panic!("flat line-image quadratic should certify without subdivision");
        };

        assert_eq!(polyline.points(), &[point(0, 0), point(2, 0)]);
        assert_eq!(polyline.certificate().segment_count(), 1);
        assert_eq!(polyline.certificate().max_depth(), 0);
    }

    /// For x = 8t(1−t) both ends are zero and the turning point is 2.
    /// The control at 4 fits the closed radius-four disk. A radius of
    /// one forces a split into two monotone line images.
    #[test]
    fn coincident_ends_use_the_closed_endpoint_disk() {
        let span = QuadraticBezier2::new(point(0, 0), point(4, 0), point(0, 0));
        let curve = Curve2::try_from(span.clone()).unwrap();
        for policy in [
            crate::PredicatePolicy::STRICT,
            crate::PredicatePolicy::APPROXIMATE_512,
        ] {
            crate::evaluate_under(policy, || {
                let loose = BezierFlatteningOptions::try_new(r!(4), 1).unwrap();
                let chord = span.flatten_certified(&loose).unwrap();
                assert_eq!(chord.points(), &[point(0, 0), point(0, 0)]);
                assert_eq!(chord.certificate().segment_count(), 1);
                assert_eq!(chord.certificate().max_depth(), 0);
                let single = curve.segment_certified(&loose).unwrap();
                assert_eq!(single.points(), &[point(0, 0)]);
                assert_eq!(single.certificate().segment_count(), 0);
                assert_eq!(single.source_fragment_count(), 1);

                let tight = BezierFlatteningOptions::try_new(Real::one(), 1).unwrap();
                let split = curve.segment_certified(&tight).unwrap();
                assert_eq!(split.points(), &[point(0, 0), point(2, 0), point(0, 0)]);
                assert_eq!(split.certificate().segment_count(), 2);
                assert_eq!(split.certificate().max_depth(), 1);
                assert_eq!(split.source_fragment_count(), 1);
            })
            .certified()
            .unwrap();
        }
    }

    #[test]
    /// Mixed weights admit local hulls on a finite chart, including after degree elevation. A pole blocks output.
    fn homogeneous_representation_flattens_finite_mixed_controls() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let half = r!(1 / 2);
            let options =
                BezierFlatteningOptions::try_new_with_policy(half.clone(), 12, &policy).unwrap();
            let quadratic = BezierSubcurve2::RationalQuadratic(
                crate::RationalQuadraticBezier2::try_unit_end_weights(
                    point(0, 0),
                    point(1, 1),
                    point(2, 0),
                    -&half,
                )
                .unwrap(),
            );
            let flatten = || quadratic.flatten_certified_with_policy(&options, &policy);
            assert!(matches!(
                crate::storage::refuse_workspace_for::<Point2, _>(3, flatten),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
            let native = crate::test_support::decided(flatten());
            assert!(native.points().contains(&point(1, -1)));
            let curve = crate::RationalBezier2::try_new(
                vec![point(0, 0), point(1, 1), point(2, 0)],
                vec![Real::one(), -half, Real::one()],
            )
            .unwrap();
            let elevated = curve.elevated_to_degree(3).unwrap();
            for curve in [curve, elevated] {
                let span = BezierSubcurve2::Rational(curve);
                let Classification::Decided(polyline) =
                    span.flatten_certified_with_policy(&options, &policy)
                else {
                    panic!("a finite mixed-weight curve must admit local hulls");
                };
                assert_eq!(polyline.points().first(), Some(&point(0, 0)));
                assert_eq!(polyline.points().last(), Some(&point(2, 0)));
                assert!(polyline.points().contains(&point(1, -1)));
                assert!(polyline.certificate().max_depth() > 0);
            }
            let pole = BezierSubcurve2::Rational(
                crate::RationalBezier2::try_new(
                    vec![point(0, 0), point(1, 1), point(2, 0)],
                    vec![Real::one(), Real::from(-2), Real::one()],
                )
                .unwrap(),
            );
            assert!(matches!(
                pole.flatten_certified_with_policy(&options, &policy),
                Classification::Uncertain(_)
            ));
        }
    }

    #[test]
    /// Requires a vertex beyond the chord endpoint where the quadratic doubles back.
    fn flatness_certificate_covers_collinear_overshoot() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let options =
                BezierFlatteningOptions::try_new_with_policy(r!(1 / 16), 12, &policy).unwrap();
            let curve = QuadraticBezier2::new(point(0, 0), point(4, 0), point(1, 0));
            let Classification::Decided(polyline) =
                curve.flatten_certified_with_policy(&options, &policy)
            else {
                panic!("a retracing quadratic must admit certified finite chords");
            };
            assert!(polyline.points().iter().any(|point| {
                compare_reals(point.x(), &Real::from(2), &policy) == Some(Ordering::Greater)
            }));
            assert!(polyline.certificate().segment_count() > 1);
        }
    }

    /// One chord covers the parabola at tolerance one. A refused hull
    /// must not cause extra subdivision. Reject initial storage, leaf
    /// growth and aggregate growth before retrying the same curve.
    #[test]
    fn certified_chord_storage() {
        use crate::storage::with_refused_workspace;
        use crate::test_support::{after_denial, homogeneous_parabola};
        use crate::{
            CancellationToken, CurveOperation2, ExactCurveError, PredicatePolicy, WorkBudget,
            WorkKind,
        };

        let options = BezierFlatteningOptions::try_new(Real::one(), 8).unwrap();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let curve = Curve2::try_from(homogeneous_parabola()).unwrap();
            curve.native_bezier_fragments().unwrap();
            let query = || curve.segment_certified(&options);
            let stopped = |reason| {
                Err(ExactCurveError::blocked_unattributed(
                    CurveOperation2::Subdivision,
                    reason,
                ))
            };
            let denied = stopped(UncertaintyReason::BudgetExhausted);
            let token = CancellationToken::new();
            let attempt = crate::evaluate_with_cancellable_budget(
                policy,
                WorkBudget::UNLIMITED,
                &token,
                || {
                    assert_eq!(
                        crate::storage::interrupt_workspace(3, 0, Some(token.clone()), query),
                        denied
                    );
                },
            );
            assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
            let output = crate::evaluate_under(policy, || {
                let refused = stopped(UncertaintyReason::StorageUnavailable);
                assert_eq!(with_refused_workspace(3, 0, query), refused);
                for skip in 0..3 {
                    assert_eq!(with_refused_workspace(1, skip, query), refused);
                }
                query()
            })
            .certified()
            .unwrap()
            .unwrap();
            assert_eq!(output.points(), &[point(0, 0), point(2, 1)]);
            assert_eq!(output.certificate().segment_count(), 1);
            assert_eq!(output.certificate().max_depth(), 0);
            assert_eq!(output.certificate().max_error(), &Real::one());
            assert_eq!(output.source_fragment_count(), 1);
            after_denial(|| assert_eq!(query(), denied));
            assert_eq!(query().unwrap(), output);
        }
    }
}
