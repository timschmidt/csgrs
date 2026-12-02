//! Piecewise-linear approximations of Bézier spans with exact-scalar vertices.
//!
//! The control hull must fit in the closed tolerance neighborhood of the
//! finite chord. Rational spans first require a denominator of constant
//! nonzero sign on the unit interval. Output records the requested distance,
//! number of edges and deepest subdivision used. Predicate decisions follow
//! the active policy. The certificate describes curve-to-chord distance and
//! carries no topology or binary64 rounding guarantee.

use std::cmp::Ordering;

use hyperreal::{Real, RealSign};

use crate::classify::{compare_reals, is_zero, orient2_real_expr, real_sign};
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

/// A polyline produced by certified Bezier flattening.
#[derive(Clone, Debug, PartialEq)]
pub struct CertifiedBezierPolyline2 {
    /// Exact-scalar vertices in traversal order.
    points: Vec<Point2>,
    /// Error tolerance and subdivision statistics for this output.
    certificate: BezierFlatteningCertificate,
}

/// An exact-scalar polyline produced by certified subdivision of a top-level curve or path.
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
    /// Returns exact `Real` vertices; no finite scalar conversion occurs.
    pub fn points(&self) -> &[Point2] {
        &self.points
    }

    /// Returns the aggregate certified chord-error bound and subdivision depth.
    pub const fn certificate(&self) -> &BezierFlatteningCertificate {
        &self.certificate
    }

    /// Returns the number of native Bezier/conic spans covered by the certificate.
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
    /// Segments this top-level curve into exact-scalar chords with a certified error bound.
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
    /// Segments every retained span in this path without converting coordinates to `f64`.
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

/// Operations needed to prove a finite control hull and bisect its unit chart.
trait FlattenableBezier: Clone {
    /// Start of the oriented chord in model coordinates.
    fn start(&self) -> &Point2;
    /// End of the oriented chord in model coordinates.
    fn end(&self) -> &Point2;
    /// Ordered affine control vertices if their convex hull encloses the span.
    fn controls(&self, policy: &CurveContext) -> Option<Vec<&Point2>>;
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
    fn controls(&self, _policy: &CurveContext) -> Option<Vec<&Point2>> {
        Some(self.control_points().into_iter().collect())
    }

    /// Uses exact de Casteljau interpolation at one half.
    fn split_half(&self, _policy: &CurveContext) -> Result<(Self, Self), UncertaintyReason> {
        Ok(self.split_at_exact(half()?))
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
    fn controls(&self, _policy: &CurveContext) -> Option<Vec<&Point2>> {
        Some(self.control_points().into_iter().collect())
    }

    /// Uses exact de Casteljau interpolation at one half.
    fn split_half(&self, _policy: &CurveContext) -> Result<(Self, Self), UncertaintyReason> {
        Ok(self.split_at_exact(half()?))
    }
}

impl BezierSubcurve2 {
    /// Returns the affine controls when their convex hull contains the finite
    /// unit span. Rational charts require common nonzero weight sign and
    /// finite affine controls. Subdivision can make that proof available.
    pub(crate) fn convex_hull_controls(&self, policy: &CurveContext) -> Option<Vec<&Point2>> {
        Some(match self {
            Self::Quadratic(curve) => curve.control_points().into_iter().collect(),
            Self::Cubic(curve) => curve.control_points().into_iter().collect(),
            Self::RationalQuadratic(curve) => {
                let weights = curve.weights();
                let sign = real_sign(weights[0], policy)?;
                if sign == RealSign::Zero
                    || weights[1..]
                        .iter()
                        .any(|weight| real_sign(weight, policy) != Some(sign))
                {
                    return None;
                }
                curve.control_points().into_iter().collect()
            }
            Self::Rational(curve) => {
                if !matches!(curve.control_weight_sign(), Classification::Decided(_)) {
                    return None;
                }
                curve.affine_control_points()?.iter().collect()
            }
        })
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
    fn controls(&self, policy: &CurveContext) -> Option<Vec<&Point2>> {
        self.convex_hull_controls(policy)
    }

    /// Restricts both half charts and propagates undecided classifications. A failed restriction maps to unsupported.
    fn split_half(&self, policy: &CurveContext) -> Result<(Self, Self), UncertaintyReason> {
        let half = half()?;
        let left = match self.subcurve_between_exact(&Real::zero(), &half, policy) {
            Ok(Classification::Decided(curve)) => curve,
            Ok(Classification::Uncertain(reason)) => return Err(reason),
            Err(_) => return Err(UncertaintyReason::Unsupported),
        };
        let right = match self.subcurve_between_exact(&half, &Real::one(), policy) {
            Ok(Classification::Decided(curve)) => curve,
            Ok(Classification::Uncertain(reason)) => return Err(reason),
            Err(_) => return Err(UncertaintyReason::Unsupported),
        };
        Ok((left, right))
    }

    /// Requires a positive or negative denominator throughout each rational unit span.
    fn certify_finite_domain(&self) -> Result<(), UncertaintyReason> {
        let sign = match self {
            Self::Quadratic(_) | Self::Cubic(_) => return Ok(()),
            Self::RationalQuadratic(curve) => crate::RationalBezier2::from(curve.clone())
                .denominator_sign(&crate::CurveParameterRange2::unit()),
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
    if let Err(reason) = curve.certify_finite_domain() {
        return Classification::Uncertain(reason);
    }
    let mut points = vec![curve.start().clone()];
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
    Classification::Decided(CertifiedBezierPolyline2 {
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
    let mut points = Vec::new();
    let mut max_depth = 0_usize;
    let mut source_fragment_count = 0;
    let mut append = |point: &Point2| {
        if points.last() != Some(point) {
            points.push(point.clone());
        }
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
                append(line.start());
                append(line.end());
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
                append(point);
            }
        }
    }
    let segment_count = points.len().saturating_sub(1);
    Ok(Classification::Decided(CertifiedCurvePolyline2 {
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
        points.push(curve.end().clone());
        return Ok(());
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

/// Checks the control polygon against the chord strip and endpoint disks. Inconclusive ordering stops the proof.
fn curve_is_flat<C>(
    curve: &C,
    max_error_squared: &Real,
    policy: &CurveContext,
) -> Result<bool, UncertaintyReason>
where
    C: FlattenableBezier,
{
    let Some(controls) = curve.controls(policy) else {
        return Ok(false);
    };
    if is_zero(&curve.start().distance_squared(curve.end()), policy) == Some(true) {
        for point in &controls {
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
    for point in controls.into_iter().skip(1).rev().skip(1) {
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

    /// Builds an exact integer Cartesian point.
    fn point(x: i32, y: i32) -> Point2 {
        Point2::new(Real::from(x), Real::from(y))
    }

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

    #[test]
    /// Mixed weights admit local hulls on a finite chart, including after degree elevation. A pole blocks output.
    fn homogeneous_representation_flattens_finite_mixed_controls() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let half = r!(1 / 2);
            let options =
                BezierFlatteningOptions::try_new_with_policy(half.clone(), 12, &policy).unwrap();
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
}
