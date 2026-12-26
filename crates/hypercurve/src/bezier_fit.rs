//! Certified zero-error fits for Bezier and rational-conic boundary data.
//!
//! This module keeps only the primitive cases needed by Bezier boolean and
//! offset work: a Bezier/conic image can be proven to be exactly one point or
//! exactly one endpoint line segment, and a certified flattened Bezier polyline
//! can be proven to have the same zero-error primitive image. These are proof
//! objects for primitive-image decisions. A polyline fit retains the original
//! flattening bound separately. Under a provisional policy, consult the receipt
//! from [`crate::evaluate_under`] for the certainty of the predicates used.
//! A denied work scope blocks positive and negative fit decisions, including
//! reuse of a retained line image. The entry and publication checks do not
//! set a limit on control count or temporary storage.

use hyperreal::{Real, RealSign};

use crate::classify::{classify_oriented_line, is_zero, real_sign};
use crate::{
    Aabb2, BezierFlatteningCertificate, CertifiedBezierPolyline2, Classification, CubicBezier2,
    CurveContext, CurveError, CurveResult, LineSeg2, LineSide, Point2, QuadraticBezier2,
    RationalBezier2, RationalQuadraticBezier2, UncertaintyReason,
};

/// Error metric used by a zero-error primitive fit.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BezierFitErrorMetric {
    /// Exact Euclidean point-to-primitive distance with a zero bound.
    ExactEuclideanDistance,
}

/// Proof status for a Bezier fitting error bound.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BezierFitBoundKind {
    /// The bound is proved exactly by symbolic predicates.
    ProvenExact,
}

/// Certificate attached to a zero-error Bezier primitive fit.
#[derive(Clone, Debug, PartialEq)]
pub struct BezierFitCertificate {
    /// Inclusive control or polyline vertex index of the fitted range.
    source_start: usize,
    /// Exclusive end of the fitted control or vertex range.
    source_end: usize,
    /// Zero distance from the fitted source image to its primitive.
    fit_error_bound: Real,
    /// Requested curve-to-chord error of the prior flattening, if present.
    source_flattening_error: Option<Real>,
    /// Greatest subdivision depth used, when the input was a flattened polyline.
    source_flattening_max_depth: Option<usize>,
    /// Predicate policy selected when constructing the fit.
    construction_policy: CurveContext,
    /// Distance used to express the primitive fit error.
    metric: BezierFitErrorMetric,
    /// Kind of evidence attached to the fit error.
    bound_kind: BezierFitBoundKind,
}

/// A Bezier or conic segment certified to be one exact affine point.
#[derive(Clone, Debug, PartialEq)]
pub struct CertifiedBezierPointImage2 {
    /// Represented singleton in the source coordinate system.
    point: Point2,
    /// Number of authored or retained controls covered by this fit.
    control_point_count: usize,
    /// Source range, fit bound and predicate policy inherited by consumers.
    fit_certificate: BezierFitCertificate,
}

/// A Bézier or conic with the endpoint segment as its exact geometric image.
/// Interior points can be visited more than once. A consumer that needs a
/// simple oriented edge must separately establish one-way traversal.
#[derive(Clone, Debug, PartialEq)]
pub struct CertifiedBezierLineImage2 {
    /// Source endpoint chord in traversal endpoint order.
    line: LineSeg2,
    /// Number of authored or retained controls covered by this fit.
    control_point_count: usize,
    /// Source range, fit bound and predicate policy inherited by consumers.
    fit_certificate: BezierFitCertificate,
}

/// Exact offset of a certified Bezier/conic line image.
#[derive(Clone, Debug, PartialEq)]
pub struct CertifiedBezierLineImageOffset2 {
    /// Displaced endpoint chord with the source chord direction.
    line: LineSeg2,
    /// Number of authored or retained controls covered by this fit.
    control_point_count: usize,
    /// Signed displacement along the left normal of the fitted chord.
    distance: Real,
    /// Source range, fit bound and predicate policy inherited by consumers.
    fit_certificate: BezierFitCertificate,
}

/// A zero-error line fit recovered from a certified flattened Bezier polyline.
#[derive(Clone, Debug, PartialEq)]
pub struct CertifiedBezierLineFit2 {
    /// Source endpoint chord in traversal endpoint order.
    line: LineSeg2,
    /// Prior curve-to-polyline error and subdivision evidence.
    source_certificate: BezierFlatteningCertificate,
    /// Source range, fit bound and predicate policy inherited by consumers.
    fit_certificate: BezierFitCertificate,
}

/// A zero-error point fit recovered from a certified flattened Bezier polyline.
#[derive(Clone, Debug, PartialEq)]
pub struct CertifiedBezierPointFit2 {
    /// Represented singleton in the source coordinate system.
    point: Point2,
    /// Prior curve-to-polyline error and subdivision evidence.
    source_certificate: BezierFlatteningCertificate,
    /// Source range, fit bound and predicate policy inherited by consumers.
    fit_certificate: BezierFitCertificate,
}

/// Exact offset of a certified zero-error line fit.
#[derive(Clone, Debug, PartialEq)]
pub struct CertifiedBezierLineOffset2 {
    /// Displaced endpoint chord with the source chord direction.
    line: LineSeg2,
    /// Prior curve-to-polyline error and subdivision evidence.
    source_certificate: BezierFlatteningCertificate,
    /// Signed displacement along the left normal of the fitted chord.
    distance: Real,
    /// Source range, fit bound and predicate policy inherited by consumers.
    fit_certificate: BezierFitCertificate,
}

/// Result of attempting a zero-error line fit.
#[derive(Clone, Debug, PartialEq)]
#[allow(clippy::large_enum_variant)]
pub enum BezierLineFitRelation {
    /// Every retained source vertex is certified on the fitted line segment.
    Fit(
        /// Endpoint chord with the original flattening certificate and the zero
        /// vertex-fit bound.
        CertifiedBezierLineFit2,
    ),
    /// At least one retained source vertex is certified off the fitted segment.
    NotLine,
}

/// Result of attempting a zero-error point fit.
#[derive(Clone, Debug, PartialEq)]
#[allow(clippy::large_enum_variant)]
pub enum BezierPointFitRelation {
    /// Every retained source vertex is certified equal to one point.
    Fit(
        /// Common vertex with the flattening error kept separate from the exact point
        /// fit.
        CertifiedBezierPointFit2,
    ),
    /// At least one retained source vertex is certified different from the point.
    NotPoint,
}

/// Result of attempting to fit the Bezier/conic object itself to a line.
#[derive(Clone, Debug, PartialEq)]
#[allow(clippy::large_enum_variant)]
pub enum BezierLineImageFitRelation {
    /// The curve covers the endpoint segment. Traversal multiplicity is unconstrained.
    Fit(
        /// Directed endpoint chord and the control-count and policy evidence for its
        /// image.
        CertifiedBezierLineImage2,
    ),
    /// No nondegenerate endpoint-segment fit was established.
    ///
    /// This includes coincident endpoints, so it does not certify a nonlinear
    /// image: a collapsed image may still admit an exact point fit.
    NotLine,
}

/// Result of attempting to fit the Bezier/conic object to one point.
#[derive(Clone, Debug, PartialEq)]
#[allow(clippy::large_enum_variant)]
pub enum BezierPointImageFitRelation {
    /// Every control point is certified equal to the endpoint point.
    Fit(
        /// Common control point and its exact image certificate, independent of any
        /// flattening.
        CertifiedBezierPointImage2,
    ),
    /// At least one control point is certified different from the endpoint point.
    NotPoint,
}

impl BezierFitCertificate {
    /// Record a zero primitive-fit bound, keeping prior flattening evidence
    /// separately when the input was a polyline.
    fn proven_exact(
        source_start: usize,
        source_end: usize,
        source_flattening_error: Option<Real>,
        source_flattening_max_depth: Option<usize>,
        construction_policy: &CurveContext,
    ) -> Self {
        Self {
            source_start,
            source_end,
            fit_error_bound: Real::zero(),
            source_flattening_error,
            source_flattening_max_depth,
            construction_policy: *construction_policy,
            metric: BezierFitErrorMetric::ExactEuclideanDistance,
            bound_kind: BezierFitBoundKind::ProvenExact,
        }
    }

    /// Returns the half-open start index of the fitted source range.
    pub const fn source_start(&self) -> usize {
        self.source_start
    }

    /// Returns the half-open end index of the fitted source range.
    pub const fn source_end(&self) -> usize {
        self.source_end
    }

    /// Returns the proven fit-error bound.
    pub const fn fit_error_bound(&self) -> &Real {
        &self.fit_error_bound
    }

    /// Returns the source curve-to-polyline flattening error, when applicable.
    pub const fn source_flattening_error(&self) -> Option<&Real> {
        self.source_flattening_error.as_ref()
    }

    /// Returns the deepest subdivision used by the source flattening, when applicable.
    pub const fn source_flattening_max_depth(&self) -> Option<usize> {
        self.source_flattening_max_depth
    }

    /// Returns the predicate policy under which this fit was proved.
    pub const fn construction_policy(&self) -> hyperlimit::PredicatePolicy {
        if self.construction_policy.selects_approximate_512() {
            hyperlimit::PredicatePolicy::APPROXIMATE_512
        } else {
            hyperlimit::PredicatePolicy::STRICT
        }
    }

    /// Returns the error metric certified by this fit.
    pub const fn metric(&self) -> BezierFitErrorMetric {
        self.metric
    }

    /// Return the kind of evidence recorded for the zero distance bound.
    pub const fn bound_kind(&self) -> BezierFitBoundKind {
        self.bound_kind
    }
}

impl CertifiedBezierPointImage2 {
    /// Returns the exact point image traced by the Bezier/conic.
    pub const fn point(&self) -> &Point2 {
        &self.point
    }

    /// Returns the number of source control points covered by the fit.
    pub const fn control_point_count(&self) -> usize {
        self.control_point_count
    }

    /// Returns the certificate proving this exact point-image fit.
    pub const fn fit_certificate(&self) -> &BezierFitCertificate {
        &self.fit_certificate
    }
}

impl CertifiedBezierLineImage2 {
    /// Returns the exact endpoint line segment traced by the Bezier/conic.
    pub const fn line(&self) -> &LineSeg2 {
        &self.line
    }

    /// Returns the number of source control points covered by the fit.
    pub const fn control_point_count(&self) -> usize {
        self.control_point_count
    }

    /// Returns the certificate proving this exact line-image fit.
    pub const fn fit_certificate(&self) -> &BezierFitCertificate {
        &self.fit_certificate
    }

    /// Offsets the certified line image exactly as a line primitive.
    pub fn offset_left_exact(
        &self,
        distance: Real,
    ) -> CurveResult<CertifiedBezierLineImageOffset2> {
        Ok(CertifiedBezierLineImageOffset2 {
            line: self.line.offset_left(distance.clone())?,
            control_point_count: self.control_point_count,
            distance,
            fit_certificate: self.fit_certificate.clone(),
        })
    }

    /// Offset right of the directed endpoint chord. The stored left distance is negated.
    pub fn offset_right_exact(
        &self,
        distance: Real,
    ) -> CurveResult<CertifiedBezierLineImageOffset2> {
        self.offset_left_exact(-distance)
    }
}

impl CertifiedBezierLineImageOffset2 {
    /// Returns the exact offset line segment.
    pub const fn line(&self) -> &LineSeg2 {
        &self.line
    }

    /// Returns the number of source control points covered by the fit.
    pub const fn control_point_count(&self) -> usize {
        self.control_point_count
    }

    /// Return the signed left offset of the directed endpoint chord.
    pub const fn distance(&self) -> &Real {
        &self.distance
    }

    /// Returns the fit certificate inherited by this exact primitive offset.
    pub const fn fit_certificate(&self) -> &BezierFitCertificate {
        &self.fit_certificate
    }
}

impl CertifiedBezierLineFit2 {
    /// Returns the fitted exact line segment.
    pub const fn line(&self) -> &LineSeg2 {
        &self.line
    }

    /// Returns the source flattening certificate.
    pub const fn source_certificate(&self) -> &BezierFlatteningCertificate {
        &self.source_certificate
    }

    /// Returns the certificate proving this zero-error fit.
    pub const fn fit_certificate(&self) -> &BezierFitCertificate {
        &self.fit_certificate
    }

    /// Offsets the certified zero-error line fit exactly.
    pub fn offset_left_exact(&self, distance: Real) -> CurveResult<CertifiedBezierLineOffset2> {
        Ok(CertifiedBezierLineOffset2 {
            line: self.line.offset_left(distance.clone())?,
            source_certificate: self.source_certificate.clone(),
            distance,
            fit_certificate: self.fit_certificate.clone(),
        })
    }

    /// Offsets the certified zero-error line fit exactly to the right side.
    pub fn offset_right_exact(&self, distance: Real) -> CurveResult<CertifiedBezierLineOffset2> {
        self.offset_left_exact(-distance)
    }
}

impl CertifiedBezierPointFit2 {
    /// Returns the fitted exact point.
    pub const fn point(&self) -> &Point2 {
        &self.point
    }

    /// Returns the source flattening certificate.
    pub const fn source_certificate(&self) -> &BezierFlatteningCertificate {
        &self.source_certificate
    }

    /// Returns the certificate proving this zero-error fit.
    pub const fn fit_certificate(&self) -> &BezierFitCertificate {
        &self.fit_certificate
    }
}

impl CertifiedBezierLineOffset2 {
    /// Returns the exact offset line segment.
    pub const fn line(&self) -> &LineSeg2 {
        &self.line
    }

    /// Returns the source flattening certificate.
    pub const fn source_certificate(&self) -> &BezierFlatteningCertificate {
        &self.source_certificate
    }

    /// Return the signed left offset of the directed endpoint chord.
    pub const fn distance(&self) -> &Real {
        &self.distance
    }

    /// Returns the fit certificate inherited by this exact primitive offset.
    pub const fn fit_certificate(&self) -> &BezierFitCertificate {
        &self.fit_certificate
    }
}

impl QuadraticBezier2 {
    /// Fits this quadratic Bezier to one exact point when possible.
    pub fn fit_exact_point_image(&self) -> crate::ExactCurveResult<BezierPointImageFitRelation> {
        self.fit_exact_point_image_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Classification,
                    crate::CurveFamily2::QuadraticBezier,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Classification,
                    crate::CurveFamily2::QuadraticBezier,
                    value,
                )
            })
    }

    /// [`Self::fit_exact_point_image`] under an explicit predicate policy.
    pub(crate) fn fit_exact_point_image_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierPointImageFitRelation>> {
        crate::policy::classify_result_with_work(|| {
            fit_control_polygon_point_image(&self.control_points(), policy)
        })
    }

    /// Fits this quadratic Bezier to its exact endpoint line image when possible.
    pub fn fit_exact_line_image(&self) -> crate::ExactCurveResult<BezierLineImageFitRelation> {
        self.fit_exact_line_image_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Classification,
                    crate::CurveFamily2::QuadraticBezier,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Classification,
                    crate::CurveFamily2::QuadraticBezier,
                    value,
                )
            })
    }

    /// [`Self::fit_exact_line_image`] under an explicit predicate policy.
    pub(crate) fn fit_exact_line_image_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierLineImageFitRelation>> {
        crate::policy::classify_result_with_work(|| {
            if let Some(line) = self.retained_exact_line_image() {
                return Ok(Classification::Decided(BezierLineImageFitRelation::Fit(
                    CertifiedBezierLineImage2 {
                        line: line.clone(),
                        control_point_count: 3,
                        fit_certificate: BezierFitCertificate::proven_exact(
                            0, 3, None, None, policy,
                        ),
                    },
                )));
            }
            fit_control_polygon_line_image(&self.control_points(), policy)
        })
    }
}

impl CubicBezier2 {
    /// Fits this cubic Bezier to one exact point when possible.
    pub fn fit_exact_point_image(&self) -> crate::ExactCurveResult<BezierPointImageFitRelation> {
        self.fit_exact_point_image_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Classification,
                    crate::CurveFamily2::CubicBezier,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Classification,
                    crate::CurveFamily2::CubicBezier,
                    value,
                )
            })
    }

    /// [`Self::fit_exact_point_image`] under an explicit predicate policy.
    pub(crate) fn fit_exact_point_image_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierPointImageFitRelation>> {
        crate::policy::classify_result_with_work(|| {
            fit_control_polygon_point_image(&self.control_points(), policy)
        })
    }

    /// Fits this cubic Bezier to its exact endpoint line image when possible.
    pub fn fit_exact_line_image(&self) -> crate::ExactCurveResult<BezierLineImageFitRelation> {
        self.fit_exact_line_image_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Classification,
                    crate::CurveFamily2::CubicBezier,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Classification,
                    crate::CurveFamily2::CubicBezier,
                    value,
                )
            })
    }

    /// [`Self::fit_exact_line_image`] under an explicit predicate policy.
    pub(crate) fn fit_exact_line_image_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierLineImageFitRelation>> {
        crate::policy::classify_result_with_work(|| {
            fit_control_polygon_line_image(&self.control_points(), policy)
        })
    }
}

impl RationalQuadraticBezier2 {
    /// Fits this rational quadratic conic to one exact affine point when possible.
    pub fn fit_exact_point_image(&self) -> crate::ExactCurveResult<BezierPointImageFitRelation> {
        self.fit_exact_point_image_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Classification,
                    crate::CurveFamily2::RationalQuadraticBezier,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Classification,
                    crate::CurveFamily2::RationalQuadraticBezier,
                    value,
                )
            })
    }

    /// [`Self::fit_exact_point_image`] under an explicit predicate policy.
    pub(crate) fn fit_exact_point_image_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierPointImageFitRelation>> {
        crate::policy::classify_result_with_work(|| {
            match weights_known_same_nonzero_sign(self.weights(), policy) {
                Some(true) => fit_control_polygon_point_image(&self.control_points(), policy),
                Some(false) => Ok(Classification::Uncertain(UncertaintyReason::Unsupported)),
                None => Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            }
        })
    }

    /// Fits this rational quadratic conic to its exact endpoint line image when possible.
    pub fn fit_exact_line_image(&self) -> crate::ExactCurveResult<BezierLineImageFitRelation> {
        self.fit_exact_line_image_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Classification,
                    crate::CurveFamily2::RationalQuadraticBezier,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Classification,
                    crate::CurveFamily2::RationalQuadraticBezier,
                    value,
                )
            })
    }

    /// [`Self::fit_exact_line_image`] under an explicit predicate policy.
    pub(crate) fn fit_exact_line_image_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierLineImageFitRelation>> {
        crate::policy::classify_result_with_work(|| {
            match weights_known_same_nonzero_sign(self.weights(), policy) {
                Some(true) => fit_control_polygon_line_image(&self.control_points(), policy),
                Some(false) => Ok(Classification::Uncertain(UncertaintyReason::Unsupported)),
                None => Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            }
        })
    }
}

impl RationalBezier2 {
    /// Reuse an exact line proof or test the finite control hull against
    /// the endpoint segment. The hull proof requires weights of one strict
    /// sign. Mixed or zero weights leave that proof unsupported. A refused
    /// projection blocks the fit and a later call can retry it.
    pub fn fit_exact_line_image(&self) -> crate::ExactCurveResult<BezierLineImageFitRelation> {
        self.fit_exact_line_image_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Classification,
                    crate::CurveFamily2::RationalBezier,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Classification,
                    crate::CurveFamily2::RationalBezier,
                    value,
                )
            })
    }

    /// [`Self::fit_exact_line_image`] under an explicit predicate policy.
    pub(crate) fn fit_exact_line_image_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierLineImageFitRelation>> {
        crate::policy::classify_result_with_work(|| {
            if let Some(line) = self.retained_exact_line_image() {
                return Ok(Classification::Decided(BezierLineImageFitRelation::Fit(
                    CertifiedBezierLineImage2 {
                        line: line.clone(),
                        control_point_count: self.degree() + 1,
                        fit_certificate: BezierFitCertificate::proven_exact(
                            0,
                            self.degree() + 1,
                            None,
                            None,
                            policy,
                        ),
                    },
                )));
            }
            let weights = self
                .homogeneous_controls()
                .iter()
                .map(|control| control.weight());
            match weights_known_same_nonzero_sign(weights, policy) {
                Some(true) => {
                    let Some(points) = decided!(
                        crate::policy::optional_predicate(self.project_affine_controls()),
                        Ok
                    ) else {
                        return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
                    };
                    fit_control_polygon_line_image(points, policy)
                }
                Some(false) => Ok(Classification::Uncertain(UncertaintyReason::Unsupported)),
                None => Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            }
        })
    }
}

impl CertifiedBezierPolyline2 {
    /// Fits this certified polyline to one exact point when the fit has zero error.
    pub fn fit_exact_point(&self) -> crate::ExactCurveResult<BezierPointFitRelation> {
        self.fit_exact_point_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Classification,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Classification, value)
            })
    }

    /// [`Self::fit_exact_point`] under an explicit predicate policy.
    pub(crate) fn fit_exact_point_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierPointFitRelation>> {
        crate::policy::classify_result_with_work(|| {
            let Some(point) = self.points().first() else {
                return Err(CurveError::InsufficientVertices);
            };
            for vertex in self.points().iter().skip(1) {
                match is_zero(&point.distance_squared(vertex), policy) {
                    Some(true) => {}
                    Some(false) => {
                        return Ok(Classification::Decided(BezierPointFitRelation::NotPoint));
                    }
                    None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
                }
            }

            Ok(Classification::Decided(BezierPointFitRelation::Fit(
                CertifiedBezierPointFit2 {
                    point: point.clone(),
                    source_certificate: self.certificate().clone(),
                    fit_certificate: BezierFitCertificate::proven_exact(
                        0,
                        self.points().len(),
                        Some(self.certificate().max_error().clone()),
                        Some(self.certificate().max_depth()),
                        policy,
                    ),
                },
            )))
        })
    }

    /// Fits this certified polyline to one exact line when the fit has zero error.
    pub fn fit_exact_line(&self) -> crate::ExactCurveResult<BezierLineFitRelation> {
        self.fit_exact_line_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Classification,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Classification, value)
            })
    }

    /// [`Self::fit_exact_line`] under an explicit predicate policy.
    pub(crate) fn fit_exact_line_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierLineFitRelation>> {
        crate::policy::classify_result_with_work(|| {
            let Some(start) = self.points().first() else {
                return Err(CurveError::InsufficientVertices);
            };
            let Some(end) = self.points().last() else {
                return Err(CurveError::InsufficientVertices);
            };
            if is_zero(&start.distance_squared(end), policy) == Some(true) {
                return Err(CurveError::ZeroLengthLine);
            }
            let line = LineSeg2::try_new(start.clone(), end.clone())?;
            let envelope = decided!(Aabb2::from_points([start, end]), Ok);

            for point in self
                .points()
                .iter()
                .skip(1)
                .take(self.points().len().saturating_sub(2))
            {
                match point_on_line_interval(start, end, &envelope, point, policy) {
                    Classification::Decided(true) => {}
                    Classification::Decided(false) => {
                        return Ok(Classification::Decided(BezierLineFitRelation::NotLine));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }

            Ok(Classification::Decided(BezierLineFitRelation::Fit(
                CertifiedBezierLineFit2 {
                    line,
                    source_certificate: self.certificate().clone(),
                    fit_certificate: BezierFitCertificate::proven_exact(
                        0,
                        self.points().len(),
                        Some(self.certificate().max_error().clone()),
                        Some(self.certificate().max_depth()),
                        policy,
                    ),
                },
            )))
        })
    }
}

/// Check the convex-hull precondition for a rational span. Empty, mixed-sign,
/// and zero-weight sets fail the test. An undecided sign defers the fit.
pub(crate) fn weights_known_same_nonzero_sign<'a>(
    weights: impl IntoIterator<Item = &'a Real>,
    policy: &CurveContext,
) -> Option<bool> {
    let mut expected = None;
    for weight in weights {
        let sign = real_sign(weight, policy)?;
        match sign {
            RealSign::Positive | RealSign::Negative => {
                if let Some(expected) = expected {
                    if sign != expected {
                        return Some(false);
                    }
                } else {
                    expected = Some(sign);
                }
            }
            RealSign::Zero => return Some(false),
        }
    }
    Some(expected.is_some())
}

/// Fit a singleton when all controls coincide. The caller establishes that
/// affine controls represent a finite curve over the entire span.
fn fit_control_polygon_point_image(
    controls: &[&Point2],
    policy: &CurveContext,
) -> CurveResult<Classification<BezierPointImageFitRelation>> {
    let Some(point) = controls.first().copied() else {
        return Err(CurveError::InsufficientVertices);
    };
    for control in controls.iter().skip(1) {
        match is_zero(&point.distance_squared(control), policy) {
            Some(true) => {}
            Some(false) => {
                return Ok(Classification::Decided(
                    BezierPointImageFitRelation::NotPoint,
                ));
            }
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
    }

    Ok(Classification::Decided(BezierPointImageFitRelation::Fit(
        CertifiedBezierPointImage2 {
            point: point.clone(),
            control_point_count: controls.len(),
            fit_certificate: BezierFitCertificate::proven_exact(
                0,
                controls.len(),
                None,
                None,
                policy,
            ),
        },
    )))
}

/// Use convex-hull containment and endpoint continuity to prove segment
/// coverage. A control outside the segment defeats this sufficient test.
fn fit_control_polygon_line_image(
    controls: &[impl std::borrow::Borrow<Point2>],
    policy: &CurveContext,
) -> CurveResult<Classification<BezierLineImageFitRelation>> {
    let Some(start) = controls.first().map(std::borrow::Borrow::borrow) else {
        return Err(CurveError::InsufficientVertices);
    };
    let Some(end) = controls.last().map(std::borrow::Borrow::borrow) else {
        return Err(CurveError::InsufficientVertices);
    };
    match is_zero(&start.distance_squared(end), policy) {
        Some(true) => {
            return Ok(Classification::Decided(BezierLineImageFitRelation::NotLine));
        }
        Some(false) => {}
        None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    }
    let line = LineSeg2::try_new(start.clone(), end.clone())?;
    let envelope = decided!(Aabb2::from_points([start, end]), Ok);

    for point in controls
        .iter()
        .skip(1)
        .take(controls.len().saturating_sub(2))
    {
        match point_on_line_interval(start, end, &envelope, point.borrow(), policy) {
            Classification::Decided(true) => {}
            Classification::Decided(false) => {
                return Ok(Classification::Decided(BezierLineImageFitRelation::NotLine));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
    }

    Ok(Classification::Decided(BezierLineImageFitRelation::Fit(
        CertifiedBezierLineImage2 {
            line,
            control_point_count: controls.len(),
            fit_certificate: BezierFitCertificate::proven_exact(
                0,
                controls.len(),
                None,
                None,
                policy,
            ),
        },
    )))
}

/// Test collinearity followed by membership in the closed endpoint box.
fn point_on_line_interval(
    start: &Point2,
    end: &Point2,
    envelope: &Aabb2,
    point: &Point2,
    policy: &CurveContext,
) -> Classification<bool> {
    match classify_oriented_line(start, end, point, policy) {
        Classification::Decided(LineSide::On) => {}
        Classification::Decided(_) => return Classification::Decided(false),
        Classification::Uncertain(reason) => return Classification::Uncertain(reason),
    }
    envelope.contains_point_with_policy(point, policy)
}

/// Primitive-image fixtures for ordinary and retained rational representations.
#[cfg(test)]
mod tests;
