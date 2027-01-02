//! Exact curved regions bounded by native and algebraic curve fragments.
//!
//! [`CurveRegion2`] is the top-level higher-order region type. It accepts
//! closed [`CurvePath2`] boundaries directly and materializes decided Boolean
//! traversals without flattening their native or algebraic carriers. It
//! deliberately does not force curved boundaries into line strings or expose
//! its private line/arc specialization, because the exactness model requires
//! exact curve objects to remain visible until a certified adapter exists.
//!
//! Exact area is exposed for polynomial Bezier loops and rational quadratic
//! conic loops whose homogeneous denominator is certified away from projective
//! zero on `[0, 1]`. Both use Green's-theorem boundary integrals, the same
//! identities used by [`crate::BezierAreaMoments2`]. Unsupported conic
//! denominator cases still return `None`
//! rather than silently sampling.

#[path = "curve_corner_chain.rs"]
pub(crate) mod curve_corner_chain;
use curve_corner_chain::CurveCornerChain2;

mod corner_edit;
mod linear_stroke;
mod native_fragments;
mod offset_joins;
mod offset_spans;
#[cfg(test)]
mod ownership_tests;
mod point_location;
mod point_ray;
mod query_bounds;
use query_bounds::*;
pub(crate) use query_bounds::{certified_f64_enclosure, f64_box};
#[cfg(test)]
mod retained_circular_tests;
use corner_edit::*;
pub(crate) use native_fragments::represented_native_subcurve;
pub(crate) use native_fragments::retained_native_fragment_segment;
pub(crate) use native_fragments::{materialized_native_subcurve_segment, native_endpoint};
use offset_joins::*;
pub(crate) use offset_spans::*;
use point_location::*;
pub(crate) use point_location::{
    add_ray_winding, classify_point_evidence_against_retained_loop, retained_fragment_query_bounds,
};

use crate::CurvePointData2;
use crate::classify::product_sign;
use crate::policy::optional_predicate as optional_query_evidence;
use once_cell::sync::OnceCell;
use std::sync::Arc;
use std::sync::OnceLock;
use triomphe::Arc as Shared;

use hyperreal::{Real, RealSign};
use hypersolve::{
    AlgebraicFiberRootCountStatus, BivariatePolynomial, CurveResultantParameter,
    count_bivariate_common_fiber_roots_at_algebraic_parameter,
};

use crate::bezier::BezierParallelLineTangentContact2;
use crate::bezier_algebraic_image::RationalBezierAlgebraicPointPredicate2;
use crate::bezier_moment::RationalQuadraticAreaIntegralCache;
use crate::bezier_offset::BezierAlgebraicCuspSemicircleSimilarityCache2;
use crate::bezier_offset::{
    BezierAlgebraicChordAxisDirection2, BezierAlgebraicFiberProjection2,
    algebraic_chord_point_linear_order_to_exact, algebraic_selected_correlated_predicate_sign,
    bivariate_fiber_has_strict_sign_certificate, selected_fiber_parameters,
};
use crate::bezier_split::BezierSelectedFiberSource2;
use crate::bezier_topology::exact_polynomial_line_contact_relation_from_direction;
use crate::classify::LineSide;
use crate::classify::{classified_real_sign, compare_reals, is_zero, real_sign};
use crate::curve::{
    ChamferOrder, CornerPlacement2, CornerTrimCut2, RetainedFilletFrame2, exact_corner_carrier,
    filter_map_corner_solutions, solve_exact_chamfer_corner, solve_exact_fillet_corner,
    validate_corner_design_value,
};
use crate::curve::{RetainedFilletRadialFrame2, resolve_curve_operation};
use crate::curve_support::CurveSupport2;
use crate::policy::{
    PolicyClassificationCache, PolicyEvaluationCache, resolve_cached_classification,
    resolve_cached_evaluation, resolve_certified_operation, resolve_certified_value,
};
use crate::region::LineArcRegion2;
use crate::region_nesting::assemble_unordered_segment_rings;
use crate::storage::{self, require_slots};
use crate::{
    Aabb2, BezierAlgebraicEndpointImage2, BezierAreaMoments2, BezierArrangementGraph2,
    BezierArrangementTraversal2, BezierEndpoint, BezierFlatteningOptions, BezierLineContact,
    BezierLineContactKind, BezierLineContactRelation, BezierLineCrossingDirection,
    BezierLineImageFitRelation, BezierParallel2, BezierParallelSource2, BezierParameter2,
    BezierParameterRange2, BezierSplitFragment2, BezierSubcurve2, BooleanOp, CircularArc2,
    Classification, Contour2, ContourPointLocation, CubicBezier2, Curve2, CurveCertainty,
    CurveContext, CurveCornerMode2, CurveCornerSolutions2, CurveError, CurveFamily2, CurveFillet2,
    CurveGeometry2, CurveOperation2, CurveOutcome, CurveParameter2, CurveParameterRange2,
    CurveParameterSide2, CurvePath2, CurvePathIntersectionContact2, CurvePoint2, CurveResult,
    ExactCurveError, ExactCurveResult, FillRule, LineSeg2, OffsetCap, OffsetCornerStyle2, Point2,
    QuadraticBezier2, RationalBezier2, RationalBezierAlgebraicPointImage2,
    RationalBezierPointIncidence2, RationalQuadraticBezier2, RegionPointLocation, Segment2,
    UncertaintyReason,
};

/// A closed native Bezier/conic boundary loop.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BezierBoundaryLoop2 {
    /// Native spans in cyclic traversal order, including the closing span.
    fragments: Vec<BezierSubcurve2>,
}

/// A closed boundary of exact curves, with retained endpoint connectivity.
///
/// [`Self::curves`] exposes authored and generated curves through the same
/// interface while preserving their selected parameters and construction evidence.
#[derive(Clone, Debug)]
pub struct CurveRegionBoundaryLoop2 {
    /// Oriented retained boundary pieces in traversal order.
    fragments: Vec<BezierSplitFragment2>,
    /// Policy of the established endpoint connections, when available.
    connectivity_policy: Option<CurveContext>,
    /// Source-preserving public curve views in fragment order.
    curves: OnceCell<Shared<[Curve2]>>,
    /// Completed rational views in fragment order. A failed conversion leaves
    /// the cell open for retry. Other fragment families occupy empty slots.
    rational_evaluators: OnceCell<Vec<Option<RationalBezier2>>>,
    /// First reusable fragment-box pass and its actual certainty, shared by repeated ray queries.
    query_bounds: OnceCell<(CurveContext, CurveOutcome<LoopQueryBounds>)>,
    /// Arrangement and source indices of the retained fragments when supplied by a face walk.
    arrangement_sources: Option<Vec<CurveRegionFragmentSource2>>,
}

impl PartialEq for CurveRegionBoundaryLoop2 {
    /// Compare oriented fragment sequences up to cyclic rotation. Starting
    /// index and cached evidence do not participate. Reversing or splitting
    /// a traversal can change this result even for equal filled sets.
    fn eq(&self, other: &Self) -> bool {
        let fragment_count = self.fragments.len();
        fragment_count == other.fragments.len()
            && (fragment_count == 0
                || other
                    .fragments
                    .iter()
                    .enumerate()
                    .filter(|(_, fragment)| *fragment == &self.fragments[0])
                    .any(|(offset, _)| {
                        self.fragments
                            .iter()
                            .zip(other.fragments.iter().cycle().skip(offset))
                            .all(|(left, right)| left == right)
                    }))
    }
}

/// Provenance recorded while constructing a retained boundary fragment.
///
/// Curve operations supply these records; completed boundaries expose them
/// for inspection without accepting caller-authored arrangement indices.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) struct CurveRegionFragmentSource2 {
    /// Index of the selected piece in the arrangement graph.
    arrangement_fragment_index: usize,
    /// Index of the source curve before arrangement splitting.
    source_curve_index: usize,
    /// Position of the fragment within its source curve.
    source_fragment_index: usize,
}

impl CurveRegionFragmentSource2 {
    /// Constructs retained fragment provenance from arrangement graph indices.
    pub(crate) const fn new(
        arrangement_fragment_index: usize,
        source_curve_index: usize,
        source_fragment_index: usize,
    ) -> Self {
        Self {
            arrangement_fragment_index,
            source_curve_index,
            source_fragment_index,
        }
    }

    /// Returns the retained arrangement-graph fragment index.
    pub const fn arrangement_fragment_index(self) -> usize {
        self.arrangement_fragment_index
    }
}

/// An exact regularized planar filled set with mixed-family boundary curves.
///
/// Public constructors resolve authored winding and canceled seams before
/// publishing the region. Its boundary retains selected-root and endpoint
/// evidence without requiring stored Cartesian coordinates. Exact area
/// integrals are optional; membership and region operations use certified
/// boundary topology.
#[derive(Clone)]
pub struct CurveRegion2 {
    /// Shared boundary definitions, topology certificates and lazy query results.
    data: Shared<CurveRegionData2>,
}

/// Keep an ordered loop collection and its semantic state together.
/// Clones share query caches until a construction needs independent evidence.
struct CurveRegionData2 {
    /// Retained traversals in the indexing order for all per-loop evidence.
    boundary_loops: Vec<CurveRegionBoundaryLoop2>,
    /// Material or hole ownership where already proved. Absence leaves nesting open.
    certified_loop_roles: Option<Shared<[CurveRegionLoopRole]>>,
    /// Winding rules before normalization or the policy used to select filled faces.
    state: CurveRegionState2,
    /// First certified normalization for reuse without repeating arrangement work.
    certified_regularization: OnceLock<CurveRegion2>,
    /// Whether all consecutive native endpoints match exactly, including closure.
    strict_materialized_connectivity_certified: bool,
    /// One material-side decision per oriented loop. The shared
    /// slice is complete before publication. Normalized carriers retain
    /// a certified all-left slice under their inherited topology policy.
    filled_side_is_left: PolicyClassificationCache<Shared<[bool]>>,
    /// Complete native conversion or a cached absence if any loop lacks that view.
    native_boundary_loops: OnceCell<Option<Shared<[BezierBoundaryLoop2]>>>,
    /// Conservative boxes in native loop order for rejecting distant candidates.
    native_boundary_bounds: PolicyClassificationCache<Shared<[Aabb2]>>,
    /// Optional exact line and arc view with the region’s ownership semantics.
    line_image_region: PolicyClassificationCache<Option<LineArcRegion2>>,
    /// Oriented area with its certainty when all required integrals are available.
    signed_area_cache: PolicyEvaluationCache<Option<Real>>,
}

/// The semantic state of a region's boundary loops.
///
/// A normalized region has filled-left loops with winding 0 or +/-1, so no
/// per-loop fill rule can change its set; authored fill rules exist only on
/// a raw loop set still being evaluated. One state makes the two exclusive.
#[derive(Clone, Debug, PartialEq)]
enum CurveRegionState2 {
    /// Retained loops with no authored winding semantics.
    Raw,
    /// Authored loops whose per-loop fill rules define the set until
    /// regularization evaluates them.
    Authored(
        /// One rule per boundary in retained loop order.
        Shared<[FillRule]>,
    ),
    /// A certified regularized, filled-left boundary under this policy.
    Normalized(
        /// Policy retaining the decisions that selected and discarded faces.
        CurveContext,
    ),
}

impl CurveRegionData2 {
    /// Install authored semantics only after both tables are complete.
    /// The constructor must validate counts and supply nonpanicking
    /// iterators in boundary order before normalizing the region.
    fn set_authored_semantics(
        &mut self,
        roles: impl ExactSizeIterator<Item = CurveRegionLoopRole>,
        fill_rules: impl ExactSizeIterator<Item = FillRule>,
    ) -> CurveResult<()> {
        debug_assert_eq!(roles.len(), self.boundary_loops.len());
        debug_assert_eq!(fill_rules.len(), self.boundary_loops.len());
        let roles = require_slots(storage::share_slice(roles))?;
        let rules = require_slots(storage::share_slice(fill_rules))?;
        self.certified_loop_roles = Some(roles);
        self.state = CurveRegionState2::Authored(rules);
        Ok(())
    }

    /// Borrow per-loop winding rules only while evaluating authored boundaries.
    fn authored_fill_rules(&self) -> Option<&[FillRule]> {
        match &self.state {
            CurveRegionState2::Authored(rules) => Some(rules),
            CurveRegionState2::Raw | CurveRegionState2::Normalized(_) => None,
        }
    }

    /// Return the inherited topology policy only after filled-left normalization.
    const fn normalized_policy(&self) -> Option<CurveContext> {
        match self.state {
            CurveRegionState2::Normalized(policy) => Some(policy),
            CurveRegionState2::Raw | CurveRegionState2::Authored(_) => None,
        }
    }

    /// Install one already proved side per loop without recomputing winding.
    /// Callers supply a complete, nonpanicking iterator in boundary order.
    /// Refusal or cancellation leaves the cache untouched. If another
    /// handle has published a certificate, require exact agreement.
    fn certify_filled_sides(
        &self,
        sides: impl IntoIterator<Item = bool, IntoIter: ExactSizeIterator>,
    ) -> CurveResult<()> {
        let sides = sides.into_iter();
        if sides.len() != self.boundary_loops.len() {
            return Err(CurveError::Topology(
                "curved-region filled-side evidence must match the boundary-loop count".into(),
            ));
        }
        crate::policy::check_curve_work()?;
        let cache = &self.filled_side_is_left;
        let agrees = if let Some(existing) = cache.certified() {
            existing.iter().copied().eq(sides)
        } else {
            let proof = require_slots(storage::share_slice(sides))?;
            cache.certify(proof.clone());
            cache
                .certified()
                .is_some_and(|existing| Shared::ptr_eq(existing, &proof) || *existing == proof)
        };
        if !agrees {
            return Err(CurveError::Topology(
                "conflicting material sides for the same oriented boundary loops".into(),
            ));
        }
        Ok(())
    }

    /// Copy the boundaries with fresh region caches. A change of retained
    /// policy or roles on an already normalized region preserves its
    /// oriented loops, so share the complete filled-left proof.
    fn copy_with_state(&self, state: CurveRegionState2) -> CurveResult<Self> {
        let loops = require_slots(storage::collect_exact(
            self.boundary_loops
                .iter()
                .map(CurveRegionBoundaryLoop2::copy_for_publication),
        )?)?;
        let mut data = Self::new(loops);
        data.state = state;
        if data.normalized_policy().is_some() {
            let sides = self
                .filled_side_is_left
                .certified()
                .expect("normalized boundaries carry their filled-left proof");
            data.filled_side_is_left.certify(sides.clone());
        }
        Ok(data)
    }

    /// Publish a fully assembled region under one immutable owner. Refusal
    /// or interrupted work drops the unpublished tables and their evidence.
    fn publish(self) -> CurveResult<Shared<Self>> {
        crate::policy::curve_result_with_work(|| storage::share(self))
    }

    /// Start raw with empty caches and check native endpoint equality once.
    fn new(boundary_loops: Vec<CurveRegionBoundaryLoop2>) -> Self {
        let strict_materialized_connectivity_certified =
            retained_region_has_strict_materialized_connectivity(&boundary_loops);
        Self {
            boundary_loops,
            certified_loop_roles: None,
            state: CurveRegionState2::Raw,
            certified_regularization: OnceLock::new(),
            strict_materialized_connectivity_certified,
            filled_side_is_left: PolicyClassificationCache::new(),
            native_boundary_loops: OnceCell::new(),
            native_boundary_bounds: PolicyClassificationCache::new(),
            line_image_region: PolicyClassificationCache::new(),
            signed_area_cache: PolicyEvaluationCache::new(),
        }
    }
}

/// Check every cyclic join by direct endpoint equality. A procedural piece
/// precludes this shortcut even when other evidence proves connectivity.
/// An empty collection has no joins to check.
fn retained_region_has_strict_materialized_connectivity(
    boundary_loops: &[CurveRegionBoundaryLoop2],
) -> bool {
    boundary_loops.iter().all(|boundary_loop| {
        let fragments = boundary_loop.fragments();
        fragments
            .iter()
            .zip(fragments.iter().cycle().skip(1))
            .take(fragments.len())
            .all(|(left, right)| {
                let (
                    BezierSplitFragment2::Materialized {
                        curve: left_curve, ..
                    },
                    BezierSplitFragment2::Materialized {
                        curve: right_curve, ..
                    },
                ) = (left, right)
                else {
                    return false;
                };
                left_curve.endpoint_refs().1 == right_curve.endpoint_refs().0
            })
    })
}

/// Share the strictly normalized empty set, including its empty ownership,
/// side and line-image proofs. Qualified empty results need their own state.
fn shared_empty_curve_region_data() -> Shared<CurveRegionData2> {
    /// Initialize the strict empty region once. Clones share its empty
    /// role, side and line-image certificates.
    static EMPTY: OnceLock<Shared<CurveRegionData2>> = OnceLock::new();
    Shared::clone(EMPTY.get_or_init(|| {
        let mut data = CurveRegionData2::new(Vec::new());
        data.state = CurveRegionState2::Normalized(CurveContext::STRICT);
        data.certified_loop_roles = Some(Vec::new().into());
        data.filled_side_is_left.certify(Vec::new().into());
        data.line_image_region
            .certify(Some(LineArcRegion2::empty()));
        Shared::new(data)
    }))
}

/// Preserve the caller's policy receipt while checking work before a region
/// query and before publishing its decision, including a cached or empty result.
/// The caller maps uncertainty to its own operation and keeps invalid input distinct.
fn resolve_region_query<T, E>(
    policy: &CurveContext,
    query: impl FnOnce(&CurveContext) -> Result<Classification<T>, E>,
) -> Result<CurveOutcome<Classification<T>>, E> {
    resolve_certified_operation(policy, |attempt| {
        crate::policy::classify_result_with_work(|| query(attempt))
    })
}

impl Default for CurveRegion2 {
    /// Construct the canonical empty region with shared empty topology and native
    /// evidence.
    fn default() -> Self {
        Self {
            data: shared_empty_curve_region_data(),
        }
    }
}

/// Borrow the exact line and arc contours recognized for a [`CurveRegion2`].
///
/// [`CurveRegion2::native_contours_fast_path`] returns `Ok(Some(view))`
/// even for the empty region. It returns `Ok(None)` when the recognizers
/// decline the complete boundary. A blocked predicate or resource refusal
/// remains an error. The view borrows the region's native storage without
/// sampling its curves or transferring ownership.
///
/// ```
/// use hypercurve::{Curve2, CurvePath2, CurveRegion2, CurveRegionLoopRole,
///                  FillRule, Point2, QuadraticBezier2};
///
/// let empty = CurveRegion2::default();
/// assert!(empty.native_contours_fast_path().unwrap().unwrap().is_empty());
///
/// // The arch has y = x(2 - x) for 0 <= x <= 2. Its chord closes the cap.
/// let p = |x: i32, y: i32| Point2::new(x.into(), y.into());
/// let path = CurvePath2::try_new(vec![
///     QuadraticBezier2::new(p(0, 0), p(1, 2), p(2, 0)).try_into().unwrap(),
///     Curve2::try_line(p(2, 0).into(), p(0, 0).into()).unwrap(),
/// ]).unwrap();
/// let cap = CurveRegion2::try_from_boundary_paths_with_loop_semantics(
///     &[path], &[CurveRegionLoopRole::Material], &[FillRule::EvenOdd],
/// ).unwrap();
/// assert!(cap.native_contours_fast_path().unwrap().is_none());
/// assert_eq!(cap.boundary_loops().len(), 1);
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurveRegionNativeContourView2<'a> {
    /// Borrowed material boundaries in the native carrier's order, excluding holes.
    material_contours: &'a [Contour2],
    /// Borrowed hole boundaries, independent of the direction of their source segments.
    hole_contours: &'a [Contour2],
}

impl<'a> CurveRegionNativeContourView2<'a> {
    /// Returns material contours in native fast-path order.
    pub const fn material_contours(&self) -> &'a [Contour2] {
        self.material_contours
    }

    /// Returns hole contours in native fast-path order.
    pub const fn hole_contours(&self) -> &'a [Contour2] {
        self.hole_contours
    }

    /// Returns true when both native contour bins are empty.
    pub const fn is_empty(&self) -> bool {
        self.material_contours.is_empty() && self.hole_contours.is_empty()
    }

    /// Returns total native boundary contour count.
    pub const fn len(&self) -> usize {
        self.material_contours.len() + self.hole_contours.len()
    }
}

/// Certified source-segmentation evidence for one region boundary loop used by an offset.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveRegionSegmentationLoopEvidence2 {
    /// Material or hole ownership assigned before chord construction.
    role: CurveRegionLoopRole,
    /// Winding rule used to interpret the source loop and its replacement contour.
    fill_rule: FillRule,
    /// Number of top-level curves in the reconstructed source path.
    source_curve_count: usize,
    /// Number of native spans certified by the path segmentation, before subdivision
    /// into chords.
    source_fragment_count: usize,
    /// Number of line segments in this loop's flattening certificate.
    output_segment_count: usize,
    /// Greatest subdivision depth recorded in the path's flattening certificate.
    max_depth: usize,
}

/// Exact-scalar chordization evidence for every unified region boundary loop.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveRegionCertifiedSegmentationEvidence2 {
    /// Requested upper bound on source-to-chord error for each accepted span.
    max_source_chord_error: Real,
    /// One record per source boundary, in path order before grouping material and holes.
    loop_evidence: Vec<CurveRegionSegmentationLoopEvidence2>,
    /// Records replacement of the source by chords even when the exact scalar endpoints
    /// agree.
    lossy_boundary: bool,
}

/// A line-only unified region emitted by certified exact-scalar segmentation.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveRegionCertifiedSegmentationResult2 {
    /// Regularized region assembled from the segmented material and hole contours.
    region: CurveRegion2,
    /// Error budget, loss marker and per-loop counts retained alongside the line-only
    /// output.
    evidence: CurveRegionCertifiedSegmentationEvidence2,
}

impl CurveRegionSegmentationLoopEvidence2 {
    /// Returns the authoritative role retained for this source loop.
    pub const fn role(&self) -> CurveRegionLoopRole {
        self.role
    }

    /// Returns the source loop's fill rule.
    pub const fn fill_rule(&self) -> FillRule {
        self.fill_rule
    }

    /// Returns authored top-level curve count in this loop.
    pub const fn source_curve_count(&self) -> usize {
        self.source_curve_count
    }

    /// Returns native Bezier/conic span count covered by segmentation.
    pub const fn source_fragment_count(&self) -> usize {
        self.source_fragment_count
    }

    /// Returns exact line-segment count emitted for the approximating loop.
    pub const fn output_segment_count(&self) -> usize {
        self.output_segment_count
    }

    /// Returns maximum subdivision depth used by any source span.
    pub const fn max_depth(&self) -> usize {
        self.max_depth
    }
}

impl CurveRegionCertifiedSegmentationEvidence2 {
    /// Returns the certified source-curve-to-chord error budget.
    pub const fn max_source_chord_error(&self) -> &Real {
        &self.max_source_chord_error
    }

    /// Returns one exact-scalar segmentation record per retained loop.
    pub fn loop_evidence(&self) -> &[CurveRegionSegmentationLoopEvidence2] {
        &self.loop_evidence
    }

    /// Returns true because replacing a non-line curve by chords is a lossy boundary.
    pub const fn lossy_boundary(&self) -> bool {
        self.lossy_boundary
    }
}

impl CurveRegionCertifiedSegmentationResult2 {
    /// Returns the line-only unified region produced by chordization.
    pub const fn region(&self) -> &CurveRegion2 {
        &self.region
    }

    /// Returns retained role, fill, and error-budget evidence.
    pub const fn evidence(&self) -> &CurveRegionCertifiedSegmentationEvidence2 {
        &self.evidence
    }

    /// Consumes the result and returns its line-only unified region.
    pub fn into_region(self) -> CurveRegion2 {
        self.region
    }

    /// Consumes the result into its line-only region and evidence.
    pub fn into_parts(self) -> (CurveRegion2, CurveRegionCertifiedSegmentationEvidence2) {
        (self.region, self.evidence)
    }
}

impl std::fmt::Debug for CurveRegion2 {
    /// Display retained boundaries, certified roles and topology state without printing
    /// derived query caches.
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter
            .debug_struct("CurveRegion2")
            .field("boundary_loops", &self.data.boundary_loops)
            .field("certified_loop_roles", &self.data.certified_loop_roles)
            .field("state", &self.data.state)
            .finish()
    }
}

impl CurveRegion2 {
    /// Whether both regions retain the same boundary up to the one
    /// representation choice construction routes make differently: a straight
    /// edge between two rational points held as an algebraic chord or as a
    /// native line. Such boundaries, roles and states describe the same set.
    pub(crate) fn has_equivalent_exact_boundary(&self, other: &Self) -> bool {
        self.data.certified_loop_roles == other.data.certified_loop_roles
            && self.data.state == other.data.state
            && self.data.boundary_loops.len() == other.data.boundary_loops.len()
            && self
                .data
                .boundary_loops
                .iter()
                .zip(&other.data.boundary_loops)
                .all(|(first, second)| {
                    first.fragments().len() == second.fragments().len()
                        && first.fragments().iter().zip(second.fragments()).all(
                            |(first, second)| {
                                first == second
                                    || exact_rational_line_endpoints(first).is_some_and(
                                        |endpoints| {
                                            exact_rational_line_endpoints(second) == Some(endpoints)
                                        },
                                    )
                            },
                        )
                })
    }
}

/// Returns the endpoints of a fragment that is exactly the segment between two
/// rational points, whether held as an algebraic chord or as a native line
/// (a midpoint-control quadratic on its full unit chart).
fn exact_rational_line_endpoints(fragment: &BezierSplitFragment2) -> Option<(&Point2, &Point2)> {
    let rational = |point: &Point2| {
        point.x().exact_rational_ref().is_some() && point.y().exact_rational_ref().is_some()
    };
    let (start, end) = match fragment {
        BezierSplitFragment2::AlgebraicChord(chord) => match (chord.start(), chord.end()) {
            (
                CurvePoint2(CurvePointData2::Exact(start)),
                CurvePoint2(CurvePointData2::Exact(end)),
            ) => (start, end),
            _ => return None,
        },
        BezierSplitFragment2::Materialized {
            start: BezierParameter2::Exact(lower),
            end: BezierParameter2::Exact(upper),
            curve: BezierSubcurve2::Quadratic(quadratic),
        } if lower.zero_status() == hyperreal::ZeroKnowledge::Zero
            && (upper - Real::one()).zero_status() == hyperreal::ZeroKnowledge::Zero
            && [
                Real::from(2_i8) * quadratic.control().x()
                    - quadratic.start().x()
                    - quadratic.end().x(),
                Real::from(2_i8) * quadratic.control().y()
                    - quadratic.start().y()
                    - quadratic.end().y(),
            ]
            .iter()
            .all(|offset| offset.zero_status() == hyperreal::ZeroKnowledge::Zero) =>
        {
            (quadratic.start(), quadratic.end())
        }
        _ => return None,
    };
    (rational(start) && rational(end)).then_some((start, end))
}

impl PartialEq for CurveRegion2 {
    /// Compare the stored loops, roles and topology state, using shared data as a
    /// shortcut. This structural comparison does not decide equality of filled sets.
    fn eq(&self, other: &Self) -> bool {
        Shared::ptr_eq(&self.data, &other.data)
            || (self.data.boundary_loops == other.data.boundary_loops
                && self.data.certified_loop_roles == other.data.certified_loop_roles
                && self.data.state == other.data.state)
    }
}

/// Filled side of an oriented closed curve boundary.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum CurveBoundaryInteriorSide2 {
    /// Material lies to the left while traversing the boundary.
    Left,
    /// Material lies to the right while traversing the boundary.
    Right,
}

/// Material/hole role assigned to one retained Bezier boundary loop.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CurveRegionLoopRole {
    /// The loop contributes filled material.
    Material,
    /// The loop subtracts from the containing material loop.
    Hole,
}

/// Share an ordered role certificate. Only the three common material-led
/// sequences of length one or two are interned for the process lifetime.
/// Their values are independent of geometry and policy. Concurrent callers
/// can retry failed initialization. Other lists live with their owners.
/// Supply a trusted, nonpanicking iterator over completed roles.
fn shared_loop_roles(
    roles: impl ExactSizeIterator<Item = CurveRegionLoopRole> + Clone,
) -> CurveResult<Shared<[CurveRegionLoopRole]>> {
    use CurveRegionLoopRole::{Hole, Material};
    /// Single exterior.
    static ONE: OnceCell<Shared<[CurveRegionLoopRole]>> = OnceCell::new();
    /// Two exteriors.
    static TWO: OnceCell<Shared<[CurveRegionLoopRole]>> = OnceCell::new();
    /// Exterior followed by a hole in boundary order.
    static PAIR: OnceCell<Shared<[CurveRegionLoopRole]>> = OnceCell::new();

    crate::policy::check_curve_work()?;
    let cell = match roles.len() {
        1 if roles.clone().eq([Material]) => &ONE,
        2 if roles.clone().eq([Material, Material]) => &TWO,
        2 if roles.clone().eq([Material, Hole]) => &PAIR,
        _ => return require_slots(storage::share_slice(roles)),
    };
    cell.get_or_try_init(|| require_slots(storage::share_slice(roles)))
        .cloned()
}

/// One exact retained material boundary and the hole boundaries it owns.
///
/// The indices and borrowed loops expose the grouping selected by
/// [`CurveRegion2::boundary_profiles`]. Converting the profile to native or
/// sampled line contours replays the policy used to normalize and group it.
#[derive(Clone, Debug)]
pub struct CurveRegionProfile2<'a> {
    /// Weakest decision used to select the surviving material and assign its holes.
    ownership_policy: CurveContext,
    /// Position of the material boundary in the source region.
    material_loop_index: usize,
    /// Borrowed exterior with its original selected fragments and junction evidence.
    material: &'a CurveRegionBoundaryLoop2,
    /// Positions of the owned hole boundaries in the source region.
    hole_loop_indices: Vec<usize>,
    /// Hole boundaries in the same order as their source indices.
    holes: Vec<&'a CurveRegionBoundaryLoop2>,
}

impl PartialEq for CurveRegionProfile2<'_> {
    /// Compare the selected loops and their source indices independently of the
    /// policy needed to reuse this grouping.
    fn eq(&self, other: &Self) -> bool {
        self.material_loop_index == other.material_loop_index
            && self.material == other.material
            && self.hole_loop_indices == other.hole_loop_indices
            && self.holes == other.holes
    }
}

impl<'a> CurveRegionProfile2<'a> {
    /// Consume the classification that grouped this profile before lowering its boundaries.
    pub(crate) fn replay_ownership(
        &self,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<()> {
        if let Classification::Uncertain(_) = policy.consume_retained_policy(self.ownership_policy)
        {
            return Err(ExactCurveError::blocked_unattributed(
                operation,
                UncertaintyReason::Predicate,
            ));
        }
        Ok(())
    }

    /// Admit both the source index and its borrowed boundary before
    /// extending either list. A failed second reservation may leave spare
    /// capacity in the first list but never an unmatched index.
    fn assign_hole(
        &mut self,
        index: usize,
        boundary: &'a CurveRegionBoundaryLoop2,
    ) -> Classification<()> {
        decided!(crate::storage::reserve_for_append(
            &mut self.hole_loop_indices,
            1
        ));
        decided!(crate::storage::reserve_for_append(&mut self.holes, 1));
        decided!(crate::policy::decided_after_work(()));
        self.hole_loop_indices.push(index);
        self.holes.push(boundary);
        Classification::Decided(())
    }

    /// Returns the material loop's index in its source region.
    pub const fn material_loop_index(&self) -> usize {
        self.material_loop_index
    }

    /// Returns the retained material boundary.
    pub const fn material(&self) -> &'a CurveRegionBoundaryLoop2 {
        self.material
    }

    /// Returns source-region indices for the owned holes.
    pub fn hole_loop_indices(&self) -> &[usize] {
        &self.hole_loop_indices
    }

    /// Returns the retained hole boundaries owned by this material boundary.
    pub fn holes(&self) -> &[&'a CurveRegionBoundaryLoop2] {
        &self.holes
    }
}

/// Internal result of nesting raw native loops. Boundary provenance remains
/// owned by the region; the caller consumes only roles and signed areas.
struct NativeLoopNesting2 {
    /// Material or hole assignment in the original boundary order.
    roles: Vec<CurveRegionLoopRole>,
    /// Signed area for each boundary in the same order as its nesting role.
    signed_areas: Vec<Real>,
}

impl BezierBoundaryLoop2 {
    /// Returns native curve fragments in loop order.
    pub fn fragments(&self) -> &[BezierSubcurve2] {
        &self.fragments
    }

    /// Consumes the loop and returns native curve fragments.
    pub fn into_fragments(self) -> Vec<BezierSubcurve2> {
        self.fragments
    }

    /// Integrate this materialized loop using a fresh cache for repeated rational
    /// quadratic denominators.
    pub(crate) fn signed_area_raw(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Real>>> {
        let mut rational_quadratic_cache = RationalQuadraticAreaIntegralCache::default();
        self.signed_area_with_cache(policy, &mut rational_quadratic_cache)
    }

    /// Sum oriented contributions in traversal order and compact powers of π when
    /// possible. Reject an empty loop and propagate the first missing integral or
    /// undecided predicate.
    fn signed_area_with_cache(
        &self,
        policy: &CurveContext,
        rational_quadratic_cache: &mut RationalQuadraticAreaIntegralCache,
    ) -> CurveResult<Classification<Option<Real>>> {
        if self.fragments.is_empty() {
            return Err(CurveError::Topology(
                "Bezier boundary loop signed area requires nonempty fragments".to_owned(),
            ));
        }

        let mut total = Real::zero();
        for fragment in &self.fragments {
            match fragment.signed_area_contribution_with_cache(policy, rational_quadratic_cache)? {
                Classification::Decided(Some(contribution)) => {
                    total = &total + &contribution;
                }
                Classification::Decided(None) => {
                    return Ok(Classification::Decided(None));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
        }
        Ok(Classification::Decided(Some(
            total.compact_pi_laurent().unwrap_or(total),
        )))
    }
}

/// Accumulate signed area and both first moments, starting at zero. A retained fragment
/// without a materialized curve or a missing contribution makes the entire triple
/// unavailable. Propagate uncertainty separately.
fn boundary_area_moments<'a>(
    fragments: impl Iterator<Item = Option<&'a BezierSubcurve2>>,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierAreaMoments2>>> {
    let mut total = BezierAreaMoments2::zero();
    for fragment in fragments {
        let Some(fragment) = fragment else {
            return Ok(Classification::Decided(None));
        };
        match fragment.area_moments_contribution_raw(policy)? {
            Classification::Decided(Some(contribution)) => {
                total = total.plus(&contribution);
            }
            Classification::Decided(None) => {
                return Ok(Classification::Decided(None));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
    }
    Ok(Classification::Decided(Some(total)))
}

impl From<BezierBoundaryLoop2> for CurveRegionBoundaryLoop2 {
    /// Keep every native span on its full unit interval. The resulting
    /// loop has no arrangement provenance or cached policy evidence.
    fn from(boundary_loop: BezierBoundaryLoop2) -> Self {
        Self {
            fragments: boundary_loop
                .into_fragments()
                .into_iter()
                .map(|curve| BezierSplitFragment2::Materialized {
                    start: BezierParameter2::Exact(Real::zero()),
                    end: BezierParameter2::Exact(Real::one()),
                    curve,
                })
                .collect(),
            arrangement_sources: None,
            connectivity_policy: None,
            curves: OnceCell::new(),
            rational_evaluators: OnceCell::new(),
            query_bounds: Default::default(),
        }
    }
}

impl BezierSubcurve2 {
    /// Borrow the stored affine endpoints in traversal order without
    /// projecting any interior homogeneous controls.
    pub(crate) fn endpoint_refs(&self) -> (&Point2, &Point2) {
        match self {
            Self::Quadratic(curve) => (curve.start(), curve.end()),
            Self::Cubic(curve) => (curve.start(), curve.end()),
            Self::RationalQuadratic(curve) => (curve.start(), curve.end()),
            Self::Rational(curve) => (curve.start(), curve.end()),
        }
    }

    /// Collapses an exact rational circle to its quadratic parameter frame and
    /// attaches the one normalized circle certificate used by every kernel.
    pub(crate) fn canonical_rational_circle_quadratic(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<RationalQuadraticBezier2>>> {
        let quadratic = match self {
            Self::RationalQuadratic(curve) => curve.clone(),
            Self::Rational(curve) => match curve.materialized_quadratic_representative(policy)? {
                Classification::Decided(Some(curve)) => curve,
                Classification::Decided(None) => {
                    return Ok(Classification::Decided(None));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            },
            Self::Quadratic(_) | Self::Cubic(_) => {
                return Ok(Classification::Decided(None));
            }
        };
        let retained_implicit = quadratic.retained_implicit_quadratic_conic().cloned();
        let retained_circular = quadratic.retained_circular_conic().cloned();
        if retained_implicit.is_some() && retained_circular.is_some() {
            return Ok(Classification::Decided(Some(quadratic)));
        }
        let support = match crate::arc_bezier::rational_quadratic_circular_arc(&quadratic, policy)?
        {
            Classification::Decided(Some(support)) => support,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let (implicit, circular) = crate::arc_bezier::circular_conic_provenance(&support)?;
        Ok(Classification::Decided(Some(
            quadratic.with_retained_conic_provenance(
                Some(retained_implicit.unwrap_or(implicit)),
                Some(retained_circular.unwrap_or(circular)),
            ),
        )))
    }
}

/// Use strict inverse elevation and circle recognition while retaining the
/// original chart. Keep the last proved representative on a geometric
/// decline. A refused reduction blocks the entire fragment.
fn canonicalize_exact_rational_subcurve(
    curve: BezierSubcurve2,
    policy: &CurveContext,
) -> Classification<BezierSubcurve2> {
    use crate::policy::optional_coordinate_proof;
    decided!(crate::policy::decided_after_work(()));
    let strict = policy.strict_counterpart();
    let mut curve = curve;
    let mut structurally_reduced = false;
    if let BezierSubcurve2::Rational(source) = &curve
        && let Some(reduced) = decided!(optional_coordinate_proof(
            source.retained_minimal_degree_representative(&strict)
        ))
        .flatten()
    {
        curve = BezierSubcurve2::Rational(reduced);
        structurally_reduced = true;
    }
    if let Some(quadratic) = decided!(optional_coordinate_proof(
        curve.canonical_rational_circle_quadratic(&strict)
    ))
    .flatten()
    {
        return Classification::Decided(BezierSubcurve2::RationalQuadratic(quadratic));
    }
    if structurally_reduced
        && let BezierSubcurve2::Rational(source) = &curve
        && source.degree() == 2
        && let Some(quadratic) = decided!(optional_coordinate_proof(
            source.materialized_quadratic_representative(&strict)
        ))
        .flatten()
    {
        return Classification::Decided(BezierSubcurve2::RationalQuadratic(quadratic));
    }
    Classification::Decided(curve)
}

/// Retained exact fragments of every authored or generated path curve, in
/// traversal order. Generated restricted curves keep their own fragments;
/// authored curves contribute their native Bezier spans, whose interior
/// spline joins are certified here. Refusal of the path table, a selected
/// branch box or extra span slots withholds the entire list.
pub(crate) fn path_retained_fragments(
    path: &CurvePath2,
    policy: &CurveContext,
) -> ExactCurveResult<Classification<Vec<BezierSplitFragment2>>> {
    let mut fragments = decided!(crate::storage::workspace(path.curves().len()), Ok);
    for curve in path.curves() {
        if let Some(branch) = curve.polynomial_branch() {
            let fragment = decided!(BezierSplitFragment2::polynomial(branch.clone()), Ok);
            decided!(crate::storage::push(&mut fragments, fragment), Ok);
        } else if let Some(fragment) = curve.retained_fragment() {
            decided!(crate::storage::push(&mut fragments, fragment.clone()), Ok);
        } else if let Some(spans) =
            curve.restricted_source_spans(policy, CurveOperation2::Arrangement)?
        {
            for adjacent in spans.windows(2) {
                match curve_fragment_endpoints_equal(
                    &adjacent[0].fragment,
                    false,
                    &adjacent[1].fragment,
                    true,
                    policy,
                ) {
                    Classification::Decided(true) => {}
                    Classification::Decided(false) => {
                        return Err(ExactCurveError::invalid(
                            CurveOperation2::Arrangement,
                            curve.family(),
                            CurveError::DisconnectedCurvePath,
                        ));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            decided!(
                crate::storage::reserve_for_append(&mut fragments, spans.len()),
                Ok
            );
            fragments.extend(spans.iter().map(|span| span.fragment.clone()));
        } else {
            let native = decided!(curve.native_bezier_fragments_raw(policy)?, Ok);
            // Path joins certify the authored curves' outer endpoints.
            // A spline can still have a discontinuous interior knot, so
            // certify its promoted span joins before retaining a cycle.
            for adjacent in native.windows(2) {
                let (_, left_end) = adjacent[0].native_curve().endpoint_refs();
                let (right_start, _) = adjacent[1].native_curve().endpoint_refs();
                match CurvePoint2::from(left_end.clone())
                    .same_point(&CurvePoint2::from(right_start.clone()), policy)
                {
                    Classification::Decided(true) => {}
                    Classification::Decided(false) => {
                        return Err(ExactCurveError::invalid(
                            CurveOperation2::Arrangement,
                            curve.family(),
                            CurveError::DisconnectedCurvePath,
                        ));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            decided!(
                crate::storage::reserve_for_append(&mut fragments, native.len()),
                Ok
            );
            fragments.extend(
                native
                    .iter()
                    .map(|native| BezierSplitFragment2::Materialized {
                        start: BezierParameter2::Exact(Real::zero()),
                        end: BezierParameter2::Exact(Real::one()),
                        curve: native.native_curve().clone(),
                    }),
            );
        }
    }
    Ok(canonicalize_retained_fragments(fragments, policy))
}

/// Canonicalize materialized rational pieces in traversal order. Preserve
/// all cut bounds and indirect fragments. Withhold the list on refusal.
fn canonicalize_retained_fragments(
    fragments: Vec<BezierSplitFragment2>,
    policy: &CurveContext,
) -> Classification<Vec<BezierSplitFragment2>> {
    crate::policy::classify_with_work(|| {
        let mut result = decided!(crate::storage::workspace(fragments.len()));
        for fragment in fragments {
            result.push(match fragment {
                BezierSplitFragment2::Materialized { start, end, curve } => {
                    BezierSplitFragment2::Materialized {
                        start,
                        end,
                        curve: decided!(canonicalize_exact_rational_subcurve(curve, policy)),
                    }
                }
                retained => retained,
            });
        }
        Classification::Decided(result)
    })
}

impl CurveRegionBoundaryLoop2 {
    /// Require a closed connected path before retaining its spans. Carry
    /// failure to certify any join or canonicalize any piece to the caller.
    pub(crate) fn from_path(
        path: &CurvePath2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<Self>> {
        match crate::curve::validate_closed_curve_path_connectivity(path, policy)? {
            Classification::Decided(()) => {}
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        let fragments = decided!(path_retained_fragments(path, policy)?, Ok);
        Self::try_new_from_certified_connected_chain(fragments, None, policy)
            .map(Classification::Decided)
            .map_err(|cause| {
                ExactCurveError::invalid(
                    CurveOperation2::Arrangement,
                    path.curves()[0].family(),
                    cause,
                )
            })
    }

    /// Keep one rational evaluator per retained Bézier source. The immutable
    /// fragment sequence fixes the key independently of predicate policy.
    /// Concurrent readers share the first complete row until the loop drops.
    /// A refusal or cancellation leaves no partial row or cached error.
    fn rational_evaluators(&self) -> CurveResult<&[Option<RationalBezier2>]> {
        crate::policy::check_curve_work()?;
        self.rational_evaluators
            .get_or_try_init(|| {
                crate::policy::curve_result_with_work(|| {
                    require_slots(storage::collect_exact(self.fragments.iter().map(
                        |fragment| match fragment {
                            BezierSplitFragment2::RetainedBezier { source_curve, .. } => {
                                rationalize_retained_subcurve(source_curve).map(Some)
                            }
                            _ => Ok(None),
                        },
                    ))?)
                })
            })
            .map(Vec::as_slice)
    }

    /// Duplicate loop tables for a new region owner. Keep completed evidence
    /// for the unchanged traversal. Fragment payloads may allocate separately.
    fn copy_for_publication(&self) -> CurveResult<Self> {
        let fragments = require_slots(storage::copy(&self.fragments))?;
        let arrangement_sources = self
            .arrangement_sources
            .as_deref()
            .map(|sources| require_slots(storage::copy(sources)))
            .transpose()?;
        let rational_evaluators = match self.rational_evaluators.get() {
            Some(row) => OnceCell::with_value(require_slots(storage::copy(row))?),
            None => OnceCell::new(),
        };
        Ok(Self {
            fragments,
            arrangement_sources,
            rational_evaluators,
            curves: self.curves.clone(),
            connectivity_policy: self.connectivity_policy,
            query_bounds: self.query_bounds.clone(),
        })
    }

    /// Classify an exact Cartesian point against this retained loop using its boundary
    /// and winding predicates under the supplied policy.
    pub(crate) fn classify_point_raw(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<ContourPointLocation>> {
        classify_point_against_retained_loop(self, point, policy)
    }

    /// Return signed area and first moments for an entirely materialized loop.
    /// A retained fragment or missing symbolic integral gives `Ok(None)`.
    /// An undecided predicate or exhausted work scope blocks the query.
    pub fn area_moments(&self) -> crate::ExactCurveResult<Option<BezierAreaMoments2>> {
        self.area_moments_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Evaluation,
                    cause,
                )
            })
            .and_then(|outcome| {
                crate::ExactCurveError::decided(
                    crate::CurveOperation2::Evaluation,
                    outcome.into_value(),
                )
            })
    }

    /// [`Self::area_moments`] under an explicit predicate policy.
    pub(crate) fn area_moments_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<CurveOutcome<Classification<Option<BezierAreaMoments2>>>> {
        resolve_certified_operation(policy, |attempt| {
            crate::policy::classify_result_with_work(|| {
                boundary_area_moments(
                    self.fragments.iter().map(|fragment| match fragment {
                        BezierSplitFragment2::Materialized { curve, .. } => Some(curve),
                        _ => None,
                    }),
                    attempt,
                )
            })
        })
    }

    /// Canonicalize split fragments, then check provenance and cyclic connectivity.
    /// Work denial blocks publication even if the joins share source evidence.
    pub(crate) fn new(
        fragments: Vec<BezierSplitFragment2>,
        policy: &CurveContext,
    ) -> CurveResult<Self> {
        crate::policy::curve_result_with_work(|| {
            let fragments = crate::policy::require_projection(canonicalize_retained_fragments(
                fragments, policy,
            ))?;
            validate_retained_boundary_loop(&fragments, policy)?;
            Ok(Self {
                fragments,
                arrangement_sources: None,
                connectivity_policy: Some(policy.retained_object_policy()),
                curves: OnceCell::new(),
                rational_evaluators: OnceCell::new(),
                query_bounds: Default::default(),
            })
        })
    }

    /// Check nonempty, one-to-one fragment and source lists and validate each fragment.
    /// The arrangement has already certified the joins. Its proof does not
    /// authorize admission after a work refusal.
    fn try_new_from_certified_arrangement_chain(
        fragments: Vec<BezierSplitFragment2>,
        arrangement_sources: Vec<CurveRegionFragmentSource2>,
        policy: &CurveContext,
    ) -> CurveResult<Self> {
        crate::policy::curve_result_with_work(|| {
            if fragments.is_empty() || fragments.len() != arrangement_sources.len() {
                return Err(CurveError::Topology(
                    "certified arrangement chain has inconsistent retained fragments".into(),
                ));
            }
            for fragment in &fragments {
                validate_retained_fragment_provenance(fragment, policy)?;
            }
            validate_retained_boundary_loop_sources(&arrangement_sources)?;
            Ok(Self::from_certified_arrangement_chain(
                fragments,
                arrangement_sources,
                policy,
            ))
        })
    }

    /// Store a certified chain in traversal order. Share line vertices when the policy
    /// permits and start with no derived curve or bound caches.
    fn from_certified_arrangement_chain(
        mut fragments: Vec<BezierSplitFragment2>,
        arrangement_sources: Vec<CurveRegionFragmentSource2>,
        policy: &CurveContext,
    ) -> Self {
        debug_assert!(!fragments.is_empty());
        debug_assert_eq!(fragments.len(), arrangement_sources.len());
        share_line_image_vertices(&mut fragments, policy);
        Self {
            fragments,
            arrangement_sources: Some(arrangement_sources),
            connectivity_policy: Some(policy.retained_object_policy()),
            curves: OnceCell::new(),
            rational_evaluators: OnceCell::new(),
            query_bounds: Default::default(),
        }
    }

    /// Constructs a loop whose complete edge-to-edge connectivity was proved
    /// by one authoritative caller before fragment materialization.
    ///
    /// Exact offset joins use tangent/contact maps that can certify a shared
    /// vertex even when the two retained endpoint images inhabit independent
    /// selected fields. Re-running the generic Cartesian endpoint predicate
    /// here would discard that stronger pair-owned proof. Fragment provenance
    /// and optional source records remain validated locally; the caller must
    /// have decided every cyclic join before invoking this constructor.
    /// A denied work scope prevents reuse even for an already connected chain.
    pub(crate) fn try_new_from_certified_connected_chain(
        mut fragments: Vec<BezierSplitFragment2>,
        arrangement_sources: Option<Vec<CurveRegionFragmentSource2>>,
        policy: &CurveContext,
    ) -> CurveResult<Self> {
        crate::policy::curve_result_with_work(|| {
            if fragments.is_empty() {
                return Err(CurveError::Topology(
                    "certified retained boundary chain requires nonempty fragments".into(),
                ));
            }
            for fragment in &fragments {
                validate_retained_fragment_provenance(fragment, policy)?;
            }
            if let Some(sources) = &arrangement_sources {
                if fragments.len() != sources.len() {
                    return Err(CurveError::Topology(
                        "certified retained boundary source count does not match fragment count"
                            .into(),
                    ));
                }
                validate_retained_boundary_loop_sources(sources)?;
            }
            share_line_image_vertices(&mut fragments, policy);
            Ok(Self {
                fragments,
                arrangement_sources,
                connectivity_policy: Some(policy.retained_object_policy()),
                curves: OnceCell::new(),
                rational_evaluators: OnceCell::new(),
                query_bounds: Default::default(),
            })
        })
    }

    /// Returns each exact boundary curve in traversal order.
    ///
    /// Analytic parallels, algebraic chords, selected circles, selected-fiber
    /// cuts and selected polynomial branches retain their [`Curve2`] values.
    /// Later operations consume their original definitions and return typed
    /// blockers for capabilities not yet implemented for a carrier.
    /// [`Curve2::geometry`] remains the optional native definition.
    ///
    /// The first access reserves every curve and the shared slice. A storage
    /// or work refusal returns a blocker and leaves an unfinished view available
    /// for retry. Later calls borrow the same complete slice and still check work.
    pub fn curves(&self) -> ExactCurveResult<&[Curve2]> {
        self.curves_for_operation(CurveOperation2::Evaluation)
    }

    /// Charge the complete view to its consumer. Attribute individual carrier
    /// refusals to the original family and publish only after the final work check.
    fn curves_for_operation(&self, operation: CurveOperation2) -> ExactCurveResult<&[Curve2]> {
        ExactCurveError::decided(operation, crate::policy::poll_work())?;
        let curves = self.curves.get_or_try_init(|| {
            let rows = storage::collect_exact(self.fragments.iter().map(|fragment| {
                Curve2::from_borrowed_fragment(fragment).map_err(|cause| {
                    ExactCurveError::invalid(operation, Curve2::retained_family(fragment), cause)
                })
            }))?;
            let values = ExactCurveError::decided(operation, rows)?;
            ExactCurveError::decided(
                operation,
                crate::policy::classification_after_work(storage::share_slice(values)),
            )
        })?;
        ExactCurveError::decided(
            operation,
            crate::policy::decided_after_work(curves.as_ref()),
        )
    }

    /// Borrow retained fragments in traversal order without constructing top-level curve
    /// wrappers.
    pub(crate) fn fragments(&self) -> &[BezierSplitFragment2] {
        &self.fragments
    }

    /// Carry the weakest compatible junction and materialization policy into the
    /// native contour. Independent Cartesian validation remains available when
    /// the source supplied no transferable proof.
    pub(crate) fn native_contour_from_segments(
        &self,
        segments: Vec<Segment2>,
        fill_rule: FillRule,
        policy: &CurveContext,
    ) -> Contour2 {
        let materialized = policy.retained_object_policy();
        let connection_policy = self.connectivity_policy.and_then(|source| {
            if materialized.accepts_retained_policy(source) {
                Some(materialized)
            } else if source.accepts_retained_policy(materialized) {
                Some(source)
            } else {
                None
            }
        });
        Contour2::from_segments_with_connectivity(segments, fill_rule, connection_policy)
    }

    /// Replay the proof that cyclic neighbours share one endpoint before a
    /// sampling adapter chooses one representation for that endpoint.
    /// Denied work blocks evaluation even when the stored proof is compatible.
    pub(crate) fn replay_connectivity(&self, policy: &CurveContext) -> ExactCurveResult<()> {
        ExactCurveError::decided(
            CurveOperation2::Evaluation,
            crate::policy::decided_after_work(()),
        )?;
        if crate::curve::replay_path_certificate(self.connectivity_policy, policy) {
            return Ok(());
        }
        for (left, right) in self
            .fragments
            .iter()
            .zip(self.fragments.iter().cycle().skip(1))
        {
            match curve_fragment_endpoints_equal(left, false, right, true, policy) {
                Classification::Decided(true) => {}
                Classification::Decided(false) => {
                    return Err(ExactCurveError::invalid_unattributed(
                        CurveOperation2::Evaluation,
                        CurveError::DisconnectedCurvePath,
                    ));
                }
                Classification::Uncertain(reason) => {
                    return Err(ExactCurveError::blocked_unattributed(
                        CurveOperation2::Evaluation,
                        reason,
                    ));
                }
            }
        }
        ExactCurveError::decided(
            CurveOperation2::Evaluation,
            crate::policy::decided_after_work(()),
        )
    }

    /// Detach the traversal-specific source indices when the loop leaves its original
    /// arrangement. Keep the fragments and connectivity evidence.
    pub(crate) fn without_arrangement_sources(mut self) -> Self {
        self.arrangement_sources = None;
        self
    }

    /// Returns arrangement/source indices for graph-built loops, when retained.
    pub(crate) fn arrangement_sources(&self) -> Option<&[CurveRegionFragmentSource2]> {
        self.arrangement_sources.as_deref()
    }

    /// Returns true when every retained fragment has graph source provenance.
    pub const fn has_arrangement_sources(&self) -> bool {
        self.arrangement_sources.is_some()
    }

    /// Returns the number of retained fragments in the loop.
    pub fn len(&self) -> usize {
        self.fragments.len()
    }

    /// Returns true when the loop contains no fragments.
    pub fn is_empty(&self) -> bool {
        self.fragments.is_empty()
    }

    /// Returns true when any retained fragment carries non-native algebraic geometry.
    pub fn has_algebraic_fragments(&self) -> bool {
        self.fragments
            .iter()
            .any(|fragment| !matches!(fragment, BezierSplitFragment2::Materialized { .. }))
    }

    /// Returns exact signed area for implemented native integrals and certified
    /// exact line/circle-image fragments with represented endpoints.
    pub fn signed_area(&self) -> crate::ExactCurveResult<Option<Real>> {
        self.signed_area_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Evaluation,
                    cause,
                )
            })
            .and_then(|outcome| {
                crate::ExactCurveError::decided(
                    crate::CurveOperation2::Evaluation,
                    outcome.into_value(),
                )
            })
    }

    /// [`Self::signed_area`] under an explicit predicate policy.
    pub(crate) fn signed_area_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<CurveOutcome<Classification<Option<Real>>>> {
        resolve_certified_operation(policy, |attempt| {
            crate::policy::classify_result_with_work(|| self.signed_area_raw(attempt))
        })
    }

    /// Evaluate the retained loop with a fresh rational quadratic integral cache for this
    /// attempt.
    pub(crate) fn signed_area_raw(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Real>>> {
        let mut rational_quadratic_cache = RationalQuadraticAreaIntegralCache::default();
        self.signed_area_with_cache(policy, &mut rational_quadratic_cache)
    }

    /// Sum materialized curves and retained native lines or arcs in traversal order. If
    /// segment recovery is inconclusive, try the represented subcurve while resources
    /// permit. Reject empty loops and propagate missing integrals or uncertainty.
    fn signed_area_with_cache(
        &self,
        policy: &CurveContext,
        rational_quadratic_cache: &mut RationalQuadraticAreaIntegralCache,
    ) -> CurveResult<Classification<Option<Real>>> {
        if self.fragments.is_empty() {
            return Err(CurveError::Topology(
                "retained Bezier boundary loop signed area requires nonempty fragments".to_owned(),
            ));
        }

        let mut total = Real::zero();
        for fragment in &self.fragments {
            if let BezierSplitFragment2::Materialized { curve, .. } = fragment {
                match curve.signed_area_contribution_with_cache(policy, rational_quadratic_cache)? {
                    Classification::Decided(Some(contribution)) => {
                        total = &total + &contribution;
                    }
                    Classification::Decided(None) => {
                        return Ok(Classification::Decided(None));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
                continue;
            }
            let segment = match retained_native_fragment_segment(fragment, policy)? {
                Classification::Decided(segment) => segment,
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Ok(Classification::Uncertain(reason));
                }
                Classification::Uncertain(_) => {
                    match represented_native_subcurve(fragment, policy)? {
                        Classification::Decided(Some(curve)) => match curve
                            .signed_area_contribution_with_cache(policy, rational_quadratic_cache)?
                        {
                            Classification::Decided(Some(contribution)) => {
                                total = &total + &contribution;
                                continue;
                            }
                            other => return Ok(other),
                        },
                        Classification::Decided(None) => return Ok(Classification::Decided(None)),
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
            };
            let contribution = match segment {
                Segment2::Line(line) => {
                    crate::contour::line_signed_area_contribution(line.start(), line.end())?
                }
                Segment2::Arc(arc) => {
                    let Some(area) = crate::contour::arc_signed_area_contribution(&arc)? else {
                        return Ok(Classification::Decided(None));
                    };
                    area
                }
            };
            total = &total + &contribution;
        }
        Ok(Classification::Decided(Some(
            total.compact_pi_laurent().unwrap_or(total),
        )))
    }
}

/// Require at least one fragment, check the evidence of each representation and validate
/// the closing join as well as the interior joins.
fn validate_retained_boundary_loop(
    fragments: &[BezierSplitFragment2],
    policy: &CurveContext,
) -> CurveResult<()> {
    if fragments.is_empty() {
        return Err(CurveError::Topology(
            "retained Bezier boundary loop requires nonempty fragments".to_owned(),
        ));
    }
    for fragment in fragments {
        validate_retained_fragment_provenance(fragment, policy)?;
    }
    validate_retained_boundary_loop_connectivity(fragments, policy)
}

/// Keep work and storage failures on the projection error channel so the
/// enclosing operation can report its blocker. Preserve the caller's topology
/// diagnostic when required evidence is unavailable for geometric reasons.
pub(crate) fn require_retained_proof<T>(
    proof: Classification<T>,
    diagnostic: impl FnOnce(UncertaintyReason) -> String,
) -> CurveResult<T> {
    match crate::policy::require_projection(proof) {
        Err(CurveError::UncertainFiniteCurveProjection { reason })
            if !reason.is_resource_failure() =>
        {
            Err(CurveError::Topology(diagnostic(reason)))
        }
        result => result,
    }
}

/// Check chart order, endpoint evidence or retained policy according to the fragment
/// carrier. A polynomial fragment needs no additional evidence here.
fn validate_retained_fragment_provenance(
    fragment: &BezierSplitFragment2,
    policy: &CurveContext,
) -> CurveResult<()> {
    match fragment {
        // The private branch carrier can only be built from validated topology,
        // certified restrictions and guarded image maps. Retaining it does not
        // replace those authorities with unvalidated coordinates or flags.
        BezierSplitFragment2::Polynomial(_) => Ok(()),
        BezierSplitFragment2::Materialized { start, end, .. } => {
            if start.scalar().is_none() || end.scalar().is_none() {
                return Err(CurveError::Topology(
                    "retained materialized Bezier fragment must carry exact range boundaries"
                        .into(),
                ));
            }
            validate_retained_fragment_parameter_order(start, end, policy)
        }
        BezierSplitFragment2::RetainedBezier {
            start,
            end,
            source_curve,
            start_image,
            end_image,
            ..
        } => {
            validate_retained_fragment_parameter_order(start, end, policy)?;
            validate_retained_source_endpoint_image(
                start,
                source_curve,
                start_image.as_ref(),
                policy,
            )?;
            validate_retained_source_endpoint_image(end, source_curve, end_image.as_ref(), policy)
        }
        BezierSplitFragment2::AnalyticParallel(fragment) => {
            validate_retained_fragment_parameter_order(
                fragment.range().start(),
                fragment.range().end(),
                policy,
            )?;
            require_retained_proof(
                crate::BezierParallelFragment2::try_new(
                    fragment.parallel().clone(),
                    fragment.range().clone(),
                    policy,
                )?,
                |reason| {
                    format!("analytic parallel fragment validation remained uncertain: {reason:?}")
                },
            )?;
            Ok(())
        }
        BezierSplitFragment2::AlgebraicChord(chord) => chord.validate_policy(policy),
        BezierSplitFragment2::AlgebraicCuspSemicircle(fragment) => fragment.validate_policy(policy),
        BezierSplitFragment2::SelectedFiber(fragment) => {
            match require_retained_proof(
                fragment
                    .range()
                    .start()
                    .cmp_by_refinement(fragment.range().end(), policy)?,
                |reason| format!("selected-fiber fragment range remained uncertain: {reason:?}"),
            )? {
                std::cmp::Ordering::Less => Ok(()),
                std::cmp::Ordering::Equal | std::cmp::Ordering::Greater => Err(
                    CurveError::Topology("selected-fiber fragment range was not increasing".into()),
                ),
            }
        }
    }
}

/// Require a strict increase in the source parameter even if traversal runs backward. A
/// reversed range is invalid. A resource refusal leaves the order undecided.
fn validate_retained_fragment_parameter_order(
    start: &BezierParameter2,
    end: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<()> {
    match require_retained_proof(
        start.cmp_by_refinement_with_policy(end, policy)?,
        |reason| format!("retained Bezier fragment range ordering is uncertain: {reason:?}"),
    )? {
        std::cmp::Ordering::Less => Ok(()),
        std::cmp::Ordering::Equal | std::cmp::Ordering::Greater => Err(CurveError::Topology(
            "retained Bezier fragment range must be certified strictly increasing".into(),
        )),
    }
}

/// Check finiteness directly for an exact parameter. For a selected root require
/// matching root identity and replay the exact or lazy first-order image against the
/// original source. A work or storage refusal stops replay before it can
/// be mistaken for a topology mismatch.
fn validate_retained_source_endpoint_image(
    boundary: &BezierParameter2,
    source_curve: &BezierSubcurve2,
    image: Option<&crate::BezierAlgebraicEndpointImage2>,
    policy: &CurveContext,
) -> CurveResult<()> {
    match boundary {
        BezierParameter2::Exact(parameter) => {
            if image.is_some() {
                return Err(CurveError::Topology(
                    "retained exact endpoint must not carry algebraic endpoint image evidence"
                        .into(),
                ));
            }
            // Connectivity may use source identity without projecting a point.
            // Establish affine endpoint validity at admission, including the
            // nonzero denominator of a rational chart, before that shortcut.
            require_retained_proof(
                source_curve.point_at_affine_with_policy(parameter, policy),
                |reason| {
                    format!(
                        "could not certify retained boundary exact endpoint from source curve: {reason:?}"
                    )
                },
            )?;
        }
        BezierParameter2::Algebraic(parameter) => {
            let Some(image) = image else {
                return Err(CurveError::Topology(
                    "retained algebraic boundary must carry endpoint image evidence".into(),
                ));
            };
            if image.parameter() != parameter {
                return Err(CurveError::Topology(
                    "retained algebraic endpoint image parameter does not match boundary".into(),
                ));
            }
            // Resolve the supplied record first. Reconstructing the source
            // must not retry a refused point or velocity as a fresh proof.
            require_retained_proof(
                crate::policy::classify_resource_errors(image.check_first_order())?,
                |_| {
                    "retained algebraic endpoint image must retain exact or replayable first-order source evidence".into()
                },
            )?;
            let expected = require_retained_proof(
                crate::BezierAlgebraicEndpointImage2::from_source_curve(
                    source_curve,
                    parameter,
                    policy,
                )?,
                |_| "retained algebraic endpoint is not a certified finite source point".into(),
            )?;
            if !require_retained_proof(image.matches_required_source_evidence(&expected)?, |_| {
                "retained algebraic endpoint comparison is unresolved".into()
            })? {
                return Err(CurveError::Topology(
                    "retained algebraic endpoint image does not match retained source curve".into(),
                ));
            }
        }
    }
    Ok(())
}

/// Check one loop's arrangement IDs without reordering its source records.
/// Refused scratch space leaves the chain unvalidated.
fn validate_retained_boundary_loop_sources(
    arrangement_sources: &[CurveRegionFragmentSource2],
) -> CurveResult<()> {
    validate_unique_arrangement_source_indices(
        std::iter::once(arrangement_sources),
        "retained boundary loop source provenance must not reuse arrangement fragments",
    )
}

/// Reject duplicate fragment and source sequences, then check arrangement index
/// ownership across all loops.
fn validate_retained_region_loops(boundary_loops: &[CurveRegionBoundaryLoop2]) -> CurveResult<()> {
    for (index, boundary_loop) in boundary_loops.iter().enumerate() {
        if boundary_loops[index + 1..].iter().any(|candidate| {
            boundary_loop.fragments == candidate.fragments
                && boundary_loop.arrangement_sources == candidate.arrangement_sources
        }) {
            return Err(CurveError::Topology(
                "Bezier region must not duplicate boundary loop evidence".to_owned(),
            ));
        }
    }
    validate_retained_region_arrangement_sources(boundary_loops)
}

/// Gather indices from loops retaining arrangement provenance. Reject reuse across the
/// whole region without manufacturing indices for other loops.
fn validate_retained_region_arrangement_sources(
    boundary_loops: &[CurveRegionBoundaryLoop2],
) -> CurveResult<()> {
    validate_unique_arrangement_source_indices(
        boundary_loops
            .iter()
            .filter_map(CurveRegionBoundaryLoop2::arrangement_sources),
        "retained Bezier region boundary loops must not reuse arrangement source fragments",
    )
}

/// Prove equality of each outgoing endpoint with the next incoming endpoint, including
/// wraparound. Report a resource refusal separately from a disconnected
/// pair or missing geometric evidence.
fn validate_retained_boundary_loop_connectivity(
    fragments: &[BezierSplitFragment2],
    policy: &CurveContext,
) -> CurveResult<()> {
    for (left, right) in fragments
        .iter()
        .zip(fragments.iter().cycle().skip(1))
        .take(fragments.len())
    {
        if !require_retained_proof(
            curve_fragment_endpoints_equal(left, false, right, true, policy),
            |_| {
                "retained Bezier boundary loop must carry certified endpoint connectivity evidence"
                    .into()
            },
        )? {
            return Err(CurveError::Topology(
                "retained Bezier boundary loop fragments must be endpoint-connected and closed"
                    .into(),
            ));
        }
    }
    Ok(())
}

/// Gives each certified loop vertex one exact representation where a
/// straight fragment meets another materialized fragment.
///
/// Arrangement connectivity proves that consecutive fragments meet, but the
/// incident curves can still carry different exact expressions for the vertex,
/// for example a conic cut at an irrational point beside a line whose endpoint
/// is the line/circle contact itself. A later operation pairing either curve
/// with a copy of the other must then re-prove that coincidence by a zero test
/// on nested surds. The line's endpoint is the contact representation, so the
/// curved neighbour adopts it as its endpoint control, which changes no value
/// and keeps its weights, interior controls and retained evidence. Only
/// strictly certified connectivity proves equality; an approximate join may
/// rest on a decided coincidence of unequal values and is left unchanged.
fn share_line_image_vertices(fragments: &mut [BezierSplitFragment2], policy: &CurveContext) {
    if policy.permits_approximate_512() || policy.is_edge_preview() {
        return;
    }
    /// Recognize a materialized quadratic with a retained exact line
    /// image. Collinearity alone would not establish that evidence.
    fn is_line(fragment: &BezierSplitFragment2) -> bool {
        matches!(
            fragment,
            BezierSplitFragment2::Materialized {
                curve: BezierSubcurve2::Quadratic(curve),
                ..
            } if curve.retained_exact_line_image().is_some()
        )
    }
    /// Borrow a stored endpoint in traversal order. Decline retained
    /// fragments and general rational curves needing projection.
    fn endpoint(fragment: &BezierSplitFragment2, at_end: bool) -> Option<&Point2> {
        let BezierSplitFragment2::Materialized { curve, .. } = fragment else {
            return None;
        };
        let (start, end) = match curve {
            BezierSubcurve2::Quadratic(curve) => (curve.start(), curve.end()),
            BezierSubcurve2::Cubic(curve) => (curve.start(), curve.end()),
            BezierSubcurve2::RationalQuadratic(curve) => (curve.start(), curve.end()),
            // General rational endpoints are projected, not stored points.
            BezierSubcurve2::Rational(_) => return None,
        };
        Some(if at_end { end } else { start })
    }
    /// Substitute an already equal vertex without moving either trim.
    /// Decline unsupported storage, lines carrying tangent contacts
    /// and failed line reconstruction so the old fragment survives.
    fn with_endpoint(
        fragment: &BezierSplitFragment2,
        point: &Point2,
        at_end: bool,
    ) -> Option<BezierSplitFragment2> {
        let BezierSplitFragment2::Materialized { start, end, curve } = fragment else {
            return None;
        };
        let replace = |first: &Point2, last: &Point2| {
            if at_end {
                (first.clone(), point.clone())
            } else {
                (point.clone(), last.clone())
            }
        };
        let curve = match curve {
            BezierSubcurve2::Quadratic(curve) => {
                let (first, last) = replace(curve.start(), curve.end());
                if curve.retained_exact_line_image().is_some() {
                    if !curve.retained_parallel_line_tangent_contacts().is_empty() {
                        return None;
                    }
                    BezierSubcurve2::Quadratic(curve.with_equal_line_endpoints(first, last).ok()?)
                } else {
                    BezierSubcurve2::Quadratic(QuadraticBezier2::new(
                        first,
                        curve.control().clone(),
                        last,
                    ))
                }
            }
            BezierSubcurve2::Cubic(curve) => {
                let (first, last) = replace(curve.start(), curve.end());
                let [_, first_control, second_control, _] = curve.control_points();
                BezierSubcurve2::Cubic(CubicBezier2::new(
                    first,
                    first_control.clone(),
                    second_control.clone(),
                    last,
                ))
            }
            BezierSubcurve2::RationalQuadratic(curve) => {
                let (first, last) = replace(curve.start(), curve.end());
                BezierSubcurve2::RationalQuadratic(curve.with_equal_endpoints(first, last))
            }
            BezierSubcurve2::Rational(_) => return None,
        };
        Some(BezierSplitFragment2::Materialized {
            start: start.clone(),
            end: end.clone(),
            curve,
        })
    }
    let count = fragments.len();
    if count < 2 {
        return;
    }
    for index in 0..count {
        let next = (index + 1) % count;
        let (Some(end), Some(start)) = (
            endpoint(&fragments[index], true).cloned(),
            endpoint(&fragments[next], false).cloned(),
        ) else {
            continue;
        };
        if end == start {
            continue;
        }
        // The curved side adopts the line's contact representation; between
        // two lines the later one adopts the earlier endpoint.
        let replaced = if is_line(&fragments[next]) && !is_line(&fragments[index]) {
            with_endpoint(&fragments[index], &start, true).map(|fragment| (index, fragment))
        } else if is_line(&fragments[index]) {
            with_endpoint(&fragments[next], &end, false).map(|fragment| (next, fragment))
        } else {
            None
        };
        if let Some((slot, fragment)) = replaced {
            fragments[slot] = fragment;
        }
    }
}

/// Resolve traversal indices against the graph and check cyclic adjacency by certified
/// vertex identity when both ends have it. Otherwise compare the actual fragment
/// endpoints.
fn validate_retained_arrangement_chain_connectivity(
    graph: &BezierArrangementGraph2,
    fragment_indices: &[usize],
    policy: &CurveContext,
) -> CurveResult<()> {
    for (&left_index, &right_index) in fragment_indices
        .iter()
        .zip(fragment_indices.iter().cycle().skip(1))
        .take(fragment_indices.len())
    {
        let left = graph.fragments().get(left_index).ok_or_else(|| {
            CurveError::Topology("retained traversal references a missing graph fragment".into())
        })?;
        let right = graph.fragments().get(right_index).ok_or_else(|| {
            CurveError::Topology("retained traversal references a missing graph fragment".into())
        })?;
        if let (Some(left_vertex), Some(right_vertex)) =
            (left.end_topology_vertex(), right.start_topology_vertex())
        {
            if left_vertex == right_vertex {
                continue;
            }
            return Err(CurveError::Topology(
                "retained arrangement chain joins distinct certified topology vertices".into(),
            ));
        }

        if !require_retained_proof(
            curve_fragment_endpoints_equal(left.fragment(), false, right.fragment(), true, policy),
            |_| "retained arrangement chain endpoint connectivity is uncertified".into(),
        )? {
            return Err(CurveError::Topology(
                "retained arrangement chain contains disconnected fragments".into(),
            ));
        }
    }
    Ok(())
}

/// Project the selected traversal endpoint, retaining its point construction
/// when the source supports it. Consume fragment evidence before projection.
/// Report projection and storage blockers as uncertainty so a refused
/// coordinate cannot be mistaken for an absent point.
pub(crate) fn curve_fragment_endpoint_point(
    fragment: &BezierSplitFragment2,
    start_endpoint: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<crate::CurvePoint2>>> {
    decided!(fragment.validate_endpoint(start_endpoint, policy)?, Ok);
    let result = project_fragment_endpoint(fragment, start_endpoint, policy);
    decided!(crate::policy::decided_after_work(()), Ok);
    match result {
        Err(
            error @ (CurveError::UncertainFiniteCurveProjection { .. }
            | CurveError::StorageUnavailable),
        ) => Ok(crate::policy::projection_failure(error)),
        other => other,
    }
}

/// Obtain the native endpoint of an admitted fragment in traversal order.
/// Rational trims and normal parallels retain their parameter-dependent images.
fn project_fragment_endpoint(
    fragment: &BezierSplitFragment2,
    start_endpoint: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<crate::CurvePoint2>>> {
    let point = match fragment {
        BezierSplitFragment2::Polynomial(branch) => branch.endpoint(start_endpoint),
        BezierSplitFragment2::Materialized { curve, .. } => crate::CurvePoint2::from(
            if start_endpoint {
                curve.start()
            } else {
                curve.end()
            }
            .clone(),
        ),
        BezierSplitFragment2::RetainedBezier {
            reversed,
            start,
            end,
            source_curve,
            ..
        } => {
            let parameter = if start_endpoint != *reversed {
                start
            } else {
                end
            };
            let source = RationalBezier2::try_from_subcurve(source_curve)?;
            return crate::rational_bezier_general::exact_contact_point_evidence(
                &source, parameter, policy,
            )
            .map(|point| point.map(Some));
        }
        BezierSplitFragment2::AnalyticParallel(fragment) => {
            let parameter = if start_endpoint != fragment.is_reversed() {
                fragment.range().start()
            } else {
                fragment.range().end()
            };
            return fragment
                .parallel()
                .point_evidence_on_regular_range(
                    &parameter.clone().into(),
                    &CurveParameterRange2::from_bezier_range(fragment.range().clone()),
                    policy,
                )
                .map(|point| point.map(Some));
        }
        BezierSplitFragment2::AlgebraicChord(chord) => if start_endpoint {
            chord.start()
        } else {
            chord.end()
        }
        .clone(),
        BezierSplitFragment2::AlgebraicCuspSemicircle(fragment) => {
            return fragment.endpoint_point_evidence(start_endpoint, policy);
        }
        BezierSplitFragment2::SelectedFiber(fragment) => if start_endpoint {
            fragment.start_point()
        } else {
            fragment.end_point()
        }
        .clone(),
    };
    Ok(Classification::Decided(Some(point)))
}

/// Compares retained endpoints before projecting their coordinates. Source and
/// overlap identities are positive certificates; unrelated endpoints continue
/// through the same exact point predicate used by paths and curve queries.
pub(crate) fn curve_fragment_endpoints_equal(
    first: &BezierSplitFragment2,
    first_start: bool,
    second: &BezierSplitFragment2,
    second_start: bool,
    policy: &CurveContext,
) -> Classification<bool> {
    for (fragment, start) in [(first, first_start), (second, second_start)] {
        let valid = fragment
            .validate_endpoint(start, policy)
            .unwrap_or(Classification::Uncertain(UncertaintyReason::Predicate));
        decided!(valid);
    }
    if let (
        BezierSplitFragment2::RetainedBezier {
            source_curve: first_curve,
            start: first_lower,
            end: first_upper,
            reversed: first_reversed,
            ..
        },
        BezierSplitFragment2::RetainedBezier {
            source_curve: second_curve,
            start: second_lower,
            end: second_upper,
            reversed: second_reversed,
            ..
        },
    ) = (first, second)
    {
        let first_parameter = if first_start != *first_reversed {
            first_lower
        } else {
            first_upper
        };
        let second_parameter = if second_start != *second_reversed {
            second_lower
        } else {
            second_upper
        };
        if first_parameter == second_parameter && first_curve == second_curve {
            return Classification::Decided(true);
        }
    }
    if let (
        BezierSplitFragment2::AlgebraicCuspSemicircle(first),
        BezierSplitFragment2::AlgebraicCuspSemicircle(second),
    ) = (first, second)
        && first.shares_endpoint_evidence(first_start, second, second_start)
    {
        return Classification::Decided(true);
    }
    if let (Some((first_curve, first_parameter)), Some((second_curve, second_parameter))) = (
        decided!(fragment_endpoint_analytic_source(first, first_start)),
        decided!(fragment_endpoint_analytic_source(second, second_start)),
    ) && first_parameter == second_parameter
        && first_curve.distance() == second_curve.distance()
        && decided!(first_curve.shares_parameterized_source_evidence(&second_curve))
    {
        return Classification::Decided(true);
    }

    let first_point = curve_fragment_endpoint_point(first, first_start, policy);
    if let Ok(Classification::Uncertain(reason)) = &first_point
        && reason.is_resource_failure()
    {
        return Classification::Uncertain(*reason);
    }
    let second_point = curve_fragment_endpoint_point(second, second_start, policy);
    if let Ok(Classification::Uncertain(reason)) = &second_point
        && reason.is_resource_failure()
    {
        return Classification::Uncertain(*reason);
    }
    // A selected circle may certify a mapped chord contact without projecting
    // its own endpoint. Preserve that incidence before requiring both points.
    for (fragment, start, point) in [
        (first, first_start, &second_point),
        (second, second_start, &first_point),
    ] {
        if let (
            BezierSplitFragment2::AlgebraicCuspSemicircle(circle),
            Ok(Classification::Decided(Some(CurvePoint2(CurvePointData2::AlgebraicCuspChord(
                point,
            ))))),
        ) = (fragment, point)
            && circle.shares_endpoint_point_evidence(start, point)
        {
            return Classification::Decided(true);
        }
    }
    match (first_point, second_point) {
        (Ok(Classification::Decided(Some(first))), Ok(Classification::Decided(Some(second)))) => {
            first.same_point(&second, policy)
        }
        (Ok(Classification::Uncertain(reason)), _) | (_, Ok(Classification::Uncertain(reason))) => {
            Classification::Uncertain(reason)
        }
        _ => Classification::Uncertain(UncertaintyReason::RealSign),
    }
}

/// Recover the parallel carrier and parameter at the requested traversal endpoint,
/// accounting for reversal. A missing analytic view permits projection.
/// Failed storage or work admission stops the comparison before fallback.
fn fragment_endpoint_analytic_source(
    fragment: &BezierSplitFragment2,
    start_endpoint: bool,
) -> Classification<Option<(BezierParallel2, CurveParameter2)>> {
    let source = match fragment {
        BezierSplitFragment2::RetainedBezier {
            source_curve,
            start,
            end,
            reversed,
            ..
        } => {
            let Some(parallel) = decided!(crate::policy::optional_coordinate_proof(
                retained_subcurve_parallel(source_curve, Real::zero()).map(Classification::Decided)
            )) else {
                return Classification::Decided(None);
            };
            Some((
                parallel,
                if start_endpoint != *reversed {
                    start
                } else {
                    end
                }
                .clone()
                .into(),
            ))
        }
        BezierSplitFragment2::AnalyticParallel(fragment) => Some((
            fragment.parallel().clone(),
            if start_endpoint != fragment.is_reversed() {
                fragment.range().start()
            } else {
                fragment.range().end()
            }
            .clone()
            .into(),
        )),
        BezierSplitFragment2::SelectedFiber(fragment) => Some((
            decided!(
                fragment
                    .parallel_carrier()
                    .map(Classification::Decided)
                    .unwrap_or_else(crate::policy::projection_failure)
            ),
            if start_endpoint != fragment.is_reversed() {
                fragment.range().start()
            } else {
                fragment.range().end()
            }
            .clone(),
        )),
        BezierSplitFragment2::AlgebraicCuspSemicircle(fragment) => {
            decided!(
                fragment
                    .endpoint_analytic_source(start_endpoint)
                    .map(Classification::Decided)
                    .unwrap_or_else(crate::policy::projection_failure)
            )
        }
        _ => None,
    };
    crate::policy::decided_after_work(source)
}

/// Construct a signed left parallel in the retained span’s own family. Zero distance
/// lets endpoint queries reuse the original source.
fn retained_subcurve_parallel(
    source: &BezierSubcurve2,
    distance: Real,
) -> CurveResult<BezierParallel2> {
    match source {
        BezierSubcurve2::Quadratic(source) => source.parallel_left(distance),
        BezierSubcurve2::Cubic(source) => source.parallel_left(distance),
        BezierSubcurve2::RationalQuadratic(source) => source.parallel_left(distance),
        BezierSubcurve2::Rational(source) => source.parallel_left(distance),
    }
}

/// A left turn or straight continuation preserves the convex dilation
/// shortcut. A reversal, right turn or unresolved direction requires the
/// arrangement. A refused proof stops dilation before either route.
fn join_certifies_nonnegative_turn(
    previous: &CurveTangent2,
    next: &CurveTangent2,
    policy: &CurveContext,
) -> Classification<bool> {
    use crate::policy::optional_predicate;
    match decided!(optional_predicate(curve_tangent_cross_sign(
        previous, next, policy
    ))) {
        Some(RealSign::Positive) => Classification::Decided(true),
        Some(RealSign::Zero) => {
            optional_predicate(curve_tangents_are_opposite(previous, next, policy))
                .map(|opposite| opposite == Some(false))
        }
        Some(RealSign::Negative) | None => Classification::Decided(false),
    }
}

/// A normalized boundary can still be concave between its junctions. The
/// convex-offset shortcut needs a certificate for every intervening carrier,
/// in addition to the endpoint turn checks made during span assembly.
fn fragment_certifies_nonnegative_turn(
    fragment: &BezierSplitFragment2,
    policy: &CurveContext,
) -> CurveResult<bool> {
    match fragment {
        BezierSplitFragment2::Polynomial(_) => Ok(false),
        BezierSplitFragment2::AlgebraicChord(_) => Ok(true),
        BezierSplitFragment2::AlgebraicCuspSemicircle(fragment) => {
            Ok(fragment.semicircle().is_clockwise() == fragment.is_reversed())
        }
        BezierSplitFragment2::Materialized { curve, .. } => retained_subcurve_parallel(
            curve,
            Real::zero(),
        )?
        .certifies_nonnegative_turn(&CurveParameterRange2::unit(), false, policy),
        BezierSplitFragment2::RetainedBezier {
            source_curve,
            reversed,
            start,
            end,
            ..
        } => retained_subcurve_parallel(source_curve, Real::zero())?.certifies_nonnegative_turn(
            &CurveParameterRange2::new_validated(start.clone().into(), end.clone().into()),
            *reversed,
            policy,
        ),
        BezierSplitFragment2::AnalyticParallel(fragment) => {
            fragment.parallel().certifies_nonnegative_turn(
                &CurveParameterRange2::from_bezier_range(fragment.range().clone()),
                fragment.is_reversed(),
                policy,
            )
        }
        BezierSplitFragment2::SelectedFiber(fragment) => fragment
            .parallel_carrier()?
            .certifies_nonnegative_turn(fragment.range(), fragment.is_reversed(), policy),
    }
}

/// Carry the certified cyclic junctions into an equivalent path of native curves.
fn curve_path_from_native_contour(
    contour: &Contour2,
    policy: &CurveContext,
) -> ExactCurveResult<CurvePath2> {
    contour.validate_connections(policy).map_err(|cause| {
        ExactCurveError::invalid_unattributed(CurveOperation2::Construction, cause)
    })?;
    promote_closed_segments(contour.segments().iter().cloned(), policy)
}

/// Reserve one path per contour and preserve input order. A failed
/// promotion drops all earlier paths before fill or nesting decisions.
fn promote_native_contours(
    contours: &[Contour2],
    policy: &CurveContext,
) -> ExactCurveResult<Vec<CurvePath2>> {
    ExactCurveError::decided(
        CurveOperation2::Construction,
        storage::collect_exact(
            contours
                .iter()
                .map(|contour| curve_path_from_native_contour(contour, policy)),
        )?,
    )
}

/// Preserve the certified joins and traversal of one nonempty ring.
/// A refused span owner identifies its family. The curve list and
/// completed path owner belong to the whole loop.
fn promote_closed_segments(
    segments: impl ExactSizeIterator<Item = Segment2>,
    policy: &CurveContext,
) -> ExactCurveResult<CurvePath2> {
    let op = CurveOperation2::Construction;
    let curves = storage::collect_exact(segments.map(|segment| {
        let geometry = match segment {
            Segment2::Line(line) => CurveGeometry2::Line(line),
            Segment2::Arc(arc) => CurveGeometry2::CircularArc(arc),
        };
        let family = geometry.family();
        Curve2::try_from(geometry).map_err(|cause| ExactCurveError::invalid(op, family, cause))
    }))?;
    CurvePath2::from_certified_closed_curves(
        ExactCurveError::decided(op, curves)?,
        policy.retained_object_policy(),
    )
    .map_err(|cause| ExactCurveError::invalid_unattributed(op, cause))
}

/// Group paths by role when each has a native line or arc view. A full-circle segment or
/// higher-order carrier declines the view. Mismatched metadata or invalid contours fail.
/// A denied segment or role buffer discards all unpublished contours and
/// returns [`CurveError::StorageUnavailable`].
fn native_region_from_curve_paths(
    paths: &[CurvePath2],
    roles: &[CurveRegionLoopRole],
    fill_rules: &[FillRule],
) -> CurveResult<Option<LineArcRegion2>> {
    if paths.len() != roles.len() || paths.len() != fill_rules.len() {
        return Err(CurveError::Topology(
            "native curve-path role and fill-rule counts must match".into(),
        ));
    }

    let mut material = Vec::new();
    let mut holes = Vec::new();
    for ((path, role), fill_rule) in paths.iter().zip(roles).zip(fill_rules) {
        let mut segments = require_slots(storage::workspace(path.curves().len()))?;
        for curve in path.curves() {
            segments.push(match curve.geometry() {
                Some(CurveGeometry2::Line(line)) => Segment2::Line(line.clone()),
                Some(CurveGeometry2::CircularArc(arc)) => Segment2::Arc(arc.clone()),
                _ => return Ok(None),
            });
        }
        // `Contour2` intentionally rejects a segment whose endpoints are the
        // same, while `CircularArc2` uses that exact endpoint topology for a
        // full circle. Such a circle is already represented losslessly by the
        // canonical rational-conic boundary above; it is merely ineligible
        // for the private line/arc specialization.
        if segments.iter().any(|segment| match segment {
            Segment2::Arc(arc) => arc.start() == arc.end(),
            Segment2::Line(_) => false,
        }) {
            return Ok(None);
        }
        let contour = Contour2::try_new_with_fill_rule(segments, *fill_rule)?;
        match role {
            CurveRegionLoopRole::Material => require_slots(storage::push(&mut material, contour))?,
            CurveRegionLoopRole::Hole => require_slots(storage::push(&mut holes, contour))?,
        }
    }
    Ok(Some(LineArcRegion2::new(material, holes)))
}

/// Attach line-family construction context to an error from the native adapter.
fn curve_region_promotion_error(cause: CurveError) -> ExactCurveError {
    ExactCurveError::invalid(CurveOperation2::Construction, CurveFamily2::Line, cause)
}

/// Carry each policy-checked cyclic walk into the unified arrangement. Retain
/// the oriented segments and the certainty of their endpoint matches.
fn arrange_unordered_native_segments_raw(
    source_segments: &[Segment2],
    fill_rule: FillRule,
    policy: &CurveContext,
) -> ExactCurveResult<CurveRegion2> {
    let rings = assemble_unordered_segment_rings(source_segments, policy)?;
    let paths = ExactCurveError::decided(
        CurveOperation2::Construction,
        storage::collect_exact(
            rings
                .into_iter()
                .map(|ring| promote_closed_segments(ring.into_iter(), policy)),
        )?,
    )?;
    let mut raw = CurveRegion2::try_from_boundary_paths_raw(&paths, policy)?;
    if !raw.is_empty() {
        raw.data_mut_for_construction()
            .map_err(curve_region_promotion_error)?
            .state = CurveRegionState2::Authored(ExactCurveError::decided(
            CurveOperation2::Construction,
            storage::share_slice(std::iter::repeat_n(fill_rule, paths.len())),
        )?);
    }
    raw.finish_construction(policy)
}

/// Attach the requested operation to a region edit. Preserve a support
/// identified by the cause and leave region-wide failures unattributed.
fn curve_region_edit_error(operation: CurveOperation2, cause: CurveError) -> ExactCurveError {
    ExactCurveError::invalid_unattributed(operation, cause)
}

/// A selected circular contact and the incident source data required to reconstruct and
/// orient the fillet trim.
struct RetainedPreselectedArcFilletContact2 {
    /// Explicit incident fragments when a single cut cannot express the selected arc.
    /// Otherwise reconstruction uses the cut itself.
    replacement: Option<Vec<BezierSplitFragment2>>,
    /// Parallel carrier on which the selected source contact and tangent direction are
    /// interpreted.
    source_parallel: BezierParallel2,
    /// Selected contact in the source chart, retained independently of the replacement
    /// fragments.
    source_parameter: CurveParameter2,
    /// Orientation of the source-arc tangent relative to the offset cell
    /// whose rational contact map selected the fillet center.
    source_direction: RealSign,
}

impl CurveRegion2 {
    /// Borrow unique construction storage, detaching a shared empty value
    /// before writing. A shared nonempty region is already published and
    /// violates the ownership precondition of this constructor path.
    fn data_mut_for_construction(&mut self) -> CurveResult<&mut CurveRegionData2> {
        if Shared::get_mut(&mut self.data).is_none() {
            assert!(
                self.data.boundary_loops.is_empty(),
                "nonempty CurveRegion2 construction must own its data"
            );
            let mut data = CurveRegionData2::new(Vec::new());
            data.certified_loop_roles = self.data.certified_loop_roles.clone();
            data.state = self.data.state.clone();
            self.data = data.publish()?;
        }
        Ok(Shared::get_mut(&mut self.data)
            .expect("CurveRegion2 construction data is uniquely owned"))
    }

    /// Constructs an empty unified region.
    pub fn empty() -> Self {
        Self::default()
    }

    /// Arranges unordered exact line/arc segments through unified region topology.
    ///
    /// The input adapter only orders endpoint-disjoint closed walks. Interior
    /// contacts, overlaps, winding, face selection, and output roles are all
    /// decided by the same all-family arrangement used by Boolean and offset
    /// operations. The rule fills each assembled walk; nesting and composition
    /// across walks use parity. An empty collection produces the canonical
    /// empty region. Unresolved assembly or arrangement returns an exact blocker.
    /// Output counts and native views are available on the returned region.
    pub fn arrange_unordered_segments(
        source_segments: &[Segment2],
        fill_rule: FillRule,
    ) -> crate::ExactCurveResult<Self> {
        Self::arrange_unordered_segments_with_policy(
            source_segments,
            fill_rule,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::arrange_unordered_segments`] under an explicit predicate policy.
    pub(crate) fn arrange_unordered_segments_with_policy(
        source_segments: &[Segment2],
        fill_rule: FillRule,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        resolve_curve_operation(CurveOperation2::Construction, None, policy, |attempt| {
            arrange_unordered_native_segments_raw(source_segments, fill_rule, attempt)
        })
    }

    /// Constructs a unified region directly from explicit native contour roles.
    ///
    /// Regularization resolves crossings and canceled seams after compacting
    /// codirected line runs. When the arrangement certifies one simple material
    /// loop with every span intact under strict predicates, the native view
    /// can retain arcs that span multiple rational charts. Traversal places
    /// material on the left. In general the result can have different loops
    /// and junctions from the supplied contours. An undecided merge leaves
    /// the contour intact. Storage refusal or exhausted work during
    /// compaction blocks admission, including for a hole. During promotion
    /// a refused parameter root or curve owner names the affected family.
    /// Refusing the path buffer or shared path owner blocks the whole loop.
    pub fn try_from_native_contours(
        material_contours: Vec<Contour2>,
        hole_contours: Vec<Contour2>,
    ) -> crate::ExactCurveResult<Self> {
        Self::try_from_native_contours_with_policy(
            material_contours,
            hole_contours,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::try_from_native_contours`] under an explicit predicate policy.
    pub(crate) fn try_from_native_contours_with_policy(
        material_contours: Vec<Contour2>,
        hole_contours: Vec<Contour2>,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        resolve_curve_operation(CurveOperation2::Construction, None, policy, |attempt| {
            // Region admission may discard authored subdivision vertices.
            // Compact certified codirected line runs before building carriers;
            // unresolved collinearity leaves the original contour intact.
            let mut material_contours = material_contours;
            let mut hole_contours = hole_contours;
            for contour in material_contours.iter_mut().chain(&mut hole_contours) {
                let merged = match contour
                    .merge_adjacent_collinear_lines_with_policy(&CurveContext::STRICT)
                {
                    Ok(value) => value,
                    Err(error) => crate::policy::projection_failure(error),
                };
                if let Some(replacement) = ExactCurveError::decided(
                    CurveOperation2::Construction,
                    crate::policy::optional_predicate(merged),
                )? {
                    *contour = replacement;
                }
            }
            Self::try_from_native_contours_raw(material_contours, hole_contours, attempt)?
                .finish_construction(attempt)
        })
    }

    /// Promote material contours followed by holes, preserving each fill rule and
    /// seeding the native view. These authored loops still need regularization.
    pub(crate) fn try_from_native_contours_raw(
        material_contours: Vec<Contour2>,
        hole_contours: Vec<Contour2>,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        if material_contours.is_empty() && hole_contours.is_empty() {
            return Ok(Self::default());
        }
        let count = material_contours.len().saturating_add(hole_contours.len());
        let op = CurveOperation2::Construction;
        let mut paths = ExactCurveError::decided(op, storage::workspace(count))?;
        let mut roles = ExactCurveError::decided(op, storage::workspace(count))?;
        let mut fill_rules = ExactCurveError::decided(op, storage::workspace(count))?;
        for (contours, role) in [
            (&material_contours, CurveRegionLoopRole::Material),
            (&hole_contours, CurveRegionLoopRole::Hole),
        ] {
            for contour in contours {
                paths.push(curve_path_from_native_contour(contour, policy)?);
                roles.push(role);
                fill_rules.push(contour.fill_rule());
            }
        }
        let mut promoted = Self::try_from_boundary_paths_with_loop_semantics_raw(
            &paths,
            &roles,
            &fill_rules,
            policy,
        )?;
        promoted
            .data_mut_for_construction()
            .map_err(curve_region_promotion_error)?
            .line_image_region = PolicyClassificationCache::new();
        promoted
            .data
            .line_image_region
            .certify(Some(LineArcRegion2::new(material_contours, hole_contours)));
        Ok(promoted)
    }

    /// Materializes already-certified, filled-left affine-line loops without
    /// replaying path construction or loop nesting.
    ///
    /// This is the compact output boundary for the authoritative Boolean
    /// arrangement. The traversal has already certified closure, face side,
    /// and material/hole role; every input contour has already merged adjacent
    /// codirected line runs. Keeping this constructor private to the crate
    /// prevents unproved authored contours from bypassing ordinary validation.
    /// If every chain cancelled, the empty result still carries the policy
    /// consumed by the arrangement. Detaching that proof can fail for storage.
    pub(crate) fn from_certified_oriented_line_contours(
        material_contours: Vec<Contour2>,
        hole_contours: Vec<Contour2>,
        policy: &CurveContext,
    ) -> CurveResult<Self> {
        if material_contours.is_empty() && hole_contours.is_empty() {
            return Self::empty().with_consumed_topology_policy(policy);
        }

        let mut boundary_loops = require_slots(storage::workspace(
            material_contours.len().saturating_add(hole_contours.len()),
        ))?;
        for contour in material_contours.iter().chain(&hole_contours) {
            let fragments = require_slots(storage::collect_exact(contour.segments().iter().map(
                |segment| {
                    let Segment2::Line(line) = segment else {
                        return Err(CurveError::Topology(
                            "certified affine-line Boolean output contains a nonlinear segment"
                                .into(),
                        ));
                    };
                    Ok(BezierSplitFragment2::Materialized {
                        start: BezierParameter2::Exact(Real::zero()),
                        end: BezierParameter2::Exact(Real::one()),
                        curve: BezierSubcurve2::Quadratic(QuadraticBezier2::from_line_segment(
                            line.clone(),
                        )?),
                    })
                },
            ))?)?;
            boundary_loops.push(CurveRegionBoundaryLoop2 {
                fragments,
                arrangement_sources: None,
                connectivity_policy: Some(policy.retained_object_policy()),
                curves: OnceCell::new(),
                rational_evaluators: OnceCell::new(),
                query_bounds: Default::default(),
            });
        }

        let loop_count = boundary_loops.len();
        let roles = shared_loop_roles((0..loop_count).map(|index| {
            if index < material_contours.len() {
                CurveRegionLoopRole::Material
            } else {
                CurveRegionLoopRole::Hole
            }
        }))?;
        let mut data = CurveRegionData2::new(boundary_loops);
        data.certified_loop_roles = Some(roles);
        // The caller's arrangement already certified these oriented, merged
        // line contours. Preserve that proof when choosing the compact native
        // representation, so the next operation does not normalize again.
        data.state = CurveRegionState2::Normalized(policy.retained_object_policy());
        data.filled_side_is_left
            .certify(require_slots(storage::share_slice(std::iter::repeat_n(
                true, loop_count,
            )))?);
        data.line_image_region
            .certify(Some(LineArcRegion2::new(material_contours, hole_contours)));
        Ok(Self {
            data: data.publish()?,
        })
    }

    /// Constructs a unified region whose native contours are all material.
    pub fn try_from_native_material_contours(
        material_contours: Vec<Contour2>,
    ) -> crate::ExactCurveResult<Self> {
        Self::try_from_native_material_contours_with_policy(
            material_contours,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::try_from_native_material_contours`] under an explicit predicate policy.
    pub(crate) fn try_from_native_material_contours_with_policy(
        material_contours: Vec<Contour2>,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        Self::try_from_native_contours_with_policy(material_contours, Vec::new(), policy)
    }

    /// Constructs the exact regularized fill of native boundary contours.
    ///
    /// The explicit fill rule applies to the sum of signed winding across all
    /// contours, independent of their individual fill rules. `EvenOdd` gives
    /// nesting parity; `NonZero` adds equally oriented contours and cancels
    /// opposite traversals. Crossings, overlaps, and touching boundaries use
    /// the same arrangement as general boundary paths.
    pub fn try_from_native_boundary_contours(
        contours: &[Contour2],
        fill_rule: FillRule,
    ) -> crate::ExactCurveResult<Self> {
        Self::try_from_native_boundary_contours_with_policy(
            contours,
            fill_rule,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::try_from_native_boundary_contours`] under an explicit predicate policy.
    pub(crate) fn try_from_native_boundary_contours_with_policy(
        contours: &[Contour2],
        fill_rule: FillRule,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        ExactCurveError::decided(
            CurveOperation2::Construction,
            crate::policy::decided_after_work(()),
        )?;
        let paths = promote_native_contours(contours, policy)?;
        Self::try_from_boundary_paths_with_policy(&paths, fill_rule, policy)
    }

    /// Classifies native contours through the shared raw-loop nesting authority.
    ///
    /// Contours become exact Bezier/conic paths. The general path-intersection
    /// kernel checks pair contacts before containment assigns roles. The
    /// result supplies roles and signed areas without copying boundary
    /// provenance into a separate report.
    fn native_boundary_contour_nesting_raw(
        contours: &[Contour2],
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<NativeLoopNesting2>> {
        let paths = promote_native_contours(contours, policy)?;
        let region = Self::try_from_boundary_paths_raw(&paths, policy)?;
        region
            .native_loop_nesting_raw(policy)
            .map_err(curve_region_promotion_error)
    }

    /// Constructs a curved region with explicit material/hole and fill semantics.
    ///
    /// This is the canonical authored-loop constructor when nesting parity is
    /// not the intended topology—for example nested material islands or
    /// self-overlapping loops using non-zero winding. One role and fill rule
    /// must be supplied for every boundary path. Each filled loop contributes
    /// +1 for material or -1 for a hole; positive total depth selects the set.
    /// The arrangement certifies the interior side from exact winding;
    /// callers do not supply orientation hints. Construction returns the
    /// regularized boundary, with material on the left. A mismatched
    /// count is invalid input. Failure to store either ordered table
    /// blocks construction before the region can be used.
    pub fn try_from_boundary_paths_with_loop_semantics(
        paths: &[CurvePath2],
        roles: &[CurveRegionLoopRole],
        fill_rules: &[FillRule],
    ) -> crate::ExactCurveResult<Self> {
        Self::try_from_boundary_paths_with_loop_semantics_with_policy(
            paths,
            roles,
            fill_rules,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::try_from_boundary_paths_with_loop_semantics`] under an explicit predicate policy.
    pub(crate) fn try_from_boundary_paths_with_loop_semantics_with_policy(
        paths: &[CurvePath2],
        roles: &[CurveRegionLoopRole],
        fill_rules: &[FillRule],
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        resolve_curve_operation(CurveOperation2::Construction, None, policy, |attempt| {
            Self::try_from_boundary_paths_with_loop_semantics_raw(
                paths, roles, fill_rules, attempt,
            )?
            .finish_construction(attempt)
        })
    }

    /// Require a role and fill rule per path, retain the authored semantics and seed a
    /// native view when all paths qualify.
    pub(crate) fn try_from_boundary_paths_with_loop_semantics_raw(
        paths: &[CurvePath2],
        roles: &[CurveRegionLoopRole],
        fill_rules: &[FillRule],
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        if paths.len() != roles.len() || paths.len() != fill_rules.len() {
            let family = paths
                .first()
                .map_or(CurveFamily2::Line, |path| path.curves()[0].family());
            return Err(ExactCurveError::invalid(
                CurveOperation2::Construction,
                family,
                CurveError::Topology(
                    "curved-region loop roles and fill rules must match boundary path count".into(),
                ),
            ));
        }
        let mut region = Self::try_from_boundary_paths_raw(paths, policy)?;
        region
            .data_mut_for_construction()
            .and_then(|data| {
                data.set_authored_semantics(roles.iter().copied(), fill_rules.iter().copied())
            })
            .map_err(|cause| {
                ExactCurveError::invalid_unattributed(CurveOperation2::Construction, cause)
            })?;
        if let Some(native) = native_region_from_curve_paths(paths, roles, fill_rules)
            .map_err(curve_region_promotion_error)?
        {
            region.data.line_image_region.certify(Some(native));
        }
        Ok(region)
    }

    /// Constructs the exact regularized fill of closed boundary paths.
    ///
    /// The fill rule applies to the sum of signed winding across all paths.
    /// Thus equally oriented overlapping paths add under `NonZero`, while
    /// opposite traversals cancel. `EvenOdd` selects odd total winding.
    /// Reuses each path's cached boundary, including retained generated curves;
    /// construction removes canceled seams and orients material on the left.
    pub fn try_from_boundary_paths(
        paths: &[CurvePath2],
        fill_rule: FillRule,
    ) -> crate::ExactCurveResult<Self> {
        Self::try_from_boundary_paths_with_policy(
            paths,
            fill_rule,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::try_from_boundary_paths`] under an explicit predicate policy.
    pub(crate) fn try_from_boundary_paths_with_policy(
        paths: &[CurvePath2],
        fill_rule: FillRule,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        resolve_curve_operation(CurveOperation2::Construction, None, policy, |attempt| {
            Self::regularize_boundary_paths_raw(paths, fill_rule, attempt, false)
                .map_err(|error| error.with_operation(CurveOperation2::Construction))
        })
    }

    /// Revalidates replayed boundaries through the same arrangement while
    /// retaining uncut native line definitions and their source evidence.
    /// This is a publication choice after proof, not trusted serialized topology.
    #[cfg(feature = "svg")]
    pub(crate) fn replay_boundary_paths_with_policy(
        paths: &[CurvePath2],
        fill_rule: FillRule,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        resolve_curve_operation(CurveOperation2::Construction, None, policy, |attempt| {
            Self::regularize_boundary_paths_raw(paths, fill_rule, attempt, true)
                .map_err(|error| error.with_operation(CurveOperation2::Construction))
        })
    }

    /// Authored loops are construction inputs. Publish only their regularized
    /// filled boundary, with canceled seams removed and ownership retained.
    fn finish_construction(self, policy: &CurveContext) -> ExactCurveResult<Self> {
        self.regularized_region_raw(policy)
            .map_err(|error| error.with_operation(CurveOperation2::Construction))
    }

    /// Collect validated boundary loops in input order and assign successive source
    /// indices across loops. Preserve connectivity blockers and leave fill selection to
    /// the caller.
    pub(crate) fn try_from_boundary_paths_raw(
        paths: &[CurvePath2],
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        let mut boundary_loops = ExactCurveError::decided(
            CurveOperation2::Construction,
            storage::workspace(paths.len()),
        )?;
        let mut next_arrangement_fragment_index = 0;
        for path in paths {
            let mut boundary_loop = match path
                .boundary_loop_raw(policy)
                .map_err(|error| error.with_operation(CurveOperation2::Construction))?
            {
                Classification::Decided(boundary) => {
                    boundary.copy_for_publication().map_err(|cause| {
                        ExactCurveError::invalid_unattributed(CurveOperation2::Construction, cause)
                    })?
                }
                Classification::Uncertain(reason) => {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Construction,
                        path.curves()[0].family(),
                        reason,
                    ));
                }
            };
            let mut sources = ExactCurveError::decided(
                CurveOperation2::Construction,
                storage::workspace(boundary_loop.len()),
            )?;
            for _ in 0..boundary_loop.len() {
                let index = next_arrangement_fragment_index;
                next_arrangement_fragment_index += 1;
                sources.push(CurveRegionFragmentSource2::new(index, index, 0));
            }
            boundary_loop.arrangement_sources = Some(sources);
            boundary_loops.push(boundary_loop);
        }
        Self::new(boundary_loops).map_err(|cause| {
            let family = paths
                .first()
                .map_or(CurveFamily2::Line, |path| path.curves()[0].family());
            ExactCurveError::invalid(CurveOperation2::Construction, family, cause)
        })
    }

    /// Applies a nonsingular exact planar affine transform to every retained
    /// carrier while preserving certified arrangement connectivity.
    #[allow(clippy::too_many_arguments)]
    pub fn transform_affine(
        &self,
        m00: &Real,
        m01: &Real,
        m10: &Real,
        m11: &Real,
        tx: &Real,
        ty: &Real,
    ) -> crate::ExactCurveResult<Self> {
        self.transform_affine_with_policy(
            m00,
            m01,
            m10,
            m11,
            tx,
            ty,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::transform_affine`] under an explicit predicate policy.
    pub(crate) fn transform_affine_with_policy(
        &self,
        m00: &Real,
        m01: &Real,
        m10: &Real,
        m11: &Real,
        tx: &Real,
        ty: &Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        resolve_curve_operation(CurveOperation2::Transformation, None, policy, |attempt| {
            self.transform_affine_raw(m00, m01, m10, m11, tx, ty, attempt)
        })
    }

    /// Validate replay policy and reuse a structural identity. Otherwise require a
    /// decided nonzero determinant, transport each carrier and reverse reflected
    /// canonical loops to keep material on the left. A geometric decline
    /// when preparing a line view leaves the retained image usable. A
    /// resource refusal blocks publication of the image. Reserve loop,
    /// fragment and source rows before filling them. A rejected row drops
    /// the partial image and leaves the input available for retry.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn transform_affine_raw(
        &self,
        m00: &Real,
        m01: &Real,
        m10: &Real,
        m11: &Real,
        tx: &Real,
        ty: &Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        self.validate_regularized_topology_replay(CurveOperation2::Transformation, policy)?;
        // The identity keeps every retained carrier and its evidence; wrapping
        // them as transformed images would only hide that shared identity.
        let structurally_zero =
            |value: &Real| value.zero_status() == hyperreal::ZeroKnowledge::Zero;
        if structurally_zero(&(m00 - Real::one()))
            && structurally_zero(&(m11 - Real::one()))
            && [m01, m10, tx, ty].into_iter().all(structurally_zero)
        {
            return Ok(self.clone());
        }
        let determinant = m00 * m11 - m01 * m10;
        let orientation_reversing = match real_sign(&determinant, policy) {
            Some(RealSign::Positive) => false,
            Some(RealSign::Negative) => true,
            Some(RealSign::Zero) => {
                return Err(ExactCurveError::invalid(
                    CurveOperation2::Transformation,
                    CurveFamily2::RationalBezier,
                    CurveError::InvalidAffineTransform,
                ));
            }
            None => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Transformation,
                    CurveFamily2::RationalBezier,
                    UncertaintyReason::RealSign,
                ));
            }
        };

        let operation = CurveOperation2::Transformation;
        let mut loops = ExactCurveError::decided(
            operation,
            storage::workspace(self.data.boundary_loops.len()),
        )?;
        // A regularized face walk is canonically filled-left. Reflection
        // reverses both ambient orientation and every transformed fragment;
        // reverse each complete loop afterward so the same filled-left
        // topology certificate remains true instead of becoming stale
        // filled-right metadata.
        let retained_regularized_topology = self.has_regularized_filled_left_topology(policy);
        let reverse_canonical_loops = orientation_reversing && retained_regularized_topology;
        let similarity = std::cell::OnceCell::new();
        let mut semicircle_similarity_cache =
            BezierAlgebraicCuspSemicircleSimilarityCache2::default();
        for boundary in &self.data.boundary_loops {
            let mut fragments = ExactCurveError::decided(
                operation,
                storage::collect_exact(boundary.fragments().iter().map(|fragment| {
                    transform_retained_region_fragment(
                        fragment,
                        m00,
                        m01,
                        m10,
                        m11,
                        tx,
                        ty,
                        &similarity,
                        &mut semicircle_similarity_cache,
                        policy,
                    )
                }))?,
            )?;
            if reverse_canonical_loops {
                fragments.reverse();
                for fragment in &mut fragments {
                    *fragment = fragment.reversed().map_err(affine_region_error)?;
                }
            }
            let boundary = match boundary.arrangement_sources() {
                Some(sources) => {
                    let mut sources = ExactCurveError::decided(operation, storage::copy(sources))?;
                    if reverse_canonical_loops {
                        sources.reverse();
                    }
                    CurveRegionBoundaryLoop2::try_new_from_certified_arrangement_chain(
                        fragments, sources, policy,
                    )
                }
                None => CurveRegionBoundaryLoop2::new(fragments, policy),
            }
            .map_err(affine_region_error)?;
            loops.push(boundary);
        }
        let mut transformed = Self::new(loops).map_err(affine_region_error)?;
        {
            let data = transformed
                .data_mut_for_construction()
                .map_err(affine_region_error)?;
            data.certified_loop_roles = self.data.certified_loop_roles.clone();
            data.state = if retained_regularized_topology {
                CurveRegionState2::Normalized(policy.retained_object_policy())
            } else {
                match &self.data.state {
                    CurveRegionState2::Authored(rules) => {
                        CurveRegionState2::Authored(rules.clone())
                    }
                    CurveRegionState2::Raw | CurveRegionState2::Normalized(_) => {
                        CurveRegionState2::Raw
                    }
                }
            };
        }
        let sides = match self
            .filled_side_is_left_raw(policy)
            .map_err(affine_region_error)?
        {
            Classification::Decided(sides) => sides.iter().map(|side| {
                if orientation_reversing != reverse_canonical_loops {
                    !side
                } else {
                    *side
                }
            }),
            Classification::Uncertain(reason) => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Transformation,
                    CurveFamily2::RationalBezier,
                    reason,
                ));
            }
        };
        let transformed = transformed
            .with_certified_filled_side_is_left(sides)
            .map_err(affine_region_error)?;
        // This accelerator has a strictly closed native contour contract.
        // A qualified transform keeps its retained boundary evidence instead
        // of requiring a stricter native view or certifying that view's cache.
        if policy.retained_object_policy() == policy.strict_counterpart()
            && let Some(region) = ExactCurveError::decided(
                CurveOperation2::Transformation,
                optional_query_evidence(
                    transformed
                        .certified_line_image_region(policy)
                        .map_err(affine_region_error)?,
                ),
            )?
        {
            transformed.data.line_image_region.certify(Some(region));
        }
        Ok(transformed)
    }

    /// Validates raw boundary collections for internal normalization.
    pub(crate) fn new(boundary_loops: Vec<CurveRegionBoundaryLoop2>) -> CurveResult<Self> {
        if boundary_loops.is_empty() {
            return Ok(Self::default());
        }
        validate_retained_region_loops(&boundary_loops)?;
        Self::from_certified_boundary_loops(boundary_loops)
    }

    /// Attaches authored role, fill, and interior-side hints before normalization.
    ///
    /// These hints retain procedural carrier semantics without requiring a
    /// represented Green integral. They do not certify a regularized boundary;
    /// public path admission normalizes the resulting internal region.
    pub(crate) fn try_new_with_loop_topology(
        boundary_loops: Vec<CurveRegionBoundaryLoop2>,
        roles: Vec<CurveRegionLoopRole>,
        fill_rules: Vec<FillRule>,
        interior_sides: Vec<CurveBoundaryInteriorSide2>,
    ) -> CurveResult<Self> {
        let loop_count = boundary_loops.len();
        if roles.len() != loop_count
            || fill_rules.len() != loop_count
            || interior_sides.len() != loop_count
        {
            return Err(CurveError::Topology(
                "retained curved-region loop topology must match the boundary-loop count".into(),
            ));
        }
        let mut region = Self::new(boundary_loops)?;
        region
            .data_mut_for_construction()?
            .set_authored_semantics(roles.into_iter(), fill_rules.into_iter())?;
        region.with_certified_filled_side_is_left(
            interior_sides
                .into_iter()
                .map(|side| side == CurveBoundaryInteriorSide2::Left),
        )
    }

    /// Install previously validated loops without repeating admission. An empty vector
    /// reuses the canonical empty region.
    fn from_certified_boundary_loops(
        boundary_loops: Vec<CurveRegionBoundaryLoop2>,
    ) -> CurveResult<Self> {
        if boundary_loops.is_empty() {
            return Ok(Self::default());
        }
        Ok(Self {
            data: CurveRegionData2::new(boundary_loops).publish()?,
        })
    }

    /// Attach proved material sides in boundary order. Reject a wrong
    /// count or a conflict with evidence published through another handle.
    pub(crate) fn with_certified_filled_side_is_left(
        self,
        sides: impl IntoIterator<Item = bool, IntoIter: ExactSizeIterator>,
    ) -> CurveResult<Self> {
        self.data.certify_filled_sides(sides)?;
        Ok(self)
    }

    /// Publishes regularized filled-left topology with its decision requirement.
    ///
    /// An authoritative filled-left face walk is the general producer. Narrow
    /// exact geometric proofs, such as the one-turn cardinal convex parallel
    /// certificate, may publish the same fact. Unlike authored boundary
    /// provenance, this marker certifies that every retained chain is a
    /// noncrossing regularized boundary. Expensive exact nesting may therefore
    /// be deferred until a caller actually needs loop roles. A consumed
    /// APPROXIMATE_512 terminal remains a dependency of this topology;
    /// requesting that policy alone does not weaken an exact certificate.
    pub(crate) fn with_regularized_filled_left_topology(
        mut self,
        policy: &CurveContext,
    ) -> CurveResult<Self> {
        if self.data.boundary_loops.iter().any(|boundary_loop| {
            !boundary_loop.has_arrangement_sources() || boundary_loop.is_empty()
        }) {
            return Err(CurveError::Topology(
                "regularized filled-left topology requires arrangement provenance".into(),
            ));
        }
        let loop_count = self.data.boundary_loops.len();
        let retained =
            policy.retained_object_policy_with_dependencies(self.data.normalized_policy());
        // Preserve the shared canonical empty when no qualification changed.
        // An approximate empty result needs its own retained topology receipt.
        if loop_count == 0 && self.data.normalized_policy() == Some(retained) {
            return Ok(self);
        }
        let data = self.data_mut_for_construction()?;
        data.certify_filled_sides(std::iter::repeat_n(true, loop_count))?;
        if loop_count == 1 && data.certified_loop_roles.is_none() {
            data.certified_loop_roles = Some(shared_loop_roles(std::iter::once(
                CurveRegionLoopRole::Material,
            ))?);
        }
        // Filled-left normalized loops have winding 0 or +/-1 everywhere, so
        // every per-loop fill rule selects the same set. Authored rules are
        // construction input and are not retained on the normalized result.
        data.state = CurveRegionState2::Normalized(retained);
        Ok(self)
    }

    /// Retains newly consumed dependencies on an otherwise unchanged normalized
    /// result. Exact identities keep their shared carrier. A changed policy
    /// gets independent caches while retaining the same boundary definitions,
    /// incidence, ownership, and filled-left normalization proof. A
    /// refusal during the copy fails the operation that consumed it.
    pub(crate) fn with_consumed_topology_policy(self, policy: &CurveContext) -> CurveResult<Self> {
        let Some(previous) = self.data.normalized_policy() else {
            return Ok(self);
        };
        let retained = policy.retained_object_policy_with_dependencies([previous]);
        if retained == previous {
            return Ok(self);
        }
        let mut data = self
            .data
            .copy_with_state(CurveRegionState2::Normalized(retained))?;
        data.certified_loop_roles = self.data.certified_loop_roles.clone();
        Ok(Self {
            data: data.publish()?,
        })
    }

    /// Reuse normalized topology only when its retained policy is admissible.
    /// A qualified proof consumes the caller’s approximation permission.
    pub(crate) fn has_regularized_filled_left_topology(&self, policy: &CurveContext) -> bool {
        let Some(retained) = self.data.normalized_policy() else {
            return false;
        };
        if !policy.accepts_retained_policy(retained) {
            return false;
        }
        if retained != retained.strict_counterpart() {
            if !policy.permits_approximate_512() {
                return false;
            }
            policy.observe_approximate_512();
        }
        true
    }

    /// Retained boundaries alone cannot re-prove the decisions that removed
    /// other boundaries during normalization. Replaying their geometry under
    /// a stronger policy must not upgrade that inherited topology claim.
    pub(crate) fn validate_regularized_topology_replay(
        &self,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<()> {
        self.validate_regularized_topology_policy(policy)
            .map_err(|cause| ExactCurveError::invalid_unattributed(operation, cause))
    }

    /// Every semantic query validates the normalization dependency before
    /// reading cached boundary facts or interpreting an empty collection.
    fn validate_regularized_topology_policy(&self, policy: &CurveContext) -> CurveResult<()> {
        if let Some(retained) = self.data.normalized_policy()
            && let Classification::Uncertain(_) = policy.consume_retained_policy(retained)
        {
            return Err(CurveError::IncompatiblePredicatePolicy);
        }
        Ok(())
    }

    /// Shares a successful, certified normalization of immutable authored loops.
    /// The certificate belongs to the operation from this input to its output:
    /// even an exact empty output does not certify approximate input decisions.
    pub(crate) fn resolve_regularization(
        &self,
        policy: &CurveContext,
        normalize: impl FnOnce() -> ExactCurveResult<Self>,
    ) -> ExactCurveResult<Self> {
        if !policy.is_edge_preview()
            && let Some(region) = self.data.certified_regularization.get()
        {
            return Ok(region.clone());
        }
        let outcome = resolve_certified_value(policy, |_| normalize());
        let region = outcome.value?;
        if outcome.certainty == CurveCertainty::Certified && !policy.is_edge_preview() {
            debug_assert!(!Shared::ptr_eq(&self.data, &region.data));
            let _ = self.data.certified_regularization.set(region);
            return Ok(self.data.certified_regularization.get().unwrap().clone());
        }
        Ok(region)
    }

    /// Attach proved roles in boundary order. A second certificate must
    /// agree with the retained one. Equal evidence keeps all caches. New
    /// roles on a shared region require a separate owner and loop tables.
    fn install_certified_loop_roles(
        &mut self,
        roles: impl ExactSizeIterator<Item = CurveRegionLoopRole> + Clone,
    ) -> CurveResult<()> {
        if roles.len() != self.len() {
            return Err(CurveError::Topology(
                "curved-region loop roles must match the boundary-loop count".into(),
            ));
        }
        crate::policy::check_curve_work()?;
        if let Some(existing) = &self.data.certified_loop_roles {
            if existing.iter().copied().eq(roles) {
                return Ok(());
            }
            return Err(CurveError::Topology(
                "conflicting material and hole roles for the same boundary loops".into(),
            ));
        }
        let roles = shared_loop_roles(roles)?;
        if let Some(data) = Shared::get_mut(&mut self.data) {
            data.certified_loop_roles = Some(roles);
        } else {
            let mut data = self.data.copy_with_state(self.data.state.clone())?;
            data.certified_loop_roles = Some(roles);
            self.data = data.publish()?;
        }
        Ok(())
    }

    /// Retain one proved role per loop. Reject a mismatched count or a
    /// contradiction with an earlier certificate before allocating a copy.
    pub(crate) fn with_certified_loop_roles(
        mut self,
        roles: Vec<CurveRegionLoopRole>,
    ) -> CurveResult<Self> {
        self.install_certified_loop_roles(roles.iter().copied())?;
        Ok(self)
    }

    /// Certify that every loop encloses material. A retained hole or
    /// mismatched count invalidates this claim.
    pub(crate) fn with_certified_all_material_loop_roles(
        mut self,
        role_count: usize,
    ) -> CurveResult<Self> {
        self.install_certified_loop_roles(std::iter::repeat_n(
            CurveRegionLoopRole::Material,
            role_count,
        ))?;
        Ok(self)
    }

    /// Publishes all-material roles when conservative loop boxes prove that
    /// no retained boundary can nest another one.
    ///
    /// This is an exact topology certificate, not a sampled classification:
    /// nested closed loops necessarily have overlapping outer boxes. It is
    /// especially useful immediately after a filled-left face walk splits a
    /// self-contacting procedural loop into disjoint material components.
    /// An ordinary bounds decline leaves the roles for nesting to decide.
    /// A resource failure stops Boolean publication and leaves this proof retryable.
    pub(crate) fn with_pairwise_disjoint_material_loop_roles(
        self,
        policy: &CurveContext,
    ) -> CurveResult<Self> {
        if self.data.certified_loop_roles.is_none() && self.data.boundary_loops.len() > 1 {
            let proof = policy.strict_predicate_pass(|| {
                retained_loops_have_pairwise_disjoint_bounds(&self.data.boundary_loops, policy)
            });
            match optional_query_evidence(proof) {
                Classification::Decided(Some(true)) => {
                    let role_count = self.data.boundary_loops.len();
                    return self.with_certified_all_material_loop_roles(role_count);
                }
                Classification::Decided(_) => {}
                Classification::Uncertain(reason) => {
                    return Err(CurveError::UncertainFiniteCurveProjection { reason });
                }
            }
        }
        Ok(self)
    }

    /// Borrows one material-side decision per retained boundary loop, in loop order.
    /// A true entry places material to the left when following that loop. An exact
    /// empty region returns an empty slice. The query checks inherited topology
    /// qualification before reusing cached sides and can return a blocker if
    /// orientation or nesting cannot be decided under the active policy.
    /// A refused side table or interrupted query leaves no partial answer
    /// in the cache. The same region can be queried again.
    pub fn filled_side_is_left(&self) -> crate::ExactCurveResult<&[bool]> {
        crate::ExactCurveError::principal_query(
            crate::CurveOperation2::Classification,
            self.filled_side_is_left_with_policy(&crate::policy::principal_context()),
        )
    }

    /// [`Self::filled_side_is_left`] under an explicit predicate policy.
    pub(crate) fn filled_side_is_left_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<CurveOutcome<Classification<&[bool]>>> {
        resolve_certified_operation(policy, |attempt| self.filled_side_is_left_raw(attempt))
    }

    /// Start a side query with an operation-local cache for rational quadratic area integrals.
    pub(crate) fn filled_side_is_left_raw(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<&[bool]>> {
        let mut rational_quadratic_cache = RationalQuadraticAreaIntegralCache::default();
        self.filled_side_is_left_with_area_cache(policy, &mut rational_quadratic_cache)
    }

    /// Validate the retained normalization policy before looking up the side
    /// slice. On a miss, reuse the caller's area integrals while deciding sides.
    pub(crate) fn filled_side_is_left_with_area_cache(
        &self,
        policy: &CurveContext,
        rational_quadratic_cache: &mut RationalQuadraticAreaIntegralCache,
    ) -> CurveResult<Classification<&[bool]>> {
        self.validate_regularized_topology_policy(policy)?;
        resolve_cached_classification(&self.data.filled_side_is_left, policy, |attempt| {
            self.compute_filled_side_is_left_with_area_cache(attempt, rational_quadratic_cache)
        })
        .map(|classification| classification.map(AsRef::as_ref))
    }

    /// Use known roles and signed areas where available, then the single-loop
    /// area sign, native nesting or certified line-image contours. Missing
    /// integrals allow another proof. A resource failure terminates the
    /// attempt before a weaker policy or a different proof can be tried.
    fn compute_filled_side_is_left_with_area_cache(
        &self,
        policy: &CurveContext,
        rational_quadratic_cache: &mut RationalQuadraticAreaIntegralCache,
    ) -> CurveResult<Classification<Shared<[bool]>>> {
        if let Some(roles) = self.data.certified_loop_roles.as_deref() {
            let mut signed_areas = decided!(storage::workspace(self.len()), Ok);
            for boundary_loop in &self.data.boundary_loops {
                match decided!(
                    crate::policy::optional_specialization(
                        boundary_loop.signed_area_with_cache(policy, rational_quadratic_cache)?
                    ),
                    Ok
                ) {
                    Some(area) => signed_areas.push(area),
                    None => break,
                }
            }
            if signed_areas.len() == self.data.boundary_loops.len() {
                return filled_sides_from_roles_and_areas(roles, &signed_areas, policy);
            }
        }
        if self.len() == 1
            && let Some(area) = decided!(
                crate::policy::optional_specialization(
                    self.data.boundary_loops[0]
                        .signed_area_with_cache(policy, rational_quadratic_cache)?
                ),
                Ok
            )
        {
            return Ok(match decided!(classified_real_sign(&area, policy), Ok) {
                RealSign::Positive => storage::share_slice([true]),
                RealSign::Negative => storage::share_slice([false]),
                RealSign::Zero => Classification::Uncertain(UncertaintyReason::Boundary),
            });
        }

        match self.native_loop_nesting_raw(policy)? {
            Classification::Decided(evidence) => {
                return filled_sides_from_roles_and_areas(
                    &evidence.roles,
                    &evidence.signed_areas,
                    policy,
                );
            }
            Classification::Uncertain(UncertaintyReason::Unsupported) => {}
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }

        match self.line_image_roles_and_contours_raw(policy)? {
            Classification::Decided((roles, contours)) => {
                let mut areas = decided!(storage::workspace(contours.len()), Ok);
                for contour in &contours {
                    let Some(area) = contour.signed_area()? else {
                        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                    };
                    areas.push(area);
                }
                filled_sides_from_roles_and_areas(&roles, &areas, policy)
            }
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        }
    }

    /// Materialize an already certified traversal without repeating endpoint
    /// comparisons. Open chains and stale graph references can still block publication.
    pub(crate) fn from_certified_arrangement_traversal(
        graph: &BezierArrangementGraph2,
        traversal: &BezierArrangementTraversal2,
        policy: &CurveContext,
    ) -> Classification<Self> {
        Self::from_arrangement_traversal_raw(graph, traversal, policy, false)
    }

    /// Recover selected fragments and their source indices from closed chains. Drop
    /// local cusp endpoint tangency hints and optionally revalidate connectivity before
    /// assembling loops. Work denial also blocks an empty traversal.
    fn from_arrangement_traversal_raw(
        graph: &BezierArrangementGraph2,
        traversal: &BezierArrangementTraversal2,
        policy: &CurveContext,
        validate: bool,
    ) -> Classification<Self> {
        decided!(crate::policy::decided_after_work(()));
        let validation_policy = validate.then_some(policy);
        let mut loops = decided!(storage::workspace(traversal.chains().len()));
        for chain in traversal.chains() {
            if !chain.is_closed() {
                return Classification::Uncertain(UncertaintyReason::Boundary);
            }

            let mut fragments = decided!(storage::workspace(chain.len()));
            let mut arrangement_sources = decided!(storage::workspace(chain.len()));
            for index in chain.fragment_indices() {
                let Some(fragment) = graph.fragments().get(*index) else {
                    return Classification::Uncertain(UncertaintyReason::Unsupported);
                };
                match fragment.fragment() {
                    BezierSplitFragment2::Materialized { .. }
                    | BezierSplitFragment2::RetainedBezier { .. }
                    | BezierSplitFragment2::AnalyticParallel(_)
                    | BezierSplitFragment2::AlgebraicChord(_) => {
                        fragments.push(fragment.fragment().clone());
                    }
                    BezierSplitFragment2::AlgebraicCuspSemicircle(circle) => {
                        // Authored tangent bits are valid only while the
                        // original input-loop adjacency is intact. An
                        // arrangement traversal may reconnect the endpoint to
                        // another carrier, so never publish that transient
                        // certificate into a later Boolean or offset.
                        fragments.push(BezierSplitFragment2::AlgebraicCuspSemicircle(
                            circle.clone().without_certified_tangent_endpoints(),
                        ));
                    }
                    BezierSplitFragment2::SelectedFiber(_)
                    | BezierSplitFragment2::Polynomial(_) => {
                        fragments.push(fragment.fragment().clone());
                    }
                }
                arrangement_sources.push(CurveRegionFragmentSource2::new(
                    *index,
                    fragment.source_curve_index(),
                    fragment.source_fragment_index(),
                ));
            }
            if let Some(policy) = validation_policy
                && let Err(error) = validate_retained_arrangement_chain_connectivity(
                    graph,
                    chain.fragment_indices(),
                    policy,
                )
            {
                return Classification::Uncertain(match error {
                    CurveError::UncertainFiniteCurveProjection { reason } => reason,
                    _ => UncertaintyReason::Boundary,
                });
            }
            let loop_ = if let Some(policy) = validation_policy {
                match CurveRegionBoundaryLoop2::try_new_from_certified_arrangement_chain(
                    fragments,
                    arrangement_sources,
                    policy,
                ) {
                    Ok(loop_) => loop_,
                    Err(CurveError::UncertainFiniteCurveProjection { reason }) => {
                        return Classification::Uncertain(reason);
                    }
                    Err(_) => return Classification::Uncertain(UncertaintyReason::Unsupported),
                }
            } else {
                CurveRegionBoundaryLoop2::from_certified_arrangement_chain(
                    fragments,
                    arrangement_sources,
                    policy,
                )
            };
            loops.push(loop_);
        }

        let result = if validation_policy.is_some() {
            Self::new(loops)
        } else {
            Self::from_certified_boundary_loops(loops)
        };
        crate::policy::classification_after_work(match result {
            Ok(region) => Classification::Decided(region),
            Err(error) => crate::policy::projection_failure(error),
        })
    }

    /// Lowers retained exact line images and assigns roles through the
    /// authoritative all-family nesting kernel.
    ///
    /// Each fragment needs a supported line-image proof and exact native endpoints.
    /// Retained Bézier trims and straight parallels also prove traversal over the
    /// consumed range. Nesting supplies the material and hole roles of the closed
    /// contours. An unsupported fragment declines this specialization; a resource
    /// failure terminates recognition before another fragment can replace it.
    fn line_image_roles_and_contours_raw(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(Vec<CurveRegionLoopRole>, Vec<Contour2>)>> {
        let mut contours = decided!(crate::storage::workspace(self.len()), Ok);
        for boundary_loop in &self.data.boundary_loops {
            let contour = decided!(retained_line_loop_to_contour(boundary_loop, policy)?, Ok);
            contours.push(contour);
        }

        let nesting = match Self::native_boundary_contour_nesting_raw(&contours, policy) {
            Ok(Classification::Decided(evidence)) => evidence,
            Ok(Classification::Uncertain(reason)) => {
                return Ok(Classification::Uncertain(reason));
            }
            Err(ExactCurveError::Invalid { cause, .. }) => return Err(cause),
            Err(ExactCurveError::Blocked(blocker)) => {
                return Ok(Classification::Uncertain(blocker.reason()));
            }
        };
        Ok(Classification::Decided((nesting.roles, contours)))
    }

    /// Assigns material/hole roles by exact curved-loop nesting.
    ///
    /// Each retained loop must be fully native and have a nonzero implemented
    /// signed area. Potentially overlapping loop pairs first pass through the
    /// all-family exact path-intersection kernel; any contact or overlap blocks
    /// nesting. The area is used only to reject degenerate/unsupported loops;
    /// role parity comes from exact containment depth. This makes
    /// same-orientation nested nonlinear loops classify as material/hole by
    /// topology instead of by their authored orientation.
    fn native_loop_nesting_raw(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<NativeLoopNesting2>> {
        let Some(native_loops) = decided!(self.native_boundary_loops(), Ok) else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        let native_bounds = decided!(self.native_boundary_bounds(policy), Ok);
        let mut native_paths = decided!(crate::storage::workspace(native_loops.len()), Ok);
        native_paths.resize_with(native_loops.len(), || None);

        // Role assignment is valid only for disjoint or strictly nested
        // loops. Validate every potentially overlapping pair through the same
        // all-family curve interaction kernel used by path and region
        // topology. A decided contact or overlap dominates an incomplete
        // predicate because either already proves that nesting is not valid.
        for first_index in 0..native_loops.len() {
            for second_index in first_index + 1..native_loops.len() {
                if let Some(bounds) = native_bounds
                    && decided!(
                        optional_query_evidence(
                            bounds[first_index].overlaps_with_policy(&bounds[second_index], policy)
                        ),
                        Ok
                    ) == Some(false)
                {
                    continue;
                }
                for index in [first_index, second_index] {
                    if native_paths[index].is_some() {
                        continue;
                    }
                    let fragments = native_loops[index].fragments();
                    let mut curves = decided!(crate::storage::workspace(fragments.len()), Ok);
                    for span in fragments {
                        curves.push(Curve2::try_from(span.clone())?);
                    }
                    match CurvePath2::try_new_raw(curves, policy) {
                        Ok(path) => native_paths[index] = Some(path),
                        Err(ExactCurveError::Invalid { cause, .. }) => return Err(cause),
                        Err(ExactCurveError::Blocked(blocker)) => {
                            return Ok(Classification::Uncertain(blocker.reason()));
                        }
                    }
                }
                let intersections = match native_paths[first_index]
                    .as_ref()
                    .expect("an overlapping first loop has one exact path")
                    .intersect_path_raw(
                        native_paths[second_index]
                            .as_ref()
                            .expect("an overlapping second loop has one exact path"),
                        policy,
                    ) {
                    Ok(intersections) => intersections,
                    Err(ExactCurveError::Invalid { cause, .. }) => return Err(cause),
                    Err(ExactCurveError::Blocked(blocker)) => {
                        return Ok(Classification::Uncertain(blocker.reason()));
                    }
                };
                if !intersections.contacts().is_empty() || !intersections.overlaps().is_empty() {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                if let Some(blocker) = intersections.blockers().first() {
                    let reason = blocker.blocker().kind().uncertainty_reason();
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }

        let mut sample_points = decided!(crate::storage::workspace(self.len()), Ok);
        let mut signed_areas = decided!(crate::storage::workspace(self.len()), Ok);
        for native_loop in native_loops {
            let area = match native_loop.signed_area_raw(policy)? {
                Classification::Decided(Some(area)) => area,
                Classification::Decided(None) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            match real_sign(&area, policy) {
                Some(RealSign::Positive | RealSign::Negative) => {}
                Some(RealSign::Zero) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            }
            let sample = decided!(native_loop_sample_point(native_loop, policy), Ok);
            sample_points.push(sample);
            signed_areas.push(area);
        }

        let mut roles = decided!(crate::storage::workspace(native_loops.len()), Ok);
        for (candidate_index, sample) in sample_points.iter().enumerate() {
            let mut depth = 0_usize;
            for (container_index, container) in native_loops.iter().enumerate() {
                if candidate_index == container_index {
                    continue;
                }
                if let Some(bounds) = native_bounds
                    && decided!(
                        optional_query_evidence(
                            bounds[container_index].contains_point_with_policy(sample, policy)
                        ),
                        Ok
                    ) == Some(false)
                {
                    continue;
                }
                match classify_point_against_native_loop_after_bounds(container, sample, policy)? {
                    Classification::Decided(ContourPointLocation::Inside) => depth += 1,
                    Classification::Decided(ContourPointLocation::Outside) => {}
                    Classification::Decided(ContourPointLocation::Boundary) => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            roles.push(if depth.is_multiple_of(2) {
                CurveRegionLoopRole::Material
            } else {
                CurveRegionLoopRole::Hole
            });
        }

        // Check source identity on its authoritative owner instead of cloning
        // provenance into a separate nesting report and validating that copy.
        validate_retained_region_arrangement_sources(&self.data.boundary_loops)?;
        Ok(crate::policy::decided_after_work(NativeLoopNesting2 {
            roles,
            signed_areas,
        }))
    }

    /// Returns one exact material/hole role per retained loop.
    ///
    /// Native curves and exact retained line images keep their direct nesting
    /// fast paths. Already-regularized higher carriers retain their point
    /// evidence and enter the Boolean carrier-pair probe. Any genuinely
    /// unsupported carrier remains explicit uncertainty; authored orientation
    /// never overrides a topology blocker. Even when the certificate is
    /// cached, copying the output can fail with a storage blocker.
    pub fn loop_roles(&self) -> crate::ExactCurveResult<Vec<CurveRegionLoopRole>> {
        crate::ExactCurveError::principal_query(
            crate::CurveOperation2::Classification,
            self.loop_roles_with_policy(&crate::policy::principal_context()),
        )
    }

    /// [`Self::loop_roles`] under an explicit predicate policy.
    pub(crate) fn loop_roles_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<CurveOutcome<Classification<Vec<CurveRegionLoopRole>>>> {
        resolve_region_query(policy, |attempt| self.loop_roles_raw(attempt))
    }

    /// Check inherited policy before using certified roles. Otherwise use single-loop or
    /// disjoint-bound evidence when available and fall back to topology queries.
    pub(crate) fn loop_roles_raw(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<CurveRegionLoopRole>>> {
        self.validate_regularized_topology_policy(policy)?;
        decided!(crate::policy::decided_after_work(()), Ok);
        if let Some(roles) = &self.data.certified_loop_roles {
            return Ok(crate::policy::classification_after_work(
                crate::storage::copy(roles),
            ));
        }
        if self.data.boundary_loops.len() == 1 {
            return Ok(crate::policy::classification_after_work(
                crate::storage::singleton(CurveRegionLoopRole::Material),
            ));
        }
        if decided!(
            optional_query_evidence(retained_loops_have_pairwise_disjoint_bounds(
                &self.data.boundary_loops,
                policy
            )),
            Ok
        ) == Some(true)
        {
            let mut roles = decided!(crate::storage::workspace(self.len()), Ok);
            roles.resize(self.len(), CurveRegionLoopRole::Material);
            return Ok(crate::policy::decided_after_work(roles));
        }
        // The authoritative face walk has already certified that every output
        // chain is a noncrossing filled-left boundary. Replaying all-family
        // pair intersections here is both redundant and weaker: compact
        // procedural conics can retain the face certificate even when a fresh
        // standalone path-construction predicate is not representable. Use the
        // certificate-aware retained classifier directly.
        if self.has_regularized_filled_left_topology(policy) {
            return self.regularized_retained_loop_roles_raw(policy);
        }
        match self.native_loop_nesting_raw(policy)? {
            Classification::Decided(evidence) => {
                return Ok(Classification::Decided(evidence.roles));
            }
            Classification::Uncertain(UncertaintyReason::Unsupported) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        match self.line_image_roles_and_contours_raw(policy)? {
            Classification::Decided((roles, _)) => Ok(Classification::Decided(roles)),
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        }
    }

    /// Assigns roles to already-regularized retained boundary loops by exact nesting.
    ///
    /// The retained regularization certificate guarantees that distinct
    /// output chains are noncrossing simple boundaries with fill on their
    /// left. Exact interior point evidence from one retained fragment is
    /// therefore inside exactly the loops that contain that complete
    /// boundary. Multi-field evidence stays retained and enters the Boolean
    /// carrier-pair probe. Nesting parity assigns material and hole roles
    /// without requiring a Green integral for procedural analytic parallels.
    /// Only a decided box exclusion skips a containment test. A work or storage
    /// refusal during sampling, bounding or classification stops the pass.
    pub(crate) fn regularized_retained_loop_roles_raw(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<CurveRegionLoopRole>>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        match self.data.boundary_loops.len() {
            0 => return Ok(Classification::Decided(Vec::new())),
            1 => {
                return Ok(crate::policy::classification_after_work(
                    crate::storage::singleton(CurveRegionLoopRole::Material),
                ));
            }
            _ => {}
        }
        let mut samples = decided!(crate::storage::workspace(self.len()), Ok);
        let mut bounds = decided!(crate::storage::workspace(self.len()), Ok);
        for boundary_loop in &self.data.boundary_loops {
            samples.push(decided!(
                retained_loop_sample_point_evidence(boundary_loop, policy)?,
                Ok
            ));
            bounds.push(decided!(
                optional_query_evidence(retained_loop_query_bounds(boundary_loop, policy)),
                Ok
            ));
        }

        let mut roles = decided!(crate::storage::workspace(self.len()), Ok);
        for (candidate_index, sample) in samples.iter().enumerate() {
            let mut depth = 0_usize;
            for (container_index, container_bounds) in bounds.iter().enumerate() {
                if candidate_index == container_index {
                    continue;
                }
                if let (Some(point), Some(bounds)) = (sample.coordinates(), container_bounds)
                    && decided!(
                        optional_query_evidence(bounds.contains_point_with_policy(point, policy)),
                        Ok
                    ) == Some(false)
                {
                    continue;
                }
                match classify_point_evidence_against_retained_loop(
                    self,
                    container_index,
                    sample,
                    policy,
                )? {
                    Classification::Decided(ContourPointLocation::Inside) => depth += 1,
                    Classification::Decided(ContourPointLocation::Outside) => {}
                    Classification::Decided(ContourPointLocation::Boundary) => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            roles.push(if depth.is_multiple_of(2) {
                CurveRegionLoopRole::Material
            } else {
                CurveRegionLoopRole::Hole
            });
        }
        Ok(crate::policy::decided_after_work(roles))
    }

    /// Returns the number of material and hole loops in authoritative topology.
    ///
    /// The tuple is `(material, holes)`. Role classification follows the same
    /// exact retained-curve path as [`CurveRegion2::loop_roles`]; no native
    /// projection is required.
    pub fn loop_role_counts(&self) -> crate::ExactCurveResult<(usize, usize)> {
        crate::ExactCurveError::principal_query(
            crate::CurveOperation2::Classification,
            self.loop_role_counts_with_policy(&crate::policy::principal_context()),
        )
    }

    /// [`Self::loop_role_counts`] under an explicit predicate policy.
    pub(crate) fn loop_role_counts_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<CurveOutcome<Classification<(usize, usize)>>> {
        resolve_region_query(policy, |attempt| self.loop_role_counts_raw(attempt))
    }

    /// Count material and hole entries only after resolving all roles. Forward any
    /// unresolved role instead of counting a partial set.
    pub(crate) fn loop_role_counts_raw(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(usize, usize)>> {
        self.loop_roles_raw(policy).map(|roles| {
            roles.map(|roles| {
                let material = roles
                    .iter()
                    .filter(|role| **role == CurveRegionLoopRole::Material)
                    .count();
                (material, roles.len() - material)
            })
        })
    }

    /// Groups retained material loops with their exact owned hole loops.
    ///
    /// Roles come from [`Self::loop_roles`]. Classify a retained representative
    /// of each hole against material carriers without materializing
    /// multi-field coordinates. If a sign or ordering remains undecided,
    /// a regularized region with just one exterior already determines
    /// the owner of every proved hole. This cannot resolve competing
    /// exteriors, missing roles or a resource failure. Material
    /// loops retain source order. Each hole joins its innermost containing
    /// material loop, in source order within that profile. Missing evidence
    /// or an ambiguous owner can block the query. A resource failure while
    /// sampling or grouping leaves no partial profile list.
    pub fn boundary_profiles(&self) -> crate::ExactCurveResult<Vec<CurveRegionProfile2<'_>>> {
        crate::ExactCurveError::principal_query(
            crate::CurveOperation2::Classification,
            self.boundary_profiles_with_policy(&crate::policy::principal_context()),
        )
    }

    /// [`Self::boundary_profiles`] under an explicit predicate policy.
    pub(crate) fn boundary_profiles_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<CurveOutcome<Classification<Vec<CurveRegionProfile2<'_>>>>> {
        resolve_region_query(policy, |attempt| self.boundary_profiles_raw(attempt))
    }

    /// Returns each regularized material exterior with its owned holes.
    ///
    /// Islands inside holes become separate components. Components may touch
    /// at isolated boundary points. Each result has its material loop first,
    /// followed by its holes, and every boundary has material on its left.
    /// Selected curves and certified connectivity are retained directly;
    /// decomposition does not reconstruct endpoints or intersect the boundary
    /// again after normalization and exact hole ownership have been decided.
    /// The empty region yields no components. Failure to reserve a component
    /// owner, boundary table or evidence row blocks the entire construction.
    /// The payloads of individual fragments can allocate separately.
    pub fn material_components(&self) -> crate::ExactCurveResult<Vec<Self>> {
        self.material_components_with_policy(&crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::material_components`] under an explicit predicate policy.
    pub(crate) fn material_components_with_policy(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Vec<Self>>> {
        resolve_curve_operation(CurveOperation2::Construction, None, policy, |attempt| {
            let normalized = self
                .regularized_region_raw(attempt)
                .map_err(|error| error.with_operation(CurveOperation2::Construction))?;
            let profiles = match normalized
                .boundary_profiles_raw(attempt)
                .map_err(curve_region_promotion_error)?
            {
                Classification::Decided(profiles) => profiles,
                Classification::Uncertain(reason) => {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Construction,
                        CurveFamily2::RationalBezier,
                        reason,
                    ));
                }
            };
            if profiles.len() == 1
                && profiles[0].material_loop_index == 0
                && profiles[0]
                    .hole_loop_indices
                    .iter()
                    .copied()
                    .eq(1..normalized.len())
            {
                return ExactCurveError::decided(
                    CurveOperation2::Construction,
                    crate::storage::singleton(normalized),
                );
            }
            let retained_policy = attempt
                .retained_object_policy_with_dependencies(normalized.data.normalized_policy());
            let operation = CurveOperation2::Construction;
            let mut components =
                ExactCurveError::decided(operation, crate::storage::workspace(profiles.len()))?;
            for profile in profiles {
                let loop_count = 1 + profile.holes.len();
                let mut boundaries =
                    ExactCurveError::decided(operation, crate::storage::workspace(loop_count))?;
                let roles = ExactCurveError::decided(
                    operation,
                    storage::share_slice((0..loop_count).map(|i| {
                        if i == 0 {
                            CurveRegionLoopRole::Material
                        } else {
                            CurveRegionLoopRole::Hole
                        }
                    })),
                )?;
                let sides = ExactCurveError::decided(
                    operation,
                    storage::share_slice(std::iter::repeat_n(true, loop_count)),
                )?;
                for boundary in std::iter::once(profile.material).chain(profile.holes) {
                    boundaries.push(boundary.copy_for_publication().map_err(|cause| {
                        ExactCurveError::invalid_unattributed(operation, cause)
                    })?);
                }
                let mut data = CurveRegionData2::new(boundaries);
                data.certified_loop_roles = Some(roles);
                // Removing complete components preserves each surviving boundary.
                // Normalization and ownership remain decision dependencies.
                data.state = CurveRegionState2::Normalized(retained_policy);
                data.filled_side_is_left.certify(sides);
                components.push(Self {
                    data: data
                        .publish()
                        .map_err(|cause| ExactCurveError::invalid_unattributed(operation, cause))?,
                });
            }
            Ok(components)
        })
    }

    /// Assign each hole to its innermost containing material loop. Incomparable
    /// candidate owners leave ordering undecided. Capture policy after the last assignment.
    pub(crate) fn boundary_profiles_raw(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<CurveRegionProfile2<'_>>>> {
        let roles = decided!(self.loop_roles_raw(policy)?, Ok);
        if roles.len() != self.data.boundary_loops.len() {
            return Err(CurveError::Topology(
                "curve-region role count is inconsistent with boundary loops".into(),
            ));
        }

        let material_count = roles
            .iter()
            .filter(|role| **role == CurveRegionLoopRole::Material)
            .count();
        let mut profiles = decided!(crate::storage::workspace(material_count), Ok);
        decided!(crate::policy::decided_after_work(()), Ok);
        for (index, role) in roles.iter().enumerate() {
            if *role == CurveRegionLoopRole::Material {
                profiles.push(CurveRegionProfile2 {
                    ownership_policy: CurveContext::STRICT,
                    material_loop_index: index,
                    material: &self.data.boundary_loops[index],
                    hole_loop_indices: Vec::new(),
                    holes: Vec::new(),
                });
            }
        }
        if profiles.is_empty() {
            return if roles.is_empty() {
                Ok(Classification::Decided(profiles))
            } else {
                Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
            };
        }

        // In a normalized bounded fill every hole has a material ancestor.
        // A single exterior must be its nearest one. Keep the exact
        // containment check, but never spend a terminal approximation on
        // that redundant decision. loop_roles_raw checked the retained policy.
        let unique_exterior = profiles.len() == 1 && self.data.normalized_policy().is_some();
        for (hole_index, role) in roles.iter().enumerate() {
            if *role != CurveRegionLoopRole::Hole {
                continue;
            }
            let point = decided!(
                retained_loop_sample_point_evidence(&self.data.boundary_loops[hole_index], policy,)?,
                Ok
            );

            let mut owner: Option<usize> = None;
            for (profile_index, profile) in profiles.iter().enumerate() {
                let material_index = profile.material_loop_index;
                let classify = || {
                    classify_point_evidence_against_retained_loop(
                        self,
                        material_index,
                        &point,
                        policy,
                    )
                };
                let containment = if unique_exterior {
                    policy.strict_predicate_pass(classify)
                } else {
                    classify()
                }?;
                match containment {
                    Classification::Decided(
                        ContourPointLocation::Inside | ContourPointLocation::Boundary,
                    ) => match owner {
                        None => owner = Some(profile_index),
                        Some(owner_index) => {
                            let candidate_point = decided!(
                                retained_loop_sample_point_evidence(profile.material, policy,)?,
                                Ok
                            );
                            let current_owner = &profiles[owner_index];
                            let current_material_index = current_owner.material_loop_index;
                            let candidate_inside_owner =
                                classify_point_evidence_against_retained_loop(
                                    self,
                                    current_material_index,
                                    &candidate_point,
                                    policy,
                                )?;
                            match candidate_inside_owner {
                                Classification::Decided(
                                    ContourPointLocation::Inside | ContourPointLocation::Boundary,
                                ) => owner = Some(profile_index),
                                Classification::Decided(ContourPointLocation::Outside) => {
                                    let owner_point = decided!(
                                        retained_loop_sample_point_evidence(
                                            current_owner.material,
                                            policy,
                                        )?,
                                        Ok
                                    );
                                    let owner_inside_candidate =
                                        classify_point_evidence_against_retained_loop(
                                            self,
                                            material_index,
                                            &owner_point,
                                            policy,
                                        )?;
                                    match owner_inside_candidate {
                                        Classification::Decided(
                                            ContourPointLocation::Inside
                                            | ContourPointLocation::Boundary,
                                        ) => {}
                                        Classification::Decided(ContourPointLocation::Outside) => {
                                            return Ok(Classification::Uncertain(
                                                UncertaintyReason::Ordering,
                                            ));
                                        }
                                        Classification::Uncertain(reason) => {
                                            return Ok(Classification::Uncertain(reason));
                                        }
                                    }
                                }
                                Classification::Uncertain(reason) => {
                                    return Ok(Classification::Uncertain(reason));
                                }
                            }
                        }
                    },
                    Classification::Decided(ContourPointLocation::Outside) => {}
                    Classification::Uncertain(
                        UncertaintyReason::Ordering | UncertaintyReason::RealSign,
                    ) if unique_exterior => {
                        owner = Some(profile_index);
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            let Some(owner) = owner else {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            };
            decided!(
                profiles[owner].assign_hole(hole_index, &self.data.boundary_loops[hole_index]),
                Ok
            );
        }
        // Hole assignment can consume a weaker decision than role classification.
        let ownership =
            policy.retained_object_policy_with_dependencies(self.data.normalized_policy());
        for profile in &mut profiles {
            profile.ownership_policy = ownership;
        }
        Ok(crate::policy::decided_after_work(profiles))
    }

    /// Reuse the coarser native junctions of an authored material loop.
    /// The caller must prove that all source charts survived unsplit in one
    /// simple cycle, with the supplied material side. A global reversal then
    /// preserves every junction. Leave qualified results to policy-aware
    /// reconstruction and keep the arrangement charts as boundary authority.
    /// Refused segment or contour storage leaves the cache unpublished.
    pub(crate) fn retain_simple_native_contour(
        &self,
        source: &Self,
        filled_side_is_left: bool,
    ) -> CurveResult<()> {
        if self.data.normalized_policy() != Some(CurveContext::STRICT)
            || source.data.authored_fill_rules().is_none()
        {
            return Ok(());
        }
        let Some(Some(native)) = source.data.line_image_region.certified() else {
            return Ok(());
        };
        let [contour] = native.material_contours() else {
            return Ok(());
        };
        let segments = contour.segments();
        if segments.len() >= source.boundary_loops()[0].len() {
            return Ok(());
        }
        let directed = if filled_side_is_left {
            require_slots(storage::copy(segments))?
        } else {
            let mut output = require_slots(storage::workspace(segments.len()))?;
            crate::curve_string::append_reversed(&mut output, segments)?;
            output
        };
        let contour = self.boundary_loops()[0].native_contour_from_segments(
            directed,
            FillRule::NonZero,
            &CurveContext::STRICT,
        );
        let material = require_slots(storage::singleton(contour))?;
        self.data
            .line_image_region
            .certify(Some(LineArcRegion2::new(material, Vec::new())));
        Ok(())
    }

    /// Borrow the certified line/arc view, trying mixed native edges before
    /// line-only recovery. Cache a complete view or a proved lack of support.
    /// A denied workspace or interrupted proof leaves the cache open for retry.
    pub(crate) fn native_line_arc_region(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<&LineArcRegion2>> {
        self.validate_regularized_topology_policy(policy)?;
        let cached = resolve_cached_classification(
            &self.data.line_image_region,
            policy,
            |attempt| -> CurveResult<Classification<Option<LineArcRegion2>>> {
                // The cache tries strict evaluation first. An inherited policy
                // barrier is uncertainty here, so an authorized approximate
                // request can continue without certifying its native view.
                match ExactCurveError::classify_result(self.validate_regularized_topology_replay(
                    CurveOperation2::NativeTopology,
                    attempt,
                ))? {
                    Classification::Decided(()) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
                match self.retained_native_line_arc_region(attempt)? {
                    Classification::Decided(region) => {
                        return Ok(Classification::Decided(Some(region)));
                    }
                    Classification::Uncertain(UncertaintyReason::Unsupported) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
                if self.data.certified_loop_roles.is_some() {
                    match self.certified_line_image_region(attempt)? {
                        Classification::Decided(region) => {
                            Ok(Classification::Decided(Some(region)))
                        }
                        Classification::Uncertain(UncertaintyReason::Unsupported) => {
                            Ok(Classification::Decided(None))
                        }
                        Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
                    }
                } else {
                    match self.line_image_roles_and_contours_raw(attempt)? {
                        Classification::Decided((roles, contours)) => {
                            let region = self.region_from_line_contours(contours, &roles)?;
                            Ok(Classification::Decided(Some(region)))
                        }
                        Classification::Uncertain(UncertaintyReason::Unsupported) => {
                            Ok(Classification::Decided(None))
                        }
                        Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
                    }
                }
            },
        )?;
        Ok(match crate::policy::classification_after_work(cached) {
            Classification::Decided(Some(region)) => Classification::Decided(region),
            Classification::Decided(None) => {
                Classification::Uncertain(UncertaintyReason::Unsupported)
            }
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        })
    }

    /// Borrows the recognized line/arc representation of the complete boundary.
    /// One native arc may span several retained rational charts. Native segment
    /// indices therefore need not match boundary curve indices.
    /// Returns `None` when the available recognizers decline that specialization.
    /// Unresolved predicates and resource failures retain their typed diagnostics.
    /// Refusing a segment or contour table blocks the query with
    /// [`UncertaintyReason::StorageUnavailable`]. A later call can retry.
    ///
    /// This adapter never segments a higher-order carrier and exposes no
    /// independent Boolean, offset, or corner-edit engine.
    pub fn native_contours_fast_path(
        &self,
    ) -> crate::ExactCurveResult<Option<CurveRegionNativeContourView2<'_>>> {
        let operation = crate::CurveOperation2::NativeTopology;
        match self
            .native_contours_fast_path_with_policy(&crate::policy::principal_context())
            .map_err(|cause| crate::ExactCurveError::invalid_unattributed(operation, cause))?
            .into_value()
        {
            Classification::Decided(view) => Ok(Some(view)),
            // The native query reports a boundary without any line/arc
            // representation as unsupported; every other unsupported
            // sub-route is consumed before that final answer.
            Classification::Uncertain(UncertaintyReason::Unsupported) => Ok(None),
            Classification::Uncertain(reason) => Err(crate::ExactCurveError::blocked_unattributed(
                operation, reason,
            )),
        }
    }

    /// [`Self::native_contours_fast_path`] under an explicit predicate policy.
    pub(crate) fn native_contours_fast_path_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<CurveOutcome<Classification<CurveRegionNativeContourView2<'_>>>> {
        resolve_certified_operation(policy, |attempt| {
            self.native_contours_fast_path_raw(attempt)
        })
    }

    /// Borrow material and hole slices from a decided line/arc representation under the
    /// active policy. Keep an unavailable view distinct from an empty view.
    pub(crate) fn native_contours_fast_path_raw(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveRegionNativeContourView2<'_>>> {
        self.native_line_arc_region(policy).map(|native| {
            native.map(|native| CurveRegionNativeContourView2 {
                material_contours: native.material_contours(),
                hole_contours: native.hole_contours(),
            })
        })
    }

    /// Solves a boundary-loop chamfer from two exact chord setbacks.
    ///
    /// Native line/arc vertices, retained exact line/circle images, and direct
    /// polynomial or rational Bezier carriers use the same exact interaction
    /// solver as open paths. Authored spline and NURBS boundaries are already
    /// canonical native Bezier spans here, so they take that route without a
    /// second decomposition. Every candidate is regularized with this region's
    /// fill semantics; cuts can merge, split, or remove boundary loops.
    /// Interior algebraic Bezier contacts
    /// retain their selected parameters and exact point images, joined by one
    /// compact algebraic chord instead of falling through to historical
    /// contour machinery. `TrimOrExtend` keeps retained straight and direct
    /// polynomial, rational Bezier, or analytic-parallel endpoints in that same
    /// support authority, with selected contacts in its original parameter
    /// chart. Finite envelopes certify admissibility without replacing those
    /// parameters. Rational extensions stay inside the incident endpoint's
    /// first projective pole; analytic replacements certify source regularity
    /// and the absence of parallel cusps on the actual replacement range.
    ///
    /// A cancelled or exhausted work scope blocks publication, including a
    /// no-solution result. A refused reservation for contacts or surviving
    /// candidates reports `StorageUnavailable` and discards the entire set.
    /// Retry in a fresh scope with sufficient resources.
    pub fn chamfer_loop_vertex_by_setbacks(
        &self,
        loop_index: usize,
        vertex_index: usize,
        previous_setback: Real,
        next_setback: Real,
        mode: CurveCornerMode2,
    ) -> crate::ExactCurveResult<CurveCornerSolutions2<Self>> {
        self.chamfer_loop_vertex_by_setbacks_with_policy(
            loop_index,
            vertex_index,
            previous_setback,
            next_setback,
            mode,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::chamfer_loop_vertex_by_setbacks`] under an explicit predicate policy.
    pub(crate) fn chamfer_loop_vertex_by_setbacks_with_policy(
        &self,
        loop_index: usize,
        vertex_index: usize,
        previous_setback: Real,
        next_setback: Real,
        mode: CurveCornerMode2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<CurveCornerSolutions2<Self>>> {
        crate::curve::resolve_corner_edit(CurveOperation2::Chamfer, policy, |attempt| {
            self.chamfer_loop_vertex_by_setbacks_raw(
                loop_index,
                vertex_index,
                previous_setback,
                next_setback,
                mode,
                attempt,
            )
        })
    }

    /// Reject absent loops, edit the selected fragment chain and regularize
    /// each candidate with the original fill semantics. A failed candidate
    /// aborts the batch. The caller guards publication and certainty.
    fn chamfer_loop_vertex_by_setbacks_raw(
        &self,
        loop_index: usize,
        vertex_index: usize,
        previous_setback: Real,
        next_setback: Real,
        mode: CurveCornerMode2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveCornerSolutions2<Self>> {
        let boundary = self.data.boundary_loops.get(loop_index).ok_or_else(|| {
            curve_region_edit_error(CurveOperation2::Chamfer, CurveError::InvalidCurveRange)
        })?;
        let chain = CurveCornerChain2::new(boundary.fragments(), true);
        let (solutions, order) = chain.chamfer_vertex_by_setbacks(
            vertex_index,
            previous_setback,
            next_setback,
            mode,
            policy,
        )?;
        let regions =
            filter_map_corner_solutions(CurveOperation2::Chamfer, solutions, |fragments| {
                self.with_corner_chain_replaced(
                    loop_index,
                    fragments,
                    CurveOperation2::Chamfer,
                    policy,
                )
                .map(Some)
            })?;
        Ok(order.finish(regions))
    }

    /// Solves a boundary-loop circular fillet from an exact radius.
    ///
    /// Exact candidates come from the same carrier-interaction authority used
    /// by open [`CurvePath2`] editing. Edited boundaries are regularized with
    /// this region's fill semantics before publication. Represented direct
    /// and canonical spline/NURBS Bezier trims
    /// use the retained path authority. Retained affine algebraic chords and
    /// direct polynomial or rational Beziers paired with affine lines also
    /// support exact exterior-ray fillet contacts. Direct Bezier incident
    /// cells are partitioned at projective and regularity barriers, and retain
    /// exact or algebraic cuts without endpoint materialization.
    ///
    /// A cancelled or exhausted work scope blocks publication, including a
    /// no-solution result. A refused reservation for contacts or surviving
    /// candidates reports `StorageUnavailable` and discards the entire set.
    /// Retry in a fresh scope with sufficient resources.
    pub fn fillet_loop_vertex(
        &self,
        loop_index: usize,
        vertex_index: usize,
        request: &CurveFillet2,
        mode: CurveCornerMode2,
    ) -> crate::ExactCurveResult<CurveCornerSolutions2<Self>> {
        self.fillet_loop_vertex_with_policy(
            loop_index,
            vertex_index,
            request,
            mode,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::fillet_loop_vertex`] under an explicit predicate policy.
    pub(crate) fn fillet_loop_vertex_with_policy(
        &self,
        loop_index: usize,
        vertex_index: usize,
        request: &CurveFillet2,
        mode: CurveCornerMode2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<CurveCornerSolutions2<Self>>> {
        crate::curve::resolve_corner_edit(CurveOperation2::Fillet, policy, |attempt| {
            self.fillet_loop_vertex_raw(loop_index, vertex_index, request, mode, attempt)
        })
    }

    /// Reject absent loops, edit the selected fragment chain and regularize
    /// each candidate with the original fill semantics. A failed candidate
    /// aborts the batch. The caller guards publication and certainty.
    fn fillet_loop_vertex_raw(
        &self,
        loop_index: usize,
        vertex_index: usize,
        request: &CurveFillet2,
        mode: CurveCornerMode2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveCornerSolutions2<Self>> {
        let boundary = self.data.boundary_loops.get(loop_index).ok_or_else(|| {
            curve_region_edit_error(CurveOperation2::Fillet, CurveError::InvalidCurveRange)
        })?;
        let chain = CurveCornerChain2::new(boundary.fragments(), true);
        let solutions = chain.fillet_vertex(vertex_index, request, mode, policy)?;
        filter_map_corner_solutions(CurveOperation2::Fillet, solutions, |fragments| {
            self.with_corner_chain_replaced(loop_index, fragments, CurveOperation2::Fillet, policy)
                .map(Some)
        })
    }

    /// Install a corner chain using the solver’s contact proofs and the original
    /// unaffected joins. Normalize the edited boundary without requiring independent
    /// point coordinates.
    fn with_corner_chain_replaced(
        &self,
        loop_index: usize,
        fragments: Vec<BezierSplitFragment2>,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        // The corner solver owns the two trim/contact equalities, while the
        // source loop owns every unaffected join. Retained selected fields can
        // make either cut impossible to re-prove by independent Cartesian
        // endpoint comparison, so retain the already-certified chain while
        // normalizing the edited boundaries.
        let edited_loop = CurveRegionBoundaryLoop2::try_new_from_certified_connected_chain(
            fragments, None, policy,
        )
        .map_err(|cause| curve_region_edit_error(operation, cause))?;

        let roles = match self
            .loop_roles_raw(policy)
            .map_err(|cause| curve_region_edit_error(operation, cause))?
        {
            Classification::Decided(roles) => roles,
            Classification::Uncertain(reason) => {
                return Err(ExactCurveError::blocked(
                    operation,
                    CurveFamily2::RationalBezier,
                    reason,
                ));
            }
        };
        let mut fill_rules = ExactCurveError::decided(operation, storage::workspace(self.len()))?;
        if let Some(rules) = self.data.authored_fill_rules() {
            fill_rules.extend_from_slice(rules);
        } else {
            fill_rules.resize(self.len(), FillRule::EvenOdd);
        }
        let interior_sides = match self
            .filled_side_is_left_raw(policy)
            .map_err(|cause| curve_region_edit_error(operation, cause))?
        {
            Classification::Decided(sides) => {
                let mut interior =
                    ExactCurveError::decided(operation, storage::workspace(sides.len()))?;
                interior.extend(sides.iter().map(|left| {
                    if *left {
                        CurveBoundaryInteriorSide2::Left
                    } else {
                        CurveBoundaryInteriorSide2::Right
                    }
                }));
                interior
            }
            Classification::Uncertain(reason) => {
                return Err(ExactCurveError::blocked(
                    operation,
                    CurveFamily2::RationalBezier,
                    reason,
                ));
            }
        };
        let mut loops = ExactCurveError::decided(operation, storage::workspace(self.len()))?;
        let (before, rest) = self.boundary_loops().split_at(loop_index);
        let copy = |boundary: &CurveRegionBoundaryLoop2| {
            boundary
                .copy_for_publication()
                .map_err(|cause| curve_region_edit_error(operation, cause))
        };
        for boundary in before {
            loops.push(copy(boundary)?);
        }
        loops.push(edited_loop);
        for boundary in &rest[1..] {
            loops.push(copy(boundary)?);
        }
        let edited = Self::try_new_with_loop_topology(loops, roles, fill_rules, interior_sides)
            .map_err(|cause| curve_region_edit_error(operation, cause))?;
        edited
            .regularized_region_raw(policy)
            .map_err(|error| error.with_operation(operation))
    }

    /// Reconstruct closed paths after checking replay policy. Reuse compatible retained
    /// connectivity or validate the path anew. Preserve operation attribution on
    /// failure.
    fn boundary_paths_for_operation(
        &self,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<Vec<CurvePath2>>> {
        self.validate_regularized_topology_replay(operation, policy)?;
        let mut paths = ExactCurveError::decided(
            operation,
            storage::workspace(self.data.boundary_loops.len()),
        )?;
        for boundary_loop in &self.data.boundary_loops {
            let curves = ExactCurveError::decided(
                operation,
                storage::copy(boundary_loop.curves_for_operation(operation)?),
            )?;
            let retained_policy = boundary_loop
                .connectivity_policy
                .or(self.data.normalized_policy())
                .filter(|retained| policy.accepts_retained_policy(*retained));
            let path = if let Some(retained) = retained_policy {
                CurvePath2::from_certified_closed_curves(curves, retained)
                    .map_err(|cause| ExactCurveError::invalid_unattributed(operation, cause))?
            } else if self.data.strict_materialized_connectivity_certified {
                CurvePath2::from_structurally_closed_curves(curves)
                    .map_err(|cause| ExactCurveError::invalid_unattributed(operation, cause))?
            } else {
                CurvePath2::try_new_raw(curves, policy)
                    .map_err(|error| error.with_operation(operation))?
            };
            match crate::curve::validate_closed_curve_path_connectivity(&path, policy)
                .map_err(|error| error.with_operation(operation))?
            {
                Classification::Decided(()) => paths.push(path),
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        Ok(Classification::Decided(paths))
    }

    /// Returns every exact boundary as a connected path in traversal order.
    ///
    /// Selected parameters, analytic carriers, and connectivity certificates
    /// survive unchanged. Authored splines retain their promoted exact spans.
    /// No endpoint or curve definition needs scalar materialization.
    pub fn boundary_paths(&self) -> crate::ExactCurveResult<Vec<CurvePath2>> {
        self.boundary_paths_with_policy(&crate::policy::principal_context())
            .and_then(|outcome| {
                crate::ExactCurveError::decided(
                    crate::CurveOperation2::Evaluation,
                    outcome.into_value(),
                )
            })
    }

    /// [`Self::boundary_paths`] under an explicit predicate policy.
    pub(crate) fn boundary_paths_with_policy(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Classification<Vec<CurvePath2>>>> {
        resolve_region_query(policy, |attempt| {
            self.boundary_paths_for_operation(CurveOperation2::NativeTopology, attempt)
        })
    }

    /// Segments every representable boundary into exact-`Real` line chords.
    ///
    /// Each polynomial or rational span is subdivided until its control hull
    /// certifies the requested source-curve chord-error budget. Material/hole
    /// roles and authored fill rules are preserved in the returned line-only
    /// [`CurveRegion2`]. No coordinate is converted to `f64`; the operation is
    /// nevertheless explicitly lossy with respect to the source curve image.
    /// Use [`Self::project_to_finite_profiles`] for direct mesh/IO output and
    /// [`Self::recover_from_finite_profiles`] for its reconstruction counterpart.
    pub fn segment_certified(
        &self,
        options: &BezierFlatteningOptions,
    ) -> crate::ExactCurveResult<CurveRegionCertifiedSegmentationResult2> {
        self.segment_certified_with_policy(options, &crate::policy::principal_context())
            .and_then(|outcome| {
                crate::ExactCurveError::decided(
                    crate::CurveOperation2::Evaluation,
                    outcome.into_value(),
                )
            })
    }

    /// [`Self::segment_certified`] under an explicit predicate policy.
    pub(crate) fn segment_certified_with_policy(
        &self,
        options: &BezierFlatteningOptions,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Classification<CurveRegionCertifiedSegmentationResult2>>>
    {
        resolve_region_query(policy, |attempt| {
            self.segment_certified_raw(options, attempt)
        })
    }

    /// Flatten each loop with the requested chord bound, reapply its role and fill rule,
    /// and regularize the line contours. Preserve per-loop counts and mark the result
    /// lossy even when the source is empty.
    fn segment_certified_raw(
        &self,
        options: &BezierFlatteningOptions,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<CurveRegionCertifiedSegmentationResult2>> {
        let paths = decided!(
            self.boundary_paths_for_operation(CurveOperation2::Subdivision, policy)?,
            Ok
        );
        let roles = decided!(
            self.loop_roles_raw(policy)
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Subdivision, cause))?,
            Ok
        );
        let fill_rules = self
            .data
            .authored_fill_rules()
            .map_or_else(|| vec![FillRule::EvenOdd; paths.len()], <[_]>::to_vec);
        if paths.len() != roles.len() || paths.len() != fill_rules.len() {
            return Err(curve_region_edit_error(
                CurveOperation2::Subdivision,
                CurveError::Topology(
                    "segmented curve-region semantics do not match boundary loops".into(),
                ),
            ));
        }

        let mut material = Vec::new();
        let mut holes = Vec::new();
        let mut loop_evidence = Vec::with_capacity(paths.len());
        for ((path, role), fill_rule) in paths.iter().zip(roles).zip(fill_rules) {
            let segmented = decided!(path.segment_certified_with_policy(options, policy)?, Ok);
            let mut segments = Vec::with_capacity(segmented.points().len().saturating_sub(1));
            for edge in segmented.points().windows(2) {
                segments.push(Segment2::Line(
                    LineSeg2::try_new(edge[0].clone(), edge[1].clone()).map_err(|cause| {
                        curve_region_edit_error(CurveOperation2::Subdivision, cause)
                    })?,
                ));
            }
            let contour = Contour2::try_new_with_fill_rule(segments, fill_rule)
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Subdivision, cause))?;
            loop_evidence.push(CurveRegionSegmentationLoopEvidence2 {
                role,
                fill_rule,
                source_curve_count: path.curves().len(),
                source_fragment_count: segmented.source_fragment_count(),
                output_segment_count: segmented.certificate().segment_count(),
                max_depth: segmented.certificate().max_depth(),
            });
            match role {
                CurveRegionLoopRole::Material => material.push(contour),
                CurveRegionLoopRole::Hole => holes.push(contour),
            }
        }

        let region = Self::try_from_native_contours_raw(material, holes, policy)?
            .regularized_region_raw(policy)
            .map_err(|error| error.with_operation(CurveOperation2::Subdivision))?;
        Ok(Classification::Decided(
            CurveRegionCertifiedSegmentationResult2 {
                region,
                evidence: CurveRegionCertifiedSegmentationEvidence2 {
                    max_source_chord_error: options.max_error().clone(),
                    loop_evidence,
                    lossy_boundary: true,
                },
            },
        ))
    }

    /// Builds the exact filled stroke of a connected curve path.
    ///
    /// `half_width` must be strictly positive. Each promoted source span is
    /// bounded by its two exact analytic parallels, every authored corner uses
    /// `corner_style`, and open endpoints use `cap_style`. The resulting span,
    /// corner, and cap loops enter the same single signed arrangement as region
    /// offset bands, so self-crossing paths and overlapping stroke bands do not
    /// escape as raw linework or create sequential intermediate regions. Closed
    /// paths receive their cyclic corner and ignore endpoint caps.
    ///
    /// A single line with certified distinct endpoints retains its two exact
    /// parallels and butt or semicircular endpoint caps. Its native boundary
    /// remains reusable for exact area, bounds, point queries and subsequent
    /// region operations. Boundary subdivisions are an implementation detail;
    /// this construction can change them while preserving the represented set.
    /// Unresolved endpoint distinctness retains the general certified path.
    ///
    /// General polynomial, rational, B-spline, and NURBS paths retain analytic
    /// parallel carriers rather than being chordized. `STRICT` accepts only
    /// certified predicates; `APPROXIMATE_512` may consume its terminal
    /// equality policy while returning the same exact carrier geometry.
    pub fn stroke_path(
        path: &CurvePath2,
        half_width: Real,
        corner_style: &OffsetCornerStyle2,
        cap_style: OffsetCap,
    ) -> crate::ExactCurveResult<Self> {
        Self::stroke_path_with_policy(
            path,
            half_width,
            corner_style,
            cap_style,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::stroke_path`] under an explicit predicate policy.
    pub(crate) fn stroke_path_with_policy(
        path: &CurvePath2,
        half_width: Real,
        corner_style: &OffsetCornerStyle2,
        cap_style: OffsetCap,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        let family = path.curves()[0].family();
        resolve_certified_operation(policy, |attempt| {
            match Self::stroke_path_raw(path, half_width.clone(), corner_style, cap_style, attempt)?
            {
                Classification::Decided(region) => Ok(region),
                Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
                    CurveOperation2::Offset,
                    family,
                    reason,
                )),
            }
        })
    }

    /// Build a filled band from the path, signed parallels, joins and applicable end
    /// caps. Validate stroke options and preserve any blocker from the selected
    /// construction.
    fn stroke_path_raw(
        path: &CurvePath2,
        half_width: Real,
        corner_style: &OffsetCornerStyle2,
        cap_style: OffsetCap,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<Self>> {
        let family = path.curves()[0].family();
        match crate::curve::validate_curve_path_connectivity(path, policy)
            .map_err(|error| error.with_operation(CurveOperation2::Offset))?
        {
            Classification::Decided(()) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        match real_sign(&half_width, policy) {
            Some(RealSign::Positive) => {}
            Some(RealSign::Zero | RealSign::Negative) => {
                return Err(ExactCurveError::invalid(
                    CurveOperation2::Offset,
                    family,
                    CurveError::InvalidOffsetOptions,
                ));
            }
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
        match crate::offset::validate_offset_corner_style(corner_style, policy)
            .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?
        {
            Classification::Decided(()) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        if let [curve] = path.curves()
            && let Some(CurveGeometry2::Line(line)) = curve.geometry()
            && line.endpoints_decided_distinct()
            && matches!(cap_style, OffsetCap::Butt | OffsetCap::Round)
        {
            return linear_stroke::native_line_stroke(line, &half_width, cap_style, policy)
                .map(Classification::Decided);
        }
        let closed = decided!(crate::curve::curve_path_is_closed(path, policy), Ok);
        // Generated curves keep their retained fragments, so a stroke of a
        // filleted or chamfered path offsets the same exact carriers a region
        // offset would, rather than requiring a native Bezier image.
        let source_fragments = decided!(
            path_retained_fragments(path, policy)
                .map_err(|error| error.with_operation(CurveOperation2::Offset))?,
            Ok
        );
        let (start_point, end_point) = (path.start(), path.end());
        let (Some(path_start), Some(path_end)) =
            (start_point.coordinates(), end_point.coordinates())
        else {
            // Caps are centered on represented path endpoints.
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        let (path_start, path_end) = (path_start.clone(), path_end.clone());
        let left_spans = decided!(
            exact_offset_span_runs_from_open_path(&source_fragments, &half_width, policy)
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
            Ok
        );
        let right_distance = -half_width.clone();
        let right_spans = decided!(
            exact_offset_span_runs_from_open_path(&source_fragments, &right_distance, policy)
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
            Ok
        );
        if left_spans.len() != right_spans.len() || left_spans.is_empty() {
            return Err(curve_region_edit_error(
                CurveOperation2::Offset,
                CurveError::Topology(
                    "exact path stroke produced inconsistent source-span inventories".into(),
                ),
            ));
        }

        let join_count = if closed {
            left_spans.len()
        } else {
            left_spans.len().saturating_sub(1)
        };
        let band_capacity = left_spans
            .len()
            .saturating_add(join_count.saturating_mul(2))
            .saturating_add(if closed { 0 } else { 2 });
        let mut band_loops = Vec::with_capacity(band_capacity);
        let mut band_filled_sides = Vec::with_capacity(band_capacity);
        for (right, left) in right_spans.iter().zip(&left_spans) {
            let boundary = decided!(
                exact_offset_span_band_loop(right, left, None, None, policy)
                    .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
                Ok
            );
            band_loops.push(boundary);
            band_filled_sides.push(true);
        }

        for index in 0..join_count {
            let next = (index + 1) % left_spans.len();
            let reversal = decided!(
                exact_offset_spans_form_reversal(&left_spans[index], &left_spans[next], policy,)
                    .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
                Ok
            );
            // Both signed offset sides describe the same join at an exact
            // 180-degree turn. Round owns one oriented semicircular sector
            // from the positive side; bevel and bounded miter reduce to the
            // butt edge already owned by the adjacent span bands.
            if reversal && !matches!(corner_style, OffsetCornerStyle2::Round) {
                continue;
            }
            let sides = [(&left_spans, &half_width), (&right_spans, &right_distance)];
            for (spans, distance) in sides.into_iter().take(if reversal { 1 } else { 2 }) {
                let corner = decided!(
                    exact_offset_corner_band(
                        &spans[index],
                        &spans[next],
                        distance,
                        corner_style,
                        policy,
                    )
                    .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
                    Ok
                );
                if let Some((boundary, filled_side_is_left)) = corner {
                    band_loops.push(boundary);
                    band_filled_sides.push(filled_side_is_left);
                }
            }
        }

        if !closed {
            match cap_style {
                OffsetCap::Butt => {}
                OffsetCap::Round => {
                    for center in [&path_start, &path_end] {
                        band_loops.push(exact_round_path_cap_band(center, &half_width, policy)?);
                        band_filled_sides.push(true);
                    }
                }
                OffsetCap::Square => {
                    let start_tangent =
                        decided!(exact_path_endpoint_unit_tangent(path, true, policy)?, Ok);
                    let end_tangent =
                        decided!(exact_path_endpoint_unit_tangent(path, false, policy)?, Ok);
                    let start_dx = &start_tangent.0 * &half_width;
                    let start_dy = &start_tangent.1 * &half_width;
                    let start_extension = LineSeg2::try_new(
                        path_start.translated(-start_dx, -start_dy),
                        path_start.clone(),
                    )
                    .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?;
                    let end_extension = LineSeg2::try_new(
                        path_end.clone(),
                        path_end
                            .translated(&end_tangent.0 * &half_width, &end_tangent.1 * &half_width),
                    )
                    .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?;
                    for extension in [start_extension, end_extension] {
                        match exact_line_stroke_band(extension, &half_width, policy)? {
                            Classification::Decided(boundary) => {
                                band_loops.push(boundary);
                                band_filled_sides.push(true);
                            }
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        }
                    }
                }
            }
        }

        // Span, join, and cap loops are all positive stroke material. One
        // signed arrangement computes their exact union and self-contact
        // regularization without growing a chain of intermediate regions.
        let region =
            regularized_exact_offset_band_arrangement(band_loops, band_filled_sides, policy)?;
        Ok(Classification::Decided(region))
    }

    /// Offsets every boundary so positive distance expands the filled region.
    ///
    /// Validate the corner style even for the empty region. Empty input
    /// then stays empty without a sign query. At zero distance return the
    /// regularized source. For a round erosion, a certified strip narrower
    /// than the disk diameter can prove that no material survives. The
    /// proof bounds the retained boundary. It requires the source topology
    /// to be admissible and preserves its qualification on the empty result.
    ///
    /// The filled side determines each signed left offset. Dilation uses
    /// an offset boundary walk when every hole is certified to survive by
    /// the circle or convex polygon tests, including when there are no
    /// holes. Other dilations and erosions assemble the span and corner
    /// bands before combining them with the source. Both routes use the
    /// exact arrangement to resolve overlaps and select filled boundaries.
    ///
    /// A circular parallel can contract to its center. Adjacent ends
    /// already there need no join. At a certified outer turn, the offset
    /// radii can select a minor round join even without a tangent at the
    /// center. Missing tangent or selection evidence can still block other
    /// corners. Unsupported constructions and undecided predicates return
    /// typed errors. Refused work or storage during tangent comparison
    /// blocks the offset, including when testing a convexity shortcut.
    /// A failed curvature proof identifies its retained support. Options
    /// and region-wide failures can have no family. No display approximation
    /// supplies boundary geometry.
    pub fn offset(
        &self,
        distance: Real,
        corner_style: &OffsetCornerStyle2,
    ) -> crate::ExactCurveResult<Self> {
        self.offset_with_policy(distance, corner_style, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::offset`] under an explicit predicate policy.
    pub(crate) fn offset_with_policy(
        &self,
        distance: Real,
        corner_style: &OffsetCornerStyle2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        resolve_curve_operation(CurveOperation2::Offset, None, policy, |attempt| {
            ExactCurveError::decided(
                CurveOperation2::Offset,
                self.offset_raw(distance.clone(), corner_style, attempt)?,
            )
        })
    }

    /// Validate options, try the round erosion strip proof and obtain a
    /// regularized source before dispatching the signed offset.
    fn offset_raw(
        &self,
        distance: Real,
        corner_style: &OffsetCornerStyle2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<Self>> {
        match crate::offset::validate_offset_corner_style(corner_style, policy)
            .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?
        {
            Classification::Decided(()) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        if matches!(corner_style, OffsetCornerStyle2::Round) && !self.data.boundary_loops.is_empty()
        {
            // The strip proof bypasses regularized_region_raw. Its control
            // hull cannot bound material discarded by earlier normalization.
            self.validate_regularized_topology_replay(CurveOperation2::Offset, policy)?;
            if real_sign(&distance, policy) == Some(RealSign::Negative)
                && self.boundary_fits_strip_narrower_than(&(Real::zero() - &distance), policy)
            {
                return Ok(Classification::Decided(
                    Self::empty()
                        .with_consumed_topology_policy(policy)
                        .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
                ));
            }
        }
        // Offsets act on the regularized filled set. Obtain its boundary
        // ownership from the arrangement before asking for incident sides;
        // authored Green integrals are neither necessary nor sufficient for
        // that topology. Already-certified boundaries share their retained
        // data, including for the zero-distance identity.
        self.regularized_region_raw(policy)
            .map_err(|error| error.with_operation(CurveOperation2::Offset))?
            .offset_exact_general_raw(distance, corner_style, policy)
    }

    /// Certifies that the filled set lies between two parallel lines closer
    /// than `2 * radius`, so no disk of `radius` fits inside it.
    ///
    /// Every polynomial Bezier fragment lies in the convex hull of its exact
    /// control points, which therefore contains the filled set. Candidate
    /// strip directions are the fragments' first-to-last control chords; any
    /// direction is sound. With `e` a chord, the hull's extent across `e` is
    /// `(max - min) / |e|` of `cross(e, p)` over control points `p`, compared
    /// squared without roots. Other carriers, unrepresented coordinates or
    /// large boundaries decline.
    fn boundary_fits_strip_narrower_than(&self, radius: &Real, policy: &CurveContext) -> bool {
        /// Limit the quadratic search over chord directions and controls
        /// across all loops. Larger boundaries take the ordinary offset path.
        const MAX_STRIP_FRAGMENTS: usize = 256;
        let mut points = Vec::new();
        let mut chords = Vec::new();
        for boundary_loop in &self.data.boundary_loops {
            for fragment in boundary_loop.fragments() {
                let BezierSplitFragment2::Materialized { curve, .. } = fragment else {
                    return false;
                };
                let controls: Vec<&Point2> = match curve {
                    BezierSubcurve2::Quadratic(curve) => curve.control_points().to_vec(),
                    BezierSubcurve2::Cubic(curve) => curve.control_points().to_vec(),
                    BezierSubcurve2::RationalQuadratic(_) | BezierSubcurve2::Rational(_) => {
                        return false;
                    }
                };
                chords.push((controls[0].clone(), controls[controls.len() - 1].clone()));
                points.extend(controls.into_iter().cloned());
                if chords.len() > MAX_STRIP_FRAGMENTS {
                    return false;
                }
            }
        }
        if chords.is_empty() {
            return false;
        }
        let four_radius_squared = Real::from(4) * radius * radius;
        chords.iter().any(|(start, end)| {
            let dx = end.x() - start.x();
            let dy = end.y() - start.y();
            let length_squared = &dx * &dx + &dy * &dy;
            if real_sign(&length_squared, policy) != Some(RealSign::Positive) {
                return false;
            }
            let mut extent: Option<(Real, Real)> = None;
            for point in &points {
                let cross = &dx * (point.y() - start.y()) - &dy * (point.x() - start.x());
                extent = Some(match extent {
                    None => (cross.clone(), cross),
                    Some((low, high)) => {
                        let below = compare_reals(&cross, &low, policy);
                        let above = compare_reals(&cross, &high, policy);
                        let (Some(below), Some(above)) = (below, above) else {
                            return false;
                        };
                        (
                            if below.is_lt() { cross.clone() } else { low },
                            if above.is_gt() { cross } else { high },
                        )
                    }
                });
            }
            let Some((low, high)) = extent else {
                return false;
            };
            let width = high - low;
            real_sign(
                &(&width * &width - &four_radius_squared * &length_squared),
                policy,
            ) == Some(RealSign::Negative)
        })
    }

    /// Assemble a dilation walk for loops whose roles and filled sides
    /// are known. Keep nonzero coverage through folds and require a
    /// separate convexity proof to bypass general regularization.
    fn offset_exact_boundary_walk_raw(
        &self,
        distance: &Real,
        corner_style: &OffsetCornerStyle2,
        filled_sides: &[bool],
        roles: Vec<CurveRegionLoopRole>,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<Self>> {
        // The input is a normalized filled boundary. Its authored fill rule
        // has already been consumed. The offset walk can cover an interior
        // face more than once around a fold; parity would incorrectly turn
        // that face into a hole. Retain its nonzero oriented coverage until
        // the arrangement selects the regularized boundary.
        if roles.len() != self.data.boundary_loops.len()
            || filled_sides.len() != self.data.boundary_loops.len()
        {
            return Err(curve_region_edit_error(
                CurveOperation2::Offset,
                CurveError::Topology(
                    "exact offset semantics are inconsistent with boundary loops".into(),
                ),
            ));
        }

        let mut certified_convex_filled_left_dilation = self.data.boundary_loops.len() == 1
            && roles[0] == CurveRegionLoopRole::Material
            && filled_sides[0]
            && self.has_regularized_filled_left_topology(policy);
        let mut offset_loops = decided!(storage::workspace(self.len()), Ok);
        for (loop_index, boundary_loop) in self.data.boundary_loops.iter().enumerate() {
            if certified_convex_filled_left_dilation {
                for fragment in boundary_loop.fragments() {
                    if !fragment_certifies_nonnegative_turn(fragment, policy).map_err(|cause| {
                        ExactCurveError::invalid(
                            CurveOperation2::Offset,
                            CurveSupport2::from_fragment(fragment).family(),
                            cause,
                        )
                    })? {
                        certified_convex_filled_left_dilation = false;
                        break;
                    }
                }
            }
            let signed_left_distance = if filled_sides[loop_index] {
                Real::zero() - distance
            } else {
                distance.clone()
            };
            let span_runs = decided!(
                exact_offset_span_runs_from_boundary_loop(
                    boundary_loop,
                    &signed_left_distance,
                    policy,
                )
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
                Ok
            );
            if span_runs.is_empty() {
                return Err(curve_region_edit_error(
                    CurveOperation2::Offset,
                    CurveError::Topology("exact offset loop has no source spans".into()),
                ));
            }
            let spans = span_runs
                .into_iter()
                .map(|(span, _)| span)
                .collect::<Vec<_>>();
            if certified_convex_filled_left_dilation {
                for span_index in 0..spans.len() {
                    let next_index = (span_index + 1) % spans.len();
                    let Some((previous_tangent, next_tangent)) = spans[span_index]
                        .end_tangent
                        .as_ref()
                        .zip(spans[next_index].start_tangent.as_ref())
                    else {
                        certified_convex_filled_left_dilation = false;
                        break;
                    };
                    if !decided!(
                        join_certifies_nonnegative_turn(previous_tangent, next_tangent, policy),
                        Ok
                    ) {
                        certified_convex_filled_left_dilation = false;
                        break;
                    }
                }
            }
            let fragment_capacity = spans
                .iter()
                .map(|span| span.fragments.len())
                .sum::<usize>()
                .saturating_add(spans.len().saturating_mul(2));
            let mut fragments = Vec::with_capacity(fragment_capacity);
            for span_index in 0..spans.len() {
                fragments.extend(spans[span_index].fragments.iter().cloned());
                let next_index = (span_index + 1) % spans.len();
                match append_exact_offset_join(
                    &mut fragments,
                    &spans[span_index],
                    &spans[next_index],
                    &signed_left_distance,
                    corner_style,
                    policy,
                )
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?
                {
                    Classification::Decided(corner) => corner,
                    Classification::Uncertain(reason) => {
                        #[cfg(feature = "dispatch-trace")]
                        hyperreal::dispatch_trace::record(
                            "hypercurve",
                            "curve-region-exact-offset-blocker",
                            "join",
                        );
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            let arrangement_sources = certified_convex_filled_left_dilation.then(|| {
                (0..fragments.len())
                    .map(|fragment_index| {
                        CurveRegionFragmentSource2::new(fragment_index, fragment_index, 0)
                    })
                    .collect()
            });
            offset_loops.push(
                CurveRegionBoundaryLoop2::try_new_from_certified_connected_chain(
                    fragments,
                    arrangement_sources,
                    policy,
                )
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
            );
        }

        let mut raw = Self::new(offset_loops)
            .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?;
        raw.data_mut_for_construction()
            .and_then(|data| {
                data.set_authored_semantics(
                    roles.into_iter(),
                    std::iter::repeat_n(FillRule::NonZero, self.len()),
                )
            })
            .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?;
        raw = raw
            .with_certified_filled_side_is_left(filled_sides.iter().copied())
            .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?;
        if certified_convex_filled_left_dilation {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "curve-region-exact-offset-regularization",
                "convex-boundary-certificate",
            );
            raw = raw
                .with_regularized_filled_left_topology(policy)
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?;
            // The convex certificate required the single material role
            // already retained above.
            return Ok(Classification::Decided(raw));
        }
        let regularized = raw.regularized_region_raw(policy);
        #[cfg(feature = "dispatch-trace")]
        if regularized.is_err() {
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "curve-region-exact-offset-blocker",
                "regularization",
            );
        }
        regularized
            .map(Classification::Decided)
            .map_err(|error| error.with_operation(CurveOperation2::Offset))
    }

    /// Select the dilation walk or combine opposite span bands with
    /// corner sectors for the complete regularized source. Reject
    /// inconsistent loop metadata or unmatched source subdivisions.
    fn offset_exact_general_raw(
        &self,
        distance: Real,
        corner_style: &OffsetCornerStyle2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<Self>> {
        if self.is_empty() || is_zero(&distance, policy) == Some(true) {
            return Ok(Classification::Decided(self.clone()));
        }
        let distance_positive = match real_sign(&distance, policy) {
            Some(RealSign::Positive) => true,
            Some(RealSign::Negative) => false,
            Some(RealSign::Zero) => return Ok(Classification::Decided(self.clone())),
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        };
        let filled_sides = decided!(
            self.filled_side_is_left_raw(policy)
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
            Ok
        );
        if filled_sides.len() != self.data.boundary_loops.len() {
            return Err(curve_region_edit_error(
                CurveOperation2::Offset,
                CurveError::Topology(
                    "exact offset filled-side semantics are inconsistent with boundary loops"
                        .into(),
                ),
            ));
        }
        if distance_positive {
            let roles = decided!(
                self.loop_roles_raw(policy)
                    .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
                Ok
            );
            // Dilation is represented most compactly by its complete offset
            // boundary walk, whose unary arrangement regularizes concave
            // self-contacts of material loops. A hole that closes past its
            // medial axis, wholly or in a channel, leaves a folded raw loop
            // that keeps the hole's orientation and so its negative winding;
            // the walk would report it as a surviving hole. Such holes use the
            // boundary bands, which encode medial collapse as exact set union
            // just as they encode it as subtraction for contraction. A circular
            // or convex polygonal hole that is certified to survive shrinks
            // without folding, so it keeps the cheaper walk.
            let walk_is_exact =
                roles
                    .iter()
                    .zip(&self.data.boundary_loops)
                    .all(|(role, boundary_loop)| {
                        *role == CurveRegionLoopRole::Material
                            || hole_loop_is_circle_wider_than(boundary_loop, &distance, policy)
                            || hole_loop_is_convex_polygon_wider_than(
                                boundary_loop,
                                &distance,
                                policy,
                            )
                    });
            if walk_is_exact {
                return self.offset_exact_boundary_walk_raw(
                    &distance,
                    corner_style,
                    filled_sides,
                    roles,
                    policy,
                );
            }
        }

        // Union the exact span and corner bands first, then apply the complete
        // band once. This prevents overlapping strips from becoming signed
        // multiplicity while retaining one authoritative Boolean application
        // for post-collapse neck removal.
        let mut band_loops = Vec::new();
        let mut band_filled_sides = Vec::new();
        for (loop_index, boundary_loop) in self.data.boundary_loops.iter().enumerate() {
            let signed_left_distance = if filled_sides[loop_index] {
                Real::zero() - &distance
            } else {
                distance.clone()
            };
            let band_filled_side_is_left = match real_sign(&signed_left_distance, policy) {
                Some(RealSign::Positive) => true,
                Some(RealSign::Negative) => false,
                Some(RealSign::Zero) => unreachable!("zero offset returned before band assembly"),
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            };
            let opposite_distance = -signed_left_distance.clone();
            let span_runs = decided!(
                exact_offset_span_runs_from_boundary_loop(
                    boundary_loop,
                    &signed_left_distance,
                    policy,
                )
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
                Ok
            );
            let opposite_runs = match exact_offset_span_runs_from_boundary_loop(
                boundary_loop,
                &opposite_distance,
                policy,
            )
            .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?
            {
                Classification::Decided(runs) => runs,
                Classification::Uncertain(reason) => {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "curve-region-exact-offset-blocker",
                        "opposite-band-span",
                    );
                    return Ok(Classification::Uncertain(reason));
                }
            };
            if span_runs.len() != opposite_runs.len()
                || span_runs
                    .iter()
                    .zip(&opposite_runs)
                    .any(|((_, consumed), (_, opposite_consumed))| consumed != opposite_consumed)
            {
                return Err(curve_region_edit_error(
                    CurveOperation2::Offset,
                    CurveError::Topology(
                        "opposite exact offset bands coalesced different source runs".into(),
                    ),
                ));
            }
            let mut spans = span_runs
                .into_iter()
                .map(|(span, _)| span)
                .collect::<Vec<_>>();
            let mut opposite_spans = opposite_runs
                .into_iter()
                .map(|(span, _)| span)
                .collect::<Vec<_>>();
            if spans.is_empty() {
                return Err(curve_region_edit_error(
                    CurveOperation2::Offset,
                    CurveError::Topology("exact offset loop has no source spans".into()),
                ));
            }

            decided!(
                share_exact_offset_band_endpoints(&mut spans, &signed_left_distance, policy),
                Ok
            );
            decided!(
                share_exact_offset_band_endpoints(&mut opposite_spans, &opposite_distance, policy),
                Ok
            );

            for span_index in 0..spans.len() {
                let previous_index = (span_index + spans.len() - 1) % spans.len();
                let next_index = (span_index + 1) % spans.len();
                // A certified corner has non-parallel adjacent tangents, so the
                // adjacent connectors cross transversally at the vertex. A
                // tangent-continuous or reversing vertex shares one connector
                // line and is left to the arrangement.
                // Straight spans meet at crossings exact arithmetic already
                // decides; retained identity matters where a curved span's
                // vertex has no cheaply recomputable form.
                let straight = |span: &ExactOffsetSpan2| {
                    span.fragments.iter().all(|fragment| match fragment {
                        BezierSplitFragment2::AlgebraicChord(_) => true,
                        BezierSplitFragment2::Materialized {
                            curve: BezierSubcurve2::Quadratic(curve),
                            ..
                        } => curve.retained_exact_line_image().is_some(),
                        _ => false,
                    })
                };
                let is_corner = |previous: &ExactOffsetSpan2, next: &ExactOffsetSpan2| {
                    if spans.len() <= 1 || (straight(previous) && straight(next)) {
                        return Classification::Decided(false);
                    }
                    let Some((a, b)) = previous
                        .end_tangent
                        .as_ref()
                        .zip(next.start_tangent.as_ref())
                    else {
                        return Classification::Decided(false);
                    };
                    crate::policy::optional_predicate(curve_tangent_cross_sign(a, b, policy))
                        .map(|sign| matches!(sign, Some(RealSign::Positive | RealSign::Negative)))
                };
                let start_vertex =
                    decided!(is_corner(&spans[previous_index], &spans[span_index]), Ok)
                        .then_some(&spans[previous_index].source_end);
                let end_vertex = decided!(is_corner(&spans[span_index], &spans[next_index]), Ok)
                    .then_some(&spans[span_index].source_end);
                let band = decided!(
                    exact_offset_span_band_loop(
                        &opposite_spans[span_index],
                        &spans[span_index],
                        start_vertex,
                        end_vertex,
                        policy,
                    )
                    .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
                    Ok
                );
                band_loops.push(band);
                band_filled_sides.push(band_filled_side_is_left);
            }

            for span_index in 0..spans.len() {
                let next_index = (span_index + 1) % spans.len();
                let corner = match exact_offset_corner_band(
                    &spans[span_index],
                    &spans[next_index],
                    &signed_left_distance,
                    corner_style,
                    policy,
                )
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?
                {
                    Classification::Decided(corner) => corner,
                    Classification::Uncertain(reason) => {
                        #[cfg(feature = "dispatch-trace")]
                        hyperreal::dispatch_trace::record(
                            "hypercurve",
                            "curve-region-exact-offset-blocker",
                            "join",
                        );
                        return Ok(Classification::Uncertain(reason));
                    }
                };
                // Adjacent span bands already own inner corners. Add only the
                // exact outward sector selected by the shared corner solver.
                let Some((band, corner_filled_side_is_left)) = corner else {
                    continue;
                };
                band_loops.push(band);
                band_filled_sides.push(corner_filled_side_is_left);
            }
        }

        if band_loops.is_empty() {
            return Err(curve_region_edit_error(
                CurveOperation2::Offset,
                CurveError::Topology("exact offset produced no boundary bands".into()),
            ));
        }
        let bands =
            regularized_exact_offset_band_arrangement(band_loops, band_filled_sides, policy)?;
        let regularized = self.boolean_region_raw(
            &bands,
            if distance_positive {
                BooleanOp::Union
            } else {
                BooleanOp::Difference
            },
            policy,
        );
        #[cfg(feature = "dispatch-trace")]
        if regularized.is_err() {
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "curve-region-exact-offset-blocker",
                "band-application",
            );
        }
        regularized
            .map(Classification::Decided)
            .map_err(|error| error.with_operation(CurveOperation2::Offset))
    }

    /// Reuse the stored loop roles after proving a complete line contour for each boundary.
    /// A missing role or line specialization can decline; other blockers propagate.
    fn certified_line_image_region(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<LineArcRegion2>> {
        let Some(roles) = self.data.certified_loop_roles.as_deref() else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        let mut contours = decided!(storage::workspace(self.len()), Ok);
        for boundary_loop in &self.data.boundary_loops {
            match retained_line_loop_to_contour(boundary_loop, policy)? {
                Classification::Decided(contour) => contours.push(contour),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        self.region_from_line_contours(contours, roles)
            .map(Classification::Decided)
    }

    /// Recover one directed line/arc contour per loop, restoring the authored fill rule or
    /// using nonzero winding. Resolve loop roles before grouping the contours.
    fn retained_native_line_arc_region(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<LineArcRegion2>> {
        let mut contours = decided!(storage::workspace(self.len()), Ok);
        for (loop_index, boundary_loop) in self.data.boundary_loops.iter().enumerate() {
            let fill_rule = self
                .data
                .authored_fill_rules()
                .and_then(|rules| rules.get(loop_index))
                .copied()
                .unwrap_or(FillRule::NonZero);
            match retained_native_loop_to_contour(boundary_loop, fill_rule, policy)? {
                Classification::Decided(contour) => contours.push(contour),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        let roles = decided!(self.loop_roles_raw(policy)?, Ok);
        self.region_from_line_contours(contours, &roles)
            .map(Classification::Decided)
    }

    /// Move contours into material and hole tables in traversal order.
    /// Check both counts before reserving the tables. A different authored
    /// fill rule requires revalidation of the same directed segments. A
    /// failed validation or reservation drops both unpublished tables.
    fn region_from_line_contours(
        &self,
        contours: Vec<Contour2>,
        roles: &[CurveRegionLoopRole],
    ) -> CurveResult<LineArcRegion2> {
        if roles.len() != contours.len() {
            return Err(CurveError::Topology(
                "curve-region certified role count is inconsistent with line contours".into(),
            ));
        }
        if self
            .data
            .authored_fill_rules()
            .is_some_and(|rules| rules.len() != contours.len())
        {
            return Err(CurveError::Topology(
                "curve-region fill-rule count is inconsistent with line contours".into(),
            ));
        }

        let hole_count = roles
            .iter()
            .filter(|&&role| role == CurveRegionLoopRole::Hole)
            .count();
        let mut material = require_slots(storage::workspace(contours.len() - hole_count))?;
        let mut holes = require_slots(storage::workspace(hole_count))?;
        for (index, (contour, role)) in contours.into_iter().zip(roles).enumerate() {
            let contour = match self.data.authored_fill_rules() {
                Some(fill_rules) if contour.fill_rule() != fill_rules[index] => {
                    Contour2::try_new_with_fill_rule(contour.into_segments(), fill_rules[index])?
                }
                _ => contour,
            };
            match role {
                CurveRegionLoopRole::Material => material.push(contour),
                CurveRegionLoopRole::Hole => holes.push(contour),
            }
        }
        Ok(LineArcRegion2::new(material, holes))
    }

    /// Classifies an exact point against the retained region.
    ///
    /// Scalar coordinates and selected algebraic fields keep their specialized
    /// predicates. Generated points reuse their retained evidence and the same
    /// boundary ownership as Boolean operations, without materializing coordinates.
    /// A work or storage refusal during loop conversion, bounding or
    /// ray intersection blocks the query. A fresh call can reuse completed
    /// evidence and retry any unfinished step.
    pub fn classify_point(
        &self,
        point: &CurvePoint2,
    ) -> crate::ExactCurveResult<RegionPointLocation> {
        crate::ExactCurveError::principal_query(
            crate::CurveOperation2::Classification,
            self.classify_point_with_policy(point, &crate::policy::principal_context()),
        )
    }

    /// [`Self::classify_point`] under an explicit predicate policy.
    pub(crate) fn classify_point_with_policy(
        &self,
        point: &CurvePoint2,
        policy: &CurveContext,
    ) -> CurveResult<CurveOutcome<Classification<RegionPointLocation>>> {
        resolve_certified_operation(policy, |attempt| {
            self.classify_curve_point_raw(point, attempt, &mut None)
        })
    }

    /// Classifies a batch of exact points against the unified region.
    ///
    /// Native query indexes and generated-point boundary preparation are shared
    /// within the batch. Input order, selected evidence and the operation-wide
    /// policy terminal are preserved, including in mixed-representation batches.
    /// Every point must be decided. A work or storage refusal during
    /// preparation, output reservation or point location blocks the batch.
    /// No partial list is returned. Even an empty batch checks topology and work.
    pub fn classify_points(
        &self,
        points: &[CurvePoint2],
    ) -> crate::ExactCurveResult<Vec<RegionPointLocation>> {
        crate::ExactCurveError::principal_query(
            crate::CurveOperation2::Classification,
            self.classify_points_with_policy(points, &crate::policy::principal_context()),
        )
    }

    /// Resolve the whole batch under one policy. Keep the first undecided
    /// predicate while checking later points for invalid input or resource
    /// failure, either of which takes precedence.
    pub(crate) fn classify_points_with_policy(
        &self,
        points: &[CurvePoint2],
        policy: &CurveContext,
    ) -> CurveResult<CurveOutcome<Classification<Vec<RegionPointLocation>>>> {
        resolve_certified_operation(policy, |attempt| {
            self.validate_regularized_topology_policy(attempt)?;
            decided!(crate::policy::decided_after_work(()), Ok);
            let native = if points.iter().any(|point| point.coordinates().is_some())
                && self.has_regularized_filled_left_topology(attempt)
            {
                match decided!(
                    optional_query_evidence(self.native_line_arc_region(attempt)?),
                    Ok
                ) {
                    Some(region) => Some(decided!(
                        crate::prepared::RegionQuery2::from_region(region, attempt),
                        Ok
                    )),
                    None => None,
                }
            } else {
                None
            };
            let mut prepared = None;
            let mut results = decided!(crate::storage::workspace(points.len()), Ok);
            let mut first_uncertain = None;
            for point in points {
                decided!(crate::policy::decided_after_work(()), Ok);
                let native_location = match (&native, point.coordinates()) {
                    (Some(native), Some(coordinates)) => {
                        optional_query_evidence(native.classify_point(coordinates, attempt))
                    }
                    _ => Classification::Decided(None),
                };
                let location = match native_location {
                    Classification::Decided(Some(location)) => Classification::Decided(location),
                    Classification::Decided(None) => {
                        self.classify_curve_point_raw(point, attempt, &mut prepared)?
                    }
                    Classification::Uncertain(reason) => Classification::Uncertain(reason),
                };
                match location {
                    Classification::Decided(value) => results.push(value),
                    Classification::Uncertain(reason) if reason.is_resource_failure() => {
                        return Ok(Classification::Uncertain(reason));
                    }
                    Classification::Uncertain(reason) => {
                        first_uncertain.get_or_insert(reason);
                    }
                }
            }
            Ok(crate::policy::classification_after_work(
                match first_uncertain {
                    Some(reason) => Classification::Uncertain(reason),
                    None => Classification::Decided(results),
                },
            ))
        })
    }

    /// Try the native-coordinate or selected-algebraic predicate first. Other
    /// carriers and ordinary incidence declines use a shared Boolean probe.
    fn classify_curve_point_raw<'a>(
        &'a self,
        point: &CurvePoint2,
        policy: &CurveContext,
        prepared: &mut Option<crate::curve_region_boolean::CurveRegionBooleanContext<'a>>,
    ) -> CurveResult<Classification<RegionPointLocation>> {
        self.validate_regularized_topology_policy(policy)?;
        let direct = match point {
            CurvePoint2(CurvePointData2::Exact(point)) => {
                Some(self.classify_point_raw(point, policy)?)
            }
            CurvePoint2(CurvePointData2::Algebraic(point)) => {
                Some(self.classify_algebraic_point_raw(point, policy)?)
            }
            _ => None,
        };
        match direct.map(crate::policy::classification_after_work) {
            Some(Classification::Uncertain(UncertaintyReason::Unsupported | UncertaintyReason::Boundary)) | None => {
                crate::curve_region_boolean::classify_retained_point_evidence_against_region_by_probe(
                    self, point.clone(), policy, prepared,
                ).map(crate::policy::classification_after_work)
            }
            Some(result) => Ok(result),
        }
    }

    /// Returns native line/arc structural facts when that exact specialization exists.
    ///
    /// Higher-order retained carriers remain explicitly unsupported because
    /// [`crate::RegionFacts`] describes native segment-family facts and must not
    /// silently flatten a curved boundary. An empty native region has no
    /// box. Missing geometric bounds clear the box flag. Work or storage
    /// refusal blocks the query, including during contour and region unions.
    pub fn structural_facts(&self) -> crate::ExactCurveResult<crate::RegionFacts> {
        crate::ExactCurveError::principal_query(
            crate::CurveOperation2::Classification,
            self.structural_facts_with_policy(&crate::policy::principal_context()),
        )
    }

    /// [`Self::structural_facts`] under an explicit predicate policy.
    pub(crate) fn structural_facts_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<CurveOutcome<Classification<crate::RegionFacts>>> {
        resolve_certified_operation(policy, |attempt| {
            Ok(match self.native_line_arc_region(attempt)? {
                Classification::Decided(native) => native.structural_facts(),
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            })
        })
    }

    /// Locate a selected algebraic image, including the possibility of a boundary hit,
    /// under the region’s retained topology policy.
    pub(crate) fn classify_algebraic_point_raw(
        &self,
        point: &RationalBezierAlgebraicPointImage2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RegionPointLocation>> {
        self.classify_algebraic_point_with_boundary_contract(point, policy, true)
    }

    /// Classify a selected image whose nonincidence is already established by the
    /// caller. Omit the boundary certification step.
    pub(crate) fn classify_algebraic_point_off_boundary_raw(
        &self,
        point: &RationalBezierAlgebraicPointImage2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RegionPointLocation>> {
        self.classify_algebraic_point_with_boundary_contract(point, policy, false)
    }

    /// Validate the loop metadata and reuse one evaluator for the selected point.
    /// Combine loop locations by the retained roles or parity and respect the caller’s
    /// boundary contract.
    fn classify_algebraic_point_with_boundary_contract(
        &self,
        point: &RationalBezierAlgebraicPointImage2,
        policy: &CurveContext,
        certify_boundary: bool,
    ) -> CurveResult<Classification<RegionPointLocation>> {
        self.validate_regularized_topology_policy(policy)?;
        if self
            .data
            .certified_loop_roles
            .as_ref()
            .is_some_and(|roles| roles.len() != self.data.boundary_loops.len())
            || self
                .data
                .authored_fill_rules()
                .is_some_and(|rules| rules.len() != self.data.boundary_loops.len())
        {
            return Err(CurveError::Topology(
                "curve-region loop semantics are inconsistent with boundary loops".into(),
            ));
        }
        if self.data.boundary_loops.is_empty() {
            return Ok(Classification::Decided(RegionPointLocation::Outside));
        }
        let predicates = decided!(point.predicate_evaluator(policy)?, Ok);
        let mut inside = false;
        let mut signed_depth = 0_isize;
        for (loop_index, boundary_loop) in self.data.boundary_loops.iter().enumerate() {
            if decided!(
                algebraic_point_outside_loop_bounds(&predicates, boundary_loop, policy)?,
                Ok
            ) {
                continue;
            }
            let fill_rule = self
                .data
                .authored_fill_rules()
                .map_or(FillRule::EvenOdd, |rules| rules[loop_index]);
            match classify_algebraic_point_against_retained_loop(
                boundary_loop,
                &predicates,
                fill_rule,
                certify_boundary,
                policy,
            )? {
                Classification::Decided(ContourPointLocation::Inside) => {
                    if let Some(roles) = &self.data.certified_loop_roles {
                        signed_depth += match roles[loop_index] {
                            CurveRegionLoopRole::Material => 1,
                            CurveRegionLoopRole::Hole => -1,
                        };
                    } else {
                        inside = !inside;
                    }
                }
                Classification::Decided(ContourPointLocation::Outside) => {}
                Classification::Decided(ContourPointLocation::Boundary) => {
                    return Ok(Classification::Decided(RegionPointLocation::Boundary));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        let inside = self
            .data
            .certified_loop_roles
            .as_ref()
            .map_or(inside, |_| signed_depth > 0);
        Ok(Classification::Decided(if inside {
            RegionPointLocation::Inside
        } else {
            RegionPointLocation::Outside
        }))
    }

    /// Classify one point without retaining native bounds for a later query.
    pub(crate) fn classify_point_raw(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RegionPointLocation>> {
        self.classify_point_using_native(point, policy, |region| {
            region.classify_point(point, policy)
        })
    }

    /// Validate topology and native admission on each query. The caller may reuse
    /// preparation for the supplied native region under this same policy.
    /// A declined native classification still falls back to retained loop evidence.
    pub(crate) fn classify_point_using_native<'a>(
        &'a self,
        point: &Point2,
        policy: &CurveContext,
        classify: impl FnOnce(&'a LineArcRegion2) -> Classification<RegionPointLocation>,
    ) -> CurveResult<Classification<RegionPointLocation>> {
        self.validate_regularized_topology_policy(policy)?;
        if self.has_regularized_filled_left_topology(policy) {
            match optional_query_evidence(self.native_line_arc_region(policy)?) {
                Classification::Decided(Some(region)) => {
                    if let Some(location) = decided!(optional_query_evidence(classify(region)), Ok)
                    {
                        return Ok(Classification::Decided(location));
                    }
                    // Native line/arc lowering is only a fast path.  Its
                    // coordinate-form arc predicates can remain undecided
                    // when retained rational-conic provenance still supplies
                    // a direct exact polynomial winding certificate.
                    return classify_point_against_retained_loops(
                        &self.data.boundary_loops,
                        point,
                        policy,
                        self.data.certified_loop_roles.as_deref(),
                        self.data.authored_fill_rules(),
                    );
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
                Classification::Decided(None) => {}
            }
        }
        let Some(native_loops) = decided!(self.native_boundary_loops(), Ok) else {
            return classify_point_against_retained_loops(
                &self.data.boundary_loops,
                point,
                policy,
                self.data.certified_loop_roles.as_deref(),
                self.data.authored_fill_rules(),
            );
        };
        if self
            .data
            .certified_loop_roles
            .as_ref()
            .is_some_and(|roles| roles.len() != native_loops.len())
            || self
                .data
                .authored_fill_rules()
                .is_some_and(|rules| rules.len() != native_loops.len())
        {
            return Err(CurveError::Topology(
                "curve-region loop semantics are inconsistent with native boundary loops".into(),
            ));
        }
        let native_bounds = decided!(self.native_boundary_bounds(policy), Ok);
        let mut inside = false;
        let mut signed_depth = 0_isize;
        for (index, boundary_loop) in native_loops.iter().enumerate() {
            if native_bounds.is_some_and(|bounds| {
                matches!(
                    bounds[index].contains_point_with_policy(point, policy),
                    Classification::Decided(false)
                )
            }) {
                continue;
            }
            let fill_rule = self
                .data
                .authored_fill_rules()
                .map_or(FillRule::EvenOdd, |rules| rules[index]);
            match classify_point_against_native_loop_after_bounds_with_fill_rule(
                boundary_loop,
                point,
                fill_rule,
                policy,
            )? {
                Classification::Decided(ContourPointLocation::Inside) => {
                    if let Some(roles) = &self.data.certified_loop_roles {
                        signed_depth += match roles[index] {
                            CurveRegionLoopRole::Material => 1,
                            CurveRegionLoopRole::Hole => -1,
                        };
                    } else {
                        inside = !inside;
                    }
                }
                Classification::Decided(ContourPointLocation::Outside) => {}
                Classification::Decided(ContourPointLocation::Boundary) => {
                    return Ok(Classification::Decided(RegionPointLocation::Boundary));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        let inside = self
            .data
            .certified_loop_roles
            .as_ref()
            .map_or(inside, |_| signed_depth > 0);
        Ok(Classification::Decided(if inside {
            RegionPointLocation::Inside
        } else {
            RegionPointLocation::Outside
        }))
    }

    /// Accumulate signed loop crossings on a ray from a known boundary event. Use the
    /// supplied source indices and parameter to identify the originating contact and
    /// check the ray direction. A refused slot for any loop blocks
    /// the entire winding vector.
    pub(crate) fn loop_windings_from_boundary_side_ray(
        &self,
        point: &Point2,
        direction_x: Real,
        direction_y: Real,
        direction_is_certified_nonzero: bool,
        source_crossing_direction: BezierLineCrossingDirection,
        source_loop_index: usize,
        source_fragment_index: usize,
        source_parameter: Option<&CurveParameter2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<i32>>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        let direction_squared = &direction_x * &direction_x + &direction_y * &direction_y;
        match real_sign(&direction_squared, policy) {
            Some(RealSign::Positive) => {}
            Some(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Some(RealSign::Negative) => {
                return Err(CurveError::Topology(
                    "boundary-side ray direction has a negative squared norm".into(),
                ));
            }
            None if direction_is_certified_nonzero => {}
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
        if source_loop_index >= self.data.boundary_loops.len()
            || source_fragment_index
                >= self.data.boundary_loops[source_loop_index]
                    .fragments()
                    .len()
        {
            return Err(CurveError::Topology(
                "boundary-side ray source is outside the retained region".into(),
            ));
        }

        let endpoint = Point2::new(point.x() + &direction_x, point.y() + &direction_y);
        let ray = BezierRay2 {
            line: LineSeg2::try_new(point.clone(), endpoint)?,
            direction_x,
            direction_y,
        };
        let source_tangent_contacts = retained_circle_tangent_contacts(
            &self.data.boundary_loops[source_loop_index].fragments()[source_fragment_index],
        );
        let mut windings = decided!(
            crate::storage::workspace(self.data.boundary_loops.len()),
            Ok
        );
        for (loop_index, boundary_loop) in self.data.boundary_loops.iter().enumerate() {
            let skipped_origin = Some(RetainedRayOriginContact {
                fragment_index: (loop_index == source_loop_index).then_some(source_fragment_index),
                parameter: source_parameter,
                crossing_direction: source_crossing_direction,
                tangent_contacts: source_tangent_contacts,
            });
            match classify_point_with_retained_ray_skipping_origin(
                boundary_loop,
                point,
                &ray,
                skipped_origin,
                policy,
            )? {
                Classification::Decided(RetainedRayWinding::Winding(winding)) => {
                    windings.push(winding);
                }
                Classification::Decided(RetainedRayWinding::Boundary) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        Ok(crate::policy::decided_after_work(windings))
    }

    /// Count each loop from the selected chord or cusp contact along the
    /// requested side ray. Omit incident origin contacts across all loops
    /// and retain later crossings. A zero direction or a ray through a
    /// nonrational fragment endpoint leaves the side ambiguous. A missing
    /// source or an off-chord origin invalidates the supplied certificate.
    /// Reserve one winding per loop and one evaluator per fragment of
    /// the current loop. Propagate refusal before returning any counts.
    pub(crate) fn algebraic_loop_windings_from_boundary_side_ray(
        &self,
        point: &RationalBezierAlgebraicPointImage2,
        direction_x: Real,
        direction_y: Real,
        source_loop_index: usize,
        source_fragment_index: usize,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<i32>>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        let direction_squared = &direction_x * &direction_x + &direction_y * &direction_y;
        match real_sign(&direction_squared, policy) {
            Some(RealSign::Positive) => {}
            Some(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Some(RealSign::Negative) => {
                return Err(CurveError::Topology(
                    "algebraic boundary-side ray has a negative squared norm".into(),
                ));
            }
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
        let Some(source_loop) = self.data.boundary_loops.get(source_loop_index) else {
            return Err(CurveError::Topology(
                "algebraic boundary-side ray source loop is missing".into(),
            ));
        };
        let Some(
            BezierSplitFragment2::AlgebraicChord(_)
            | BezierSplitFragment2::AlgebraicCuspSemicircle(_),
        ) = source_loop.fragments().get(source_fragment_index)
        else {
            return Err(CurveError::Topology(
                "algebraic boundary-side ray source is not a retained algebraic fragment".into(),
            ));
        };
        let point = decided!(point.predicate_evaluator(policy)?, Ok);
        let side_x = -direction_y.clone();
        let side_y = direction_x.clone();
        let mut windings = decided!(
            crate::storage::workspace(self.data.boundary_loops.len()),
            Ok
        );
        for (loop_index, boundary_loop) in self.data.boundary_loops.iter().enumerate() {
            let source = (loop_index == source_loop_index).then_some(source_fragment_index);
            let fragments = decided!(
                prepare_algebraic_ray_retained_fragments(boundary_loop, source, policy)?,
                Ok
            );
            match algebraic_ray_retained_fragments_admit_direction(
                &fragments, &point, &side_x, &side_y, policy,
            )? {
                Classification::Decided(true) => {}
                Classification::Decided(false) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            let winding = decided!(
                algebraic_ray_retained_fragments_winding(
                    &fragments,
                    &point,
                    &direction_x,
                    &direction_y,
                    source,
                    true,
                    policy,
                )?,
                Ok
            );
            windings.push(winding);
        }
        Ok(crate::policy::decided_after_work(windings))
    }

    /// Apply each loop’s fill rule to its signed winding, then combine the
    /// containing loops by role or parity. The vector is indexed in boundary order.
    pub(crate) fn region_location_from_loop_windings(
        &self,
        windings: &[i32],
    ) -> CurveResult<RegionPointLocation> {
        self.region_location_from_loop_winding_entries(
            windings.len(),
            windings
                .iter()
                .copied()
                .enumerate()
                .filter(|(_, winding)| *winding != 0),
        )
    }

    /// Classify from sparse winding entries with distinct, in-range loop indices.
    /// Omitted loops have zero winding. The declared loop count and stored role
    /// and fill metadata must agree with the region boundary.
    pub(crate) fn region_location_from_loop_winding_entries(
        &self,
        loop_count: usize,
        entries: impl IntoIterator<Item = (usize, i32)>,
    ) -> CurveResult<RegionPointLocation> {
        let windings_len = loop_count;
        if windings_len != self.data.boundary_loops.len()
            || self
                .data
                .certified_loop_roles
                .as_ref()
                .is_some_and(|roles| roles.len() != windings_len)
            || self
                .data
                .authored_fill_rules()
                .is_some_and(|rules| rules.len() != windings_len)
        {
            return Err(CurveError::Topology(
                "curve-region winding vector is inconsistent with boundary loops".into(),
            ));
        }
        let mut inside = false;
        let mut signed_depth = 0_isize;
        for (loop_index, winding) in entries {
            let fill_rule = self
                .data
                .authored_fill_rules()
                .map_or(FillRule::EvenOdd, |rules| rules[loop_index]);
            if winding_location(winding, fill_rule) != ContourPointLocation::Inside {
                continue;
            }
            if let Some(roles) = &self.data.certified_loop_roles {
                signed_depth += match roles[loop_index] {
                    CurveRegionLoopRole::Material => 1,
                    CurveRegionLoopRole::Hole => -1,
                };
            } else {
                inside = !inside;
            }
        }
        let inside = self
            .data
            .certified_loop_roles
            .as_ref()
            .map_or(inside, |_| signed_depth > 0);
        Ok(if inside {
            RegionPointLocation::Inside
        } else {
            RegionPointLocation::Outside
        })
    }

    /// Returns retained boundary loops.
    pub fn boundary_loops(&self) -> &[CurveRegionBoundaryLoop2] {
        &self.data.boundary_loops
    }

    /// Return the retained loops in evidence order. A unique region moves
    /// out its table. A shared region clones the loops and their populated
    /// caches, which can allocate without a recoverable storage error.
    pub fn into_boundary_loops(self) -> Vec<CurveRegionBoundaryLoop2> {
        match Shared::try_unwrap(self.data) {
            Ok(data) => data.boundary_loops,
            Err(data) => data.boundary_loops.clone(),
        }
    }

    /// Returns true when the region has no boundary loops.
    pub fn is_empty(&self) -> bool {
        self.data.boundary_loops.is_empty()
    }

    /// Returns the number of retained boundary loops.
    pub fn len(&self) -> usize {
        self.data.boundary_loops.len()
    }

    /// Returns true when any boundary loop retains non-native algebraic geometry.
    pub fn has_algebraic_fragments(&self) -> bool {
        self.data
            .boundary_loops
            .iter()
            .any(CurveRegionBoundaryLoop2::has_algebraic_fragments)
    }

    /// Sums the oriented loop areas when their Green integrals or line images
    /// are available. An exact empty region returns `Ok(Some(0))`. An
    /// unavailable integral can yield `Ok(None)`. An unresolved predicate can
    /// block the query. Cached areas retain the boundary's normalization qualification.
    pub fn signed_area(&self) -> crate::ExactCurveResult<Option<Real>> {
        crate::ExactCurveError::principal_query(
            crate::CurveOperation2::Classification,
            self.signed_area_with_policy(&crate::policy::principal_context()),
        )
    }

    /// [`Self::signed_area`] under an explicit predicate policy.
    pub(crate) fn signed_area_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<CurveOutcome<Classification<Option<Real>>>> {
        resolve_certified_operation(policy, |attempt| {
            crate::policy::classify_result_with_work(|| {
                self.validate_regularized_topology_policy(attempt)?;
                if let Some(area) = self.data.signed_area_cache.certified() {
                    return Ok(Classification::Decided(area.clone()));
                }
                self.signed_area_raw(attempt)
            })
        })
    }

    /// Require admissible topology evidence before resolving the policy-qualified signed
    /// area cache. Clone the optional integral while preserving any uncertainty.
    pub(crate) fn signed_area_raw(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Real>>> {
        self.validate_regularized_topology_policy(policy)?;
        resolve_cached_evaluation(&self.data.signed_area_cache, policy, |attempt| {
            self.compute_signed_area(attempt)
        })
        .map(|classification| classification.map(Clone::clone))
    }

    /// Returns exact material-minus-hole area when every loop has an implemented integral.
    ///
    /// Unlike [`Self::signed_area`], this query uses explicit/nesting-derived
    /// loop roles and ignores authored orientation. Nested material islands add
    /// area while owned holes subtract it.
    /// An exact empty region returns `Ok(Some(0))`. The active policy must
    /// admit the retained normalization evidence. Without a regularized
    /// orientation proof, check simplicity of each loop or its shortest
    /// structurally repeated unit. Count a simple unit once, except that
    /// even repetitions cancel under [parity fill](FillRule::EvenOdd).
    ///
    /// A missing integral or a unit proved non-simple returns `Ok(None)`.
    /// An inconclusive proof, refused workspace or interrupted operation
    /// blocks the query. A later attempt can retry on the same region.
    pub fn filled_area(&self) -> crate::ExactCurveResult<Option<Real>> {
        crate::ExactCurveError::principal_query(
            crate::CurveOperation2::Classification,
            self.filled_area_with_policy(&crate::policy::principal_context()),
        )
    }

    /// [`Self::filled_area`] under an explicit predicate policy.
    pub(crate) fn filled_area_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<CurveOutcome<Classification<Option<Real>>>> {
        resolve_certified_operation(policy, |attempt| {
            crate::policy::classify_result_with_work(|| self.filled_area_raw(attempt))
        })
    }

    /// Combine loop magnitudes by role, subtracting holes from material and returning
    /// zero for an empty region. Use regularized orientation evidence or check the
    /// authored fill rule. Reject inconsistent role or fill counts and propagate
    /// unavailable or uncertain measurements.
    pub(crate) fn filled_area_raw(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Real>>> {
        self.validate_regularized_topology_policy(policy)?;
        let mut magnitudes = decided!(
            crate::policy::classification_after_work(storage::workspace(self.len())),
            Ok
        );
        if self
            .data
            .authored_fill_rules()
            .is_some_and(|rules| rules.len() != self.data.boundary_loops.len())
        {
            return Err(CurveError::Topology(
                "curve-region filled-area fill rules are inconsistent with boundary loops".into(),
            ));
        }
        for (index, boundary_loop) in self.data.boundary_loops.iter().enumerate() {
            let area = match boundary_loop.signed_area_raw(policy)? {
                Classification::Decided(Some(area)) => area,
                Classification::Decided(None) => return Ok(Classification::Decided(None)),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            let fill_rule = self
                .data
                .authored_fill_rules()
                .map_or(FillRule::EvenOdd, |rules| rules[index]);
            let magnitude = match if self.has_regularized_filled_left_topology(policy) {
                absolute_nonzero_area(area, policy).map(|area| area.map(Some))?
            } else {
                curve_region_loop_filled_area_magnitude(boundary_loop, area, fill_rule, policy)?
            } {
                Classification::Decided(Some(magnitude)) => magnitude,
                Classification::Decided(None) => return Ok(Classification::Decided(None)),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            magnitudes.push(magnitude);
        }
        let roles = decided!(self.loop_roles_raw(policy)?, Ok);
        if roles.len() != magnitudes.len() {
            return Err(CurveError::Topology(
                "curve-region filled-area role count is inconsistent with boundary loops".into(),
            ));
        }
        let total =
            roles
                .into_iter()
                .zip(magnitudes)
                .fold(Real::zero(), |total, (role, magnitude)| match role {
                    CurveRegionLoopRole::Material => &total + &magnitude,
                    CurveRegionLoopRole::Hole => &total - &magnitude,
                });
        Ok(Classification::Decided(Some(total)))
    }

    /// Accumulate signed areas in traversal order, starting at zero. Propagate
    /// the first unavailable integral, uncertain classification or domain error.
    fn compute_signed_area(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Real>>> {
        let mut total = Real::zero();
        for boundary_loop in &self.data.boundary_loops {
            match boundary_loop.signed_area_raw(policy)? {
                Classification::Decided(Some(area)) => {
                    total = &total + &area;
                }
                Classification::Decided(None) => {
                    return Ok(Classification::Decided(None));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
        }
        Ok(Classification::Decided(Some(total)))
    }

    /// Borrow the complete native view, or remember that a retained fragment
    /// requires another classifier. Refusal or cancellation during conversion
    /// leaves the cell empty. The immutable fragment sequence fixes eligibility
    /// independently of the predicate policy.
    fn native_boundary_loops(&self) -> Classification<Option<&[BezierBoundaryLoop2]>> {
        decided!(crate::policy::poll_work());
        let view = self.data.native_boundary_loops.get_or_try_init(|| {
            let mut loops = storage::proof_slots(storage::workspace(self.len()))?;
            storage::proof_slots(crate::policy::poll_work())?;
            for boundary in &self.data.boundary_loops {
                let Some(native) = retained_loop_to_native(boundary)? else {
                    return storage::proof_slots(crate::policy::decided_after_work(None));
                };
                loops.push(native);
            }
            storage::proof_slots(storage::share_slice(loops)).map(Some)
        });
        crate::policy::classification_after_work(Classification::from(view.map(Option::as_deref)))
    }
}

/// Require a simple loop or a simple repeating unit. Even repetitions cancel under even-
/// odd fill. Otherwise count the absolute area of the unit once. A proved non-simple unit
/// has no reduction here. Copy and validate the unit before applying parity
/// so a failed reservation or unresolved join cannot yield zero area.
fn curve_region_loop_filled_area_magnitude(
    boundary_loop: &CurveRegionBoundaryLoop2,
    signed_area: Real,
    fill_rule: FillRule,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Real>>> {
    if let Some(period) = repeated_boundary_fragment_period(boundary_loop.fragments()) {
        let unit = decided!(
            crate::policy::classification_after_work(storage::copy(
                &boundary_loop.fragments()[..period]
            )),
            Ok
        );
        let base_loop = CurveRegionBoundaryLoop2::new(unit, policy)?;
        match represented_boundary_loop_is_simple(&base_loop, policy)? {
            Classification::Decided(true) => {}
            Classification::Decided(false) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        let repeat_count = boundary_loop.fragments().len() / period;
        if fill_rule == FillRule::EvenOdd && repeat_count.is_multiple_of(2) {
            return Ok(Classification::Decided(Some(Real::zero())));
        }
        let base_area = match base_loop.signed_area_raw(policy)? {
            Classification::Decided(Some(area)) => area,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        return absolute_nonzero_area(base_area, policy).map(|area| area.map(Some));
    }

    match represented_boundary_loop_is_simple(boundary_loop, policy)? {
        Classification::Decided(true) => {
            absolute_nonzero_area(signed_area, policy).map(|area| area.map(Some))
        }
        Classification::Decided(false) => Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
    }
}

/// Find the shortest fragment prefix repeated exactly two or more times by structural
/// equality. Equivalent paths with different subdivisions may go unrecognized.
fn repeated_boundary_fragment_period(fragments: &[BezierSplitFragment2]) -> Option<usize> {
    let len = fragments.len();
    (1..=len / 2).find(|period| {
        len.is_multiple_of(*period)
            && fragments
                .iter()
                .enumerate()
                .all(|(index, fragment)| fragment == &fragments[index % period])
    })
}

/// Take the magnitude only after deciding strict orientation. Zero leaves the boundary
/// ambiguous and an undecided sign retains sign uncertainty.
fn absolute_nonzero_area(area: Real, policy: &CurveContext) -> CurveResult<Classification<Real>> {
    Ok(match real_sign(&area, policy) {
        Some(RealSign::Negative) => Classification::Decided(Real::zero() - area),
        Some(RealSign::Positive) => Classification::Decided(area),
        Some(RealSign::Zero) => Classification::Uncertain(UncertaintyReason::Boundary),
        None => Classification::Uncertain(UncertaintyReason::RealSign),
    })
}

/// Try to certify a simple represented loop by checking individual spans and pair
/// contacts. Reject overlaps or contacts beyond the ordinary joins. A retained
/// span needs a directed line certificate. Keep the reason for a missing
/// certificate or pair proof, including an interrupted projection.
fn represented_boundary_loop_is_simple(
    boundary_loop: &CurveRegionBoundaryLoop2,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    let mut curves = decided!(
        crate::policy::classification_after_work(storage::workspace(boundary_loop.len())),
        Ok
    );
    for fragment in boundary_loop.fragments() {
        match fragment {
            BezierSplitFragment2::Materialized { curve, .. } => {
                match curve.certified_injective_image(policy)? {
                    Classification::Decided(true) => {}
                    Classification::Decided(false) => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
                curves.push(Curve2::try_from(curve.clone())?);
            }
            _ => {
                let line = decided!(retained_line_fragment_segment(fragment, policy)?, Ok);
                curves.push(Curve2::try_from(line)?);
            }
        }
    }
    let path = match CurvePath2::try_new_raw(curves, policy) {
        Ok(path) => path,
        Err(ExactCurveError::Invalid { cause, .. }) => return Err(cause),
        Err(ExactCurveError::Blocked(blocker)) => {
            return Ok(Classification::Uncertain(blocker.reason()));
        }
    };
    let evidence = match path.intersect_path_raw(&path, policy) {
        Ok(evidence) => evidence,
        Err(ExactCurveError::Invalid { cause, .. }) => return Err(cause),
        Err(ExactCurveError::Blocked(blocker)) => {
            return Ok(Classification::Uncertain(blocker.reason()));
        }
    };

    if let Some(blocker) = evidence
        .blockers()
        .iter()
        .find(|blocker| blocker.first_curve_index() < blocker.second_curve_index())
    {
        let reason = blocker.blocker().kind().uncertainty_reason();
        return Ok(Classification::Uncertain(reason));
    }
    if evidence
        .overlaps()
        .iter()
        .any(|overlap| overlap.first_curve_index() < overlap.second_curve_index())
    {
        return Ok(Classification::Decided(false));
    }
    for contact in evidence
        .contacts()
        .iter()
        .filter(|contact| contact.first_curve_index() < contact.second_curve_index())
    {
        match curve_path_contact_is_ordinary_adjacent_endpoint(&path, contact, policy) {
            Classification::Decided(true) => {}
            Classification::Decided(false) => return Ok(Classification::Decided(false)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    Ok(Classification::Decided(true))
}

/// Compare the contact parameters with the end and start of consecutive spans, including
/// the last-to-first join. Preserve uncertainty in those comparisons.
fn curve_path_contact_is_ordinary_adjacent_endpoint(
    path: &CurvePath2,
    contact: &CurvePathIntersectionContact2,
    policy: &CurveContext,
) -> Classification<bool> {
    let first_index = contact.first_curve_index();
    let second_index = contact.second_curve_index();
    let consecutive = (second_index == first_index + 1).then(|| {
        (
            path.curves()[first_index].parameter_domain().end(),
            path.curves()[second_index].parameter_domain().start(),
        )
    });
    let closing = (first_index == 0 && second_index + 1 == path.curves().len()).then(|| {
        (
            path.curves()[first_index].parameter_domain().start(),
            path.curves()[second_index].parameter_domain().end(),
        )
    });
    if consecutive.is_none() && closing.is_none() {
        return Classification::Decided(false);
    }
    let (Ok(Classification::Decided(first)), Ok(Classification::Decided(second))) = (
        contact.contact().first().parameter_with_policy(policy),
        contact.contact().second().parameter_with_policy(policy),
    ) else {
        return Classification::Uncertain(UncertaintyReason::Ordering);
    };
    let mut uncertain = false;
    for (expected_first, expected_second) in consecutive.into_iter().chain(closing) {
        match (
            first
                .cmp_by_refinement(expected_first, policy)
                .ok()
                .and_then(|r| match r {
                    Classification::Decided(r) => Some(r),
                    _ => None,
                }),
            second
                .cmp_by_refinement(expected_second, policy)
                .ok()
                .and_then(|r| match r {
                    Classification::Decided(r) => Some(r),
                    _ => None,
                }),
        ) {
            (Some(std::cmp::Ordering::Equal), Some(std::cmp::Ordering::Equal)) => {
                return Classification::Decided(true);
            }
            (Some(_), Some(_)) => {}
            _ => uncertain = true,
        }
    }
    if uncertain {
        Classification::Uncertain(UncertaintyReason::Ordering)
    } else {
        Classification::Decided(false)
    }
}

/// Attribute an affine transport failure to the rational Bézier region path.
/// The error constructor keeps uncertain projections as typed blockers.
fn affine_region_error(cause: CurveError) -> ExactCurveError {
    ExactCurveError::invalid(
        CurveOperation2::Transformation,
        CurveFamily2::RationalBezier,
        cause,
    )
}

/// Transport one fragment with a certified similarity and a fresh cache of
/// support images. Shared region transforms reuse a cache across fragments.
pub(crate) fn transform_curve_fragment_similarity(
    fragment: &BezierSplitFragment2,
    transform: &crate::Similarity2,
    policy: &CurveContext,
) -> ExactCurveResult<BezierSplitFragment2> {
    let (m00, m01, m10, m11, tx, ty) = transform.affine_components();
    let similarity = std::cell::OnceCell::from(Ok(transform.clone()));
    transform_retained_region_fragment(
        fragment,
        m00,
        m01,
        m10,
        m11,
        tx,
        ty,
        &similarity,
        &mut BezierAlgebraicCuspSemicircleSimilarityCache2::default(),
        policy,
    )
}

/// Transform a retained fragment with one affine map per region. Reuse its
/// similarity certificate and support images across cuts. Selected branches,
/// parallels, selected circles and fibers require a similarity here. Chords
/// also admit general affine transport when their endpoint families allow it.
/// Rebuild selected images on the new chart. Refused endpoint storage
/// blocks the operation without transferring old point or tangent caches.
/// Failure to box a transformed graph blocks the transformation even if
/// its new map and endpoints have already been computed.
/// Cache the complete similarity decision. A general affine path may
/// proceed without that proof, but a required similarity must distinguish
/// a disproved Gram condition from an undecided one. Work denial is terminal.
#[allow(clippy::too_many_arguments)]
fn transform_retained_region_fragment<'a>(
    fragment: &BezierSplitFragment2,
    m00: &Real,
    m01: &Real,
    m10: &Real,
    m11: &Real,
    tx: &Real,
    ty: &Real,
    similarity: &'a std::cell::OnceCell<CurveResult<crate::Similarity2>>,
    semicircle_similarity_cache: &mut BezierAlgebraicCuspSemicircleSimilarityCache2<'a>,
    policy: &CurveContext,
) -> ExactCurveResult<BezierSplitFragment2> {
    let decision = similarity.get_or_init(|| {
        crate::Similarity2::try_from_real_affine(
            m00.clone(),
            m01.clone(),
            m10.clone(),
            m11.clone(),
            tx.clone(),
            ty.clone(),
        )
    });
    let family = match fragment {
        BezierSplitFragment2::Polynomial(_) => CurveFamily2::ImplicitPolynomial,
        _ => CurveFamily2::RationalBezier,
    };
    let similarity = decision.as_ref().map_err(|cause| match cause {
        CurveError::InvalidSimilarityTransform => ExactCurveError::blocked(
            CurveOperation2::Transformation,
            family,
            UncertaintyReason::Unsupported,
        ),
        cause => ExactCurveError::invalid(CurveOperation2::Transformation, family, cause.clone()),
    });
    match fragment {
        BezierSplitFragment2::Polynomial(branch) => {
            let similarity = similarity?;
            let transformed = Curve2::from_polynomial_branch(
                (**branch).clone(),
                CurveOperation2::Transformation,
            )?
            .transform_similarity_with_policy(similarity, policy)?
            .into_value();
            ExactCurveError::decided_for(
                CurveOperation2::Transformation,
                CurveFamily2::ImplicitPolynomial,
                BezierSplitFragment2::polynomial(
                    transformed
                        .polynomial_branch()
                        .expect("a similarity retains the selected branch")
                        .clone(),
                ),
            )
        }

        BezierSplitFragment2::Materialized { start, end, curve } => {
            Ok(BezierSplitFragment2::Materialized {
                start: start.clone(),
                end: end.clone(),
                curve: transform_region_subcurve(
                    curve,
                    m00,
                    m01,
                    m10,
                    m11,
                    tx,
                    ty,
                    crate::error::optional_exact_proof(similarity)?,
                )?,
            })
        }
        BezierSplitFragment2::RetainedBezier {
            reversed,
            start,
            end,
            source_curve: source,
            ..
        } => {
            let source = transform_region_subcurve(
                source,
                m00,
                m01,
                m10,
                m11,
                tx,
                ty,
                crate::error::optional_exact_proof(similarity)?,
            )?;
            Ok(BezierSplitFragment2::RetainedBezier {
                reversed: *reversed,
                start: start.clone(),
                end: end.clone(),
                start_image: BezierAlgebraicEndpointImage2::for_boundary(&source, start, policy)
                    .map_err(affine_region_error)?,
                end_image: BezierAlgebraicEndpointImage2::for_boundary(&source, end, policy)
                    .map_err(affine_region_error)?,
                source_curve: source,
            })
        }
        BezierSplitFragment2::AnalyticParallel(fragment) => {
            let parallel = fragment
                .parallel()
                .transform_similarity(similarity?)
                .map_err(affine_region_error)?;
            Ok(BezierSplitFragment2::AnalyticParallel(
                crate::BezierParallelFragment2::from_certified_range(
                    parallel,
                    fragment.range().clone(),
                    fragment.is_reversed(),
                ),
            ))
        }
        BezierSplitFragment2::AlgebraicChord(chord) => {
            let similarity = crate::error::optional_exact_proof(similarity)?;
            match if let Some(similarity) = similarity {
                semicircle_similarity_cache.chord(chord, similarity, policy)
            } else {
                chord.transform_affine(m00, m01, m10, m11, tx, ty, policy)
            }
            .map_err(affine_region_error)?
            {
                Classification::Decided(transformed) => {
                    Ok(BezierSplitFragment2::AlgebraicChord(transformed))
                }
                Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
                    CurveOperation2::Transformation,
                    CurveFamily2::RationalBezier,
                    reason,
                )),
            }
        }
        BezierSplitFragment2::AlgebraicCuspSemicircle(fragment) => {
            Ok(BezierSplitFragment2::AlgebraicCuspSemicircle(
                fragment
                    .transform_similarity_cached(similarity?, semicircle_similarity_cache)
                    .map_err(affine_region_error)?,
            ))
        }
        BezierSplitFragment2::SelectedFiber(fragment) => {
            let transform = similarity?;
            let source = match fragment.source() {
                BezierSelectedFiberSource2::Rational(curve) => {
                    BezierSelectedFiberSource2::Rational(
                        curve
                            .transform_similarity(transform)
                            .map_err(affine_region_error)?,
                    )
                }
                BezierSelectedFiberSource2::AnalyticParallel(parallel) => {
                    BezierSelectedFiberSource2::AnalyticParallel(
                        parallel
                            .transform_similarity(transform)
                            .map_err(affine_region_error)?,
                    )
                }
            };
            let (source_start, source_end) = if fragment.is_reversed() {
                (fragment.end_point(), fragment.start_point())
            } else {
                (fragment.start_point(), fragment.end_point())
            };
            let transformed_start = CurvePoint2::from(
                crate::BezierSimilarityPoint2::new(source_start.clone(), transform.clone(), policy)
                    .map_err(affine_region_error)?,
            );
            let transformed_end = CurvePoint2::from(
                crate::BezierSimilarityPoint2::new(source_end.clone(), transform.clone(), policy)
                    .map_err(affine_region_error)?,
            );
            let transformed = BezierSplitFragment2::SelectedFiber(
                crate::bezier_split::BezierSelectedFiberFragment2::new(
                    source,
                    fragment.range().clone(),
                    transformed_start,
                    transformed_end,
                ),
            );
            if fragment.is_reversed() {
                transformed.reversed().map_err(affine_region_error)
            } else {
                Ok(transformed)
            }
        }
    }
}

/// Map the native control data under the given affine coefficients, preserving weights.
/// Use the certified similarity when available to transport compatible provenance.
#[allow(clippy::too_many_arguments)]
fn transform_region_subcurve(
    curve: &BezierSubcurve2,
    m00: &Real,
    m01: &Real,
    m10: &Real,
    m11: &Real,
    tx: &Real,
    ty: &Real,
    similarity: Option<&crate::Similarity2>,
) -> ExactCurveResult<BezierSubcurve2> {
    let failure = |cause| {
        ExactCurveError::invalid(
            CurveOperation2::Transformation,
            crate::curve_support::subcurve_family(curve),
            cause,
        )
    };
    let point = |point: &Point2| {
        point
            .affine_image([m00, m01, m10, m11, tx, ty])
            .map_err(failure)
    };
    match curve {
        BezierSubcurve2::Quadratic(curve) => {
            if let Some(similarity) = similarity {
                return curve
                    .transform_similarity_with_retained_provenance(similarity)
                    .map(BezierSubcurve2::Quadratic)
                    .map_err(failure);
            }
            curve
                .transform_affine(m00, m01, m10, m11, tx, ty)
                .map(BezierSubcurve2::Quadratic)
                .map_err(failure)
        }
        BezierSubcurve2::Cubic(curve) => Ok(BezierSubcurve2::Cubic(CubicBezier2::new(
            point(curve.start())?,
            point(curve.control1())?,
            point(curve.control2())?,
            point(curve.end())?,
        ))),
        BezierSubcurve2::RationalQuadratic(curve) => {
            if let Some(similarity) = similarity {
                return curve
                    .transform_similarity_with_retained_provenance(similarity)
                    .map(BezierSubcurve2::RationalQuadratic)
                    .map_err(failure);
            }
            Ok(BezierSubcurve2::RationalQuadratic(
                RationalQuadraticBezier2::try_new(
                    point(curve.start())?,
                    point(curve.control())?,
                    point(curve.end())?,
                    curve.start_weight().clone(),
                    curve.control_weight().clone(),
                    curve.end_weight().clone(),
                )
                .map_err(failure)?,
            ))
        }
        BezierSubcurve2::Rational(curve) => Ok(BezierSubcurve2::Rational(
            if let Some(similarity) = similarity {
                curve.transform_similarity(similarity)
            } else {
                curve.transformed_affine([m00, m01, m10, m11, tx, ty])
            }
            .map_err(failure)?,
        )),
    }
}

/// Positive material loops and negative hole loops put material on
/// the left. Reject mismatched evidence or proved zero area as invalid.
/// A provisional zero leaves the side undecided. Only a certified
/// zero proves degeneracy. Propagate resource refusals without
/// returning a prefix of the side table.
fn filled_sides_from_roles_and_areas(
    roles: &[CurveRegionLoopRole],
    signed_areas: &[Real],
    policy: &CurveContext,
) -> CurveResult<Classification<Shared<[bool]>>> {
    if roles.len() != signed_areas.len() {
        return Err(CurveError::Topology(
            "curved-region role and orientation evidence counts differ".into(),
        ));
    }
    let mut sides = decided!(storage::workspace(roles.len()), Ok);
    for (role, area) in roles.iter().zip(signed_areas) {
        sides.push(match decided!(classified_real_sign(area, policy), Ok) {
            RealSign::Positive => *role == CurveRegionLoopRole::Material,
            RealSign::Negative => *role == CurveRegionLoopRole::Hole,
            RealSign::Zero if policy.retained_object_policy() != policy.strict_counterpart() => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            RealSign::Zero => {
                return Err(CurveError::Topology(
                    "curved-region boundary loop has zero signed area".into(),
                ));
            }
        });
    }
    Ok(storage::share_slice(sides))
}

/// Reserve one scratch slot per source across the supplied loops, then
/// sort only the IDs. A repeated ID is a topology error. Count overflow
/// and reservation failure return `StorageUnavailable` before comparison.
fn validate_unique_arrangement_source_indices<'a>(
    sources: impl Iterator<Item = &'a [CurveRegionFragmentSource2]> + Clone,
    error: &str,
) -> CurveResult<()> {
    let count = sources
        .clone()
        .try_fold(0usize, |sum, row| sum.checked_add(row.len()))
        .ok_or(CurveError::StorageUnavailable)?;
    if count < 2 {
        return Ok(());
    }
    let mut indices = storage::require_slots(storage::workspace(count))?;
    for row in sources {
        indices.extend(row.iter().map(|source| source.arrangement_fragment_index()));
    }
    indices.sort_unstable();
    if indices.windows(2).any(|window| window[0] == window[1]) {
        return Err(CurveError::Topology(error.into()));
    }
    Ok(())
}

/// Assemble the exact line images in loop order. An unsupported edge rules out this
/// specialization. A resource failure stops immediately. Otherwise preserve the first
/// unresolved predicate if no later edge proves the specialization inapplicable.
fn retained_line_loop_to_contour(
    boundary_loop: &CurveRegionBoundaryLoop2,
    policy: &CurveContext,
) -> CurveResult<Classification<Contour2>> {
    let mut segments = decided!(storage::workspace(boundary_loop.len()), Ok);
    let mut blocker = None;
    for fragment in boundary_loop.fragments() {
        let line = match crate::policy::classification_after_work(retained_line_fragment_segment(
            fragment, policy,
        )?) {
            Classification::Decided(line) => line,
            Classification::Uncertain(reason)
                if reason == UncertaintyReason::Unsupported || reason.is_resource_failure() =>
            {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(reason) => {
                blocker.get_or_insert(reason);
                continue;
            }
        };
        segments.push(Segment2::Line(line));
    }
    if let Some(reason) = blocker {
        return Ok(Classification::Uncertain(reason));
    }
    Contour2::try_new(segments).map(Classification::Decided)
}

/// Returns exact line-segment endpoints for a retained line-image fragment.
///
/// A whole-chart line fit proves coverage. Require consistent traversal
/// as well before exporting the directed chord. A retained trim or
/// parallel must justify the range actually used. Algebraic endpoints
/// require exact witnesses or replay against the original source.
/// A declined traversal proof leaves the source intact. Resource failure
/// blocks the query even when another representation could be tried.
fn retained_line_fragment_endpoints(
    fragment: &BezierSplitFragment2,
    policy: &CurveContext,
) -> CurveResult<Classification<(Point2, Point2)>> {
    match fragment {
        BezierSplitFragment2::Polynomial(_) => {
            Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
        }
        BezierSplitFragment2::Materialized { curve, .. } => {
            let fit = match subcurve_fit_exact_line_image(curve, policy)? {
                Classification::Decided(BezierLineImageFitRelation::Fit(fit)) => fit,
                Classification::Decided(BezierLineImageFitRelation::NotLine) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            decided!(
                native_fragments::certify_materialized_line_traversal(curve, policy)?,
                Ok
            );
            Ok(Classification::Decided((
                fit.line().start().clone(),
                fit.line().end().clone(),
            )))
        }
        BezierSplitFragment2::RetainedBezier {
            reversed,
            start,
            end,
            source_curve,
            start_image,
            end_image,
        } => {
            match subcurve_fit_exact_line_image(source_curve, policy)? {
                Classification::Decided(BezierLineImageFitRelation::Fit(_)) => {}
                Classification::Decided(BezierLineImageFitRelation::NotLine) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            decided!(
                native_fragments::certify_retained_line_traversal(
                    source_curve,
                    start,
                    end,
                    policy
                )?,
                Ok
            );
            let start = decided!(
                retained_bezier_endpoint_point(start, start_image.as_ref(), source_curve, policy,),
                Ok
            );
            let end = decided!(
                retained_bezier_endpoint_point(end, end_image.as_ref(), source_curve, policy),
                Ok
            );
            let points = if *reversed {
                (end, start)
            } else {
                (start, end)
            };
            Ok(Classification::Decided(points))
        }
        BezierSplitFragment2::AnalyticParallel(fragment) => {
            let source = match fragment.parallel().source() {
                BezierParallelSource2::Quadratic(curve) => {
                    BezierSubcurve2::Quadratic(curve.clone())
                }
                BezierParallelSource2::Cubic(curve) => BezierSubcurve2::Cubic(curve.clone()),
                BezierParallelSource2::Rational(curve) => BezierSubcurve2::Rational(curve.clone()),
            };
            let relation = subcurve_fit_exact_line_image(&source, policy)?;
            match relation {
                Classification::Decided(BezierLineImageFitRelation::Fit(_)) => {}
                Classification::Decided(BezierLineImageFitRelation::NotLine) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            let Some((start_parameter, end_parameter)) = fragment.range().scalar_endpoints() else {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            };
            decided!(
                native_fragments::certify_retained_line_traversal(
                    &source,
                    fragment.range().start(),
                    fragment.range().end(),
                    policy,
                )?,
                Ok
            );
            let start = decided!(
                fragment
                    .parallel()
                    .point_at_with_policy(start_parameter, policy)?,
                Ok
            );
            let end = decided!(
                fragment
                    .parallel()
                    .point_at_with_policy(end_parameter, policy)?,
                Ok
            );
            Ok(Classification::Decided(if fragment.is_reversed() {
                (end, start)
            } else {
                (start, end)
            }))
        }
        BezierSplitFragment2::AlgebraicChord(chord) => {
            chord.validate_policy(policy)?;
            decided!(chord.consume_policy(policy), Ok);
            let line = if let Some(line) = chord.exact_line() {
                line
            } else {
                let start = decided!(retained_native_line_point(chord.start(), policy)?, Ok);
                let end = decided!(retained_native_line_point(chord.end(), policy)?, Ok);
                LineSeg2::try_new(start, end)?
            };
            Ok(Classification::Decided((
                line.start().clone(),
                line.end().clone(),
            )))
        }
        BezierSplitFragment2::AlgebraicCuspSemicircle(_) => {
            Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
        }
        BezierSplitFragment2::SelectedFiber(fragment) => {
            let Some(source) = fragment.rational_curve() else {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            };
            // The source's line-image and monotonicity certificates cover its
            // unit chart. A restriction inside that chart has exactly the
            // segment between its endpoints; collinearity alone would miss
            // excursions beyond the endpoints of a nonmonotone restriction.
            for (endpoint, limit, outside) in [
                (
                    fragment.range().start(),
                    Real::zero(),
                    std::cmp::Ordering::Less,
                ),
                (
                    fragment.range().end(),
                    Real::one(),
                    std::cmp::Ordering::Greater,
                ),
            ] {
                match endpoint.cmp_by_refinement(&limit.into(), policy)? {
                    Classification::Decided(order) if order == outside => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                    }
                    Classification::Decided(_) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            let line = match source.fit_exact_line_image_with_policy(policy)? {
                Classification::Decided(BezierLineImageFitRelation::Fit(fit)) => fit,
                Classification::Decided(BezierLineImageFitRelation::NotLine) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            };
            let axis = match compare_reals(line.line().start().x(), line.line().end().x(), policy) {
                Some(std::cmp::Ordering::Equal) => crate::Axis2::Y,
                Some(_) => crate::Axis2::X,
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            };
            match source.axis_monotonicity_classified(axis, policy)? {
                Classification::Decided(true) => {}
                Classification::Decided(false) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
            let start = decided!(
                retained_native_line_point(fragment.start_point(), policy)?,
                Ok
            );
            Ok(retained_native_line_point(fragment.end_point(), policy)?.map(|end| (start, end)))
        }
    }
}

/// Borrow the exact endpoint or project its scalar witnesses without replacing
/// the selected endpoint. A missing pair is unsupported. Refused storage or
/// work must reach the caller even when another chart exists.
pub(crate) fn retained_native_line_point(
    point: &CurvePoint2,
    policy: &CurveContext,
) -> CurveResult<Classification<Point2>> {
    let represented = match point {
        CurvePoint2(CurvePointData2::Exact(point)) => Classification::Decided(Some(point.clone())),
        CurvePoint2(CurvePointData2::Algebraic(point)) => {
            Classification::Decided(point.exact_point(policy)?)
        }
        CurvePoint2(CurvePointData2::AlgebraicChordPair(point)) => {
            point.exact_represented_point(policy)?
        }
        CurvePoint2(CurvePointData2::Endpoint(endpoint)) => match endpoint.resolve(policy)? {
            Classification::Decided(Some(point)) => {
                return retained_native_line_point(&point, policy);
            }
            Classification::Decided(None) => Classification::Decided(None),
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        },
        _ => Classification::Decided(None),
    };
    Ok(match represented {
        Classification::Decided(Some(point)) => Classification::Decided(point),
        Classification::Decided(None) => Classification::Uncertain(UncertaintyReason::Unsupported),
        Classification::Uncertain(reason) => Classification::Uncertain(reason),
    })
}

/// Construct the directed line from the admitted endpoints. Transport the affine support
/// and signed offset evidence when present, accounting for reversal.
pub(crate) fn retained_line_fragment_segment(
    fragment: &BezierSplitFragment2,
    policy: &CurveContext,
) -> CurveResult<Classification<LineSeg2>> {
    let endpoints = decided!(retained_line_fragment_endpoints(fragment, policy)?, Ok);
    // Endpoint admission above proves the represented image. When the source
    // also retains an affine line chart, transport its support and signed offset
    // relation through this selected interval instead of discarding that proof.
    let native_line = |curve: &BezierSubcurve2| match curve {
        BezierSubcurve2::Quadratic(curve) => curve.retained_exact_line_image().cloned(),
        BezierSubcurve2::Rational(curve) => curve.retained_exact_line_image().cloned(),
        _ => None,
    };
    let source = match fragment {
        BezierSplitFragment2::Materialized { curve, .. } => {
            native_line(curve).map(|line| (line, false))
        }
        BezierSplitFragment2::RetainedBezier {
            source_curve,
            reversed,
            ..
        } => native_line(source_curve).map(|line| (line, *reversed)),
        BezierSplitFragment2::AnalyticParallel(fragment) => {
            let source = match fragment.parallel().source() {
                crate::BezierParallelSource2::Quadratic(curve) => curve.retained_exact_line_image(),
                crate::BezierParallelSource2::Rational(curve) => curve.retained_exact_line_image(),
                crate::BezierParallelSource2::Cubic(_) => None,
            };
            source
                .map(|line| line.offset_left(fragment.parallel().distance().clone()))
                .transpose()?
                .map(|line| (line, fragment.is_reversed()))
        }
        BezierSplitFragment2::SelectedFiber(fragment) => fragment
            .rational_curve()
            .and_then(RationalBezier2::retained_exact_line_image)
            .cloned()
            .map(|line| (line, fragment.is_reversed())),
        BezierSplitFragment2::AlgebraicChord(chord) => chord.exact_line().map(|line| (line, false)),
        BezierSplitFragment2::AlgebraicCuspSemicircle(_) | BezierSplitFragment2::Polynomial(_) => {
            None
        }
    };
    if let Some((line, reversed)) = source {
        return line
            .fragment_between_with_certified_direction(endpoints.0, endpoints.1, reversed)
            .map(Classification::Decided);
    }
    LineSeg2::try_new(endpoints.0, endpoints.1).map(Classification::Decided)
}

/// Dispatch to the source family’s exact line-image recognizer on its whole unit chart. A
/// fit bounds the image. Directed reconstruction also needs a traversal proof.
fn subcurve_fit_exact_line_image(
    curve: &BezierSubcurve2,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierLineImageFitRelation>> {
    match curve {
        BezierSubcurve2::Quadratic(curve) => curve.fit_exact_line_image_with_policy(policy),
        BezierSubcurve2::Cubic(curve) => curve.fit_exact_line_image_with_policy(policy),
        BezierSubcurve2::RationalQuadratic(curve) => curve.fit_exact_line_image_with_policy(policy),
        BezierSubcurve2::Rational(curve) => curve.fit_exact_line_image_with_policy(policy),
    }
}

/// Evaluate a scalar parameter on the source chart or reuse the retained algebraic endpoint
/// image. Missing image evidence or a failed image lookup leaves the boundary unresolved.
fn retained_bezier_endpoint_point(
    parameter: &BezierParameter2,
    image: Option<&crate::BezierAlgebraicEndpointImage2>,
    source_curve: &BezierSubcurve2,
    policy: &CurveContext,
) -> Classification<Point2> {
    match parameter {
        BezierParameter2::Exact(value) => source_curve.point_at_affine_with_policy(value, policy),
        BezierParameter2::Algebraic(_) => {
            let Some(image) = image else {
                return Classification::Uncertain(UncertaintyReason::Boundary);
            };
            let point = match crate::policy::classify_resource_errors(image.point()) {
                Ok(Classification::Decided(point)) => point,
                Ok(Classification::Uncertain(reason)) => return Classification::Uncertain(reason),
                Err(_) => return Classification::Uncertain(UncertaintyReason::Boundary),
            };
            match point.exact_point(policy) {
                Ok(Some(point)) => Classification::Decided(point),
                Ok(None) => Classification::Uncertain(UncertaintyReason::Unsupported),
                Err(error) => crate::policy::projection_failure(error),
            }
        }
    }
}

/// Clone materialized charts in traversal order. A retained or selected
/// fragment declines the native view. Failure to store the charts stops
/// conversion before the caller can cache a structural decline.
fn retained_loop_to_native(
    boundary_loop: &CurveRegionBoundaryLoop2,
) -> Result<Option<BezierBoundaryLoop2>, UncertaintyReason> {
    let mut fragments = storage::proof_slots(storage::workspace(boundary_loop.fragments().len()))?;
    storage::proof_slots(crate::policy::poll_work())?;
    for fragment in boundary_loop.fragments() {
        let BezierSplitFragment2::Materialized { curve, .. } = fragment else {
            return Ok(None);
        };
        fragments.push(curve.clone());
    }
    Ok(Some(BezierBoundaryLoop2 { fragments }))
}

/// Reconstruct line and circular arcs in traversal order under the supplied fill rule. The
/// loop carries the connectivity evidence for the assembled contour. Reserve
/// every segment slot before converting the first fragment.
fn retained_native_loop_to_contour(
    boundary_loop: &CurveRegionBoundaryLoop2,
    fill_rule: FillRule,
    policy: &CurveContext,
) -> CurveResult<Classification<Contour2>> {
    let mut segments = decided!(storage::workspace(boundary_loop.len()), Ok);
    for fragment in boundary_loop.fragments() {
        let segment = retained_native_fragment_segment(fragment, policy)?;
        match segment {
            Classification::Decided(segment) => segments.push(segment),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    Ok(Classification::Decided(
        boundary_loop.native_contour_from_segments(segments, fill_rule, policy),
    ))
}

impl BezierSubcurve2 {
    /// Return a certified polynomial area directly. Resolve rational area under the
    /// requested policy, keeping the receipt, missing reductions and uncertainty
    /// distinct.
    #[cfg(test)]
    pub(crate) fn signed_area_contribution(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<CurveOutcome<Classification<Option<Real>>>> {
        match self {
            Self::Quadratic(curve) => {
                return curve.signed_area_contribution().map(certified_measurement);
            }
            Self::Cubic(curve) => {
                return curve.signed_area_contribution().map(certified_measurement);
            }
            Self::RationalQuadratic(_) | Self::Rational(_) => {}
        }
        resolve_certified_operation(policy, |attempt| self.signed_area_contribution_raw(attempt))
    }

    /// Compute one area attempt without a receipt. For a general rational span with no
    /// closed reduction, try proving it traces a line before returning an unavailable
    /// area.
    #[cfg(test)]
    pub(crate) fn signed_area_contribution_raw(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Real>>> {
        match self {
            Self::Quadratic(curve) => curve
                .signed_area_contribution()
                .map(|area| Classification::Decided(Some(area))),
            Self::Cubic(curve) => curve
                .signed_area_contribution()
                .map(|area| Classification::Decided(Some(area))),
            Self::RationalQuadratic(curve) => curve
                .signed_area_contribution()
                .map(Classification::Decided),
            Self::Rational(curve) => match curve.signed_area_contribution()? {
                Some(area) => Ok(Classification::Decided(Some(area))),
                None => rational_line_signed_area_contribution(curve, policy),
            },
        }
    }

    /// Certify polynomial moments directly and let the policy resolve rational reductions
    /// and line cases. Preserve unavailable moments and undecided predicates separately.
    #[cfg(test)]
    pub(crate) fn area_moments_contribution(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<CurveOutcome<Classification<Option<BezierAreaMoments2>>>> {
        match self {
            Self::Quadratic(curve) => {
                return curve.area_moments_contribution().map(certified_measurement);
            }
            Self::Cubic(curve) => {
                return curve.area_moments_contribution().map(certified_measurement);
            }
            Self::RationalQuadratic(_) | Self::Rational(_) => {}
        }
        resolve_certified_operation(policy, |attempt| {
            self.area_moments_contribution_raw(attempt)
        })
    }

    /// Integrate polynomial spans directly. For either rational family with no symbolic
    /// triple, try the oriented chord after proving collinearity.
    pub(crate) fn area_moments_contribution_raw(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierAreaMoments2>>> {
        match self {
            Self::Quadratic(curve) => curve
                .area_moments_contribution()
                .map(|moments| Classification::Decided(Some(moments))),
            Self::Cubic(curve) => curve
                .area_moments_contribution()
                .map(|moments| Classification::Decided(Some(moments))),
            Self::RationalQuadratic(curve) => match curve.area_moments_contribution()? {
                Some(moments) => Ok(Classification::Decided(Some(moments))),
                None => rational_line_area_moments_contribution(self, policy),
            },
            Self::Rational(curve) => match curve.area_moments_contribution()? {
                Some(moments) => Ok(Classification::Decided(Some(moments))),
                None => rational_line_area_moments_contribution(self, policy),
            },
        }
    }

    /// Share denominator integrals across rational quadratics. Use direct polynomial
    /// integration and allow a proved line fallback for a general rational span whose
    /// area reduction is unavailable.
    fn signed_area_contribution_with_cache(
        &self,
        policy: &CurveContext,
        rational_quadratic_cache: &mut RationalQuadraticAreaIntegralCache,
    ) -> CurveResult<Classification<Option<Real>>> {
        match self {
            Self::Quadratic(curve) => curve
                .signed_area_contribution()
                .map(|area| Classification::Decided(Some(area))),
            Self::Cubic(curve) => curve
                .signed_area_contribution()
                .map(|area| Classification::Decided(Some(area))),
            Self::RationalQuadratic(curve) => curve
                .signed_area_contribution_with_cache(rational_quadratic_cache)
                .map(Classification::Decided),
            Self::Rational(curve) => match curve.signed_area_contribution()? {
                Some(area) => Ok(Classification::Decided(Some(area))),
                None => rational_line_signed_area_contribution(curve, policy),
            },
        }
    }
}

/// Use half the endpoint determinant when a valid chord supports the entire finite span.
/// A missing chord or a different contact relation yields no area here. Preserve
/// uncertainty about contact.
fn rational_line_signed_area_contribution(
    curve: &RationalBezier2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Real>>> {
    let Ok(line) = LineSeg2::try_new(curve.start().clone(), curve.end().clone()) else {
        return Ok(Classification::Decided(None));
    };
    match curve.relation_to_line_with_contacts(&line, policy) {
        Classification::Decided(BezierLineContactRelation::OnSupportingLine) => {}
        Classification::Decided(_) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    }
    let twice_area = curve.start().x() * curve.end().y() - curve.start().y() * curve.end().x();
    Ok(Classification::Decided(Some(
        (twice_area / Real::from(2_i8))?,
    )))
}

/// Integrate the oriented chord only after proving the rational span lies on its
/// supporting line. A missing chord or different contact relation yields no triple.
/// Preserve uncertainty about the proof.
fn rational_line_area_moments_contribution(
    curve: &BezierSubcurve2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierAreaMoments2>>> {
    let (start, end) = curve.endpoints();
    let Ok(line) = LineSeg2::try_new(start, end) else {
        return Ok(Classification::Decided(None));
    };
    match subcurve_relation_to_line_with_contacts(curve, &line, None, policy) {
        Classification::Decided(BezierLineContactRelation::OnSupportingLine) => {}
        Classification::Decided(_) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    }
    BezierAreaMoments2::line_contribution(line.start(), line.end())
        .map(|moments| Classification::Decided(Some(moments)))
}

#[cfg(test)]
mod ray_filter_tests;

#[cfg(test)]
mod tests;

/// Exercise corner publication when a selected edit must survive normalization into a
/// single boundary loop.
#[cfg(test)]
mod single_loop_corner_publication_tests {
    use super::*;

    /// Require both isolated fillet candidates to publish certified normalized
    /// single-loop regions under both policies.
    #[test]
    fn selected_circle_corner_candidates_publish_normalized_single_loops() {
        let p = Point2::from_values;
        let path = CurvePath2::try_new(vec![
            LineSeg2::try_new(p(2, 0), p(4, 0))
                .unwrap()
                .try_into()
                .unwrap(),
            crate::QuadraticBezier2::new(p(4, 0), p(3, 4), p(2, 0))
                .try_into()
                .unwrap(),
        ])
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let source = CurveRegion2::try_from_boundary_paths_with_policy(
                std::slice::from_ref(&path),
                crate::FillRule::EvenOdd,
                &policy,
            )
            .unwrap()
            .into_value();
            assert_eq!(source.len(), 1);
            let Classification::Decided(paths) = source
                .boundary_paths_with_policy(&policy)
                .unwrap()
                .into_value()
            else {
                panic!("the cap has an exact connected boundary");
            };
            let corner = paths[0]
                .curves()
                .iter()
                .position(|curve| curve.start().coordinates() == Some(&p(4, 0)))
                .unwrap();
            let outcome = source
                .fillet_loop_vertex_with_policy(
                    0,
                    corner,
                    &crate::CurveFillet2::new(r!(1 / 2)),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap();
            assert_eq!(outcome.certainty, crate::CurveCertainty::Certified);
            let candidates = {
                let solutions = outcome.value;
                let candidates = solutions.into_solutions();
                assert!(candidates.len() > 1, "expected multiple isolated fillets");
                candidates
            };
            assert_eq!(candidates.len(), 2);
            for candidate in candidates {
                assert!(
                    candidate
                        .boundary_loops()
                        .iter()
                        .flat_map(|boundary| boundary.fragments())
                        .any(|fragment| matches!(
                            fragment,
                            BezierSplitFragment2::AlgebraicCuspSemicircle(_)
                        ))
                );
                assert!(
                    candidate.has_regularized_filled_left_topology(&policy),
                    "corner contact connectivity does not certify a simple or regularized loop"
                );
                assert_eq!(
                    candidate.regularized_region_raw(&policy).unwrap(),
                    candidate
                );
                assert_eq!(
                    candidate.classify_point_raw(&p(10, 10), &policy).unwrap(),
                    Classification::Decided(crate::RegionPointLocation::Outside)
                );
            }
        }
    }
}

/// Compare retained point queries against exact coordinate bounds for nested square
/// boundaries.
#[cfg(test)]
mod retained_point_classification_tests {
    use super::*;

    use crate::test_support::{displaced_point, ratio as q};

    /// Represent the same coordinates as a displaced chord endpoint (0), analytic
    /// parallel image (1), translated displacement (2) or quadratic fragment start (3).
    /// Other indices are invalid.
    fn image(point: &Point2, kind: usize, policy: &CurveContext) -> CurvePoint2 {
        match kind {
            0 => displaced_point(point, policy),
            1 => {
                let start = Point2::new(point.x() + q(4, 5), point.y() - q(3, 5));
                let end = Point2::new(start.x() + Real::from(3), start.y() + Real::from(4));
                let parallel = RationalBezier2::try_new(vec![start, end], vec![Real::one(); 2])
                    .unwrap()
                    .parallel_left(Real::one())
                    .unwrap();
                crate::BezierAnalyticParallelPoint2::new(
                    parallel,
                    BezierParameter2::Exact(Real::zero()),
                    policy,
                )
                .into()
            }
            2 => {
                let preimage = Point2::new(point.x() - Real::from(2), point.y() + Real::from(3));
                let translation = crate::Similarity2::try_from_real_affine(
                    Real::one(),
                    Real::zero(),
                    Real::zero(),
                    Real::one(),
                    Real::from(2),
                    Real::from(-3),
                )
                .unwrap();
                crate::bezier_offset::BezierSimilarityPoint2::new(
                    displaced_point(&preimage, policy),
                    translation,
                    policy,
                )
                .unwrap()
                .into()
            }
            3 => CurvePoint2::from_endpoint(
                crate::curve::CurveRestrictedCarrier2::share(BezierSplitFragment2::Materialized {
                    start: BezierParameter2::Exact(Real::zero()),
                    end: BezierParameter2::Exact(Real::one()),
                    curve: BezierSubcurve2::Quadratic(QuadraticBezier2::new(
                        point.clone(),
                        Point2::new(point.x() + Real::one(), point.y().clone()),
                        Point2::new(point.x() + Real::from(2), point.y().clone()),
                    )),
                })
                .unwrap(),
                true,
            ),
            _ => unreachable!(),
        }
    }

    /// Check fifteen locations against three nested squares under both policies. Compare
    /// individual queries, uniform and mixed batches, and local winding with the
    /// coordinate oracle.
    fn check(kind: usize) {
        let coordinates = [
            (-1, 5),
            (1, 1),
            (3, 3),
            (5, 5),
            (9, 9),
            (11, 5),
            (0, 5),
            (2, 5),
            (4, 5),
            (6, 5),
            (8, 5),
            (10, 5),
            (0, 0),
            (2, 2),
            (4, 4),
        ];
        let mut checked = 0;
        let mut failures = Vec::new();
        for (policy_index, policy) in [CurveContext::STRICT, CurveContext::APPROXIMATE_512]
            .into_iter()
            .enumerate()
        {
            let images = coordinates.map(|(x, y)| image(&Point2::from_values(x, y), kind, &policy));
            assert!(images.iter().all(|point| point.coordinates().is_none()));
            for (rectangle_index, (low, high)) in [(0, 10), (2, 8), (4, 6)].into_iter().enumerate()
            {
                let vertices = [(low, low), (high, low), (high, high), (low, high)]
                    .map(|(x, y)| Point2::from_values(x, y));
                let contour = Contour2::try_new(
                    (0..4)
                        .map(|i| {
                            Segment2::Line(
                                LineSeg2::try_new(
                                    vertices[i].clone(),
                                    vertices[(i + 1) % 4].clone(),
                                )
                                .unwrap(),
                            )
                        })
                        .collect(),
                )
                .unwrap();
                let region = CurveRegion2::try_from_native_material_contours_with_policy(
                    vec![contour],
                    &policy,
                )
                .unwrap()
                .value;
                assert_eq!(region.boundary_loops().len(), 1);
                let mut expected_region = Vec::new();
                for (point_index, ((x, y), point)) in coordinates.iter().zip(&images).enumerate() {
                    let expected = if *x < low || *x > high || *y < low || *y > high {
                        ContourPointLocation::Outside
                    } else if *x == low || *x == high || *y == low || *y == high {
                        ContourPointLocation::Boundary
                    } else {
                        ContourPointLocation::Inside
                    };
                    let location = match expected {
                        ContourPointLocation::Inside => RegionPointLocation::Inside,
                        ContourPointLocation::Outside => RegionPointLocation::Outside,
                        ContourPointLocation::Boundary => RegionPointLocation::Boundary,
                    };
                    expected_region.push(location);
                    let public = region.classify_point_with_policy(point, &policy).unwrap();
                    assert_eq!(public.certainty, CurveCertainty::Certified);
                    assert_eq!(public.value, Classification::Decided(location));
                    let actual =
                        classify_point_evidence_against_retained_loop(&region, 0, point, &policy);
                    if !matches!(actual, Ok(Classification::Decided(location)) if location == expected)
                    {
                        let code = match actual {
                            Ok(Classification::Decided(_)) => 0,
                            Ok(Classification::Uncertain(_)) => 1,
                            Err(_) => 2,
                        };
                        failures.push((policy_index, rectangle_index, point_index, code));
                    }
                    checked += 1;
                }
                let batch = region
                    .classify_points_with_policy(&images, &policy)
                    .unwrap();
                assert_eq!(batch.certainty, CurveCertainty::Certified);
                assert_eq!(
                    batch.value,
                    Classification::Decided(expected_region.clone())
                );
                let mixed: Vec<_> = coordinates
                    .iter()
                    .zip(&images)
                    .enumerate()
                    .map(|(index, ((x, y), point))| {
                        if index % 2 == 0 {
                            Point2::from_values(*x, *y).into()
                        } else {
                            point.clone()
                        }
                    })
                    .collect();
                let mixed = region.classify_points_with_policy(&mixed, &policy).unwrap();
                assert_eq!(mixed.certainty, CurveCertainty::Certified);
                assert_eq!(mixed.value, Classification::Decided(expected_region));
            }
        }
        eprintln!(
            "retained point kind={kind} checks={checked} failures={}",
            failures.len()
        );
        assert!(
            failures.is_empty(),
            "bounded point classification failures: {failures:?}"
        );
    }

    /// Classify points selected by chord-normal construction against the known sides of
    /// a rectangle.
    #[test]
    fn chord_normal_points_classify_on_exact_rectangle_oracles() {
        check(0);
    }
    /// Check analytic parallel point locations using the exact rectangle queries,
    /// including batch agreement.
    #[test]
    fn analytic_parallel_points_classify_on_exact_rectangle_oracles() {
        check(1);
    }
    /// Use transported points to check that a similarity preserves the expected
    /// rectangle locations.
    #[test]
    fn similarity_points_classify_on_exact_rectangle_oracles() {
        check(2);
    }
    /// Exercise the same rectangle locations using deferred endpoints without requiring
    /// prior Cartesian projection.
    #[test]
    fn lazy_endpoint_points_classify_on_exact_rectangle_oracles() {
        check(3);
    }

    /// Traverse the square `[low,high]²` counterclockwise with straight edges. The
    /// fixture requires `low < high`.
    fn rectangle_path(low: i32, high: i32) -> CurvePath2 {
        let vertices = [(low, low), (high, low), (high, high), (low, high)]
            .map(|(x, y)| Point2::from_values(x, y));
        CurvePath2::try_new(
            (0..4)
                .map(|i| {
                    LineSeg2::try_new(vertices[i].clone(), vertices[(i + 1) % 4].clone())
                        .unwrap()
                        .try_into()
                        .unwrap()
                })
                .collect(),
        )
        .unwrap()
    }

    /// Compare individual and batched queries through nested material, a hole and an
    /// island, then require every probe to be outside the empty set.
    #[test]
    fn public_point_queries_preserve_nested_islands_holes_and_empty_regions() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let region = CurveRegion2::try_from_boundary_paths_with_loop_semantics_with_policy(
                &[
                    rectangle_path(0, 10),
                    rectangle_path(2, 8),
                    rectangle_path(4, 6),
                ],
                &[
                    CurveRegionLoopRole::Material,
                    CurveRegionLoopRole::Hole,
                    CurveRegionLoopRole::Material,
                ],
                &[FillRule::NonZero; 3],
                &policy,
            )
            .unwrap()
            .value;
            assert_eq!(region.boundary_loops().len(), 3);
            for kind in 0..4 {
                let cases = [
                    ((-1, -1), RegionPointLocation::Outside),
                    ((1, 1), RegionPointLocation::Inside),
                    ((3, 3), RegionPointLocation::Outside),
                    ((5, 5), RegionPointLocation::Inside),
                    ((0, 5), RegionPointLocation::Boundary),
                    ((2, 5), RegionPointLocation::Boundary),
                    ((4, 5), RegionPointLocation::Boundary),
                ];
                let points: Vec<_> = cases
                    .iter()
                    .map(|((x, y), _)| image(&Point2::from_values(*x, *y), kind, &policy))
                    .collect();
                let expected: Vec<_> = cases.iter().map(|(_, location)| *location).collect();
                let batch = region
                    .classify_points_with_policy(&points, &policy)
                    .unwrap();
                assert_eq!(batch.certainty, CurveCertainty::Certified);
                assert_eq!(batch.value, Classification::Decided(expected.clone()));
                for (point, expected) in points.iter().zip(&expected) {
                    let result = region.classify_point_with_policy(point, &policy).unwrap();
                    assert_eq!(result.certainty, CurveCertainty::Certified);
                    assert_eq!(result.value, Classification::Decided(*expected));
                }
                let empty = CurveRegion2::empty()
                    .classify_points_with_policy(&points, &policy)
                    .unwrap();
                assert_eq!(empty.certainty, CurveCertainty::Certified);
                assert_eq!(
                    empty.value,
                    Classification::Decided(vec![RegionPointLocation::Outside; points.len()])
                );
            }
        }
    }

    /// Retracing a segment removes filled material. Generated points can still lie on
    /// the original path boundary.
    #[test]
    fn generated_point_queries_preserve_the_boundary_of_a_retraced_path() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let line =
                LineSeg2::try_new(Point2::from_values(0, 0), Point2::from_values(2, 0)).unwrap();
            let path = CurvePath2::try_new(vec![
                line.clone().try_into().unwrap(),
                line.reversed().try_into().unwrap(),
            ])
            .unwrap();
            let filled = CurveRegion2::try_from_boundary_paths_with_policy(
                std::slice::from_ref(&path),
                crate::FillRule::EvenOdd,
                &policy,
            )
            .unwrap();
            assert_eq!(filled.certainty, CurveCertainty::Certified);
            assert!(filled.value.is_empty());
            for kind in 0..4 {
                for (coordinates, expected) in [
                    ((1, 0), ContourPointLocation::Boundary),
                    ((0, 0), ContourPointLocation::Boundary),
                    ((1, 1), ContourPointLocation::Outside),
                ] {
                    let point = image(
                        &Point2::from_values(coordinates.0, coordinates.1),
                        kind,
                        &policy,
                    );
                    let result = path.classify_point_with_policy(&point, &policy).unwrap();
                    assert_eq!(result.certainty, CurveCertainty::Certified);
                    assert_eq!(result.value, Classification::Decided(expected));
                }
            }
        }
    }

    /// Query a parabolic cap after a round offset of one quarter, retaining
    /// certification for generated point locations under both policies.
    #[test]
    fn generated_point_queries_reenter_an_exact_parabolic_offset() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            // The cap is x^2 <= y <= 1, -1 <= x <= 1. Its outward
            // quarter-unit offset meets the y axis at -1/4 and 5/4.
            let lower = QuadraticBezier2::new(
                Point2::from_values(-1, 1),
                Point2::from_values(0, -1),
                Point2::from_values(1, 1),
            );
            let top =
                LineSeg2::try_new(Point2::from_values(1, 1), Point2::from_values(-1, 1)).unwrap();
            let path =
                CurvePath2::try_new(vec![lower.try_into().unwrap(), top.try_into().unwrap()])
                    .unwrap();
            let cap = CurveRegion2::try_from_boundary_paths_with_policy(
                &[path],
                crate::FillRule::EvenOdd,
                &policy,
            )
            .unwrap()
            .value;
            let offset = cap
                .offset_with_policy(q(1, 4), &OffsetCornerStyle2::Round, &policy)
                .unwrap();
            assert_eq!(offset.certainty, CurveCertainty::Certified);
            let cases = [
                (q(-1, 1), RegionPointLocation::Outside),
                (q(-1, 4), RegionPointLocation::Boundary),
                (q(1, 2), RegionPointLocation::Inside),
                (q(5, 4), RegionPointLocation::Boundary),
                (q(2, 1), RegionPointLocation::Outside),
            ];
            let points: Vec<_> = cases
                .iter()
                .map(|(y, _)| displaced_point(&Point2::new(Real::zero(), y.clone()), &policy))
                .collect();
            let expected: Vec<_> = cases.iter().map(|(_, location)| *location).collect();
            let batch = offset
                .value
                .classify_points_with_policy(&points, &policy)
                .unwrap();
            assert_eq!(batch.certainty, CurveCertainty::Certified);
            assert_eq!(batch.value, Classification::Decided(expected.clone()));
            for (point, expected) in points.iter().zip(expected) {
                let result = offset
                    .value
                    .classify_point_with_policy(point, &policy)
                    .unwrap();
                assert_eq!(result.certainty, CurveCertainty::Certified);
                assert_eq!(result.value, Classification::Decided(expected));
            }
        }
    }
}

/// Publish a known polynomial measurement as present and decided with a certified
/// receipt.
#[cfg(test)]
fn certified_measurement<T>(value: T) -> CurveOutcome<Classification<Option<T>>> {
    CurveOutcome::new(
        Classification::Decided(Some(value)),
        CurveCertainty::Certified,
    )
}

/// Whether a hole loop is one circle whose radius exceeds `distance`. Its
/// dilation is then the concentric circle of radius `r - distance`, which the
/// boundary walk represents exactly. Any other loop, an undecided comparison
/// or an inspection failure returns false and selects the general route.
fn hole_loop_is_circle_wider_than(
    boundary_loop: &CurveRegionBoundaryLoop2,
    distance: &Real,
    policy: &CurveContext,
) -> bool {
    let equal =
        |left: &Real, right: &Real| real_sign(&(left - right), policy) == Some(RealSign::Zero);
    let mut circle: Option<(Point2, Real)> = None;
    for fragment in boundary_loop.fragments() {
        // A retained supporting-circle certificate already names the circle;
        // other fragments go through the general native arc recognizer.
        let (center, radius_squared) = match fragment {
            BezierSplitFragment2::Materialized {
                curve: BezierSubcurve2::RationalQuadratic(curve),
                ..
            } if curve.retained_circular_conic().is_some() => {
                let support = curve.retained_circular_conic().expect("checked above");
                (support.center.clone(), support.radius_squared.clone())
            }
            _ => {
                let Ok(Classification::Decided(Segment2::Arc(arc))) =
                    retained_native_fragment_segment(fragment, policy)
                else {
                    return false;
                };
                (arc.center().clone(), arc.radius_squared_ref().clone())
            }
        };
        match &circle {
            None => circle = Some((center, radius_squared)),
            Some((first_center, first_radius_squared)) => {
                if !equal(first_center.x(), center.x())
                    || !equal(first_center.y(), center.y())
                    || !equal(first_radius_squared, &radius_squared)
                {
                    return false;
                }
            }
        }
    }
    circle.is_some_and(|(_, radius_squared)| {
        real_sign(&(radius_squared - distance * distance), policy) == Some(RealSign::Positive)
    })
}

/// Whether a hole loop is a strictly convex polygon whose inward parallels at
/// `distance` all keep positive length in their original direction. The
/// inward offset of a convex polygon is the intersection of its shifted edge
/// half-planes; when no trimmed edge vanishes or reverses, the boundary walk's
/// loop is exactly that polygon. Any other loop, an undecided sign or an
/// inspection failure returns false and selects the general route.
fn hole_loop_is_convex_polygon_wider_than(
    boundary_loop: &CurveRegionBoundaryLoop2,
    distance: &Real,
    policy: &CurveContext,
) -> bool {
    let positive = |value: &Real| real_sign(value, policy) == Some(RealSign::Positive);
    let cross = |a: &(Real, Real), b: &(Real, Real)| &a.0 * &b.1 - &a.1 * &b.0;
    let mut starts = Vec::new();
    let mut directions = Vec::new();
    for fragment in boundary_loop.fragments() {
        let Ok(Classification::Decided(Segment2::Line(line))) =
            retained_native_fragment_segment(fragment, policy)
        else {
            return false;
        };
        let (start, end) = (line.start(), line.end());
        starts.push((start.x().clone(), start.y().clone()));
        directions.push((end.x() - start.x(), end.y() - start.y()));
    }
    let count = directions.len();
    if count < 3 {
        return false;
    }
    // A simple loop whose turns all share one strict sign is convex; that sign
    // is its orientation.
    let turn = |index: usize| cross(&directions[index], &directions[(index + 1) % count]);
    let counterclockwise = positive(&turn(0));
    if !(0..count).all(|index| {
        let turn = turn(index);
        if counterclockwise {
            positive(&turn)
        } else {
            positive(&-turn)
        }
    }) {
        return false;
    }
    // Each edge line moves by `distance` along its unit normal into the hole.
    let mut shifted = Vec::with_capacity(count);
    for ((x, y), (dx, dy)) in starts.iter().zip(&directions) {
        let Ok(length) = (dx * dx + dy * dy).sqrt() else {
            return false;
        };
        let Ok(scale) = distance / &length else {
            return false;
        };
        let (nx, ny) = if counterclockwise {
            (-dy.clone(), dx.clone())
        } else {
            (dy.clone(), -dx.clone())
        };
        shifted.push((x + &nx * &scale, y + &ny * &scale));
    }
    // Corner `index` is where shifted edge `index - 1` meets shifted edge `index`.
    let mut corners = Vec::with_capacity(count);
    for index in 0..count {
        let previous = (index + count - 1) % count;
        let delta = (
            &shifted[index].0 - &shifted[previous].0,
            &shifted[index].1 - &shifted[previous].1,
        );
        let Ok(parameter) = cross(&delta, &directions[index]) / turn(previous) else {
            return false;
        };
        corners.push((
            &shifted[previous].0 + &directions[previous].0 * &parameter,
            &shifted[previous].1 + &directions[previous].1 * &parameter,
        ));
    }
    (0..count).all(|index| {
        let next = (index + 1) % count;
        let along = &(&corners[next].0 - &corners[index].0) * &directions[index].0
            + &(&corners[next].1 - &corners[index].1) * &directions[index].1;
        positive(&along)
    })
}
