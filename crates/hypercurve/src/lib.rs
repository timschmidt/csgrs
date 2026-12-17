// Rustdoc's auto-trait walk crosses the shared curve/provenance graph. This
// compiler bound is separate from every runtime geometry/resource limit.
#![recursion_limit = "256"]
#![allow(
    clippy::large_enum_variant,
    clippy::result_large_err,
    clippy::too_many_arguments,
    clippy::type_complexity
)]

//! Curve primitives built on the hyper geometry stack.
//!
//! This crate starts with a line/circular-arc core using [`hyperreal::Real`]
//! coordinates and the `hyperlimit` predicate policy model. The core topology
//! follows the robust-computation principle of deciding predicates before
//! branching.

// `decided!` is the shared exact pass-through for `Classification`.
#[macro_use]
extern crate hypersolve;

// `r!` exact literals for unit tests; declared before every module that uses it.
#[cfg(test)]
#[macro_use]
mod test_macros;

/// Prepared native rational-span coordinate and tangent enclosures.
#[cfg(feature = "interval-ranges")]
pub mod interval_ranges;

#[cfg(test)]
mod algebraic_image_tests;
mod arc_bezier;
#[cfg(test)]
mod arrangement_tests;
mod bbox;
mod bezier;
mod bezier_algebraic_image;
mod bezier_arrangement;
mod bezier_fit;
mod bezier_flatten;
mod bezier_metric;
mod bezier_moment;
mod bezier_offset;
mod bezier_parameter;
mod bezier_region;
mod bezier_retained_measure;
mod bezier_split;
mod bezier_split_endpoint;
mod bezier_tangent_order;
mod bezier_topology;
mod boolean_op;
mod bspline;
mod bulge;
mod classify;
mod contour;
mod curve;
mod curve_box_containment;
mod curve_intersection;
mod curve_native_image;
mod curve_native_segment;
mod curve_parallel;
mod curve_path_intersection;
mod curve_point;
mod curve_region_boolean;
mod curve_region_trim;
mod curve_scalar_chart;
mod curve_string;
mod curve_support;
mod direction;
#[cfg(test)]
mod endpoint_image_tests;
mod error;
mod events;
mod facts;
mod finite_projection;
mod fragment;
#[cfg(feature = "hershey")]
pub mod hershey;
#[cfg(feature = "hershey")]
mod hershey_data;
mod intersect;
mod linear_profile;
mod marching_squares;
#[cfg(test)]
mod native_region_tests;
mod nurbs;
mod nurbs_interpolation;
mod offset;
#[cfg(test)]
mod parallel_kernel_tests;
mod point;
mod policy;
mod polynomial_point;
mod polynomial_spline;
mod prepared;
mod rational_bezier;
mod rational_bezier_general;
mod rational_map;
pub use rational_map::RationalMap2;
#[cfg(test)]
mod rational_bezier_tests;
mod reconstruct;
mod region;
mod region_nesting;
#[cfg(test)]
mod region_pipeline_tests;
mod segment;
mod segment_metric;
mod selected_field;
mod selected_query_scalar;
mod selected_scalar;
mod self_intersect;
mod spline_periodic;
mod split;
#[cfg(test)]
mod split_materialization_tests;
mod storage;
mod straight_skeleton;
#[cfg(feature = "svg")]
mod svg;
#[cfg(test)]
mod tangent_order_tests;
#[cfg(test)]
mod test_support;
mod transform;
mod translation_obstacle;
#[cfg(feature = "triangulation")]
mod triangulation;

pub use arc_bezier::{CircularArcBezierDecomposition2, CircularArcBezierSpan2};
pub use bbox::Aabb2;
pub use bezier::{BezierEndpoint, CubicBezier2, EndpointTangent2, QuadraticBezier2};
pub(crate) use bezier_algebraic_image::{
    BezierAlgebraicImageStatus, BezierAlgebraicRationalCoordinateImage,
    RationalBezierAlgebraicPointImage2, RationalBezierAlgebraicTangentImage2,
};
pub(crate) use bezier_arrangement::{
    BezierArrangementFragment2, BezierArrangementGraph2, BezierArrangementTraversal2,
};
pub use bezier_fit::{
    BezierFitBoundKind, BezierFitCertificate, BezierFitErrorMetric, BezierLineFitRelation,
    BezierLineImageFitRelation, BezierPointFitRelation, BezierPointImageFitRelation,
    CertifiedBezierLineFit2, CertifiedBezierLineImage2, CertifiedBezierLineImageOffset2,
    CertifiedBezierLineOffset2, CertifiedBezierPointFit2, CertifiedBezierPointImage2,
};
pub use bezier_flatten::{
    BezierFlatteningCertificate, BezierFlatteningOptions, CertifiedBezierPolyline2,
    CertifiedCurvePolyline2,
};
pub use bezier_metric::{BezierArcLengthParameterRegion2, BezierLengthBounds2};
pub use bezier_moment::{BezierAreaMomentPrefixSums2, BezierAreaMoments2, BezierAreaPrefixSums2};
pub(crate) use bezier_offset::BezierAlgebraicChord2;
pub(crate) use bezier_offset::BezierAlgebraicChordPairPoint2;
pub(crate) use bezier_offset::BezierAlgebraicCuspSemicircleFragment2;
pub(crate) use bezier_offset::{
    BezierAlgebraicChordParallelPoint2, BezierAlgebraicCuspChordDerivedPoint2,
    BezierAlgebraicCuspChordPoint2, BezierAnalyticParallelPoint2, BezierSimilarityPoint2,
};
pub use bezier_offset::{
    BezierParallel2, BezierParallelApproximationCurve2, BezierParallelSingularityAnalysis2,
    BezierParallelSource2, BezierParallelVerificationOptions, Blend2dCubicQuadraticReduction2,
    Blend2dQuadraticOffsetCandidate2, CertifiedBezierParallelApproximation2,
    CertifiedBezierParallelPath2, CertifiedBezierParallelSpan2, CertifiedCurvePathParallel2,
    CertifiedPythagoreanHodographOffset2, LevienCubicOffsetCandidate2,
};
pub(crate) use bezier_offset::{BezierParallelIncidence2, BezierParallelPairIntersectionSet2};
pub use bezier_parameter::{
    BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
    BezierParameterPolynomial, BezierParameterRange2, BezierParameterRayDirection2,
    BezierRootIsolationResult2, BezierRootIsolationTrace2,
};
pub(crate) use bezier_region::CurveRegionFragmentSource2;
pub use bezier_region::{
    CurveRegion2, CurveRegionBoundaryLoop2, CurveRegionCertifiedSegmentationEvidence2,
    CurveRegionCertifiedSegmentationResult2, CurveRegionLoopRole, CurveRegionNativeContourView2,
    CurveRegionProfile2, CurveRegionSegmentationLoopEvidence2,
};

pub(crate) use bezier_split::BezierSubcurve2;
pub(crate) use bezier_split::{BezierParallelFragment2, BezierSplitFragment2};
pub use bezier_split::{CurveParameter2, CurveParameterRange2};
pub(crate) use bezier_split_endpoint::BezierAlgebraicEndpointImage2;
pub(crate) use bezier_tangent_order::{
    BezierAlgebraicSameTangentOrderStatus, BezierAlgebraicTangentOrderStatus,
    BezierAlgebraicTangentVector2, BezierTangentTurnOrdering2,
    compare_algebraic_same_tangent_second_order, compare_algebraic_same_tangent_third_order,
};
pub use bezier_topology::Axis2;
pub(crate) use bezier_topology::{
    BezierLineContact, BezierLineContactKind, BezierLineContactRelation,
    BezierLineCrossingDirection,
};
pub use boolean_op::BooleanOp;
pub use bulge::BulgeVertex2;
/// Outcome of a geometric predicate. A decided answer is interpreted under the
/// active curve policy and its operation-level certainty receipt.
pub use classify::Classification;
pub use classify::LineSide;
/// Reason a predicate remained unresolved, including failures of ordering,
/// support admission, work allowance or checked storage.
pub use classify::UncertaintyReason;
pub use contour::{Contour2, ContourPointLocation, FillRule};
/// Specify the radius and any exact constraints needed to select a circular corner.
pub use curve::CurveFillet2;
/// Identify a fillet contact in the original incident curve's chart.
pub use curve::CurveFilletContact2;
/// Inspect a generated span's source, signed offset and guarantee after later edits.
pub use curve::CurveParallelFidelity2;
/// Distinguish exact image equality from a bound at matching source parameters.
pub use curve::CurveParallelFidelityMetric2;
/// Follow the reference parallel through one of the maps applied to the output.
pub use curve::CurveParallelFidelityTransform2;
/// Evaluate a selected real branch in its original parameter even after mapping.
pub use curve::PolynomialCurveBranch2;
/// Recover all admitted branches and isolated points from certified topology.
pub use curve::PolynomialCurveSet2;
pub use curve::{
    Curve2, CurveCornerMode2, CurveCornerNoSolution2, CurveCornerSolutions2, CurveDerivative2,
    CurveFamily2, CurveGeometry2, CurveLoopOrientation2, CurveParameterSide2, CurvePath2,
    CurveSpanRange2, CurveVector2, NativeBezierFragment2,
};
pub use curve_box_containment::{BoxBoundary2, CurveBoxContainment2, CurveBoxEscape2};
pub(crate) use curve_intersection::CurveIntersectionCandidates2;
pub use curve_intersection::{
    CurveIntersectionContact2, CurveIntersectionOverlap2, CurveIntersectionPairBlocker2,
    CurveIntersectionPairBlockerKind2, CurveIntersectionParameterComponent2,
    CurveIntersectionResult2, CurveIntersectionTopology2, CurveLocation2, CurveLocationComponent2,
    CurveOverlapOrientation2, CurveParameterSet2, CurvePointLocations2,
};
pub use curve_native_image::CurveNativeImage2;
pub use curve_native_segment::CurveNativeSegment2;
pub use curve_parallel::CurveAnalyticParallel2;
pub use curve_path_intersection::{
    CurvePathIntersectionBlocker2, CurvePathIntersectionContact2, CurvePathIntersectionOverlap2,
    CurvePathIntersectionParameterComponent2, CurvePathIntersectionResult2,
    CurvePathIntersectionTopology2, CurvePathSplit2,
};
/// Compare selected points directly when separate coordinates are unavailable.
pub use curve_point::CurvePoint2;
/// Query a linear combination of both coordinates plus a constant.
pub use curve_point::CurvePointAffineForm2;
pub(crate) use curve_point::CurvePointData2;
/// Inspect a point's construction for replay without rounding its coordinates.
pub use curve_point::CurvePointDefinition2;
/// Compare a rational expression to a scalar where its weight is nonzero.
pub use curve_point::CurvePointRationalForm2;
pub use curve_region_boolean::{
    CurveRegionBooleanOperand2, CurveRegionBooleanResults2, CurveRegionCarrier2,
    CurveRegionIntersectionBlocker2, CurveRegionIntersectionContact2,
    CurveRegionIntersectionOverlap2, CurveRegionIntersectionResult2,
};
pub use curve_region_trim::{
    CurvePathRegionTrim2, CurvePathRegionTrimFragment2, CurveRegionBoundaryContact2,
    CurveRegionBoundaryKind2, CurveRegionTrimFragment2,
};
pub use curve_scalar_chart::CurveScalarChart2;
pub use curve_string::{
    CurveString2, CurveStringEndpoint2, CurveStringIntersection, CurveStringLinkKind2,
    CurveStringTrimPoint2,
};
pub use error::{
    CurveError, CurveOperation2, CurveResult, ExactCurveBlocker, ExactCurveError, ExactCurveResult,
};
pub use events::{
    ContourIntersection, ContourIntersectionSet, ContourOperand, ContourOverlapIntersection,
    ContourPointIntersection, ContourUncertainIntersection,
};
pub use facts::{
    Bezier2Facts, BezierDegree, CircularArc2Facts, CurveStringFacts, LineSeg2Facts, Point2Facts,
    RationalQuadraticBezier2Facts, RegionFacts, Segment2Facts, SegmentKind, SegmentKindCounts,
};
pub use finite_projection::{
    FinitePolyline2, FiniteProjectionOptions, FiniteRegionProfile2,
    finite_polyline_vertex_centroid, finite_ring_signed_area, try_finite_polyline_vertex_centroid,
    try_finite_ring_signed_area,
};
pub use fragment::{ContourFragment, ContourFragmentSet};
/// Cause reported by the bivariate topology solver, including invalid domains,
/// whole vertical fibers, inadmissible coefficients and reached resource limits.
pub use hypersolve::bivariate_topology::BivariateTopologyError;
/// Receipt for a refused work request, identifying the kind and the applicable limit.
pub use hypersolve::work_budget::BudgetExceeded;
/// Carries admitted work counts alongside the operation result or its budget refusal.
pub use hypersolve::work_budget::BudgetOutcome;
/// Shared one-way cancellation signal observed at instrumented work checks.
pub use hypersolve::work_budget::CancellationToken;
/// Allowances for instrumented root refinements and algebraic promotions across
/// a synchronous operation and nested calls. Other costs can grow independently.
pub use hypersolve::work_budget::WorkBudget;
/// Identifies a charged refinement or promotion, cancellation, or a coefficient-size stop.
pub use hypersolve::work_budget::WorkKind;
/// Counts refinement and promotion units admitted during this scope, including nested work.
pub use hypersolve::work_budget::WorkUsage;
/// One continuous pair of angular ranges in a split circular overlap.
pub use intersect::ArcArcOverlap;
pub use intersect::{
    ArcArcIntersection, ArcArcIntersectionPoint, CircleCircleRelation, IntersectionKind,
    LineArcIntersection, LineArcIntersectionPoint, LineArcOrder, LineCircleRelation,
    LineLineIntersection, ParamRange, SegmentIntersection,
};
pub use marching_squares::{MarchingSquaresError, MarchingSquaresGrid, marching_squares};
pub use nurbs::NurbsCurve2;
pub use offset::{OffsetCap, OffsetCornerStyle2};
pub use point::Point2;
/// Keep principal curve queries strict across nested callbacks in an authoritative consumer.
pub use policy::with_strict_topology;
pub use policy::{
    CurveCertainty, CurvePreviewOptions, Provisional, evaluate_under, evaluate_with_budget,
    evaluate_with_cancellable_budget, provisional,
};
pub(crate) use policy::{CurveContext, CurveOutcome};
pub use polynomial_spline::PolynomialSplineCurve2;
pub use rational_bezier::{RationalQuadraticBezier2, RationalQuadraticConicKind};
pub use rational_bezier_general::{HomogeneousControl2, RationalBezier2};
pub(crate) use rational_bezier_general::{
    RationalBezierIntersectionContact2, RationalBezierIntersectionContacts2,
    RationalBezierIntersectionOverlap2, RationalBezierPointIncidence2,
};
pub use reconstruct::PolylineReconstructionOptions;
pub use region::RegionPointLocation;
pub use segment::{CircularArc2, LineSeg2, Segment2};
pub use spline_periodic::SplinePeriodicity2;
pub use split::{ContourSplitMap, ContourSplitMarkers, SegmentSplitMarker, SegmentSplitPoint};
pub use straight_skeleton::{
    StraightSkeleton2, StraightSkeletonAffineTime2, StraightSkeletonArc2,
    StraightSkeletonArcGeometry2, StraightSkeletonArcKind2, StraightSkeletonBlocker2,
    StraightSkeletonConicBranch2, StraightSkeletonCurveFamilySupport2,
    StraightSkeletonGeneratedBisector2, StraightSkeletonGlobalContactEvent2,
    StraightSkeletonGlobalContactKind2, StraightSkeletonImplicitConic2,
    StraightSkeletonLocalArcEvent2, StraightSkeletonLocalArcEventKind2, StraightSkeletonNode2,
    StraightSkeletonNodeKind2, StraightSkeletonResult2, StraightSkeletonSpliceEvent2,
    StraightSkeletonStage2, StraightSkeletonSupportProvenance2,
    StraightSkeletonTrajectoryGeometry2, StraightSkeletonTrajectoryKind2,
    StraightSkeletonVertexTrajectory2,
};
#[cfg(feature = "svg")]
pub use svg::{
    NativeParallelFidelityShape2, SvgError, SvgGeometry2, SvgOptions, SvgResult, SvgSubpath2,
    export_svg_document, export_svg_document_with_options, import_svg_document,
    import_svg_document_with_options, parse_svg_path_data,
};
pub use transform::Similarity2;
pub use translation_obstacle::{
    TranslationObstacle2, TranslationObstacleBlocker2, TranslationObstacleEvidence2,
    TranslationObstacleOperand2, TranslationObstacleVertexSource2, translation_obstacle_convex,
};
#[cfg(feature = "triangulation")]
pub use triangulation::{FiniteTriangle2, triangulate_finite_rings, triangulate_linear_contours};

/// Exact rational scalar for coordinates, coefficients and parameter bounds.
pub use hyperreal::Rational;
/// Scalar carrier for rational and computable real geometry. Decisions about
/// general represented values can require refinement or remain unresolved.
pub use hyperreal::Real;
/// Negative, zero or positive sign reported for a scalar. The surrounding
/// predicate or operation supplies the qualification of that decision.
pub use hyperreal::RealSign;
/// Bitset of symbolic families retained by a scalar representation, used to schedule proofs.
pub use hyperreal::SymbolicDependencyMask;
/// Structural evidence that a scalar is zero, nonzero or still undetermined.
pub use hyperreal::ZeroKnowledge;

/// Selects certified-only decisions or permits the approximate −512 terminal.
/// Use the operation receipt to determine which decisions consumed approximation.
pub use hyperlimit::PredicatePolicy;

/// Check primitive construction, intersection and topology through the crate’s exported
/// curve types.
#[cfg(test)]
mod tests {
    use super::*;

    /// Extract decided values for sibling test modules using the crate fixture namespace.
    pub(crate) use crate::test_support::decided;
    use crate::test_support::{point as p, ratio as q, scalar as s};

    /// Require strict topology decisions for the primitive fixtures.
    fn topology_policy() -> CurveContext {
        CurveContext::STRICT
    }

    /// Reject identical endpoints as a zero-length line before the segment can
    /// participate in intersection tests.
    #[test]
    fn line_segment_rejects_zero_length() {
        let err = LineSeg2::try_new(p(1, 2), p(1, 2))
            .expect_err("zero-length segment should be rejected");
        assert_eq!(err, CurveError::ZeroLengthLine);
    }

    /// The exactly representable binary half maps the segment from (0, 0) to (2, 4) to
    /// its midpoint (1, 2).
    #[test]
    fn line_segment_interpolates_midpoint() {
        let line = LineSeg2::try_new(p(0, 0), p(2, 4)).unwrap();
        let midpoint = line.point_at(Real::try_from(0.5_f64).unwrap());
        assert_eq!(midpoint, p(1, 2));
    }

    /// A zero bulge selects the straight chord between distinct vertices.
    #[test]
    fn bulge_zero_constructs_line_segment() {
        let segment = Segment2::from_bulge(p(0, 0), p(2, 0), s(0)).unwrap();
        assert!(matches!(segment, Segment2::Line(_)));
    }

    /// A unit bulge over a diameter of length two retains counterclockwise traversal,
    /// center (1, 0), unit squared radius and its original bulge.
    #[test]
    fn positive_semicircle_bulge_constructs_arc() {
        let segment = Segment2::from_bulge(p(0, 0), p(2, 0), s(1)).unwrap();
        let Segment2::Arc(arc) = segment else {
            panic!("semicircle bulge should construct an arc");
        };

        assert_eq!(arc.center(), &p(1, 0));
        assert_eq!(arc.radius_squared(), s(1));
        assert!(!arc.is_clockwise());
        assert_eq!(arc.bulge(), Some(&s(1)));
    }

    /// Negating the unit bulge keeps the diameter midpoint and records clockwise
    /// traversal with a negative bulge.
    #[test]
    fn negative_semicircle_bulge_constructs_clockwise_arc() {
        let segment = Segment2::from_bulge(p(0, 0), p(2, 0), s(-1)).unwrap();
        let Segment2::Arc(arc) = segment else {
            panic!("semicircle bulge should construct an arc");
        };

        assert_eq!(arc.center(), &p(1, 0));
        assert!(arc.is_clockwise());
        assert_eq!(arc.bulge(), Some(&s(-1)));
    }

    /// Split a quarter turn at 30°, then bisect the remaining sweep. Check both joins
    /// against the exact 30° and 60° coordinates.
    #[test]
    fn angular_arc_splits_retain_root_lineage_across_nested_edits() {
        let arc = CircularArc2::try_from_center(p(1, 0), p(0, 1), p(0, 0), false).unwrap();
        let Classification::Decided((first, second)) = arc
            .split_at_sweep_fraction_with_policy(&q(1, 3), &topology_policy())
            .unwrap()
        else {
            panic!("exact rational sweep fraction must decide");
        };
        let sqrt_three_over_two = (s(3).sqrt().unwrap() / s(2)).unwrap();
        let expected_first_cut = Point2::new(sqrt_three_over_two.clone(), q(1, 2));
        assert_eq!(
            crate::classify::is_zero(
                &first.end().distance_squared(&expected_first_cut),
                &topology_policy(),
            ),
            Some(true)
        );
        assert_eq!(first.end(), second.start());

        let Classification::Decided((nested_first, nested_second)) = second
            .split_at_sweep_fraction_with_policy(&q(1, 2), &topology_policy())
            .unwrap()
        else {
            panic!("nested exact rational sweep fraction must decide");
        };
        let expected_second_cut = Point2::new(q(1, 2), sqrt_three_over_two);
        assert_eq!(
            crate::classify::is_zero(
                &nested_first.end().distance_squared(&expected_second_cut),
                &topology_policy(),
            ),
            Some(true)
        );
        assert_eq!(nested_first.end(), nested_second.start());
    }

    /// At 45° on a radius-two quarter circle the point is (√2, √2), while the rational
    /// chart parameter is √2 − 1.
    #[test]
    fn angular_fraction_maps_directly_to_native_rational_arc_parameter() {
        let arc = CircularArc2::try_from_center(p(2, 0), p(0, 2), p(0, 0), false).unwrap();
        let fraction = q(1, 2);
        let Classification::Decided(parameter) = arc
            .parameter_at_sweep_fraction_with_policy(&fraction, &topology_policy())
            .unwrap()
        else {
            panic!("an exact interior angular fraction must map exactly");
        };
        let Classification::Decided(angular_point) = arc
            .point_at_sweep_fraction_with_policy(&fraction, &topology_policy())
            .unwrap()
        else {
            panic!("an exact interior angular fraction must evaluate exactly");
        };
        let expected_midpoint = Point2::new(s(2).sqrt().unwrap(), s(2).sqrt().unwrap());
        assert_eq!(
            crate::classify::is_zero(
                &angular_point.distance_squared(&expected_midpoint),
                &topology_policy(),
            ),
            Some(true)
        );
        let expected_parameter = s(2).sqrt().unwrap() - s(1);
        assert_eq!(
            crate::classify::compare_reals(&parameter, &expected_parameter, &topology_policy()),
            Some(std::cmp::Ordering::Equal)
        );
    }

    /// The departing vertex supplies the nonzero bulge even when the next vertex carries
    /// zero.
    #[test]
    fn bulge_vertex_builds_segment_to_next_vertex() {
        let a = BulgeVertex2::new(p(0, 0), s(1));
        let b = BulgeVertex2::new(p(2, 0), s(0));
        let segment = a.segment_to(&b).unwrap();
        assert!(matches!(segment, Segment2::Arc(_)));
    }

    /// Require a first segment for checked string construction and preserve the
    /// empty-string error.
    #[test]
    fn curve_string_rejects_empty_segment_list() {
        let err = CurveString2::try_new(Vec::new())
            .expect_err("empty checked curve string should be rejected");
        assert_eq!(err, CurveError::EmptyCurveString);
    }

    /// Reject a gap of one unit between consecutive horizontal segments without
    /// inserting a connector.
    #[test]
    fn curve_string_rejects_disconnected_segments() {
        let first = Segment2::Line(LineSeg2::try_new(p(0, 0), p(1, 0)).unwrap());
        let second = Segment2::Line(LineSeg2::try_new(p(2, 0), p(3, 0)).unwrap());
        let err = CurveString2::try_new(vec![first, second])
            .expect_err("disconnected segments should be rejected");
        assert_eq!(err, CurveError::DisconnectedCurveString);
    }

    /// Build an open line followed by a semicircle and check the segment order and the
    /// two outer endpoints.
    #[test]
    fn curve_string_builds_from_bulge_vertices() {
        let vertices = [
            BulgeVertex2::new(p(0, 0), s(0)),
            BulgeVertex2::new(p(1, 0), s(1)),
            BulgeVertex2::new(p(3, 0), s(0)),
        ];
        let curve = CurveString2::from_bulge_vertices(&vertices).unwrap();

        assert_eq!(curve.len(), 2);
        assert_eq!(curve.start(), Some(&p(0, 0)));
        assert_eq!(curve.end(), Some(&p(3, 0)));
        assert!(matches!(curve.segments()[0], Segment2::Line(_)));
        assert!(matches!(curve.segments()[1], Segment2::Arc(_)));
    }

    /// Closing a counterclockwise two-by-three rectangle gives signed area six.
    #[test]
    fn contour_signed_area_accumulates_line_segments_exactly() {
        let contour = Contour2::from_bulge_vertices(&[
            BulgeVertex2::new(p(0, 0), s(0)),
            BulgeVertex2::new(p(2, 0), s(0)),
            BulgeVertex2::new(p(2, 3), s(0)),
            BulgeVertex2::new(p(0, 3), s(0)),
        ])
        .unwrap();

        assert_eq!(contour.signed_area().unwrap(), Some(Real::from(6_i8)));
    }

    /// A unit semicircle closed by its diameter contributes positive signed area π/2.
    #[test]
    fn contour_signed_area_accumulates_bulge_arc_segments() {
        let contour = Contour2::from_bulge_vertices(&[
            BulgeVertex2::new(p(1, 0), s(1)),
            BulgeVertex2::new(p(-1, 0), s(0)),
        ])
        .unwrap();

        assert_eq!(
            contour.signed_area().unwrap(),
            Some((Real::pi() / Real::from(2_i8)).unwrap())
        );
    }

    /// Subtract the clockwise two-by-two hole from the four-by-four material contour to
    /// retain area twelve.
    #[test]
    fn region_filled_area_uses_material_minus_hole_roles() {
        let material = Contour2::from_bulge_vertices(&[
            BulgeVertex2::new(p(0, 0), s(0)),
            BulgeVertex2::new(p(4, 0), s(0)),
            BulgeVertex2::new(p(4, 4), s(0)),
            BulgeVertex2::new(p(0, 4), s(0)),
        ])
        .unwrap();
        let clockwise_hole = Contour2::from_bulge_vertices(&[
            BulgeVertex2::new(p(1, 1), s(0)),
            BulgeVertex2::new(p(1, 3), s(0)),
            BulgeVertex2::new(p(3, 3), s(0)),
            BulgeVertex2::new(p(3, 1), s(0)),
        ])
        .unwrap();
        let region = CurveRegion2::try_from_native_contours_with_policy(
            vec![material],
            vec![clockwise_hole],
            &topology_policy(),
        )
        .unwrap()
        .into_value();

        assert_eq!(
            region
                .filled_area_with_policy(&topology_policy())
                .unwrap()
                .into_value(),
            Classification::Decided(Some(Real::from(12_i8)))
        );
    }

    /// Report insufficient vertices when one bulge vertex supplies no outgoing span.
    #[test]
    fn curve_string_rejects_too_few_bulge_vertices() {
        let vertices = [BulgeVertex2::new(p(0, 0), s(0))];
        let err = CurveString2::from_bulge_vertices(&vertices)
            .expect_err("open curve string needs at least two vertices");
        assert_eq!(err, CurveError::InsufficientVertices);
    }

    /// A single line crossing at (1, 0) must retain index zero in each of the two input
    /// strings.
    #[test]
    fn curve_string_intersections_collect_line_line_event() {
        let a = CurveString2::try_new(vec![Segment2::Line(
            LineSeg2::try_new(p(0, 0), p(2, 0)).unwrap(),
        )])
        .unwrap();
        let b = CurveString2::try_new(vec![Segment2::Line(
            LineSeg2::try_new(p(1, -1), p(1, 1)).unwrap(),
        )])
        .unwrap();

        let intersections = a
            .intersect_curve_string_with_policy(&b, &topology_policy())
            .unwrap();
        assert_eq!(intersections.len(), 1);
        assert_eq!(intersections[0].a_segment_index, 0);
        assert_eq!(intersections[0].b_segment_index, 0);

        let SegmentIntersection::LineLine(LineLineIntersection::Point { point, kind, .. }) =
            &intersections[0].relation
        else {
            panic!("expected line-line curve-string event");
        };
        assert_eq!(point, &p(1, 0));
        assert_eq!(*kind, IntersectionKind::Crossing);
    }

    /// A line visits the lower semicircle at (1, −1). Keep just that event and record
    /// the line as the first operand.
    #[test]
    fn curve_string_intersections_collect_line_arc_event() {
        let line_curve = CurveString2::try_new(vec![Segment2::Line(
            LineSeg2::try_new(p(1, -2), p(1, 2)).unwrap(),
        )])
        .unwrap();
        let arc_curve = CurveString2::try_new(vec![Segment2::Arc(
            CircularArc2::from_bulge(p(0, 0), p(2, 0), s(1)).unwrap(),
        )])
        .unwrap();

        let intersections = line_curve
            .intersect_curve_string_with_policy(&arc_curve, &topology_policy())
            .unwrap();
        assert_eq!(intersections.len(), 1);

        let SegmentIntersection::LineArc {
            order,
            result: LineArcIntersection::Point(hit),
        } = &intersections[0].relation
        else {
            panic!("expected line-arc curve-string event");
        };
        assert_eq!(*order, LineArcOrder::LineThenArc);
        assert_eq!(hit.point, p(1, -1));
    }

    /// A pair with no geometric contact contributes no string intersection record.
    #[test]
    fn curve_string_intersections_drop_empty_segment_pairs() {
        let a = CurveString2::try_new(vec![Segment2::Line(
            LineSeg2::try_new(p(0, 0), p(1, 0)).unwrap(),
        )])
        .unwrap();
        let b = CurveString2::try_new(vec![Segment2::Line(
            LineSeg2::try_new(p(0, 1), p(1, 1)).unwrap(),
        )])
        .unwrap();

        let intersections = a
            .intersect_curve_string_with_policy(&b, &topology_policy())
            .unwrap();
        assert!(intersections.is_empty());
    }

    /// Use an eastward segment to distinguish the left and right half-planes from points
    /// on its supporting line.
    #[test]
    fn line_side_classifies_left_right_and_on() {
        let line = LineSeg2::try_new(p(0, 0), p(2, 0)).unwrap();
        assert_eq!(
            line.classify_point_with_policy(&p(1, 1), &topology_policy()),
            Classification::Decided(LineSide::Left)
        );
        assert_eq!(
            line.classify_point_with_policy(&p(1, -1), &topology_policy()),
            Classification::Decided(LineSide::Right)
        );
        assert_eq!(
            line.classify_point_with_policy(&p(1, 0), &topology_policy()),
            Classification::Decided(LineSide::On)
        );
    }

    /// The diagonals meet at (1, 1), halfway along both segments, with crossing
    /// classification.
    #[test]
    fn line_line_intersection_crosses_at_point() {
        let a = LineSeg2::try_new(p(0, 0), p(2, 2)).unwrap();
        let b = LineSeg2::try_new(p(0, 2), p(2, 0)).unwrap();
        let intersection = a
            .intersect_line_with_policy(&b, &topology_policy())
            .unwrap();

        let LineLineIntersection::Point {
            point,
            a_param,
            b_param,
            kind,
        } = intersection
        else {
            panic!("expected one point intersection");
        };

        let half = Real::try_from(0.5_f64).unwrap();
        assert_eq!(point, p(1, 1));
        assert_eq!(a_param, half);
        assert_eq!(b_param, Real::try_from(0.5_f64).unwrap());
        assert_eq!(kind, IntersectionKind::Crossing);
    }

    /// A right-angle join at (1, 0) is an endpoint contact even though the supporting
    /// lines cross.
    #[test]
    fn line_line_intersection_detects_endpoint_touch() {
        let a = LineSeg2::try_new(p(0, 0), p(1, 0)).unwrap();
        let b = LineSeg2::try_new(p(1, 0), p(1, 1)).unwrap();
        let intersection = a
            .intersect_line_with_policy(&b, &topology_policy())
            .unwrap();

        let LineLineIntersection::Point { point, kind, .. } = intersection else {
            panic!("expected endpoint point intersection");
        };

        assert_eq!(point, p(1, 0));
        assert_eq!(kind, IntersectionKind::Endpoint);
    }

    /// Keep the exact shared point (π, 1) and its endpoint parameters one and zero on
    /// the two segments.
    #[test]
    fn line_line_intersection_retains_symbolic_shared_endpoint_parameters() {
        let shared = Point2::new(Real::pi(), Real::one());
        let a = LineSeg2::try_new(p(0, 0), shared.clone()).unwrap();
        let b =
            LineSeg2::try_new(shared.clone(), Point2::new(Real::pi(), Real::from(2_i8))).unwrap();

        let LineLineIntersection::Point {
            point,
            a_param,
            b_param,
            kind,
        } = a
            .intersect_line_with_policy(&b, &topology_policy())
            .unwrap()
        else {
            panic!("expected symbolic endpoint point intersection");
        };

        assert_eq!(point, shared);
        assert_eq!(a_param, Real::one());
        assert_eq!(b_param, Real::zero());
        assert_eq!(kind, IntersectionKind::Endpoint);
    }

    /// The overlap from x = 2 to x = 4 occupies the second half of the first segment and
    /// the first half of the second.
    #[test]
    fn line_line_intersection_detects_collinear_overlap() {
        let a = LineSeg2::try_new(p(0, 0), p(4, 0)).unwrap();
        let b = LineSeg2::try_new(p(2, 0), p(6, 0)).unwrap();
        let intersection = a
            .intersect_line_with_policy(&b, &topology_policy())
            .unwrap();

        let LineLineIntersection::Overlap {
            segment,
            a_range,
            b_range,
        } = intersection
        else {
            panic!("expected overlap");
        };

        assert_eq!(segment.start(), &p(2, 0));
        assert_eq!(segment.end(), &p(4, 0));
        assert_eq!(a_range.start(), &Real::try_from(0.5_f64).unwrap());
        assert_eq!(a_range.end(), &s(1));
        assert_eq!(b_range.start(), &s(0));
        assert_eq!(b_range.end(), &Real::try_from(0.5_f64).unwrap());
    }

    /// Parallel horizontal segments on distinct supporting lines have no contact.
    #[test]
    fn line_line_intersection_detects_parallel_disjoint() {
        let a = LineSeg2::try_new(p(0, 0), p(1, 0)).unwrap();
        let b = LineSeg2::try_new(p(0, 1), p(1, 1)).unwrap();
        assert_eq!(
            a.intersect_line_with_policy(&b, &topology_policy())
                .unwrap(),
            LineLineIntersection::None
        );
    }

    /// Independent offsets at signed distances +1 and −1 from a trigonometric chord must
    /// remain disjoint.
    #[test]
    fn independently_constructed_exact_offsets_retain_parallel_relation() {
        let angle = (Real::pi() / Real::from(20_u8)).unwrap();
        let source = LineSeg2::try_new(
            Point2::new(Real::from(15_u8), Real::zero()),
            Point2::new(
                Real::from(15_u8) * angle.clone().cos(),
                Real::from(15_u8) * angle.sin(),
            ),
        )
        .unwrap();
        let left = source.offset_left(Real::one()).unwrap();
        let right = source.offset_left(-Real::one()).unwrap();

        assert_eq!(
            left.intersect_line_with_policy(&right, &topology_policy())
                .unwrap(),
            LineLineIntersection::None
        );
    }

    /// The positive bulge selects the lower half of this circle and includes the
    /// starting endpoint.
    #[test]
    fn arc_sweep_classifies_positive_bulge_semicircle() {
        let arc = CircularArc2::from_bulge(p(0, 0), p(2, 0), s(1)).unwrap();
        assert_eq!(
            arc.contains_sweep_point_with_policy(&p(1, -1), &topology_policy()),
            Classification::Decided(true)
        );
        assert_eq!(
            arc.contains_sweep_point_with_policy(&p(1, 1), &topology_policy()),
            Classification::Decided(false)
        );
        assert_eq!(
            arc.contains_sweep_point_with_policy(&p(0, 0), &topology_policy()),
            Classification::Decided(true)
        );
    }

    /// The negative bulge selects the upper half and includes the terminal endpoint.
    #[test]
    fn arc_sweep_classifies_negative_bulge_semicircle() {
        let arc = CircularArc2::from_bulge(p(0, 0), p(2, 0), s(-1)).unwrap();
        assert_eq!(
            arc.contains_sweep_point_with_policy(&p(1, 1), &topology_policy()),
            Classification::Decided(true)
        );
        assert_eq!(
            arc.contains_sweep_point_with_policy(&p(1, -1), &topology_policy()),
            Classification::Decided(false)
        );
        assert_eq!(
            arc.contains_sweep_point_with_policy(&p(2, 0), &topology_policy()),
            Classification::Decided(true)
        );
    }

    /// The lower semicircle keeps the crossing one quarter along the vertical line and
    /// halfway along the sweep.
    #[test]
    fn line_arc_intersection_keeps_only_points_inside_sweep() {
        let arc = CircularArc2::from_bulge(p(0, 0), p(2, 0), s(1)).unwrap();
        let line = LineSeg2::try_new(p(1, -2), p(1, 2)).unwrap();
        let intersection = line
            .intersect_arc_with_policy(&arc, &topology_policy())
            .unwrap();

        let LineArcIntersection::Point(hit) = intersection else {
            panic!("expected one line-arc hit");
        };

        assert_eq!(hit.point, p(1, -1));
        assert_eq!(hit.line_param, Real::try_from(0.25_f64).unwrap());
        assert_eq!(hit.arc_param, q(1, 2));
        assert_eq!(hit.kind, IntersectionKind::Crossing);
    }

    /// Clockwise traversal selects the upper crossing at line parameter 3/4 and sweep
    /// fraction 1/2.
    #[test]
    fn line_arc_intersection_keeps_clockwise_sweep() {
        let arc = CircularArc2::from_bulge(p(0, 0), p(2, 0), s(-1)).unwrap();
        let line = LineSeg2::try_new(p(1, -2), p(1, 2)).unwrap();
        let intersection = line
            .intersect_arc_with_policy(&arc, &topology_policy())
            .unwrap();

        let LineArcIntersection::Point(hit) = intersection else {
            panic!("expected one line-arc hit");
        };

        assert_eq!(hit.point, p(1, 1));
        assert_eq!(hit.line_param, Real::try_from(0.75_f64).unwrap());
        assert_eq!(hit.arc_param, q(1, 2));
        assert_eq!(hit.kind, IntersectionKind::Crossing);
    }

    /// At y = −1 the line and semicircle touch once at both parameter midpoints.
    #[test]
    fn line_arc_intersection_detects_tangent() {
        let arc = CircularArc2::from_bulge(p(0, 0), p(2, 0), s(1)).unwrap();
        let line = LineSeg2::try_new(p(0, -1), p(2, -1)).unwrap();
        let intersection = line
            .intersect_arc_with_policy(&arc, &topology_policy())
            .unwrap();

        let LineArcIntersection::Point(hit) = intersection else {
            panic!("expected tangent hit");
        };

        assert_eq!(hit.point, p(1, -1));
        assert_eq!(hit.line_param, q(1, 2));
        assert_eq!(hit.arc_param, q(1, 2));
        assert_eq!(hit.kind, IntersectionKind::Tangent);
    }

    /// Reject the supporting circle's upper tangent contact because the selected sweep
    /// is below the diameter.
    #[test]
    fn line_arc_intersection_rejects_circle_hit_outside_sweep() {
        let arc = CircularArc2::from_bulge(p(0, 0), p(2, 0), s(1)).unwrap();
        let line = LineSeg2::try_new(p(0, 1), p(2, 1)).unwrap();
        assert_eq!(
            line.intersect_arc_with_policy(&arc, &topology_policy())
                .unwrap(),
            LineArcIntersection::None
        );
    }

    /// The extended diameter meets the arc twice. Retain both endpoint classifications
    /// and the ordered arc parameters zero and one.
    #[test]
    fn line_arc_intersection_detects_two_endpoint_hits() {
        let arc = CircularArc2::from_bulge(p(0, 0), p(2, 0), s(1)).unwrap();
        let line = LineSeg2::try_new(p(-1, 0), p(3, 0)).unwrap();
        let intersection = line
            .intersect_arc_with_policy(&arc, &topology_policy())
            .unwrap();

        let LineArcIntersection::TwoPoints { first, second } = intersection else {
            panic!("expected two endpoint hits");
        };

        assert_eq!(first.point, p(0, 0));
        assert_eq!(first.arc_param, s(0));
        assert_eq!(first.kind, IntersectionKind::Endpoint);
        assert_eq!(second.point, p(2, 0));
        assert_eq!(second.arc_param, s(1));
        assert_eq!(second.kind, IntersectionKind::Endpoint);
    }

    /// Two radius-five circles cross twice, but the selected sweeps share only (4, 3).
    /// Both sweep fractions equal atan(3/4)/π.
    #[test]
    fn arc_arc_intersection_detects_one_filtered_crossing() {
        let a = CircularArc2::try_from_center(p(5, 0), p(-5, 0), p(0, 0), false).unwrap();
        let b = CircularArc2::try_from_center(p(3, 0), p(13, 0), p(8, 0), true).unwrap();

        let intersection = a.intersect_arc_with_policy(&b, &topology_policy()).unwrap();
        let ArcArcIntersection::Point(hit) = intersection else {
            panic!("expected one filtered arc-arc hit");
        };

        assert_eq!(hit.point, p(4, 3));
        let hit_fraction = (q(3, 4).atan().unwrap() / Real::pi()).unwrap();
        assert_eq!(hit.a_param, hit_fraction);
        assert_eq!(hit.b_param, hit.a_param);
        assert_eq!(hit.kind, IntersectionKind::Crossing);
    }

    /// Externally tangent radius-five semicircles meet at (5, 0), halfway along each
    /// sweep.
    #[test]
    fn arc_arc_intersection_detects_tangent() {
        let a = CircularArc2::try_from_center(p(0, -5), p(0, 5), p(0, 0), false).unwrap();
        let b = CircularArc2::try_from_center(p(10, 5), p(10, -5), p(10, 0), false).unwrap();

        let intersection = a.intersect_arc_with_policy(&b, &topology_policy()).unwrap();
        let ArcArcIntersection::Point(hit) = intersection else {
            panic!("expected tangent arc-arc hit");
        };

        assert_eq!(hit.point, p(5, 0));
        assert_eq!(hit.a_param, q(1, 2));
        assert_eq!(hit.b_param, q(1, 2));
        assert_eq!(hit.kind, IntersectionKind::Tangent);
    }

    /// For two shared endpoints, order the contacts along the first arc and retain the
    /// complementary parameters on the second.
    #[test]
    fn arc_arc_intersection_detects_two_endpoint_hits() {
        let a = CircularArc2::try_from_center(p(4, 3), p(4, -3), p(0, 0), true).unwrap();
        let b = CircularArc2::try_from_center(p(4, -3), p(4, 3), p(8, 0), true).unwrap();

        let intersection = a.intersect_arc_with_policy(&b, &topology_policy()).unwrap();
        let ArcArcIntersection::TwoPoints { first, second } = intersection else {
            panic!("expected two endpoint arc-arc hits");
        };

        assert_eq!(first.point, p(4, 3));
        assert_eq!(first.a_param, s(0));
        assert_eq!(first.b_param, s(1));
        assert_eq!(first.kind, IntersectionKind::Endpoint);
        assert_eq!(second.point, p(4, -3));
        assert_eq!(second.a_param, s(1));
        assert_eq!(second.b_param, s(0));
        assert_eq!(second.kind, IntersectionKind::Endpoint);
    }

    /// Centers twelve units apart put two radius-five supports strictly out of contact.
    #[test]
    fn arc_arc_intersection_detects_disjoint_circles() {
        let a = CircularArc2::try_from_center(p(5, 0), p(-5, 0), p(0, 0), false).unwrap();
        let b = CircularArc2::try_from_center(p(17, 0), p(7, 0), p(12, 0), false).unwrap();

        assert_eq!(
            a.intersect_arc_with_policy(&b, &topology_policy()).unwrap(),
            ArcArcIntersection::None
        );
    }

    /// The shared quarter circle runs from (0, 5) to (−5, 0) and occupies opposite
    /// halves of the two parameter intervals.
    #[test]
    fn arc_arc_intersection_evidence_same_circle_overlap() {
        let a = CircularArc2::try_from_center(p(5, 0), p(-5, 0), p(0, 0), false).unwrap();
        let b = CircularArc2::try_from_center(p(0, 5), p(0, -5), p(0, 0), false).unwrap();

        let intersection = a.intersect_arc_with_policy(&b, &topology_policy()).unwrap();
        let ArcArcIntersection::Overlap {
            segment,
            a_range,
            b_range,
        } = intersection
        else {
            panic!("expected same-circle arc overlap");
        };

        assert_eq!(segment.start(), &p(0, 5));
        assert_eq!(segment.end(), &p(-5, 0));
        assert_eq!(a_range.start(), &Real::try_from(0.5_f64).unwrap());
        assert_eq!(a_range.end(), &s(1));
        assert_eq!(b_range.start(), &s(0));
        assert_eq!(b_range.end(), &Real::try_from(0.5_f64).unwrap());
    }

    /// Reversing the second semicircle preserves the common image and reverses its
    /// overlap correspondence from one to zero.
    #[test]
    fn arc_arc_intersection_evidence_reversed_same_circle_overlap() {
        let a = CircularArc2::try_from_center(p(0, 0), p(2, 0), p(1, 0), false).unwrap();
        let b = CircularArc2::try_from_center(p(2, 0), p(0, 0), p(1, 0), true).unwrap();

        let intersection = a.intersect_arc_with_policy(&b, &topology_policy()).unwrap();
        let ArcArcIntersection::Overlap {
            segment,
            a_range,
            b_range,
        } = intersection
        else {
            panic!("expected reversed same-circle arc overlap");
        };

        assert_eq!(segment.start(), &p(0, 0));
        assert_eq!(segment.end(), &p(2, 0));
        assert_eq!(a_range.start(), &s(0));
        assert_eq!(a_range.end(), &s(1));
        assert_eq!(b_range.start(), &s(1));
        assert_eq!(b_range.end(), &s(0));
    }

    /// Complementary semicircles on the same support share two endpoint contacts and no
    /// arc of positive length.
    #[test]
    fn arc_arc_intersection_evidence_same_circle_endpoint_only_pair() {
        let a = CircularArc2::try_from_center(p(5, 0), p(-5, 0), p(0, 0), false).unwrap();
        let b = CircularArc2::try_from_center(p(5, 0), p(-5, 0), p(0, 0), true).unwrap();

        let intersection = a.intersect_arc_with_policy(&b, &topology_policy()).unwrap();
        let ArcArcIntersection::TwoPoints { first, second } = intersection else {
            panic!("expected same-circle endpoint-only pair");
        };

        assert_eq!(first.point, p(5, 0));
        assert_eq!(first.kind, IntersectionKind::Endpoint);
        assert_eq!(second.point, p(-5, 0));
        assert_eq!(second.kind, IntersectionKind::Endpoint);
    }

    /// Segment dispatch preserves the diagonal line crossing at (1, 1).
    #[test]
    fn segment_intersection_dispatches_line_line() {
        let a = Segment2::Line(LineSeg2::try_new(p(0, 0), p(2, 2)).unwrap());
        let b = Segment2::Line(LineSeg2::try_new(p(0, 2), p(2, 0)).unwrap());
        let intersection = a
            .intersect_segment_with_policy(&b, &topology_policy())
            .unwrap();

        let SegmentIntersection::LineLine(LineLineIntersection::Point { point, kind, .. }) =
            intersection
        else {
            panic!("expected dispatched line-line point");
        };

        assert_eq!(point, p(1, 1));
        assert_eq!(kind, IntersectionKind::Crossing);
    }

    /// Keep line-first operand order when dispatch finds the lower semicircle crossing
    /// at (1, −1).
    #[test]
    fn segment_intersection_dispatches_line_arc_with_order() {
        let line = Segment2::Line(LineSeg2::try_new(p(1, -2), p(1, 2)).unwrap());
        let arc = Segment2::Arc(CircularArc2::from_bulge(p(0, 0), p(2, 0), s(1)).unwrap());
        let intersection = line
            .intersect_segment_with_policy(&arc, &topology_policy())
            .unwrap();

        let SegmentIntersection::LineArc {
            order,
            result: LineArcIntersection::Point(hit),
        } = intersection
        else {
            panic!("expected dispatched line-arc point");
        };

        assert_eq!(order, LineArcOrder::LineThenArc);
        assert_eq!(hit.point, p(1, -1));
    }

    /// Swapping the operands retains the lower crossing while recording the arc first.
    #[test]
    fn segment_intersection_dispatches_arc_line_with_order() {
        let arc = Segment2::Arc(CircularArc2::from_bulge(p(0, 0), p(2, 0), s(1)).unwrap());
        let line = Segment2::Line(LineSeg2::try_new(p(1, -2), p(1, 2)).unwrap());
        let intersection = arc
            .intersect_segment_with_policy(&line, &topology_policy())
            .unwrap();

        let SegmentIntersection::LineArc {
            order,
            result: LineArcIntersection::Point(hit),
        } = intersection
        else {
            panic!("expected dispatched arc-line point");
        };

        assert_eq!(order, LineArcOrder::ArcThenLine);
        assert_eq!(hit.point, p(1, -1));
    }

    /// Arc-pair dispatch returns the sole crossing (4, 3) retained by both sweeps.
    #[test]
    fn segment_intersection_dispatches_arc_arc() {
        let a = Segment2::Arc(
            CircularArc2::try_from_center(p(5, 0), p(-5, 0), p(0, 0), false).unwrap(),
        );
        let b =
            Segment2::Arc(CircularArc2::try_from_center(p(3, 0), p(13, 0), p(8, 0), true).unwrap());
        let intersection = a
            .intersect_segment_with_policy(&b, &topology_policy())
            .unwrap();

        let SegmentIntersection::ArcArc(ArcArcIntersection::Point(hit)) = intersection else {
            panic!("expected dispatched arc-arc point");
        };

        assert_eq!(hit.point, p(4, 3));
        assert_eq!(hit.kind, IntersectionKind::Crossing);
    }
}
