// Rustdoc's auto-trait walk crosses the shared curve/provenance graph. This
// compiler bound is separate from every runtime geometry/resource limit.
#![recursion_limit = "256"]
#![allow(
    clippy::large_enum_variant,
    clippy::result_large_err,
    clippy::too_many_arguments,
    clippy::type_complexity
)]

//! Planar curves, connected paths and regularized filled regions.
//!
//! [`Point2`] holds two [`Real`] coordinates. A generated [`CurvePoint2`] can
//! instead keep a common selected root or a construction that relates both
//! coordinates. Use [`CurvePoint2::coincides_with`] for geometric equality,
//! including when [`CurvePoint2::coordinates`] returns `None`.
//!
//! - [`Curve2::intersect_curve`] reports visits in both curves' parameter
//!   charts. Inspect contacts, shared spans and point images of whole ranges.
//! - [`CurvePath2::intersect_path`] also records the contributing curve indices.
//! - [`CurveRegion2::intersect_boundaries`] compares regularized boundaries.
//!   For the common filled region, use [`CurveRegion2::boolean_region`] with
//!   [`BooleanOp::Intersection`]. Strict containment can give disjoint
//!   boundaries and a nonempty filled intersection.
//!
//! # Reading a result
//!
//! Principal queries use strict predicates by default. An [`ExactCurveError`]
//! can report invalid input or a blocked operation. A successful intersection
//! report can still list unresolved pairs. Check its completeness before
//! inferring that missing visits exclude an intersection.
//!
//! [`evaluate_under`] returns a [`Provisional`] receipt for decisions on the
//! calling thread. A complete report can depend on an authorized approximate
//! decision. Keep the receipt with the report, including when a worker sends
//! it to another thread. [`evaluate_with_budget`] also reports exhaustion of
//! instrumented work counters. Inspect that outer result first.
//!
//! Curves, paths, regions and intersection reports can cross thread and
//! unwind boundaries. A worker starts with its own predicate policy. Moving
//! a report leaves the caller's policy unchanged and preserves any blockers.
//!
//! ```
//! use hypercurve::{Curve2, LineSeg2, Point2, PredicatePolicy, evaluate_under};
//!
//! let a = Curve2::try_from(LineSeg2::try_new(Point2::from_values(0, 0), Point2::from_values(2, 2))?)?;
//! let b = Curve2::try_from(LineSeg2::try_new(Point2::from_values(0, 2), Point2::from_values(2, 0))?)?;
//! let attempt = evaluate_under(PredicatePolicy::APPROXIMATE_512, || a.intersect_curve(&b));
//! let report = attempt.certified().expect("integer diagonals need no terminal decision")?;
//! assert!(report.is_complete());
//! assert_eq!(report.contacts().len(), 1);
//! let crossing = report.contacts()[0].point();
//! assert!(crossing.coincides_with(&Point2::from_values(1, 1).into())?);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

// `decided!` is the shared exact pass-through for `Classification`.
#[macro_use]
extern crate hypersolve;

/// Structural thread and unwind checks for recursive exact carriers.
#[macro_use]
mod carrier_traits;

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
mod bezier_power;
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
/// Map a planar point through two polynomial numerators and a shared weight. Check
/// domain and injectivity separately.
///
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

/// Traverse a circular arc through ordered finite rational charts.
///
pub use arc_bezier::CircularArcBezierDecomposition2;
/// Recover a single rational quadratic piece of a circular arc.
///
pub use arc_bezier::CircularArcBezierSpan2;
/// Bound planar geometry with a closed box that includes its edges.
///
pub use bbox::Aabb2;
/// Choose the initial or final parameter for a Bézier endpoint query.
///
pub use bezier::BezierEndpoint;
/// Build a cubic from four Bernstein controls, including lower-degree and stationary
/// cases.
///
pub use bezier::CubicBezier2;
/// Inspect the derivative at a Bézier endpoint before using it as a direction.
///
pub use bezier::EndpointTangent2;
/// Describe a quadratic with three ordered controls that may coincide.
///
pub use bezier::QuadraticBezier2;
/// Share selected rational coordinate, point and tangent images across private
/// predicates.
pub(crate) use bezier_algebraic_image::{
    BezierAlgebraicImageStatus, BezierAlgebraicRationalCoordinateImage,
    RationalBezierAlgebraicPointImage2, RationalBezierAlgebraicTangentImage2,
};
/// Retain source provenance while linking split fragments into boundary chains.
pub(crate) use bezier_arrangement::{
    BezierArrangementFragment2, BezierArrangementGraph2, BezierArrangementTraversal2,
};
/// Identify the proof supporting a primitive fit’s error bound.
///
pub use bezier_fit::BezierFitBoundKind;
/// Inspect the fitted range, decision policy and error bound separately from any
/// earlier flattening error.
///
pub use bezier_fit::BezierFitCertificate;
/// Interpret the fit bound in Euclidean distance.
///
pub use bezier_fit::BezierFitErrorMetric;
/// Check whether the vertices of a flattened span fit its endpoint chord exactly.
///
pub use bezier_fit::BezierLineFitRelation;
/// Check whether the whole source image covers just its endpoint segment.
///
pub use bezier_fit::BezierLineImageFitRelation;
/// Determine whether all vertices of a flattened span coincide.
///
pub use bezier_fit::BezierPointFitRelation;
/// Test the source itself for a single-point image.
///
pub use bezier_fit::BezierPointImageFitRelation;
/// Recover a line through the flattened vertices with the source subdivision evidence.
///
pub use bezier_fit::CertifiedBezierLineFit2;
/// Use the exact endpoint segment of a Bézier or conic while allowing repeated
/// traversal.
///
pub use bezier_fit::CertifiedBezierLineImage2;
/// Inspect the displaced segment and signed distance of a certified line image.
///
pub use bezier_fit::CertifiedBezierLineImageOffset2;
/// Follow a line fit through a signed displacement while keeping its original
/// flattening bound.
///
pub use bezier_fit::CertifiedBezierLineOffset2;
/// Inspect the common vertex and both stages of the error accounting.
///
pub use bezier_fit::CertifiedBezierPointFit2;
/// Recover the one point occupied by the entire certified source.
///
pub use bezier_fit::CertifiedBezierPointImage2;
/// Read the distance tolerance and subdivision statistics of an accepted flattening.
///
pub use bezier_flatten::BezierFlatteningCertificate;
/// Choose the requested chord error and subdivision limits.
///
pub use bezier_flatten::BezierFlatteningOptions;
/// Use an ordered chord approximation together with its Bézier error evidence.
///
pub use bezier_flatten::CertifiedBezierPolyline2;
/// Inspect the certified polyline produced from a curve or a multi-piece path.
///
pub use bezier_flatten::CertifiedCurvePolyline2;
/// Locate a parameter attaining a requested prefix length inside a certified interval.
///
pub use bezier_metric::BezierArcLengthParameterRegion2;
/// Enclose distance along the curve, counting every traversal.
///
pub use bezier_metric::BezierLengthBounds2;
/// Accumulate signed area and first moments up to each boundary index.
///
pub use bezier_moment::BezierAreaMomentPrefixSums2;
/// Combine oriented boundary integrals to obtain area and first moments of a closed
/// path.
///
pub use bezier_moment::BezierAreaMoments2;
/// Query accumulated signed area contributions of successive Bézier pieces.
///
pub use bezier_moment::BezierAreaPrefixSums2;
/// Build a straight carrier from two retained endpoints without rounding either one.
pub(crate) use bezier_offset::BezierAlgebraicChord2;
/// Keep the construction of a point shared by two algebraic chords.
pub(crate) use bezier_offset::BezierAlgebraicChordPairPoint2;
/// Restrict a cusp semicircle with its endpoint cuts and traversal intact.
pub(crate) use bezier_offset::BezierAlgebraicCuspSemicircleFragment2;
/// Retain the source and signed normal distance of an exact parallel, including
/// nonrational images.
///
pub use bezier_offset::BezierParallel2;
/// Submit a polynomial candidate for a separate error check against a parallel.
///
pub use bezier_offset::BezierParallelApproximationCurve2;
/// Inspect exact evidence for exceptional parameters on an analytic parallel.
///
pub use bezier_offset::BezierParallelSingularityAnalysis2;
/// Recover the original polynomial or rational span behind an offset.
///
pub use bezier_offset::BezierParallelSource2;
/// Control the proof of a distance bound at corresponding source and candidate
/// parameters.
///
pub use bezier_offset::BezierParallelVerificationOptions;
/// Inspect the two quadratic pieces proposed for one cubic span.
///
pub use bezier_offset::Blend2dCubicQuadraticReduction2;
/// Evaluate a quadratic offset proposal with its bound on radial excursion.
///
pub use bezier_offset::Blend2dQuadraticOffsetCandidate2;
/// Inspect a verified polynomial approximation and its distance bound relative to the
/// analytic parallel.
///
pub use bezier_offset::CertifiedBezierParallelApproximation2;
/// Follow connected polynomial pieces approximating one retained parallel.
///
pub use bezier_offset::CertifiedBezierParallelPath2;
/// Match one certified candidate to its interval on the source.
///
pub use bezier_offset::CertifiedBezierParallelSpan2;
/// Inspect the ordered output and evidence of a primitive path offset.
///
pub use bezier_offset::CertifiedCurvePathParallel2;
/// Recover a rational offset using a certified polynomial speed identity.
///
pub use bezier_offset::CertifiedPythagoreanHodographOffset2;
/// Inspect a cubic interpolating the displaced endpoints before distance verification.
///
pub use bezier_offset::LevienCubicOffsetCandidate2;
/// Preserve the construction of generated points through displacement, intersection
/// and similarity.
pub(crate) use bezier_offset::{
    BezierAlgebraicChordParallelPoint2, BezierAlgebraicCuspChordDerivedPoint2,
    BezierAlgebraicCuspChordPoint2, BezierAnalyticParallelPoint2, BezierSimilarityPoint2,
};
/// Distinguish isolated parallel contacts from incidence along a whole component.
pub(crate) use bezier_offset::{BezierParallelIncidence2, BezierParallelPairIntersectionSet2};
/// Keep a parameter root selected by its defining polynomial and isolator.
///
pub use bezier_parameter::BezierAlgebraicParameter2;
/// Carry a scalar or selected algebraic cut into a source-specific domain check.
///
pub use bezier_parameter::BezierParameter2;
/// Bound a parameter root with ordered closed endpoints, allowing a singleton.
///
pub use bezier_parameter::BezierParameterInterval;
/// Define a parameter equation by coefficients in ascending powers.
///
pub use bezier_parameter::BezierParameterPolynomial;
/// Select a nonempty span with distinct endpoints and an explicit traversal.
///
pub use bezier_parameter::BezierParameterRange2;
/// Order incident extension roots away from a finite anchor.
///
pub use bezier_parameter::BezierParameterRayDirection2;
/// Retrieve the isolated unit-chart roots and the work recorded for their discovery.
///
pub use bezier_parameter::BezierRootIsolationResult2;
/// Inspect root-isolation counters without treating them as a bound on total work.
///
pub use bezier_parameter::BezierRootIsolationTrace2;
/// Represent regularized planar material with exact boundaries, holes and disconnected
/// components.
///
pub use bezier_region::CurveRegion2;
/// Follow a closed chain of boundary pieces with its retained connectivity.
///
pub use bezier_region::CurveRegionBoundaryLoop2;
/// Inspect the chord approximation evidence for every region loop.
///
pub use bezier_region::CurveRegionCertifiedSegmentationEvidence2;
/// Use the line-only result of a region segmentation with its supporting bounds.
///
pub use bezier_region::CurveRegionCertifiedSegmentationResult2;
/// Trace a boundary fragment back to its contributing curve.
pub(crate) use bezier_region::CurveRegionFragmentSource2;
/// Distinguish the outer boundary of material from a hole.
///
pub use bezier_region::CurveRegionLoopRole;
/// Borrow a compatible boundary as lines and circular arcs without converting the
/// filled set.
///
pub use bezier_region::CurveRegionNativeContourView2;
/// Find the holes belonging to a retained material boundary.
///
pub use bezier_region::CurveRegionProfile2;
/// Trace one segmented boundary back to its source loop.
///
pub use bezier_region::CurveRegionSegmentationLoopEvidence2;

/// Keep the native Bézier or conic representation of a restricted source.
pub(crate) use bezier_split::BezierSubcurve2;
/// Keep a cut in the native chart of its curve, including selected contact parameters.
///
pub use bezier_split::CurveParameter2;
/// Restrict one curve to an oriented interval of local cuts.
///
pub use bezier_split::CurveParameterRange2;
/// Carry exact split pieces and their parallel supports into reconstruction.
pub(crate) use bezier_split::{BezierParallelFragment2, BezierSplitFragment2};
/// Evaluate an algebraic cut while retaining the parameter defining its endpoint.
pub(crate) use bezier_split_endpoint::BezierAlgebraicEndpointImage2;
/// Order incident tangents and compare higher derivatives when directions agree.
pub(crate) use bezier_tangent_order::{
    BezierAlgebraicSameTangentOrderStatus, BezierAlgebraicTangentOrderStatus,
    BezierAlgebraicTangentVector2, BezierTangentTurnOrdering2,
    compare_algebraic_same_tangent_second_order, compare_algebraic_same_tangent_third_order,
};
/// Select the coordinate for a monotonicity or bounding query.
///
pub use bezier_topology::Axis2;
/// Retain contact type and crossing direction when testing a Bézier against a line.
pub(crate) use bezier_topology::{
    BezierLineContact, BezierLineContactKind, BezierLineContactRelation,
    BezierLineCrossingDirection,
};
/// Choose which material to keep from two regularized regions.
///
pub use boolean_op::BooleanOp;
/// Encode an outgoing line or circular sweep at a chain vertex.
///
pub use bulge::BulgeVertex2;
/// Outcome of a geometric predicate. A decided answer is interpreted under the
/// active curve policy and its operation-level certainty receipt.
///
pub use classify::Classification;
/// Locate a point on, to the left of or to the right of a directed support.
///
pub use classify::LineSide;
/// Reason a predicate remained unresolved, including failures of ordering,
/// support admission, work allowance or checked storage.
///
pub use classify::UncertaintyReason;
/// Close a connected sequence of native line and arc segments.
///
pub use contour::Contour2;
/// Classify a point with respect to a closed contour and its boundary.
///
pub use contour::ContourPointLocation;
/// Choose how winding determines the filled interior.
///
pub use contour::FillRule;
/// Model a planar curve and share its exact representation across operations.
///
pub use curve::Curve2;
/// Control whether a corner solution may extend either incident curve.
///
pub use curve::CurveCornerMode2;
/// Inspect the geometric reason a supported corner request has no solution.
///
pub use curve::CurveCornerNoSolution2;
/// Distinguish proved absence, one solution and multiple ordered candidates.
///
pub use curve::CurveCornerSolutions2;
/// Access the two scalar derivative components and their known zero status.
///
pub use curve::CurveDerivative2;
/// Identify the geometric family used for curve dispatch and diagnostics.
///
pub use curve::CurveFamily2;
/// Specify the radius and any exact constraints needed to select a circular corner.
///
pub use curve::CurveFillet2;
/// Identify a fillet contact in the original incident curve's chart.
///
pub use curve::CurveFilletContact2;
/// Inspect the underlying geometry of a top-level curve.
///
pub use curve::CurveGeometry2;
/// Read the traversal direction of a certified simple loop.
///
pub use curve::CurveLoopOrientation2;
/// Inspect a generated span's source, signed offset and guarantee after later edits.
///
pub use curve::CurveParallelFidelity2;
/// Distinguish exact image equality from a bound at matching source parameters.
///
pub use curve::CurveParallelFidelityMetric2;
/// Follow the reference parallel through one of the maps applied to the output.
///
pub use curve::CurveParallelFidelityTransform2;
/// Choose which adjacent piece to evaluate at a span boundary.
///
pub use curve::CurveParameterSide2;
/// Operate on a connected sequence of curves in authored order.
///
pub use curve::CurvePath2;
/// Translate an individual support chart into the public parameter of its curve.
///
pub use curve::CurveSpanRange2;
/// Retain derivative coordinates at a selected cut even when they need a joint
/// algebraic description.
///
pub use curve::CurveVector2;
/// Locate an exact Bézier or conic fragment in its parent parameter range.
///
pub use curve::NativeBezierFragment2;
/// Evaluate a selected real branch in its original parameter even after mapping.
///
pub use curve::PolynomialCurveBranch2;
/// Recover all admitted branches and isolated points from certified topology.
///
pub use curve::PolynomialCurveSet2;
/// Identify the box edge crossed by a containment witness.
///
pub use curve_box_containment::BoxBoundary2;
/// Distinguish full containment in a closed box from a witnessed escape.
///
pub use curve_box_containment::CurveBoxContainment2;
/// Recover the point beyond a box edge and its location on the source.
///
pub use curve_box_containment::CurveBoxEscape2;
/// Keep candidate parameter sets separate from contacts checked on the original
/// branches.
pub(crate) use curve_intersection::CurveIntersectionCandidates2;
/// Recover a contact point and the corresponding cut on each curve.
///
pub use curve_intersection::CurveIntersectionContact2;
/// Follow a shared arc through both source ranges and their endpoint inclusion rules.
///
pub use curve_intersection::CurveIntersectionOverlap2;
/// Locate the two promoted spans whose intersection remains incomplete.
///
pub use curve_intersection::CurveIntersectionPairBlocker2;
/// Identify which decision prevented complete topology for a pair of spans.
///
pub use curve_intersection::CurveIntersectionPairBlockerKind2;
/// Track a single common image point reached by an entire parameter range on at least
/// one operand.
///
pub use curve_intersection::CurveIntersectionParameterComponent2;
/// Inspect discovered contacts and check for unresolved curve pairs before consuming
/// the result.
///
pub use curve_intersection::CurveIntersectionResult2;
/// Use the exact pieces split from both curves after a complete intersection.
///
pub use curve_intersection::CurveIntersectionTopology2;
/// Locate a source span and its local cut without losing selected-root evidence.
///
pub use curve_intersection::CurveLocation2;
/// Retain a connected set of parameter visits with excluded ends where the source is
/// undefined.
///
pub use curve_intersection::CurveLocationComponent2;
/// Determine whether two traversals agree on their shared image.
///
pub use curve_intersection::CurveOverlapOrientation2;
/// Keep a single cut or a closed interval of cuts in one support chart.
///
pub use curve_intersection::CurveParameterSet2;
/// Enumerate all source visits to a point, including parameter ranges.
///
pub use curve_intersection::CurvePointLocations2;
/// Borrow a proved oriented image together with the curve establishing it.
///
pub use curve_native_image::CurveNativeImage2;
/// Use the complete line or arc image while retaining the original source.
///
pub use curve_native_segment::CurveNativeSegment2;
/// Inspect the signed displacement and finite source chart underlying an analytic
/// offset.
///
pub use curve_parallel::CurveAnalyticParallel2;
/// Identify the authored curve pair blocking a complete path intersection.
///
pub use curve_path_intersection::CurvePathIntersectionBlocker2;
/// Trace a path contact to the incident curves and spans.
///
pub use curve_path_intersection::CurvePathIntersectionContact2;
/// Match the two path portions sharing a certified arc.
///
pub use curve_path_intersection::CurvePathIntersectionOverlap2;
/// Preserve repeated parameters with one common image point across two paths.
///
pub use curve_path_intersection::CurvePathIntersectionParameterComponent2;
/// Read path contacts alongside any blockers left by the pair queries.
///
pub use curve_path_intersection::CurvePathIntersectionResult2;
/// Retrieve complete contact evidence and both paths’ split pieces.
///
pub use curve_path_intersection::CurvePathIntersectionTopology2;
/// Recover the pieces of one path element in traversal order.
///
pub use curve_path_intersection::CurvePathSplit2;
/// Compare selected points directly when separate coordinates are unavailable.
///
pub use curve_point::CurvePoint2;
/// Query a linear combination of both coordinates plus a constant.
///
pub use curve_point::CurvePointAffineForm2;
/// Dispatch point queries to the stored construction and its selection evidence.
pub(crate) use curve_point::CurvePointData2;
/// Inspect a point's construction for replay without rounding its coordinates.
///
pub use curve_point::CurvePointDefinition2;
/// Compare a rational expression to a scalar where its weight is nonzero.
///
pub use curve_point::CurvePointRationalForm2;
/// Trace an unresolved intersection to its pair of retained boundaries.
///
pub use curve_region_boolean::BoundaryIntersectionBlocker2;
/// Inspect a point shared by two region boundary carriers.
///
pub use curve_region_boolean::BoundaryIntersectionContact2;
/// Pair corresponding endpoints across a shared boundary span.
///
pub use curve_region_boolean::BoundaryIntersectionOverlap2;
/// Inspect contacts, shared spans and unresolved pairs before using boundary topology.
///
pub use curve_region_boolean::BoundaryIntersectionResult2;
/// Identify which input supplied a boundary carrier.
///
pub use curve_region_boolean::CurveRegionBooleanOperand2;
/// Access union, intersection, difference and symmetric difference for one pair of
/// filled sets.
///
pub use curve_region_boolean::CurveRegionBooleanResults2;
/// Evaluate a boundary curve in its own chart and recover its loop and fragment
/// provenance.
///
pub use curve_region_boolean::CurveRegionCarrier2;
/// Follow a maximal connected portion of a clipped path.
///
pub use curve_region_trim::CurvePathRegionTrim2;
/// Locate a clipped curve piece by its original position in the path.
///
pub use curve_region_trim::CurvePathRegionTrimFragment2;
/// Identify the boundary carrier and source evidence at a trim endpoint.
///
pub use curve_region_trim::CurveRegionBoundaryContact2;
/// Identify whether a trim endpoint belongs to a material or hole boundary.
///
pub use curve_region_trim::CurveRegionBoundaryKind2;
/// Trace a clipped span and its endpoint contacts back to the input curve.
///
pub use curve_region_trim::CurveRegionTrimFragment2;
/// Use a scalar parameterization of the whole finite image while retaining the source
/// curve.
///
pub use curve_scalar_chart::CurveScalarChart2;
/// Join native segments into an ordered chain.
///
pub use curve_string::CurveString2;
/// Select the end of an open chain for an edit.
///
pub use curve_string::CurveStringEndpoint2;
/// Locate a segment-pair event on two connected chains.
///
pub use curve_string::CurveStringIntersection;
/// Record the relative orientation used to join two open strings.
///
pub use curve_string::CurveStringLinkKind2;
/// Keep a trim location in the original segment chart.
///
pub use curve_string::CurveStringTrimPoint2;
/// Inspect the native cause of a construction, arithmetic or topology failure.
///
pub use error::CurveError;
/// Identify the curve operation associated with an error or unresolved decision.
///
pub use error::CurveOperation2;
/// Return a native curve value or its diagnostic.
///
pub use error::CurveResult;
/// Inspect why an exact operation could not certify a required decision.
///
pub use error::ExactCurveBlocker;
/// Distinguish invalid geometry from a blocked operation with its context.
///
pub use error::ExactCurveError;
/// Receive the principal operation’s value or contextual failure. Policy evaluation
/// supplies the certainty receipt.
///
pub use error::ExactCurveResult;
/// Inspect a normalized point, shared span or unresolved relation between contours.
///
pub use events::ContourIntersection;
/// Process the normalized events from one contour pair.
///
pub use events::ContourIntersectionSet;
/// Choose which contour’s parameters to read from a pair event.
///
pub use events::ContourOperand;
/// Match the two portions of a finite contour overlap.
///
pub use events::ContourOverlapIntersection;
/// Locate an isolated event on both input contours.
///
pub use events::ContourPointIntersection;
/// Trace an undecided contour event to its segment pair.
///
pub use events::ContourUncertainIntersection;
/// Inspect structural information derived from a polynomial control polygon.
///
pub use facts::Bezier2Facts;
/// Read the stored polynomial degree even for a lower-degree image.
///
pub use facts::BezierDegree;
/// Reuse structural evidence from an arc’s defining coordinates.
///
pub use facts::CircularArc2Facts;
/// Summarize scalar and segment structure across a chain or contour.
///
pub use facts::CurveStringFacts;
/// Read endpoint facts and differences in the stored line direction.
///
pub use facts::LineSeg2Facts;
/// Inspect structural evidence for the two stored coordinates.
///
pub use facts::Point2Facts;
/// Distinguish control-coordinate facts from the three Bernstein weight flags.
///
pub use facts::RationalQuadraticBezier2Facts;
/// Inspect a native region summary covering material and holes.
///
pub use facts::RegionFacts;
/// Recover the cached facts for a native line or arc.
///
pub use facts::Segment2Facts;
/// Choose between the native straight and circular families.
///
pub use facts::SegmentKind;
/// Read separate totals for straight and circular pieces.
///
pub use facts::SegmentKindCounts;
/// Inspect projected binary64 vertices and the requested chord tolerance.
///
pub use finite_projection::FinitePolyline2;
/// Set the display tolerance used to sample geometry into binary64 segments.
///
pub use finite_projection::FiniteProjectionOptions;
/// Keep the projected holes grouped with their material ring.
///
pub use finite_projection::FiniteRegionProfile2;
/// Project a scalar for display with distinct interruption and range failures.
///
pub use finite_projection::finite_display_scalar;
/// Average projected vertices, omitting one closing copy and rejecting
/// nonfinite coordinates and sums.
///
pub use finite_projection::finite_polyline_vertex_centroid;
/// Compute the signed shoelace area with implicit closure and checked
/// normalization and arithmetic.
///
pub use finite_projection::finite_ring_signed_area;
/// Recover the source portion between consecutive contour cuts.
///
pub use fragment::ContourFragment;
/// Traverse split pieces in the order of their source contour.
///
pub use fragment::ContourFragmentSet;
/// Cause reported by the bivariate topology solver, including invalid domains,
/// whole vertical fibers, inadmissible coefficients and reached resource limits.
///
pub use hypersolve::bivariate_topology::BivariateTopologyError;
/// Receipt for a refused work request, identifying the kind and the applicable limit.
///
pub use hypersolve::work_budget::BudgetExceeded;
/// Carries admitted work counts alongside the operation result or its budget refusal.
///
pub use hypersolve::work_budget::BudgetOutcome;
/// Shared one-way cancellation signal observed at instrumented work checks.
///
pub use hypersolve::work_budget::CancellationToken;
/// Allowances for instrumented root refinements and algebraic promotions across
/// a synchronous operation and nested calls. Other costs can grow independently.
///
pub use hypersolve::work_budget::WorkBudget;
/// Identifies a charged refinement or promotion, cancellation, or a coefficient-size stop.
///
pub use hypersolve::work_budget::WorkKind;
/// Counts refinement and promotion units admitted during this scope, including nested work.
///
pub use hypersolve::work_budget::WorkUsage;
/// Distinguish isolated contacts, shared arcs and unresolved circle-arc relations.
///
pub use intersect::ArcArcIntersection;
/// Locate one point shared by two bounded arcs.
///
pub use intersect::ArcArcIntersectionPoint;
/// One continuous pair of angular ranges in a split circular overlap.
///
pub use intersect::ArcArcOverlap;
/// Compare full supporting circles before testing the selected arc domains.
///
pub use intersect::CircleCircleRelation;
/// Distinguish a crossing, endpoint, tangency or shared interval.
///
pub use intersect::IntersectionKind;
/// Inspect up to two meetings of a finite segment with a circular arc.
///
pub use intersect::LineArcIntersection;
/// Recover a line–arc hit with both incident parameters.
///
pub use intersect::LineArcIntersectionPoint;
/// Track which operand of a mixed segment pair supplied the arc.
///
pub use intersect::LineArcOrder;
/// Classify an oriented infinite line against an entire supporting circle.
///
pub use intersect::LineCircleRelation;
/// Inspect a finite line pair for separation, contact, overlap or an unresolved
/// predicate.
///
pub use intersect::LineLineIntersection;
/// Store two scalar chart endpoints in traversal order, including descending and
/// singleton ranges.
///
pub use intersect::ParamRange;
/// Recover the native line–line, line–arc or arc–arc intersection evidence.
///
pub use intersect::SegmentIntersection;
/// Identify the failure that prevented publication of a sampled region.
///
pub use marching_squares::MarchingSquaresError;
/// Borrow a grid with increasing axes and x-fast values. Nonpositive samples select
/// the interior.
///
pub use marching_squares::MarchingSquaresGrid;
/// Interpolate grid edge crossings and build the region of the resulting polygonal
/// model.
///
pub use marching_squares::marching_squares;
/// Retain an authored rational B-spline and share its span calculations across clones.
///
pub use nurbs::NurbsCurve2;
/// Choose the endpoint treatment of a stroked open path.
///
pub use offset::OffsetCap;
/// Choose the outward join construction for a signed region offset.
///
pub use offset::OffsetCornerStyle2;
/// Store two independently represented real coordinates.
///
pub use point::Point2;
/// Read the weakest predicate qualification observed during a completed operation.
///
pub use policy::CurveCertainty;
/// Configure a lossy edge preview for display.
///
pub use policy::CurvePreviewOptions;
/// Keep a callback value with the weakest certainty observed during its evaluation.
///
pub use policy::Provisional;
/// Run principal curve operations with a chosen predicate policy and inspect the
/// resulting certainty.
///
pub use policy::evaluate_under;
/// Share a work allowance across nested operations under the selected predicate
/// policy.
///
pub use policy::evaluate_with_budget;
/// Add cooperative cancellation to a budgeted curve evaluation.
///
pub use policy::evaluate_with_cancellable_budget;
/// Evaluate with the approximate −512 terminal enabled and retain the qualification of
/// the result.
///
pub use policy::provisional;
/// Keep principal curve queries strict across nested callbacks in an authoritative consumer.
///
pub use policy::with_strict_topology;
/// Pass the active decision policy and retain the certainty consumed by a computation.
pub(crate) use policy::{CurveContext, CurveOutcome};
/// Retain the authored controls and knot data through polynomial B-spline
/// decomposition.
///
pub use polynomial_spline::PolynomialSplineCurve2;
/// Use three weighted control points to describe a rational quadratic span.
///
pub use rational_bezier::RationalQuadraticBezier2;
/// Inspect the weight-discriminant class subject to the conic’s nondegeneracy
/// conditions.
///
pub use rational_bezier::RationalQuadraticConicKind;
/// Specify a projective Bernstein control, including a direction with zero weight.
///
pub use rational_bezier_general::HomogeneousControl2;
/// Represent a positive-degree rational span with homogeneous polynomial controls.
///
pub use rational_bezier_general::RationalBezier2;
/// Share rational contacts, overlaps and point preimages with the arrangement kernel.
pub(crate) use rational_bezier_general::{
    RationalBezierIntersectionContacts2, RationalBezierIntersectionOverlap2,
    RationalBezierPointIncidence2,
};
/// Choose how sampled points may be reconstructed into lines and circular arcs.
///
pub use reconstruct::PolylineReconstructionOptions;
/// Locate a query relative to the filled region and its boundary.
///
pub use region::RegionPointLocation;
/// Represent a bounded circular sweep between two endpoints.
///
pub use segment::CircularArc2;
/// Keep the ordered endpoints of a finite straight segment.
///
pub use segment::LineSeg2;
/// Carry a native line or circular arc through segment operations.
///
pub use segment::Segment2;
/// Inspect the periodicity evidence retained with a spline.
///
pub use spline_periodic::SplinePeriodicity2;
/// Collect contour cuts by segment, including each segment’s two ends.
///
pub use split::ContourSplitMap;
/// Group split parameters and their points by source segment.
///
pub use split::ContourSplitMarkers;
/// Pair a segment-local cut with its geometric point.
///
pub use split::SegmentSplitMarker;
/// Traverse a completed contour skeleton by its indexed nodes and arcs.
///
pub use straight_skeleton::StraightSkeleton2;
/// Evaluate wavefront time as an affine function of position on a trajectory.
///
pub use straight_skeleton::StraightSkeletonAffineTime2;
/// Follow a skeleton edge between two node indices and inspect its geometry.
///
pub use straight_skeleton::StraightSkeletonArc2;
/// Distinguish a straight graph edge from a retained conic branch.
///
pub use straight_skeleton::StraightSkeletonArcGeometry2;
/// Identify an original bisector, a generated bisector or a terminal ridge.
///
pub use straight_skeleton::StraightSkeletonArcKind2;
/// Inspect the reason a skeleton calculation stopped without a complete graph.
///
pub use straight_skeleton::StraightSkeletonBlocker2;
/// Recover the supporting equation, trajectory family and any affine time map of a
/// curved edge.
///
pub use straight_skeleton::StraightSkeletonConicBranch2;
/// Check which image certificate a curve family needs before skeleton construction.
///
pub use straight_skeleton::StraightSkeletonCurveFamilySupport2;
/// Trace a bisector to the wavefront supports created by earlier events.
///
pub use straight_skeleton::StraightSkeletonGeneratedBisector2;
/// Inspect a global contact candidate checked against the moving finite edges.
///
pub use straight_skeleton::StraightSkeletonGlobalContactEvent2;
/// Classify the participating wavefront features at a global contact.
///
pub use straight_skeleton::StraightSkeletonGlobalContactKind2;
/// Read the quadratic equation underlying a trajectory. Selecting the moving branch
/// requires further evidence.
///
pub use straight_skeleton::StraightSkeletonImplicitConic2;
/// Locate a possible meeting of the endpoints of a moving circular edge.
///
pub use straight_skeleton::StraightSkeletonLocalArcEvent2;
/// Classify a local event involving an arc and its two neighboring supports.
///
pub use straight_skeleton::StraightSkeletonLocalArcEventKind2;
/// Inspect a skeleton vertex and its recorded wavefront event.
///
pub use straight_skeleton::StraightSkeletonNode2;
/// Recover the event or source feature responsible for a graph node.
///
pub use straight_skeleton::StraightSkeletonNodeKind2;
/// Check the stage reached and retrieve the completed graph or its blocker.
///
pub use straight_skeleton::StraightSkeletonResult2;
/// Inspect an exact splice candidate for a reflex vertex.
///
pub use straight_skeleton::StraightSkeletonSpliceEvent2;
/// Distinguish validation, wavefront preparation, scheduling and completion.
///
pub use straight_skeleton::StraightSkeletonStage2;
/// Trace a moving support back to an input edge or a later event.
///
pub use straight_skeleton::StraightSkeletonSupportProvenance2;
/// Inspect the implicit geometry used to track one moving vertex.
///
pub use straight_skeleton::StraightSkeletonTrajectoryGeometry2;
/// Identify a linear, elliptic, hyperbolic or parabolic vertex path.
///
pub use straight_skeleton::StraightSkeletonTrajectoryKind2;
/// Recover the incident sources and path of an initial wavefront vertex.
///
pub use straight_skeleton::StraightSkeletonVertexTrajectory2;
/// Inspect native parallel graph size before decoding coordinates or validating the
/// construction.
///
#[cfg(feature = "svg")]
pub use svg::NativeParallelFidelityShape2;
/// Inspect a failure of SVG parsing, reconstruction or export.
///
#[cfg(feature = "svg")]
pub use svg::SvgError;
/// Access the supported geometric contents of an SVG document.
///
#[cfg(feature = "svg")]
pub use svg::SvgGeometry2;
/// Configure finite rendering and exact metadata limits for SVG interchange.
///
#[cfg(feature = "svg")]
pub use svg::SvgOptions;
/// Return a geometry interchange result with SVG-specific diagnostics.
///
#[cfg(feature = "svg")]
pub use svg::SvgResult;
/// Inspect an individual subpath decoded from SVG path data.
///
#[cfg(feature = "svg")]
pub use svg::SvgSubpath2;
/// Write display paths and native reconstruction metadata with the default settings.
///
#[cfg(feature = "svg")]
pub use svg::export_svg_document;
/// Choose projection and exact metadata bounds for a complete SVG export.
///
#[cfg(feature = "svg")]
pub use svg::export_svg_document_with_options;
/// Read a supported SVG document using the default sampling and replay settings.
///
#[cfg(feature = "svg")]
pub use svg::import_svg_document;
/// Set explicit sampling and reconstruction limits when importing SVG geometry.
///
#[cfg(feature = "svg")]
pub use svg::import_svg_document_with_options;
/// Decode SVG path commands while retaining the rational values of decimal input.
///
#[cfg(feature = "svg")]
pub use svg::parse_svg_path_data;
/// Transform planar geometry by translation and a nonsingular uniform scale with
/// rotation or reflection.
///
pub use transform::Similarity2;
/// Query the closed set of displacements causing contact or overlap.
///
pub use translation_obstacle::TranslationObstacle2;
/// Identify why a forbidden translation set could not be constructed.
///
pub use translation_obstacle::TranslationObstacleBlocker2;
/// Inspect normalization counts and either the constructed obstacle or its blocker.
///
pub use translation_obstacle::TranslationObstacleEvidence2;
/// Identify the fixed or moving input named by a construction blocker.
///
pub use translation_obstacle::TranslationObstacleOperand2;
/// Recover the two original vertices whose difference generated an obstacle vertex.
///
pub use translation_obstacle::TranslationObstacleVertexSource2;
/// Construct the forbidden translations of a moving convex polygon against a fixed
/// convex polygon.
///
pub use translation_obstacle::translation_obstacle_convex;
/// Read triangle vertices from the finite projection of a region.
///
#[cfg(feature = "triangulation")]
pub use triangulation::FiniteTriangle2;
/// Triangulate projected material and its supplied holes after normalizing the finite
/// rings.
///
#[cfg(feature = "triangulation")]
pub use triangulation::triangulate_finite_rings;
/// Triangulate native polygonal contours with the supplied hole ownership and original
/// exact vertices.
///
#[cfg(feature = "triangulation")]
pub use triangulation::triangulate_linear_contours;

/// Exact rational scalar for coordinates, coefficients and parameter bounds.
///
pub use hyperreal::Rational;
/// Scalar carrier for rational and computable real geometry. Decisions about
/// general represented values can require refinement or remain unresolved.
///
pub use hyperreal::Real;
/// Negative, zero or positive sign reported for a scalar. The surrounding
/// predicate or operation supplies the qualification of that decision.
///
pub use hyperreal::RealSign;
/// Borrow a directed scalar such as a retained CAD bulge.
///
pub use hyperreal::SignedRealRef;
/// Bitset of symbolic families retained by a scalar representation, used to schedule proofs.
///
pub use hyperreal::SymbolicDependencyMask;
/// Structural evidence that a scalar is zero, nonzero or still undetermined.
///
pub use hyperreal::ZeroKnowledge;

/// Selects certified-only decisions or permits the approximate −512 terminal.
/// Use the operation receipt to determine which decisions consumed approximation.
///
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
        let midpoint = line.point_at(Real::try_from(0.5_f64).unwrap()).unwrap();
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
        assert_eq!(
            arc.bulge().map(|view| view.value().into_owned()),
            Some(s(1))
        );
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
        assert_eq!(
            arc.bulge().map(|view| view.value().into_owned()),
            Some(s(-1))
        );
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
