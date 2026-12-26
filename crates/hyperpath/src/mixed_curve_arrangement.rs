//! Merge line breakpoints across explicit arcs, quadratic and cubic Béziers
//! and rational conics. Non-line fragment pairs must be siblings of the
//! same source or pass a [separation test](MixedCurveFragmentSeparationClass).
//! For two quadratic fragments an extremal coordinate can restrict
//! all contacts to their endpoints, even when their boxes share a
//! whole side. A stationary cubic return to an endpoint can also
//! supply an interior visit. Callers must supply other required
//! curve-curve splits.
//! A line/quadratic event that remains unknown suppresses the shared
//! graph. Unresolved cubic and conic contacts can retain endpoint
//! incidence without successors. Check the event and promotion records
//! before using the graph.

use std::cmp::Ordering;

use hyperlimit::{Point2, PredicatePolicy, compare_reals, point2_equal};
use hyperreal::{Real, RealExactSetFacts};

use crate::arc::{ExplicitArcPointClassification, ExplicitCircularArc};
use crate::arrangement::{
    ExplicitArcArrangementFragment, ExplicitArcSetArrangementEvent, LineArcArrangementEvent,
    LineArrangementBreakpoint, LineArrangementError, LineArrangementEvent,
    arrange_line_segments_with_explicit_arcs,
};
use crate::bezier::{BezierParameter, CubicBezier, QuadraticBezier, RationalQuadraticBezier};
use crate::bezier_arrangement::{derivative_cubic_real, eval_quadratic_at_real};
use crate::curve_cell::{
    CurveArrangementCellError, CurveArrangementCellGraph, WalkMode, arrangement_buffer,
    build_line_mixed_bezier_cell_graph, push_arrangement_entry, stationary_endpoint_direction,
    vector_is_zero,
};
use crate::mixed_bezier_arrangement::compare_line_parameters;
use crate::mixed_bezier_arrangement::{
    LineQuadraticBezierArrangementError, LineQuadraticBezierArrangementEvent,
    MixedLineArrangementBreakpoint, MixedLineArrangementFragment, QuadraticBezierRealFragment,
    arrange_line_segments_with_quadratic_beziers,
};
use crate::mixed_conic_arrangement::{
    LineRationalQuadraticBezierAlgebraicBreakpoint,
    LineRationalQuadraticBezierAlgebraicBreakpointOrder,
    LineRationalQuadraticBezierAlgebraicBreakpointSequence,
    LineRationalQuadraticBezierAlgebraicEndpointEnvelope,
    LineRationalQuadraticBezierAlgebraicSourceSpan, LineRationalQuadraticBezierArrangementError,
    LineRationalQuadraticBezierArrangementEvent,
    LineRationalQuadraticBezierExactAlgebraicBreakpointPromotion,
    LineRationalQuadraticBezierSupportOverlapCandidate, MixedConicLineArrangementBreakpoint,
    RationalQuadraticBezierRealFragment, arrange_line_segments_with_rational_quadratic_beziers,
    conic_events_allow_walks,
};
use crate::mixed_cubic_arrangement::{
    CubicBezierRealBreakpoint, CubicBezierRealFragment, LineCubicBezierAlgebraicBreakpoint,
    LineCubicBezierAlgebraicBreakpointOrder, LineCubicBezierAlgebraicBreakpointSequence,
    LineCubicBezierAlgebraicEndpointEnvelope, LineCubicBezierAlgebraicOverlapBreakpoint,
    LineCubicBezierAlgebraicOverlapBreakpointOrder,
    LineCubicBezierAlgebraicOverlapBreakpointSequence,
    LineCubicBezierAlgebraicOverlapEndpointEnvelope, LineCubicBezierAlgebraicOverlapSourceSpan,
    LineCubicBezierAlgebraicSourceSpan, LineCubicBezierArrangementError,
    LineCubicBezierArrangementEvent, LineCubicBezierExactAlgebraicBreakpointPromotion,
    LineCubicBezierExactAlgebraicOverlapBreakpointPromotion,
    LineCubicBezierSupportOverlapCandidate, MixedCubicLineArrangementBreakpoint,
    arrange_line_segments_with_cubic_beziers, cubic_events_allow_walks,
    restrict_cubic_with_endpoints,
};
use crate::segment::{Axis, LinePathSegment};

/// Errors that prevent the bounded mixed-family scheduler from certifying topology.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum LineMixedBezierArrangementError {
    /// A line/quadratic sub-scheduler rejected exact replay.
    Quadratic(
        /// Original line/quadratic error with its local indices.
        LineQuadraticBezierArrangementError,
    ),
    /// A line/explicit-arc sub-scheduler rejected exact replay.
    Arc(
        /// Original line/arc error with its local indices.
        LineArrangementError,
    ),
    /// A line/cubic sub-scheduler rejected exact replay.
    Cubic(
        /// Original line/cubic error with its local indices.
        LineCubicBezierArrangementError,
    ),
    /// A line/conic sub-scheduler rejected exact replay.
    RationalQuadratic(
        /// Original line/conic error with its local indices.
        LineRationalQuadraticBezierArrangementError,
    ),
    /// Exact comparison of merged line split parameters was undecidable.
    UndecidableLineOrder {
        /// Input segment index.
        line: usize,
    },
    /// Endpoint equality, extrema, projection or outgoing direction
    /// could not be certified. A constant piece has no outgoing direction.
    UndecidablePointEquality,
    /// The available envelope and endpoint tests could not exclude
    /// additional contacts between distinct sources. This does not
    /// distinguish actual intersections from overlapping boxes.
    UnsupportedCurveCurveInteraction {
        /// Earlier fragment in family and emission order.
        left: MixedCurveFragmentRef,
        /// Later fragment whose envelope failed separation.
        right: MixedCurveFragmentRef,
    },
    /// Exact tangent ordering around a retained cell vertex was undecidable.
    UndecidableCellOrder {
        /// Vertex index in the graph under construction.
        vertex: usize,
    },
    /// Exact Green-integral face-area replay was unavailable for a retained cell edge.
    UndecidableCellArea {
        /// Edge index in the graph under construction.
        edge: usize,
    },
    /// A merged chart, fragment, separation proof or curved cell
    /// graph buffer could not be reserved. A family-specific failure
    /// instead carries its originating scheduler's error.
    StorageUnavailable,
}

/// Source identity for a non-line fragment in the bounded mixed scheduler.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum MixedCurveFragmentRef {
    /// Explicit circular-arc fragment index.
    ExplicitArc(
        /// Position in the corresponding fragment list.
        usize,
    ),
    /// Quadratic Bezier fragment index.
    Quadratic(
        /// Position in the corresponding fragment list.
        usize,
    ),
    /// Cubic Bezier fragment index.
    Cubic(
        /// Position in the corresponding fragment list.
        usize,
    ),
    /// Rational quadratic conic fragment index.
    RationalQuadratic(
        /// Position in the corresponding fragment list.
        usize,
    ),
}

/// Original non-line curve source for a mixed scheduler fragment.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum MixedCurveSourceRef {
    /// Input explicit circular arc index.
    ExplicitArc(
        /// Position in the original family input.
        usize,
    ),
    /// Input quadratic Bezier index.
    Quadratic(
        /// Position in the original family input.
        usize,
    ),
    /// Input cubic Bezier index.
    Cubic(
        /// Position in the original family input.
        usize,
    ),
    /// Input rational quadratic conic index.
    RationalQuadratic(
        /// Position in the original family input.
        usize,
    ),
}

/// Exact reason a pair of non-line fragments was accepted by the bounded mixed scheduler.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum MixedCurveFragmentSeparationClass {
    /// Both fragments are exact sub-fragments of the same original curve.
    SameSourceSibling,
    /// Distinct-source boxes meet at a corner shared by just one pair
    /// of fragment endpoints.
    EndpointContact,
    /// At least one fragment starts and ends at the shared box corner.
    /// The boxes exclude any other shared point. At least one pair
    /// has a certified turn. The graph separately checks angular order.
    RepeatedCorner {
        /// Left endpoint by right endpoint, each in start, end order.
        /// Equal coordinates can have distinct outgoing directions.
        relations: [[MixedCurveEndpointRelation; 2]; 2],
    },
    /// Two polynomial or rational quadratic fragments lie on opposite
    /// sides of a common box boundary. Only endpoints reach it on either
    /// fragment. All endpoint pairs were checked, even if none coincide.
    /// An unsplit retracing with equal endpoints retains both visits
    /// here. Its cell vertex has no edge from that fragment until a
    /// split introduces a distinct vertex.
    QuadraticBoundary {
        /// Coordinate constant along the shared boundary. For X, one
        /// fragment's maximum x equals the other's minimum x.
        axis: Axis,
        /// Outgoing turns indexed by left then right endpoint in
        /// start, end order. None certifies distinct points for that
        /// pair. Four absent entries certify disjoint images.
        turns: [[Option<MixedCurveEndpointTangentClass>; 2]; 2],
    },
    /// The left fragment box is strictly before the right box on the x-axis.
    LeftBeforeRightX,
    /// The right fragment box is strictly before the left box on the x-axis.
    RightBeforeLeftX,
    /// The left fragment box is strictly below the right box on the y-axis.
    LeftBelowRightY,
    /// The right fragment box is strictly below the left box on the y-axis.
    RightBelowLeftY,
}

/// Endpoint selector for a retained mixed-curve fragment.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum MixedCurveFragmentEndpoint {
    /// Fragment start endpoint.
    Start,
    /// Fragment end endpoint.
    End,
}

/// Exact outgoing tangent orientation at an admitted endpoint contact.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum MixedCurveEndpointTangentClass {
    /// The left outgoing tangent turns counter-clockwise to the right outgoing tangent.
    CounterClockwise,
    /// The left outgoing tangent turns clockwise to the right outgoing tangent.
    Clockwise,
    /// The outgoing tangent directions are collinear.
    Collinear,
}

/// Certified incidence of two fragment endpoints, with the outgoing
/// direction comparison kept separate from equality of position.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum MixedCurveEndpointRelation {
    /// The endpoint positions differ.
    Distinct,
    /// The endpoints coincide and their outgoing turn is certified.
    Contact(
        /// Orientation from the left departure to the right departure.
        MixedCurveEndpointTangentClass,
    ),
    /// The endpoints coincide but the outgoing turn could not be
    /// certified. This supplies no evidence of collinearity.
    UndecidableTurn,
}

/// Admission record for a pair of non-line fragments. Use
/// [`Self::endpoint_relations`] to inspect all endpoint pairs. The
/// three optional fields retain one witness for an isolated corner.
/// Siblings record only common provenance, with no disjointness or
/// self-intersection claim.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct MixedCurveFragmentSeparation {
    /// Left non-line fragment in report fragment-index space.
    pub left: MixedCurveFragmentRef,
    /// Right non-line fragment in report fragment-index space.
    pub right: MixedCurveFragmentRef,
    /// Original curve source of `left`.
    pub left_source: MixedCurveSourceRef,
    /// Original curve source of `right`.
    pub right_source: MixedCurveSourceRef,
    /// Left endpoint of the first certified corner turn in traversal order.
    pub left_endpoint: Option<MixedCurveFragmentEndpoint>,
    /// Right endpoint of that corner turn.
    pub right_endpoint: Option<MixedCurveFragmentEndpoint>,
    /// First certified corner turn. Quadratic boundary turns reside in the class.
    pub endpoint_tangent_class: Option<MixedCurveEndpointTangentClass>,
    /// Certified reason this pair was accepted.
    pub class: MixedCurveFragmentSeparationClass,
}

impl MixedCurveFragmentSeparation {
    /// Read the four endpoint relations without rerunning predicates.
    /// Index by left then right fragment, using 0 for start and 1 for
    /// end. Sibling evidence and incomplete single-corner records give
    /// `None`. This does not enumerate interior parameter visits or
    /// validate edits to public fields.
    ///
    /// Two loops can share a vertex with four different pairs of rays.
    ///
    /// ```
    /// use hyperlimit::{Point2, PredicatePolicy};
    /// use hyperpath::{
    ///     CubicBezier, MixedCurveEndpointRelation::Contact,
    ///     MixedCurveEndpointTangentClass::{Clockwise, Collinear, CounterClockwise},
    ///     arrange_line_segments_with_mixed_beziers,
    /// };
    /// let p = |x: i64, y: i64| Point2::new(x.into(), y.into());
    /// let loops = [
    ///     CubicBezier::new(p(0, 0), p(-3, 0), p(0, -3), p(0, 0)),
    ///     CubicBezier::new(p(0, 0), p(3, 0), p(0, 3), p(0, 0)),
    /// ];
    /// let report = arrange_line_segments_with_mixed_beziers(
    ///     &[], &[], &loops, &[], PredicatePolicy::STRICT,
    /// ).unwrap();
    /// let visits = report.fragment_separations[0].endpoint_relations().unwrap();
    /// assert_eq!(visits[0], [Contact(Collinear), Contact(Clockwise)]);
    /// assert_eq!(visits[1], [Contact(CounterClockwise), Contact(Collinear)]);
    /// ```
    pub fn endpoint_relations(&self) -> Option<[[MixedCurveEndpointRelation; 2]; 2]> {
        use MixedCurveEndpointRelation::{Contact, Distinct};
        use MixedCurveFragmentSeparationClass::*;
        let mut pairs = [[Distinct; 2]; 2];
        match self.class {
            SameSourceSibling => return None,
            EndpointContact => {
                let index = |end| usize::from(end == MixedCurveFragmentEndpoint::End);
                pairs[index(self.left_endpoint?)][index(self.right_endpoint?)] =
                    Contact(self.endpoint_tangent_class?);
            }
            RepeatedCorner { relations } => return Some(relations),
            QuadraticBoundary { turns, .. } => {
                return Some(turns.map(|row| row.map(|turn| turn.map_or(Distinct, Contact))));
            }
            LeftBeforeRightX | RightBeforeLeftX | LeftBelowRightY | RightBelowLeftY => {}
        }
        Some(pairs)
    }
}

/// Exact coordinate extrema used for cross-source separation. Arcs include cardinal points
/// in the sweep. Bézier fragments include derivative roots in their local unit interval.
/// Conics use the quotient derivative numerator and require nonzero weight at projection.
/// When its power equation cannot be solved, the scheduler can certify
/// interior extrema using the positive ratio `t/(1−t)`. The endpoints
/// are always evaluated separately. These bounds do not certify area.
#[derive(Clone, Debug, PartialEq)]
pub struct MixedCurveFragmentEnvelope {
    /// Non-line fragment in report fragment-index space.
    pub fragment: MixedCurveFragmentRef,
    /// Original source curve that produced `fragment`.
    pub source: MixedCurveSourceRef,
    /// Exact affine start point of the retained fragment.
    pub start: Point2,
    /// Exact affine end point of the retained fragment.
    pub end: Point2,
    /// Minimum x-coordinate over the retained fragment.
    pub x_min: Real,
    /// Maximum x-coordinate over the retained fragment.
    pub x_max: Real,
    /// Minimum y-coordinate over the retained fragment.
    pub y_min: Real,
    /// Maximum y-coordinate over the retained fragment.
    pub y_max: Real,
}

/// Cached exact facts for a bounded mixed line/arc/Bezier/conic schedule.
#[derive(Clone, Debug, PartialEq)]
pub struct LineMixedBezierArrangementFacts {
    /// Exact-set facts across all retained input line and curve controls.
    pub input_exact: RealExactSetFacts,
    /// Exact-set facts across emitted line and curve fragment controls.
    pub fragment_exact: RealExactSetFacts,
}

/// Retained algebraic evidence copied from the line/cubic sub-scheduler.
///
/// The bounded mixed scheduler merges native line breakpoints and then builds
/// one concrete cell graph only from exact `Real` fragments. Cubic support
/// roots and overlap boundaries may still be represented algebraic objects, so
/// they are retained here as replay evidence instead of being discarded at the
/// family boundary. Exact objects and exact predicates
/// are preserved even when construction is not yet available. The represented
/// roots and order certificates use the Sturm/Collins-Loos model described by
/// Collins and Loos, "Real Zeros of Polynomials" (1982), while native cubic
/// fragments remain Bezier restrictions in the Farouki curve-carrier sense
/// (*Pythagorean Hodograph Curves*, 2008).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LineMixedCubicAlgebraicEvidence {
    /// Same-support line/cubic overlap candidates retained by the cubic scheduler.
    pub support_overlaps: Vec<LineCubicBezierSupportOverlapCandidate>,
    /// True line/cubic support roots retained as represented algebraic candidates.
    pub algebraic_breakpoints: Vec<LineCubicBezierAlgebraicBreakpoint>,
    /// Pairwise order evidence for retained true-support algebraic breakpoints.
    pub algebraic_breakpoint_orders: Vec<LineCubicBezierAlgebraicBreakpointOrder>,
    /// Per-line and per-cubic readiness sequences for true-support algebraic breakpoints.
    pub algebraic_breakpoint_sequences: Vec<LineCubicBezierAlgebraicBreakpointSequence>,
    /// Conservative source spans induced by ordered true-support algebraic breakpoints.
    pub algebraic_source_spans: Vec<LineCubicBezierAlgebraicSourceSpan>,
    /// Conservative endpoint coordinate envelopes for true-support algebraic spans.
    pub algebraic_endpoint_envelopes: Vec<LineCubicBezierAlgebraicEndpointEnvelope>,
    /// Same-support overlap boundaries retained as represented algebraic candidates.
    pub algebraic_overlap_breakpoints: Vec<LineCubicBezierAlgebraicOverlapBreakpoint>,
    /// Pairwise order evidence for retained overlap-boundary candidates.
    pub algebraic_overlap_breakpoint_orders: Vec<LineCubicBezierAlgebraicOverlapBreakpointOrder>,
    /// Per-line and per-cubic readiness sequences for retained overlap boundaries.
    pub algebraic_overlap_breakpoint_sequences:
        Vec<LineCubicBezierAlgebraicOverlapBreakpointSequence>,
    /// Conservative source spans induced by ordered overlap-boundary candidates.
    pub algebraic_overlap_source_spans: Vec<LineCubicBezierAlgebraicOverlapSourceSpan>,
    /// Conservative endpoint coordinate envelopes for overlap-boundary source spans.
    pub algebraic_overlap_endpoint_envelopes: Vec<LineCubicBezierAlgebraicOverlapEndpointEnvelope>,
    /// Exact rational true-support roots that were promoted into native split parameters.
    pub exact_algebraic_breakpoint_promotions:
        Vec<LineCubicBezierExactAlgebraicBreakpointPromotion>,
    /// Exact rational overlap-boundary roots that were promoted into native split parameters.
    pub exact_algebraic_overlap_breakpoint_promotions:
        Vec<LineCubicBezierExactAlgebraicOverlapBreakpointPromotion>,
}

/// Retained algebraic evidence copied from the line/rational-quadratic sub-scheduler.
///
/// Rational quadratic same-support overlap boundaries can be nonmonotone in
/// the affine line image. The conic sub-scheduler therefore retains
/// homogeneous boundary roots, exact order evidence, and source-span envelopes
/// without pretending every represented root is a native `Real` breakpoint.
/// The mixed scheduler keeps that evidence intact across the family merge.
/// This is the Yap (1997) exact-geometric-computation boundary: preserve
/// exact replay artifacts and leave unknown construction explicit. The root
/// isolation/order model follows Collins and Loos (1982), and the rational
/// curve remains in the homogeneous Farouki (2008) form until a certified
/// materializer consumes it.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LineMixedRationalQuadraticAlgebraicEvidence {
    /// Same-support line/conic overlap candidates retained by the conic scheduler.
    pub support_overlaps: Vec<LineRationalQuadraticBezierSupportOverlapCandidate>,
    /// All represented inverse roots, including extrapolations and uncertain domains.
    pub algebraic_breakpoints: Vec<LineRationalQuadraticBezierAlgebraicBreakpoint>,
    /// Pairwise order evidence for retained conic algebraic breakpoints.
    pub algebraic_breakpoint_orders: Vec<LineRationalQuadraticBezierAlgebraicBreakpointOrder>,
    /// Only in-domain candidates, indexed in the original root list.
    pub algebraic_breakpoint_sequences: Vec<LineRationalQuadraticBezierAlgebraicBreakpointSequence>,
    /// Conservative source spans induced by ordered retained conic breakpoints.
    pub algebraic_source_spans: Vec<LineRationalQuadraticBezierAlgebraicSourceSpan>,
    /// Conservative endpoint coordinate envelopes for retained conic algebraic spans.
    pub algebraic_endpoint_envelopes: Vec<LineRationalQuadraticBezierAlgebraicEndpointEnvelope>,
    /// Exact rational represented roots that were promoted into native conic split parameters.
    pub exact_algebraic_breakpoint_promotions:
        Vec<LineRationalQuadraticBezierExactAlgebraicBreakpointPromotion>,
}

/// Combined split schedule. The arc scheduler also contributes line-line and arc-arc
/// splits. Other pairs of distinct non-line sources must pass the [pair
/// checks](MixedCurveFragmentSeparation) or return [an indexed
/// error](LineMixedBezierArrangementError::UnsupportedCurveCurveInteraction). Siblings can
/// overlap. Callers remain responsible for self-intersections.
#[derive(Clone, Debug, PartialEq)]
pub struct LineMixedBezierArrangementReport {
    /// Line/line contacts used when merging the line charts.
    pub line_pair_events: Vec<LineArrangementEvent>,
    /// Arc/arc contacts and overlap endpoints consumed by the circular fragment builder.
    pub arc_pair_events: Vec<ExplicitArcSetArrangementEvent>,
    /// Retained input line segments.
    pub lines: Vec<LinePathSegment>,
    /// Retained input explicit circular arcs.
    pub arcs: Vec<ExplicitCircularArc>,
    /// Retained input quadratic Beziers.
    pub quadratic_curves: Vec<QuadraticBezier>,
    /// Retained input cubic Beziers.
    pub cubic_curves: Vec<CubicBezier>,
    /// Retained input rational quadratic conics.
    pub rational_quadratic_curves: Vec<RationalQuadraticBezier>,
    /// Line/arc events accepted by the arc scheduler.
    pub arc_events: Vec<LineArcArrangementEvent>,
    /// Certified or unknown line/quadratic events.
    pub quadratic_events: Vec<LineQuadraticBezierArrangementEvent>,
    /// Certified or unknown line/cubic events.
    pub cubic_events: Vec<LineCubicBezierArrangementEvent>,
    /// Certified or unknown line/conic events.
    pub rational_quadratic_events: Vec<LineRationalQuadraticBezierArrangementEvent>,
    /// Retained algebraic evidence from the line/cubic sub-scheduler.
    pub cubic_algebraic_evidence: LineMixedCubicAlgebraicEvidence,
    /// Retained algebraic evidence from the line/conic sub-scheduler.
    pub rational_quadratic_algebraic_evidence: LineMixedRationalQuadraticAlgebraicEvidence,
    /// Merged line breakpoints induced by every retained curve family.
    pub line_breakpoints: Vec<Vec<MixedLineArrangementBreakpoint>>,
    /// Positive-length merged line fragments.
    pub line_fragments: Vec<MixedLineArrangementFragment>,
    /// Positive-length explicit-arc fragments from the pairwise exact scheduler.
    pub arc_fragments: Vec<ExplicitArcArrangementFragment>,
    /// Positive-length quadratic fragments from the pairwise exact scheduler.
    pub quadratic_fragments: Vec<QuadraticBezierRealFragment>,
    /// Line-induced cubic fragments, further split at certified stationary
    /// returns to an endpoint and the matching limits of the retraced span.
    /// Breakpoints retain parameters on the input cubic.
    pub cubic_fragments: Vec<CubicBezierRealFragment>,
    /// Positive parameter intervals of the homogeneous conics.
    pub rational_quadratic_fragments: Vec<RationalQuadraticBezierRealFragment>,
    /// Exact coordinate envelopes for every retained non-line fragment.
    pub fragment_envelopes: Vec<MixedCurveFragmentEnvelope>,
    /// Certificates for every accepted non-line fragment pair.
    pub fragment_separations: Vec<MixedCurveFragmentSeparation>,
    /// An unknown line/quadratic pair suppresses this graph. Unresolved
    /// conic or cubic contacts can retain endpoint incidence with no
    /// successors, faces or roles. A linked graph records missing area
    /// decisions in [`CurveArrangementCellGraph::unresolved_walks`].
    pub cell_graph: CurveArrangementCellGraph,
    /// Cached exact facts for the retained schedule.
    pub facts: LineMixedBezierArrangementFacts,
}

/// Run [mixed scheduling](arrange_line_segments_with_mixed_curves) with an
/// empty arc list. Line-line contacts still contribute split parameters.
pub fn arrange_line_segments_with_mixed_beziers(
    lines: &[LinePathSegment],
    quadratic_curves: &[QuadraticBezier],
    cubic_curves: &[CubicBezier],
    rational_quadratic_curves: &[RationalQuadraticBezier],
    policy: PredicatePolicy,
) -> Result<LineMixedBezierArrangementReport, LineMixedBezierArrangementError> {
    arrange_line_segments_with_mixed_curves(
        lines,
        &[],
        quadratic_curves,
        cubic_curves,
        rational_quadratic_curves,
        policy,
    )
}

/// Arrange retained lines against arcs, polynomial Béziers and conics using
/// certified comparisons under either policy. A line/quadratic `Unknown`
/// preserves the partial split records and excludes the shared graph.
/// An unknown conic or unresolved cubic limits the graph to incidence.
/// Isolated cubic contacts can enable walks when every possible visit
/// has a native split. Promoting overlap boundaries alone is insufficient.
///
/// Family errors keep their source indices. Merging requires decided
/// line order, equality, coordinate extrema and local directions. Every
/// unordered non-line fragment pair needs a separation record, requiring
/// quadratic space in the fragment count on success. A
/// [quadratic boundary](MixedCurveFragmentSeparationClass::QuadraticBoundary)
/// record can describe zero, one or multiple endpoint contacts.
/// At a shared box corner one certified turn suffices for pair
/// admission. Check the other endpoint relations for unresolved
/// turns on returning fragments. Cubics with unequal endpoints and
/// a certified stationary return to one endpoint contribute three
/// to five monotone spans per such restriction. A return can appear
/// in several pair records. Inspect the cubic source parameters to
/// distinguish visits. Ordering the graph and deciding face areas
/// are separate steps. A storage refusal while merging cuts, splitting
/// returns, retaining envelopes or separation proofs, or constructing
/// the combined graph stops publication. Family-specific schedules,
/// sorting scratch and scalar work have separate resource limits.
pub fn arrange_line_segments_with_mixed_curves(
    lines: &[LinePathSegment],
    arcs: &[ExplicitCircularArc],
    quadratic_curves: &[QuadraticBezier],
    cubic_curves: &[CubicBezier],
    rational_quadratic_curves: &[RationalQuadraticBezier],
    policy: PredicatePolicy,
) -> Result<LineMixedBezierArrangementReport, LineMixedBezierArrangementError> {
    let policy = policy.certified_only();
    let arc_report = arrange_line_segments_with_explicit_arcs(lines, arcs, policy)
        .map_err(LineMixedBezierArrangementError::Arc)?;
    let quadratic_report =
        arrange_line_segments_with_quadratic_beziers(lines, quadratic_curves, policy)
            .map_err(LineMixedBezierArrangementError::Quadratic)?;
    let cubic_report = arrange_line_segments_with_cubic_beziers(lines, cubic_curves, policy)
        .map_err(LineMixedBezierArrangementError::Cubic)?;
    let rational_quadratic_report = arrange_line_segments_with_rational_quadratic_beziers(
        lines,
        rational_quadratic_curves,
        policy,
    )
    .map_err(LineMixedBezierArrangementError::RationalQuadratic)?;

    let mut line_breakpoints = seed_line_breakpoints(lines)?;
    merge_arc_line_breakpoints(&mut line_breakpoints, &arc_report.line_breakpoints, policy)?;
    merge_quadratic_line_breakpoints(
        &mut line_breakpoints,
        &quadratic_report.line_breakpoints,
        policy,
    )?;
    merge_cubic_line_breakpoints(
        &mut line_breakpoints,
        &cubic_report.line_breakpoints,
        policy,
    )?;
    merge_conic_line_breakpoints(
        &mut line_breakpoints,
        &rational_quadratic_report.line_breakpoints,
        policy,
    )?;
    sort_and_dedup_line_breakpoints(&mut line_breakpoints, policy)?;

    let line_fragments = build_line_fragments(&line_breakpoints, policy)?;
    let mut cubic_fragments = cubic_report.cubic_fragments;
    let fragment_boxes = build_curve_fragment_boxes(
        &arc_report.arc_fragments,
        &quadratic_report.bezier_fragments,
        &mut cubic_fragments,
        &rational_quadratic_report.conic_fragments,
        policy,
    )?;
    let mut fragment_envelopes =
        arrangement_buffer(fragment_boxes.len()).map_err(mixed_error_from_curve_cell_error)?;
    fragment_envelopes.extend(
        fragment_boxes
            .iter()
            .map(MixedCurveFragmentEnvelope::from_box),
    );
    let fragment_separations =
        validate_curve_fragment_separation(&fragment_boxes, &cubic_fragments, policy)?;
    // An unresolved quadratic pair excludes topology in its owning
    // scheduler. Merging line breakpoints cannot supply the missing proof.
    let cell_graph = if quadratic_report
        .events
        .iter()
        .any(|e| e.class == crate::LineQuadraticBezierIntersectionClass::Unknown)
    {
        CurveArrangementCellGraph::empty()
    } else {
        let walk_mode = if conic_events_allow_walks(&rational_quadratic_report.events)
            && cubic_events_allow_walks(
                &cubic_report.events,
                &cubic_report.exact_algebraic_breakpoint_promotions,
            ) {
            WalkMode::RetainUnresolved
        } else {
            WalkMode::IncidenceOnly
        };
        build_line_mixed_bezier_cell_graph(
            &line_fragments,
            &arc_report.arc_fragments,
            &quadratic_report.bezier_fragments,
            &cubic_fragments,
            &rational_quadratic_report.conic_fragments,
            walk_mode,
            policy,
        )
        .map_err(mixed_error_from_curve_cell_error)?
    };
    let facts = LineMixedBezierArrangementFacts {
        input_exact: input_exact_facts(
            lines,
            arcs,
            quadratic_curves,
            cubic_curves,
            rational_quadratic_curves,
        ),
        fragment_exact: fragment_exact_facts(
            &line_fragments,
            &arc_report.arc_fragments,
            &quadratic_report.bezier_fragments,
            &cubic_fragments,
            &rational_quadratic_report.conic_fragments,
        ),
    };

    Ok(LineMixedBezierArrangementReport {
        // Each family already retained its original input order.
        lines: arc_report.lines,
        arcs: arc_report.arcs,
        quadratic_curves: quadratic_report.curves,
        cubic_curves: cubic_report.curves,
        rational_quadratic_curves: rational_quadratic_report.curves,
        line_pair_events: arc_report.line_pair_events,
        arc_pair_events: arc_report.arc_pair_events,
        arc_events: arc_report.events,
        quadratic_events: quadratic_report.events,
        cubic_events: cubic_report.events,
        rational_quadratic_events: rational_quadratic_report.events,
        cubic_algebraic_evidence: LineMixedCubicAlgebraicEvidence {
            support_overlaps: cubic_report.support_overlaps,
            algebraic_breakpoints: cubic_report.algebraic_breakpoints,
            algebraic_breakpoint_orders: cubic_report.algebraic_breakpoint_orders,
            algebraic_breakpoint_sequences: cubic_report.algebraic_breakpoint_sequences,
            algebraic_source_spans: cubic_report.algebraic_source_spans,
            algebraic_endpoint_envelopes: cubic_report.algebraic_endpoint_envelopes,
            algebraic_overlap_breakpoints: cubic_report.algebraic_overlap_breakpoints,
            algebraic_overlap_breakpoint_orders: cubic_report.algebraic_overlap_breakpoint_orders,
            algebraic_overlap_breakpoint_sequences: cubic_report
                .algebraic_overlap_breakpoint_sequences,
            algebraic_overlap_source_spans: cubic_report.algebraic_overlap_source_spans,
            algebraic_overlap_endpoint_envelopes: cubic_report.algebraic_overlap_endpoint_envelopes,
            exact_algebraic_breakpoint_promotions: cubic_report
                .exact_algebraic_breakpoint_promotions,
            exact_algebraic_overlap_breakpoint_promotions: cubic_report
                .exact_algebraic_overlap_breakpoint_promotions,
        },
        rational_quadratic_algebraic_evidence: LineMixedRationalQuadraticAlgebraicEvidence {
            support_overlaps: rational_quadratic_report.support_overlaps,
            algebraic_breakpoints: rational_quadratic_report.algebraic_breakpoints,
            algebraic_breakpoint_orders: rational_quadratic_report.algebraic_breakpoint_orders,
            algebraic_breakpoint_sequences: rational_quadratic_report
                .algebraic_breakpoint_sequences,
            algebraic_source_spans: rational_quadratic_report.algebraic_source_spans,
            algebraic_endpoint_envelopes: rational_quadratic_report.algebraic_endpoint_envelopes,
            exact_algebraic_breakpoint_promotions: rational_quadratic_report
                .exact_algebraic_breakpoint_promotions,
        },
        line_breakpoints,
        line_fragments,
        arc_fragments: arc_report.arc_fragments,
        quadratic_fragments: quadratic_report.bezier_fragments,
        cubic_fragments,
        rational_quadratic_fragments: rational_quadratic_report.conic_fragments,
        fragment_envelopes,
        fragment_separations,
        cell_graph,
        facts,
    })
}

/// Preserve the failed vertex or edge in the combined graph's index space.
/// Keep storage refusal distinct from an undecided predicate.
fn mixed_error_from_curve_cell_error(
    error: CurveArrangementCellError,
) -> LineMixedBezierArrangementError {
    match error {
        CurveArrangementCellError::UndecidablePointEquality => {
            LineMixedBezierArrangementError::UndecidablePointEquality
        }
        CurveArrangementCellError::UndecidableCellOrder { vertex } => {
            LineMixedBezierArrangementError::UndecidableCellOrder { vertex }
        }
        CurveArrangementCellError::UndecidableCellArea { edge } => {
            LineMixedBezierArrangementError::UndecidableCellArea { edge }
        }
        CurveArrangementCellError::StorageUnavailable => {
            LineMixedBezierArrangementError::StorageUnavailable
        }
    }
}

/// Initialize each line chart with its own projected endpoints before family merges.
fn seed_line_breakpoints(
    lines: &[LinePathSegment],
) -> Result<Vec<Vec<MixedLineArrangementBreakpoint>>, LineMixedBezierArrangementError> {
    let mut rows = arrangement_buffer(lines.len()).map_err(mixed_error_from_curve_cell_error)?;
    for (line_index, line) in lines.iter().enumerate() {
        let mut row = arrangement_buffer(2).map_err(mixed_error_from_curve_cell_error)?;
        row.push(line_breakpoint(line_index, line, line.start().clone()));
        row.push(line_breakpoint(line_index, line, line.end().clone()));
        rows.push(row);
    }
    Ok(rows)
}

/// Copy line-line and line-arc visits from the arc scheduler, retaining the original
/// segment and projection ratio.
fn merge_arc_line_breakpoints(
    target: &mut [Vec<MixedLineArrangementBreakpoint>],
    source: &[Vec<LineArrangementBreakpoint>],
    policy: PredicatePolicy,
) -> Result<(), LineMixedBezierArrangementError> {
    for (line, points) in source.iter().enumerate() {
        for point in points {
            insert_line_breakpoint(
                &mut target[line],
                MixedLineArrangementBreakpoint {
                    line: point.segment,
                    point: point.point.clone(),
                    parameter_numerator: point.parameter_numerator.clone(),
                    parameter_denominator: point.parameter_denominator.clone(),
                },
                policy,
            )?;
        }
    }
    Ok(())
}

/// Insert the quadratic scheduler's native visits directly into the shared line charts.
fn merge_quadratic_line_breakpoints(
    target: &mut [Vec<MixedLineArrangementBreakpoint>],
    source: &[Vec<MixedLineArrangementBreakpoint>],
    policy: PredicatePolicy,
) -> Result<(), LineMixedBezierArrangementError> {
    for (line, points) in source.iter().enumerate() {
        for point in points {
            insert_line_breakpoint(&mut target[line], point.clone(), policy)?;
        }
    }
    Ok(())
}

/// Copy native cubic visits and successful support-root promotions, retaining their
/// projected parameters.
fn merge_cubic_line_breakpoints(
    target: &mut [Vec<MixedLineArrangementBreakpoint>],
    source: &[Vec<MixedCubicLineArrangementBreakpoint>],
    policy: PredicatePolicy,
) -> Result<(), LineMixedBezierArrangementError> {
    for (line, points) in source.iter().enumerate() {
        for point in points {
            insert_line_breakpoint(
                &mut target[line],
                MixedLineArrangementBreakpoint {
                    line: point.line,
                    point: point.point.clone(),
                    parameter_numerator: point.parameter_numerator.clone(),
                    parameter_denominator: point.parameter_denominator.clone(),
                },
                policy,
            )?;
        }
    }
    Ok(())
}

/// Merge projected conic contacts. Represented inverse boundaries already correspond to
/// line endpoints.
fn merge_conic_line_breakpoints(
    target: &mut [Vec<MixedLineArrangementBreakpoint>],
    source: &[Vec<MixedConicLineArrangementBreakpoint>],
    policy: PredicatePolicy,
) -> Result<(), LineMixedBezierArrangementError> {
    for (line, points) in source.iter().enumerate() {
        for point in points {
            insert_line_breakpoint(
                &mut target[line],
                MixedLineArrangementBreakpoint {
                    line: point.line,
                    point: point.point.clone(),
                    parameter_numerator: point.parameter_numerator.clone(),
                    parameter_denominator: point.parameter_denominator.clone(),
                },
                policy,
            )?;
        }
    }
    Ok(())
}

/// Coalesce contacts by exact point equality within one segment. Stop on unresolved
/// equality.
fn insert_line_breakpoint(
    breakpoints: &mut Vec<MixedLineArrangementBreakpoint>,
    point: MixedLineArrangementBreakpoint,
    policy: PredicatePolicy,
) -> Result<(), LineMixedBezierArrangementError> {
    for existing in breakpoints.iter() {
        match point2_equal(&existing.point, &point.point, policy).value() {
            Some(true) => return Ok(()),
            Some(false) => {}
            None => return Err(LineMixedBezierArrangementError::UndecidablePointEquality),
        }
    }
    push_arrangement_entry(breakpoints, point).map_err(mixed_error_from_curve_cell_error)
}

/// Project the displacement onto the segment direction and retain squared length as the
/// denominator.
fn line_breakpoint(
    line_index: usize,
    line: &LinePathSegment,
    point: Point2,
) -> MixedLineArrangementBreakpoint {
    let dx = line.end().x.clone() - line.start().x.clone();
    let dy = line.end().y.clone() - line.start().y.clone();
    let px = point.x.clone() - line.start().x.clone();
    let py = point.y.clone() - line.start().y.clone();
    let parameter_numerator = px * dx.clone() + py * dy.clone();
    let parameter_denominator = dx.clone() * dx + dy.clone() * dy;
    MixedLineArrangementBreakpoint {
        line: line_index,
        point,
        parameter_numerator,
        parameter_denominator,
    }
}

/// Compare every pair before sorting. The sort assumes those decisions remain available.
/// Merge neighboring equal points only after exact replay.
fn sort_and_dedup_line_breakpoints(
    breakpoints: &mut [Vec<MixedLineArrangementBreakpoint>],
    policy: PredicatePolicy,
) -> Result<(), LineMixedBezierArrangementError> {
    for (line_index, points) in breakpoints.iter_mut().enumerate() {
        for left in 0..points.len() {
            for right in (left + 1)..points.len() {
                compare_line_parameters(&points[left], &points[right], policy).ok_or(
                    LineMixedBezierArrangementError::UndecidableLineOrder { line: line_index },
                )?;
            }
        }
        points.sort_by(|left, right| {
            compare_line_parameters(left, right, policy)
                .expect("merged line breakpoint order was certified before sorting")
        });
        let mut deduped: Vec<MixedLineArrangementBreakpoint> = Vec::new();
        for point in points.drain(..) {
            if let Some(last) = deduped.last() {
                match point2_equal(&last.point, &point.point, policy).value() {
                    Some(true) => continue,
                    Some(false) => {}
                    None => return Err(LineMixedBezierArrangementError::UndecidablePointEquality),
                }
            }
            push_arrangement_entry(&mut deduped, point)
                .map_err(mixed_error_from_curve_cell_error)?;
        }
        *points = deduped;
    }
    Ok(())
}

/// Connect adjacent projected visits, skipping equal parameters and mapping failed segment
/// construction to the point error.
fn build_line_fragments(
    breakpoints: &[Vec<MixedLineArrangementBreakpoint>],
    policy: PredicatePolicy,
) -> Result<Vec<MixedLineArrangementFragment>, LineMixedBezierArrangementError> {
    let mut fragments = Vec::new();
    for points in breakpoints {
        for window in points.windows(2) {
            if compare_line_parameters(&window[0], &window[1], policy) == Some(Ordering::Equal) {
                continue;
            }
            push_arrangement_entry(
                &mut fragments,
                MixedLineArrangementFragment {
                    source_line: window[0].line,
                    start: window[0].clone(),
                    end: window[1].clone(),
                    segment: LinePathSegment::new(
                        window[0].point.clone(),
                        window[1].point.clone(),
                        policy,
                    )
                    .map_err(|_| LineMixedBezierArrangementError::UndecidablePointEquality)?,
                },
            )
            .map_err(mixed_error_from_curve_cell_error)?;
        }
    }
    Ok(fragments)
}

/// Local extrema and forward endpoint derivatives for a single restricted
/// fragment. The family pass supplies both indices before pair checks.
#[derive(Clone, Debug)]
struct FragmentBox {
    /// Family and index in the emitted fragment array.
    source: MixedCurveFragmentRef,
    /// Position in the input array of the same family as `source`.
    owner_index: usize,
    /// Affine image at the beginning of the fragment.
    start: Point2,
    /// Affine image at the end of the fragment.
    end: Point2,
    /// Both endpoint coordinates compared equal before adding extrema.
    equal_endpoints: bool,
    /// Forward initial tangent up to positive scale, possibly zero.
    start_tangent: Point2,
    /// Forward terminal tangent before reversal for contact tests.
    end_tangent: Point2,
    /// Least abscissa attained by this fragment.
    x_min: Real,
    /// Greatest abscissa attained by this fragment.
    x_max: Real,
    /// Least ordinate attained by this fragment.
    y_min: Real,
    /// Greatest ordinate attained by this fragment.
    y_max: Real,
}

impl FragmentBox {
    /// Splitting preserves the input family. Only the index changes
    /// between the fragment array and the authored curve array.
    fn owner(&self) -> MixedCurveSourceRef {
        match self.source {
            MixedCurveFragmentRef::ExplicitArc(_) => {
                MixedCurveSourceRef::ExplicitArc(self.owner_index)
            }
            MixedCurveFragmentRef::Quadratic(_) => MixedCurveSourceRef::Quadratic(self.owner_index),
            MixedCurveFragmentRef::Cubic(_) => MixedCurveSourceRef::Cubic(self.owner_index),
            MixedCurveFragmentRef::RationalQuadratic(_) => {
                MixedCurveSourceRef::RationalQuadratic(self.owner_index)
            }
        }
    }

    /// Attach both forward derivatives without disturbing the extrema or endpoints.
    fn with_tangents(mut self, start_tangent: Point2, end_tangent: Point2) -> Self {
        self.start_tangent = start_tangent;
        self.end_tangent = end_tangent;
        self
    }
}

impl MixedCurveFragmentEnvelope {
    /// Publish the extrema and index mapping while keeping tangent work local to the
    /// scheduler.
    fn from_box(fragment_box: &FragmentBox) -> Self {
        Self {
            fragment: fragment_box.source,
            source: fragment_box.owner(),
            start: fragment_box.start.clone(),
            end: fragment_box.end.clone(),
            x_min: fragment_box.x_min.clone(),
            x_max: fragment_box.x_max.clone(),
            y_min: fragment_box.y_min.clone(),
            y_max: fragment_box.y_max.clone(),
        }
    }
}

/// Compute bounds in arc, quadratic, cubic and conic order. Split
/// stationary cubic returns before assigning final fragment indices.
/// Indices restart at zero in each family of emitted fragments.
fn build_curve_fragment_boxes(
    arcs: &[ExplicitArcArrangementFragment],
    quadratics: &[QuadraticBezierRealFragment],
    cubics: &mut Vec<CubicBezierRealFragment>,
    conics: &[RationalQuadraticBezierRealFragment],
    policy: PredicatePolicy,
) -> Result<Vec<FragmentBox>, LineMixedBezierArrangementError> {
    let mut boxes = Vec::new();
    for (index, fragment) in arcs.iter().enumerate() {
        push_arrangement_entry(&mut boxes, box_from_explicit_arc(index, fragment, policy)?)
            .map_err(mixed_error_from_curve_cell_error)?;
    }
    for (index, fragment) in quadratics.iter().enumerate() {
        push_arrangement_entry(
            &mut boxes,
            box_from_quadratic_fragment(index, fragment, policy)?,
        )
        .map_err(mixed_error_from_curve_cell_error)?;
    }
    let mut index = 0;
    while index < cubics.len() {
        let fragment = &cubics[index];
        let (hull, revisit) = box_from_cubic_fragment(index, fragment, policy)?;
        if let Some((endpoint, parameter)) = revisit {
            let parts = split_cubic_return(fragment, endpoint, parameter, policy)?;
            // The replacement has at least one part. Its exact length
            // bounds every new fragment index before the splice.
            cubics
                .try_reserve(parts.len() - 1)
                .map_err(|_| LineMixedBezierArrangementError::StorageUnavailable)?;
            // Each piece follows a single monotone leg of a line.
            // Its two endpoint images therefore give the exact bounds.
            for (offset, part) in parts.iter().enumerate() {
                let bounds = box_from_endpoints(
                    MixedCurveFragmentRef::Cubic(index + offset),
                    part.source_curve,
                    [part.curve.start(), part.curve.end()],
                    policy,
                )?;
                push_arrangement_entry(
                    &mut boxes,
                    bounds.with_tangents(cubic_start_tangent(part), cubic_end_tangent(part)),
                )
                .map_err(mixed_error_from_curve_cell_error)?;
            }
            let count = parts.len();
            cubics.splice(index..=index, parts);
            index += count;
        } else {
            push_arrangement_entry(&mut boxes, hull).map_err(mixed_error_from_curve_cell_error)?;
            index += 1;
        }
    }
    for (index, fragment) in conics.iter().enumerate() {
        push_arrangement_entry(
            &mut boxes,
            box_from_conic_fragment(index, fragment, policy)?,
        )
        .map_err(mixed_error_from_curve_cell_error)?;
    }
    Ok(boxes)
}

/// Record each unordered pair once. Accept siblings by provenance, otherwise try strict
/// gaps, a shared corner and finally quadratic boundary separation.
/// Grow the proof list after each successful decision so an early
/// rejection does not require space for every possible pair.
fn validate_curve_fragment_separation(
    boxes: &[FragmentBox],
    cubics: &[CubicBezierRealFragment],
    policy: PredicatePolicy,
) -> Result<Vec<MixedCurveFragmentSeparation>, LineMixedBezierArrangementError> {
    let mut separations = Vec::new();
    for left in 0..boxes.len() {
        for right in (left + 1)..boxes.len() {
            // Same-source siblings are already the output of one retained
            // pairwise split scheduler. Yap's exact-object boundary lets this
            // layer consume those constructed fragments as one source object;
            // only cross-source curve-curve topology needs a new certificate
            // before the bounded mixed graph may accept it. This distinction
            // is essential for exact algebraic root promotions: Collins-Loos
            // isolated roots can split a conic or cubic into multiple native
            // fragments whose convex hull boxes still overlap at certified
            // same-source boundaries.
            let separation = if boxes[left].owner() == boxes[right].owner() {
                fragment_separation(
                    &boxes[left],
                    &boxes[right],
                    MixedCurveFragmentSeparationClass::SameSourceSibling,
                    None,
                    None,
                    None,
                )
            } else if let Some(class) = boxes_separation_class(&boxes[left], &boxes[right], policy)?
            {
                fragment_separation(&boxes[left], &boxes[right], class, None, None, None)
            } else {
                endpoint_separation(&boxes[left], &boxes[right], cubics, policy)?.ok_or(
                    LineMixedBezierArrangementError::UnsupportedCurveCurveInteraction {
                        left: boxes[left].source,
                        right: boxes[right].source,
                    },
                )?
            };
            push_arrangement_entry(&mut separations, separation)
                .map_err(mixed_error_from_curve_cell_error)?;
        }
    }
    Ok(separations)
}

/// Keep both input and fragment indices alongside the chosen test.
/// Only a corner supplies the three single-contact fields.
fn fragment_separation(
    left: &FragmentBox,
    right: &FragmentBox,
    class: MixedCurveFragmentSeparationClass,
    left_endpoint: Option<MixedCurveFragmentEndpoint>,
    right_endpoint: Option<MixedCurveFragmentEndpoint>,
    endpoint_tangent_class: Option<MixedCurveEndpointTangentClass>,
) -> MixedCurveFragmentSeparation {
    MixedCurveFragmentSeparation {
        left: left.source,
        right: right.source,
        left_source: left.owner(),
        right_source: right.owner(),
        left_endpoint,
        right_endpoint,
        endpoint_tangent_class,
        class,
    }
}

/// Build a sweep-aware exact hull box for an explicit circular-arc fragment.
///
/// Topology is accepted only from
/// exact predicates over retained objects. The only interior extrema of an
/// axis-aligned circular-arc box occur at the four cardinal points of the
/// retained circle, so this routine asks the arc sweep predicate whether each
/// cardinal witness is on the fragment. This is the same predicate-carrier
/// discipline used by circular-arc arrangements such as CGAL
/// `Arrangement_on_surface_2`; no sampled angle or approximate tessellation is
/// allowed to shrink the box.
fn box_from_explicit_arc(
    index: usize,
    fragment: &ExplicitArcArrangementFragment,
    policy: PredicatePolicy,
) -> Result<FragmentBox, LineMixedBezierArrangementError> {
    let arc = &fragment.arc;
    let mut hull = box_from_endpoints(
        MixedCurveFragmentRef::ExplicitArc(index),
        fragment.source_arc,
        [arc.start(), arc.end()],
        policy,
    )?;
    let center = arc.center();
    let radius = arc.radius();
    let cardinal_points = [
        Point2::new(center.x.clone() + radius.clone(), center.y.clone()),
        Point2::new(center.x.clone() - radius.clone(), center.y.clone()),
        Point2::new(center.x.clone(), center.y.clone() + radius.clone()),
        Point2::new(center.x.clone(), center.y.clone() - radius.clone()),
    ];

    for point in cardinal_points {
        match arc.classify_point(&point, policy) {
            ExplicitArcPointClassification::OnArc => {
                update_min_max(&mut hull.x_min, &mut hull.x_max, &point.x, policy)?;
                update_min_max(&mut hull.y_min, &mut hull.y_max, &point.y, policy)?;
            }
            ExplicitArcPointClassification::OnCircleOutsideSweep
            | ExplicitArcPointClassification::OffCircle => {}
            ExplicitArcPointClassification::Unknown => {
                return Err(LineMixedBezierArrangementError::UndecidablePointEquality);
            }
        }
    }
    Ok(hull.with_tangents(arc.start_tangent(), arc.end_tangent()))
}

/// Extend the endpoint box by the in-domain stationary points of each coordinate. Reject
/// unresolved derivative degree, membership or ordering.
fn box_from_quadratic_fragment(
    index: usize,
    fragment: &QuadraticBezierRealFragment,
    policy: PredicatePolicy,
) -> Result<FragmentBox, LineMixedBezierArrangementError> {
    let curve = &fragment.curve;
    let mut hull = box_from_endpoints(
        MixedCurveFragmentRef::Quadratic(index),
        fragment.source_curve,
        [curve.start(), curve.end()],
        policy,
    )?;
    for root in quadratic_coordinate_extrema_parameters(curve, Coordinate::X, policy)? {
        update_box_with_point(&mut hull, &eval_quadratic_at_real(curve, &root), policy)?;
    }
    for root in quadratic_coordinate_extrema_parameters(curve, Coordinate::Y, policy)? {
        update_box_with_point(&mut hull, &eval_quadratic_at_real(curve, &root), policy)?;
    }
    Ok(hull.with_tangents(
        quadratic_start_tangent(fragment),
        quadratic_end_tangent(fragment),
    ))
}

/// Compute both coordinate ranges and look for a stationary return
/// to an endpoint. For a nonconstant cubic with unequal endpoints
/// such a return requires two distinct stationary parameters on
/// every varying axis. Reuse the extrema already needed for the box.
fn box_from_cubic_fragment(
    index: usize,
    fragment: &CubicBezierRealFragment,
    policy: PredicatePolicy,
) -> Result<
    (FragmentBox, Option<(MixedCurveFragmentEndpoint, Real)>),
    LineMixedBezierArrangementError,
> {
    let curve = &fragment.curve;
    let mut hull = box_from_endpoints(
        MixedCurveFragmentRef::Cubic(index),
        fragment.source_curve,
        [curve.start(), curve.end()],
        policy,
    )?;
    let mut revisit = None;
    for coordinate in [Coordinate::X, Coordinate::Y] {
        let roots = cubic_coordinate_extrema_parameters(curve, coordinate, policy)?;
        let possible = !hull.equal_endpoints && roots.len() == 2;
        for root in roots {
            let point = eval_cubic_real(curve, &root);
            // A stationary return is a one-sided extremum on every
            // varying axis. Its endpoint bounds cannot have moved.
            let corner = update_box_with_point(&mut hull, &point, policy)?;
            if possible
                && corner
                && revisit.is_none()
                && is_less(&Real::zero(), &root, policy)?
                && is_less(&root, &Real::one(), policy)?
            {
                for (endpoint, target) in [
                    (MixedCurveFragmentEndpoint::Start, curve.start()),
                    (MixedCurveFragmentEndpoint::End, curve.end()),
                ] {
                    if point2_equal(&point, target, policy)
                        .value()
                        .ok_or(LineMixedBezierArrangementError::UndecidablePointEquality)?
                        && vector_is_zero(&derivative_cubic_real(curve, &root), policy)
                            .ok_or(LineMixedBezierArrangementError::UndecidablePointEquality)?
                    {
                        revisit = Some((endpoint, root));
                        break;
                    }
                }
            }
        }
    }
    Ok((
        hull.with_tangents(cubic_start_tangent(fragment), cubic_end_tangent(fragment)),
        revisit,
    ))
}

/// Orient the repeated endpoint first. Subtracting its image gives
/// a vector polynomial with a root at 0 and a double root at s, so
/// the entire fragment has the form P + D t(t−s)². Its first turn
/// at s/3 is reached again at 4s/3 if that parameter is in range.
/// Otherwise the final endpoint lies inside the initial excursion.
/// Dividing t(t−s)² − (1−s)² by t−1 gives the quadratic for its two
/// earlier visits. These cuts align all traversals of the shared span.
fn split_cubic_return(
    fragment: &CubicBezierRealFragment,
    endpoint: MixedCurveFragmentEndpoint,
    parameter: Real,
    policy: PredicatePolicy,
) -> Result<Vec<CubicBezierRealFragment>, LineMixedBezierArrangementError> {
    let reverse = endpoint == MixedCurveFragmentEndpoint::End;
    let orient = |t: Real| if reverse { Real::one() - t } else { t };
    let s = orient(parameter);
    let turn = (&s / Real::from(3))
        .map_err(|_| LineMixedBezierArrangementError::UndecidablePointEquality)?;
    let reach = Real::from(4) * &turn;
    let (origin, last) = if reverse {
        (&fragment.end, &fragment.start)
    } else {
        (&fragment.start, &fragment.end)
    };
    let mut cuts = arrangement_buffer(6).map_err(mixed_error_from_curve_cell_error)?;
    cuts.push((Real::zero(), origin.point.clone()));
    match compare_required(&reach, &Real::one(), policy)? {
        Ordering::Less => {
            let peak = eval_cubic_real(&fragment.curve, &orient(turn.clone()));
            cuts.push((turn, peak.clone()));
            cuts.push((s, origin.point.clone()));
            cuts.push((reach, peak));
        }
        Ordering::Equal => {
            cuts.push((turn, last.point.clone()));
            cuts.push((s, origin.point.clone()));
        }
        Ordering::Greater => {
            let remaining = Real::one() - &s;
            let roots = solve_quadratic_real(
                Real::one(),
                Real::one() - Real::from(2) * &s,
                &remaining * &remaining,
                policy,
            )?;
            let [first, second] = roots
                .try_into()
                .map_err(|_| LineMixedBezierArrangementError::UndecidablePointEquality)?;
            cuts.push((first, last.point.clone()));
            let peak = eval_cubic_real(&fragment.curve, &orient(turn.clone()));
            cuts.push((turn, peak));
            cuts.push((second, last.point.clone()));
            cuts.push((s, origin.point.clone()));
        }
    }
    cuts.push((Real::one(), last.point.clone()));
    if reverse {
        cuts.reverse();
        for (t, _) in &mut cuts {
            *t = Real::one() - &*t;
        }
    }
    let span = &fragment.end.parameter - &fragment.start.parameter;
    let mut start = fragment.start.clone();
    let mut parts =
        arrangement_buffer(cuts.len() - 1).map_err(mixed_error_from_curve_cell_error)?;
    for (i, pair) in cuts.windows(2).enumerate() {
        let (t, point) = &pair[1];
        let end = if i + 2 == cuts.len() {
            fragment.end.clone()
        } else {
            CubicBezierRealBreakpoint {
                curve: fragment.source_curve,
                parameter: &fragment.start.parameter + &span * t,
                point: point.clone(),
            }
        };
        let curve = restrict_cubic_with_endpoints(
            &fragment.curve,
            &pair[0].0,
            t,
            start.point.clone(),
            end.point.clone(),
        );
        parts.push(CubicBezierRealFragment {
            source_curve: fragment.source_curve,
            start,
            end: end.clone(),
            curve,
        });
        start = end;
    }
    Ok(parts)
}

/// Build a certified coordinate-extrema box for a rational-quadratic fragment.
///
/// Rational conic coordinates are quotient curves `R(t)=N(t)/W(t)`. Following
/// Yap's exact geometric-computation model, the mixed scheduler may use the
/// resulting box only when every extremum witness is an exact retained object:
/// derivative roots are solved from the denominator-cleared numerator
/// `N'W - NW'`, admitted by exact `[0, 1]` comparisons, and evaluated only
/// after proving the homogeneous weight is nonzero. The quotient-derivative
/// form is the standard rational Bezier hodograph relation described by
/// Farouki, *Pythagorean Hodograph Curves* (2008).
fn box_from_conic_fragment(
    index: usize,
    fragment: &RationalQuadraticBezierRealFragment,
    policy: PredicatePolicy,
) -> Result<FragmentBox, LineMixedBezierArrangementError> {
    let start = affine_homogeneous_point(&fragment.start_control, policy)?;
    let end = affine_homogeneous_point(&fragment.end_control, policy)?;
    let mut hull = box_from_endpoints(
        MixedCurveFragmentRef::RationalQuadratic(index),
        fragment.source_curve,
        [&start, &end],
        policy,
    )?;
    for root in conic_coordinate_extrema_parameters(fragment, Coordinate::X, policy)? {
        update_box_with_point(
            &mut hull,
            &eval_conic_fragment_real(fragment, &root, policy)?,
            policy,
        )?;
    }
    for root in conic_coordinate_extrema_parameters(fragment, Coordinate::Y, policy)? {
        update_box_with_point(
            &mut hull,
            &eval_conic_fragment_real(fragment, &root, policy)?,
            policy,
        )?;
    }
    Ok(hull.with_tangents(
        homogeneous_endpoint_tangent(&fragment.start_control, &fragment.control),
        homogeneous_endpoint_tangent(&fragment.control, &fragment.end_control),
    ))
}

/// Seed the box from the two endpoint images. Keep the equality
/// proof before interior extrema can widen either interval.
fn box_from_endpoints(
    source: MixedCurveFragmentRef,
    owner_index: usize,
    [start, end]: [&Point2; 2],
    policy: PredicatePolicy,
) -> Result<FragmentBox, LineMixedBezierArrangementError> {
    let mut x_min = start.x.clone();
    let mut x_max = start.x.clone();
    let mut y_min = start.y.clone();
    let mut y_max = start.y.clone();
    let x = update_min_max(&mut x_min, &mut x_max, &end.x, policy)?;
    let y = update_min_max(&mut y_min, &mut y_max, &end.y, policy)?;
    Ok(FragmentBox {
        source,
        owner_index,
        start: start.clone(),
        end: end.clone(),
        equal_endpoints: x && y,
        start_tangent: Point2::new(Real::zero(), Real::zero()),
        end_tangent: Point2::new(Real::zero(), Real::zero()),
        x_min,
        x_max,
        y_min,
        y_max,
    })
}

/// Include a stationary point. Report whether both coordinates
/// matched bounds of the previous box, including a degenerate axis.
fn update_box_with_point(
    hull: &mut FragmentBox,
    point: &Point2,
    policy: PredicatePolicy,
) -> Result<bool, LineMixedBezierArrangementError> {
    let x = update_min_max(&mut hull.x_min, &mut hull.x_max, &point.x, policy)?;
    let y = update_min_max(&mut hull.y_min, &mut hull.y_max, &point.y, policy)?;
    Ok(x && y)
}

/// Select a scalar coordinate for an independent extrema calculation.
#[derive(Clone, Copy)]
enum Coordinate {
    /// Horizontal component.
    X,
    /// Vertical component.
    Y,
}

/// Return the isolated derivative zero if it lies in the local unit interval. Constant
/// derivatives need no extra sample.
fn quadratic_coordinate_extrema_parameters(
    curve: &QuadraticBezier,
    coordinate: Coordinate,
    policy: PredicatePolicy,
) -> Result<Vec<Real>, LineMixedBezierArrangementError> {
    let p0 = coordinate_value(curve.start(), coordinate);
    let p1 = coordinate_value(curve.control(), coordinate);
    let p2 = coordinate_value(curve.end(), coordinate);
    let denominator = p0.clone() - Real::from(2) * p1.clone() + p2;
    if compare_required(&denominator, &Real::zero(), policy)? == Ordering::Equal {
        return Ok(Vec::new());
    }
    let root = ((p0 - p1) / denominator)
        .map_err(|_| LineMixedBezierArrangementError::UndecidablePointEquality)?;
    if real_in_unit_interval(&root, policy)? {
        Ok(vec![root])
    } else {
        Ok(Vec::new())
    }
}

/// Differentiate the power-basis cubic and clip all isolated real zeros to the fragment
/// domain.
fn cubic_coordinate_extrema_parameters(
    curve: &CubicBezier,
    coordinate: Coordinate,
    policy: PredicatePolicy,
) -> Result<Vec<Real>, LineMixedBezierArrangementError> {
    let p0 = coordinate_value(curve.start(), coordinate);
    let p1 = coordinate_value(curve.control0(), coordinate);
    let p2 = coordinate_value(curve.control1(), coordinate);
    let p3 = coordinate_value(curve.end(), coordinate);
    let a = -p0.clone() + Real::from(3) * p1.clone() - Real::from(3) * p2.clone() + p3;
    let b = Real::from(3) * p0.clone() - Real::from(6) * p1.clone() + Real::from(3) * p2;
    let c = Real::from(3) * (p1 - p0);
    let roots = solve_quadratic_or_linear_real(Real::from(3) * a, Real::from(2) * b, c, policy)?;
    let mut accepted = Vec::new();
    for root in roots {
        if real_in_unit_interval(&root, policy)? {
            accepted.push(root);
        }
    }
    Ok(accepted)
}

/// Solve N′W − NW′ = 0 after the cubic terms cancel. If the power
/// equation cannot be decided, retry in the positive parameter ratio.
/// The caller already included both endpoints in the box.
fn conic_coordinate_extrema_parameters(
    fragment: &RationalQuadraticBezierRealFragment,
    coordinate: Coordinate,
    policy: PredicatePolicy,
) -> Result<Vec<Real>, LineMixedBezierArrangementError> {
    let numerator = conic_coordinate_power_coefficients(fragment, coordinate);
    let denominator = conic_weight_power_coefficients(fragment);
    let constant = numerator[1].clone() * denominator[0].clone()
        - numerator[0].clone() * denominator[1].clone();
    let linear = Real::from(2)
        * (numerator[2].clone() * denominator[0].clone()
            - numerator[0].clone() * denominator[2].clone());
    let quadratic = numerator[2].clone() * denominator[1].clone()
        - numerator[1].clone() * denominator[2].clone();
    let roots = match solve_quadratic_or_linear_real(quadratic, linear, constant, policy) {
        Err(LineMixedBezierArrangementError::UndecidablePointEquality) => {
            return conic_interior_extrema_by_ratio(fragment, coordinate, policy);
        }
        other => other?,
    };
    let mut accepted = Vec::new();
    for root in roots {
        if real_in_unit_interval(&root, policy)? {
            accepted.push(root);
        }
    }
    Ok(accepted)
}

/// With z = t/(1−t), half the derivative numerator divided by (1−t)²
/// is a + bz + cz². Its coefficients are the three ordered minors of
/// the weighted coordinate and weight controls. This avoids deciding
/// whether a nearly polynomial conic has a vanishing leading power
/// coefficient. A common weak sign needs no interior sample, including
/// the constant-coordinate case. Otherwise map only positive roots back
/// to the open unit interval. Projection still checks the denominator.
fn conic_interior_extrema_by_ratio(
    fragment: &RationalQuadraticBezierRealFragment,
    coordinate: Coordinate,
    policy: PredicatePolicy,
) -> Result<Vec<Real>, LineMixedBezierArrangementError> {
    let start = &fragment.start_control;
    let middle = &fragment.control;
    let end = &fragment.end_control;
    let a = coordinate_value(&homogeneous_endpoint_tangent(start, middle), coordinate);
    let b = coordinate_value(&homogeneous_endpoint_tangent(start, end), coordinate);
    let c = coordinate_value(&homogeneous_endpoint_tangent(middle, end), coordinate);
    let zero = Real::zero();
    let signs = [&a, &b, &c].map(|value| compare_reals(value, &zero, policy).value());
    if signs.iter().all(Option::is_some)
        && (!signs.contains(&Some(Ordering::Less)) || !signs.contains(&Some(Ordering::Greater)))
    {
        return Ok(Vec::new());
    }
    let mut parameters = Vec::new();
    for z in solve_quadratic_or_linear_real(c, b, a, policy)? {
        if compare_required(&z, &zero, policy)? == Ordering::Greater {
            parameters.push(
                (&z / (Real::one() + &z))
                    .map_err(|_| LineMixedBezierArrangementError::UndecidablePointEquality)?,
            );
        }
    }
    Ok(parameters)
}

/// Convert the restricted homogeneous numerator to ascending powers. Its controls already
/// include weights.
fn conic_coordinate_power_coefficients(
    fragment: &RationalQuadraticBezierRealFragment,
    coordinate: Coordinate,
) -> [Real; 3] {
    let p0 = homogeneous_coordinate(&fragment.start_control, coordinate);
    let p1 = homogeneous_coordinate(&fragment.control, coordinate);
    let p2 = homogeneous_coordinate(&fragment.end_control, coordinate);
    [
        p0.clone(),
        Real::from(2) * (p1.clone() - p0.clone()),
        p0 - Real::from(2) * p1 + p2,
    ]
}

/// Convert all three restricted weights to ascending powers, allowing nonunit endpoint
/// weights.
fn conic_weight_power_coefficients(fragment: &RationalQuadraticBezierRealFragment) -> [Real; 3] {
    let w0 = fragment.start_control.w.clone();
    let w1 = fragment.control.w.clone();
    let w2 = fragment.end_control.w.clone();
    [
        w0.clone(),
        Real::from(2) * (w1.clone() - w0.clone()),
        w0 - Real::from(2) * w1 + w2,
    ]
}

/// Determine the derivative degree before division. Failed comparisons abort box
/// construction.
fn solve_quadratic_or_linear_real(
    a: Real,
    b: Real,
    c: Real,
    policy: PredicatePolicy,
) -> Result<Vec<Real>, LineMixedBezierArrangementError> {
    match compare_required(&a, &Real::zero(), policy)? {
        Ordering::Equal => solve_linear_real(b, c, policy),
        Ordering::Less | Ordering::Greater => solve_quadratic_real(a, b, c, policy),
    }
}

/// Return the unique zero of bt+c or no isolated events for a constant, including zero.
fn solve_linear_real(
    b: Real,
    c: Real,
    policy: PredicatePolicy,
) -> Result<Vec<Real>, LineMixedBezierArrangementError> {
    match compare_required(&b, &Real::zero(), policy)? {
        Ordering::Equal => Ok(Vec::new()),
        Ordering::Less | Ordering::Greater => {
            Ok(vec![((-c) / b).map_err(|_| {
                LineMixedBezierArrangementError::UndecidablePointEquality
            })?])
        }
    }
}

/// Solve with certified nonzero leading coefficient. Emit a repeated root once and
/// propagate undecided discriminants or failed arithmetic.
fn solve_quadratic_real(
    a: Real,
    b: Real,
    c: Real,
    policy: PredicatePolicy,
) -> Result<Vec<Real>, LineMixedBezierArrangementError> {
    let discriminant = b.clone() * b.clone() - Real::from(4) * a.clone() * c;
    match compare_required(&discriminant, &Real::zero(), policy)? {
        Ordering::Less => Ok(Vec::new()),
        Ordering::Equal => {
            Ok(vec![((-b) / (Real::from(2) * a)).map_err(|_| {
                LineMixedBezierArrangementError::UndecidablePointEquality
            })?])
        }
        Ordering::Greater => {
            let root = discriminant
                .sqrt()
                .map_err(|_| LineMixedBezierArrangementError::UndecidablePointEquality)?;
            let denominator = Real::from(2) * a;
            Ok(vec![
                ((-b.clone() - root.clone()) / denominator.clone())
                    .map_err(|_| LineMixedBezierArrangementError::UndecidablePointEquality)?,
                ((-b + root) / denominator)
                    .map_err(|_| LineMixedBezierArrangementError::UndecidablePointEquality)?,
            ])
        }
    }
}

/// Require both comparisons and include either endpoint in the extrema search.
fn real_in_unit_interval(
    value: &Real,
    policy: PredicatePolicy,
) -> Result<bool, LineMixedBezierArrangementError> {
    let lower = compare_required(value, &Real::zero(), policy)?;
    let upper = compare_required(value, &Real::one(), policy)?;
    Ok(matches!(lower, Ordering::Equal | Ordering::Greater)
        && matches!(upper, Ordering::Equal | Ordering::Less))
}

/// Convert an unavailable scalar order to the mixed scheduler's point error.
fn compare_required(
    left: &Real,
    right: &Real,
    policy: PredicatePolicy,
) -> Result<Ordering, LineMixedBezierArrangementError> {
    compare_reals(left, right, policy)
        .value()
        .ok_or(LineMixedBezierArrangementError::UndecidablePointEquality)
}

/// Select a component from an affine polynomial control.
fn coordinate_value(point: &Point2, coordinate: Coordinate) -> Real {
    match coordinate {
        Coordinate::X => point.x.clone(),
        Coordinate::Y => point.y.clone(),
    }
}

/// Select a weighted coordinate without dividing by W.
fn homogeneous_coordinate(
    point: &crate::bezier_arrangement::HomogeneousPoint2,
    coordinate: Coordinate,
) -> Real {
    match coordinate {
        Coordinate::X => point.x.clone(),
        Coordinate::Y => point.y.clone(),
    }
}

/// Evaluate the three restricted Bernstein polynomials at a local parameter and require an
/// admissible projection.
fn eval_conic_fragment_real(
    fragment: &RationalQuadraticBezierRealFragment,
    parameter: &Real,
    policy: PredicatePolicy,
) -> Result<Point2, LineMixedBezierArrangementError> {
    let one_minus_t = Real::one() - parameter.clone();
    let start_weight = one_minus_t.clone() * one_minus_t.clone();
    let control_weight = Real::from(2) * one_minus_t * parameter.clone();
    let end_weight = parameter.clone() * parameter.clone();
    let homogeneous = crate::bezier_arrangement::HomogeneousPoint2 {
        x: fragment.start_control.x.clone() * start_weight.clone()
            + fragment.control.x.clone() * control_weight.clone()
            + fragment.end_control.x.clone() * end_weight.clone(),
        y: fragment.start_control.y.clone() * start_weight.clone()
            + fragment.control.y.clone() * control_weight.clone()
            + fragment.end_control.y.clone() * end_weight.clone(),
        w: fragment.start_control.w.clone() * start_weight
            + fragment.control.w.clone() * control_weight
            + fragment.end_control.w.clone() * end_weight,
    };
    affine_homogeneous_point(&homogeneous, policy)
}

/// Evaluate the restricted cubic in Bernstein form at an already admitted local extremum.
fn eval_cubic_real(curve: &CubicBezier, parameter: &Real) -> Point2 {
    let one_minus_t = Real::one() - parameter.clone();
    let start_weight = one_minus_t.clone() * one_minus_t.clone() * one_minus_t.clone();
    let control0_weight =
        Real::from(3) * one_minus_t.clone() * one_minus_t.clone() * parameter.clone();
    let control1_weight = Real::from(3) * one_minus_t * parameter.clone() * parameter.clone();
    let end_weight = parameter.clone() * parameter.clone() * parameter.clone();
    Point2::new(
        curve.start().x.clone() * start_weight.clone()
            + curve.control0().x.clone() * control0_weight.clone()
            + curve.control1().x.clone() * control1_weight.clone()
            + curve.end().x.clone() * end_weight.clone(),
        curve.start().y.clone() * start_weight
            + curve.control0().y.clone() * control0_weight
            + curve.control1().y.clone() * control1_weight
            + curve.end().y.clone() * end_weight,
    )
}

/// Widen a coordinate range and report equality to either previous
/// bound. When both bounds started at one point this proves equality
/// to that coordinate. Propagate either undecided comparison.
fn update_min_max(
    min: &mut Real,
    max: &mut Real,
    value: &Real,
    policy: PredicatePolicy,
) -> Result<bool, LineMixedBezierArrangementError> {
    let lower = compare_required(value, min, policy)?;
    if lower == Ordering::Less {
        *min = value.clone();
    }
    let upper = compare_required(value, max, policy)?;
    if upper == Ordering::Greater {
        *max = value.clone();
    }
    Ok(lower == Ordering::Equal || upper == Ordering::Equal)
}

/// Return the first certified strict gap in x then y order. Touching bounds need a corner
/// test.
fn boxes_separation_class(
    left: &FragmentBox,
    right: &FragmentBox,
    policy: PredicatePolicy,
) -> Result<Option<MixedCurveFragmentSeparationClass>, LineMixedBezierArrangementError> {
    if is_less(&left.x_max, &right.x_min, policy)? {
        Ok(Some(MixedCurveFragmentSeparationClass::LeftBeforeRightX))
    } else if is_less(&right.x_max, &left.x_min, policy)? {
        Ok(Some(MixedCurveFragmentSeparationClass::RightBeforeLeftX))
    } else if is_less(&left.y_max, &right.y_min, policy)? {
        Ok(Some(MixedCurveFragmentSeparationClass::LeftBelowRightY))
    } else if is_less(&right.y_max, &left.y_min, policy)? {
        Ok(Some(MixedCurveFragmentSeparationClass::RightBelowLeftY))
    } else {
        Ok(None)
    }
}

/// Check endpoint pairs in traversal order. Preserve the isolated
/// corner certificate when available. Otherwise retain each equality
/// for the quadratic boundary test, including repeated point visits.
fn endpoint_separation(
    left: &FragmentBox,
    right: &FragmentBox,
    cubics: &[CubicBezierRealFragment],
    policy: PredicatePolicy,
) -> Result<Option<MixedCurveFragmentSeparation>, LineMixedBezierArrangementError> {
    use MixedCurveFragmentEndpoint::{End, Start};
    let endpoints = [Start, End];
    let mut matches = [[false; 2]; 2];
    for (i, a) in [&left.start, &left.end].into_iter().enumerate() {
        for (j, b) in [&right.start, &right.end].into_iter().enumerate() {
            if point2_equal(a, b, policy)
                .value()
                .ok_or(LineMixedBezierArrangementError::UndecidablePointEquality)?
            {
                if boxes_touch_only_at_corner(left, right, a, policy)? {
                    if left.equal_endpoints || right.equal_endpoints {
                        return repeated_corner(left, right, i, j, cubics, policy).map(Some);
                    }
                    let turn = endpoint_tangent_class(
                        left,
                        endpoints[i],
                        right,
                        endpoints[j],
                        cubics,
                        policy,
                    )?;
                    return Ok(Some(fragment_separation(
                        left,
                        right,
                        MixedCurveFragmentSeparationClass::EndpointContact,
                        Some(endpoints[i]),
                        Some(endpoints[j]),
                        Some(turn),
                    )));
                }
                matches[i][j] = true;
            }
        }
    }
    let Some(axis) = quadratic_boundary_axis(left, right, policy)? else {
        return Ok(None);
    };
    let mut turns = [[None; 2]; 2];
    for (i, a) in endpoints.into_iter().enumerate() {
        for (j, b) in endpoints.into_iter().enumerate() {
            if matches[i][j] {
                turns[i][j] = Some(endpoint_tangent_class(left, a, right, b, cubics, policy)?);
            }
        }
    }
    Ok(Some(fragment_separation(
        left,
        right,
        MixedCurveFragmentSeparationClass::QuadraticBoundary { axis, turns },
        None,
        None,
        None,
    )))
}

/// A common corner fixes the position. Endpoint equality on each
/// fragment identifies every endpoint visit without more point comparisons.
/// Keep the first certified turn as the corner witness. Other turns
/// may be unresolved even when the rays lie in opposite half-planes.
fn repeated_corner(
    left: &FragmentBox,
    right: &FragmentBox,
    row: usize,
    column: usize,
    cubics: &[CubicBezierRealFragment],
    policy: PredicatePolicy,
) -> Result<MixedCurveFragmentSeparation, LineMixedBezierArrangementError> {
    use MixedCurveEndpointRelation::{Contact, Distinct, UndecidableTurn};
    use MixedCurveFragmentEndpoint::{End, Start};
    let mut relations = [[Distinct; 2]; 2];
    let mut witness = None;
    for (i, a) in [Start, End].into_iter().enumerate() {
        if i != row && !left.equal_endpoints {
            continue;
        }
        for (j, b) in [Start, End].into_iter().enumerate() {
            if j != column && !right.equal_endpoints {
                continue;
            }
            relations[i][j] = match endpoint_tangent_class(left, a, right, b, cubics, policy) {
                Ok(turn) => {
                    witness.get_or_insert((a, b, turn));
                    Contact(turn)
                }
                Err(LineMixedBezierArrangementError::UndecidablePointEquality) => UndecidableTurn,
                Err(error) => return Err(error),
            };
        }
    }
    let (a, b, turn) = witness.ok_or(LineMixedBezierArrangementError::UndecidablePointEquality)?;
    Ok(fragment_separation(
        left,
        right,
        MixedCurveFragmentSeparationClass::RepeatedCorner { relations },
        Some(a),
        Some(b),
        Some(turn),
    ))
}

/// Find a common extremal coordinate attained only at endpoints on
/// both fragments. For a bound h, N − hW has one weak sign because
/// W is positive on the restricted fragment. Positive coordinate
/// range excludes the zero polynomial. An endpoint root and an
/// interior root would require degree at least three, since an
/// interior extremum is a multiple root. The argument also covers
/// polynomial quadratics (W = 1) and stationary endpoints.
fn quadratic_boundary_axis(
    left: &FragmentBox,
    right: &FragmentBox,
    policy: PredicatePolicy,
) -> Result<Option<Axis>, LineMixedBezierArrangementError> {
    use MixedCurveFragmentRef::{Quadratic, RationalQuadratic};
    if ![left, right]
        .iter()
        .all(|b| matches!(b.source, Quadratic(_) | RationalQuadratic(_)))
    {
        return Ok(None);
    }
    for axis in [Axis::X, Axis::Y] {
        let (lmin, lmax, rmin, rmax) = match axis {
            Axis::X => (&left.x_min, &left.x_max, &right.x_min, &right.x_max),
            Axis::Y => (&left.y_min, &left.y_max, &right.y_min, &right.y_max),
        };
        let bound = if real_equal(lmax, rmin, policy)? {
            lmax
        } else if real_equal(lmin, rmax, policy)? {
            lmin
        } else {
            continue;
        };
        let touches = |b: &FragmentBox| {
            let (start, end) = match axis {
                Axis::X => (&b.start.x, &b.end.x),
                Axis::Y => (&b.start.y, &b.end.y),
            };
            Ok(real_equal(start, bound, policy)? || real_equal(end, bound, policy)?)
        };
        if is_less(lmin, lmax, policy)?
            && is_less(rmin, rmax, policy)?
            && touches(left)?
            && touches(right)?
        {
            return Ok(Some(axis));
        }
    }
    Ok(None)
}

/// Classify the determinant of the two outgoing directions. A constant
/// piece or unresolved sign cannot supply a turn witness.
fn endpoint_tangent_class(
    left: &FragmentBox,
    left_endpoint: MixedCurveFragmentEndpoint,
    right: &FragmentBox,
    right_endpoint: MixedCurveFragmentEndpoint,
    cubics: &[CubicBezierRealFragment],
    policy: PredicatePolicy,
) -> Result<MixedCurveEndpointTangentClass, LineMixedBezierArrangementError> {
    let left_tangent = outgoing_endpoint_tangent(left, left_endpoint, cubics, policy)?;
    let right_tangent = outgoing_endpoint_tangent(right, right_endpoint, cubics, policy)?;
    let cross = &left_tangent.x * &right_tangent.y - &left_tangent.y * &right_tangent.x;
    let zero = Real::zero();
    let sign = compare_reals(&cross, &zero, policy).value().or_else(|| {
        // Tiny directions can have certifiable components even when
        // their products fall below the refinement limit. Only products
        // of the same nonzero sign require a magnitude comparison.
        let product_sign = |a: &Real, b: &Real| {
            let first = compare_reals(a, &zero, policy).value()?;
            if first == Ordering::Equal {
                return Some(Ordering::Equal);
            }
            let second = compare_reals(b, &zero, policy).value()?;
            Some(if first == Ordering::Less {
                second.reverse()
            } else {
                second
            })
        };
        let lhs = product_sign(&left_tangent.x, &right_tangent.y)?;
        let rhs = product_sign(&left_tangent.y, &right_tangent.x)?;
        (lhs != rhs || lhs == Ordering::Equal).then(|| lhs.cmp(&rhs))
    });
    match sign {
        Some(Ordering::Greater) => Ok(MixedCurveEndpointTangentClass::CounterClockwise),
        Some(Ordering::Less) => Ok(MixedCurveEndpointTangentClass::Clockwise),
        Some(Ordering::Equal) => Ok(MixedCurveEndpointTangentClass::Collinear),
        None => Err(LineMixedBezierArrangementError::UndecidablePointEquality),
    }
}

/// Point away from the shared endpoint. If the derivative vanishes, use
/// the same higher differences as the cell graph. For a conic the two
/// positive endpoint weights scale the affine chord by a positive factor.
fn outgoing_endpoint_tangent(
    fragment: &FragmentBox,
    endpoint: MixedCurveFragmentEndpoint,
    cubics: &[CubicBezierRealFragment],
    policy: PredicatePolicy,
) -> Result<Point2, LineMixedBezierArrangementError> {
    let forward = endpoint == MixedCurveFragmentEndpoint::Start;
    let (from, last, tangent) = if forward {
        (
            &fragment.start,
            &fragment.end,
            fragment.start_tangent.clone(),
        )
    } else {
        (
            &fragment.end,
            &fragment.start,
            Point2::new(
                -fragment.end_tangent.x.clone(),
                -fragment.end_tangent.y.clone(),
            ),
        )
    };
    let unresolved = LineMixedBezierArrangementError::UndecidablePointEquality;
    if !vector_is_zero(&tangent, policy).ok_or(unresolved.clone())? {
        return Ok(tangent);
    }
    let second = match fragment.source {
        MixedCurveFragmentRef::Cubic(i) => {
            let curve = &cubics[i].curve;
            Some(if forward {
                curve.control1()
            } else {
                curve.control0()
            })
        }
        MixedCurveFragmentRef::Quadratic(_) | MixedCurveFragmentRef::RationalQuadratic(_) => None,
        MixedCurveFragmentRef::ExplicitArc(_) => return Err(unresolved),
    };
    stationary_endpoint_direction(from, second, last, policy).ok_or(unresolved)
}

/// Check opposing bounds on both axes in every quadrant pairing, allowing a zero-width
/// dimension.
fn boxes_touch_only_at_corner(
    left: &FragmentBox,
    right: &FragmentBox,
    point: &Point2,
    policy: PredicatePolicy,
) -> Result<bool, LineMixedBezierArrangementError> {
    Ok((real_equal(&left.x_max, &point.x, policy)?
        && real_equal(&right.x_min, &point.x, policy)?
        && real_equal(&left.y_max, &point.y, policy)?
        && real_equal(&right.y_min, &point.y, policy)?)
        || (real_equal(&left.x_max, &point.x, policy)?
            && real_equal(&right.x_min, &point.x, policy)?
            && real_equal(&left.y_min, &point.y, policy)?
            && real_equal(&right.y_max, &point.y, policy)?)
        || (real_equal(&left.x_min, &point.x, policy)?
            && real_equal(&right.x_max, &point.x, policy)?
            && real_equal(&left.y_max, &point.y, policy)?
            && real_equal(&right.y_min, &point.y, policy)?)
        || (real_equal(&left.x_min, &point.x, policy)?
            && real_equal(&right.x_max, &point.x, policy)?
            && real_equal(&left.y_min, &point.y, policy)?
            && real_equal(&right.y_max, &point.y, policy)?))
}

/// Evaluate the restricted quadratic derivative at its start for the outgoing tangent.
fn quadratic_start_tangent(fragment: &QuadraticBezierRealFragment) -> Point2 {
    fragment.curve.derivative(BezierParameter::START)
}

/// Evaluate the restricted quadratic derivative at its end for the incoming tangent.
fn quadratic_end_tangent(fragment: &QuadraticBezierRealFragment) -> Point2 {
    fragment.curve.derivative(BezierParameter::END)
}

/// Evaluate the restricted cubic derivative at its start for the outgoing tangent.
fn cubic_start_tangent(fragment: &CubicBezierRealFragment) -> Point2 {
    fragment.curve.derivative(BezierParameter::START)
}

/// Evaluate the restricted cubic derivative at its end for the incoming tangent.
fn cubic_end_tangent(fragment: &CubicBezierRealFragment) -> Point2 {
    fragment.curve.derivative(BezierParameter::END)
}

/// Form W₀P₁ − W₁P₀ from weighted controls. The omitted derivative scale is positive at
/// either finite endpoint.
fn homogeneous_endpoint_tangent(
    from: &crate::bezier_arrangement::HomogeneousPoint2,
    to: &crate::bezier_arrangement::HomogeneousPoint2,
) -> Point2 {
    Point2::new(
        from.w.clone() * to.x.clone() - to.w.clone() * from.x.clone(),
        from.w.clone() * to.y.clone() - to.w.clone() * from.y.clone(),
    )
}

/// Test a strict axis gap, propagating uncertainty even if another axis might separate the
/// boxes.
fn is_less(
    left: &Real,
    right: &Real,
    policy: PredicatePolicy,
) -> Result<bool, LineMixedBezierArrangementError> {
    match compare_reals(left, right, policy).value() {
        Some(Ordering::Less) => Ok(true),
        Some(Ordering::Equal | Ordering::Greater) => Ok(false),
        None => Err(LineMixedBezierArrangementError::UndecidablePointEquality),
    }
}

/// Require a decided scalar equality for a corner coordinate.
fn real_equal(
    left: &Real,
    right: &Real,
    policy: PredicatePolicy,
) -> Result<bool, LineMixedBezierArrangementError> {
    match compare_reals(left, right, policy).value() {
        Some(Ordering::Equal) => Ok(true),
        Some(Ordering::Less | Ordering::Greater) => Ok(false),
        None => Err(LineMixedBezierArrangementError::UndecidablePointEquality),
    }
}

/// Prove W nonzero before dividing both coordinates. Map any failed division to the point
/// error.
fn affine_homogeneous_point(
    point: &crate::bezier_arrangement::HomogeneousPoint2,
    policy: PredicatePolicy,
) -> Result<Point2, LineMixedBezierArrangementError> {
    match compare_reals(&point.w, &Real::zero(), policy).value() {
        Some(Ordering::Less | Ordering::Greater) => Ok(Point2::new(
            (point.x.clone() / point.w.clone())
                .map_err(|_| LineMixedBezierArrangementError::UndecidablePointEquality)?,
            (point.y.clone() / point.w.clone())
                .map_err(|_| LineMixedBezierArrangementError::UndecidablePointEquality)?,
        )),
        Some(Ordering::Equal) | None => {
            Err(LineMixedBezierArrangementError::UndecidablePointEquality)
        }
    }
}

/// Summarize representations of line endpoints, arc center, radius and endpoints,
/// polynomial controls and weighted conic inputs.
fn input_exact_facts(
    lines: &[LinePathSegment],
    arcs: &[ExplicitCircularArc],
    quadratics: &[QuadraticBezier],
    cubics: &[CubicBezier],
    conics: &[RationalQuadraticBezier],
) -> RealExactSetFacts {
    let values = lines
        .iter()
        .flat_map(|line| {
            [
                &line.start().x,
                &line.start().y,
                &line.end().x,
                &line.end().y,
            ]
        })
        .chain(arcs.iter().flat_map(|arc| {
            [
                &arc.center().x,
                &arc.center().y,
                arc.radius(),
                &arc.start().x,
                &arc.start().y,
                &arc.end().x,
                &arc.end().y,
            ]
        }))
        .chain(quadratics.iter().flat_map(|curve| {
            [
                &curve.start().x,
                &curve.start().y,
                &curve.control().x,
                &curve.control().y,
                &curve.end().x,
                &curve.end().y,
            ]
        }))
        .chain(cubics.iter().flat_map(|curve| {
            [
                &curve.start().x,
                &curve.start().y,
                &curve.control0().x,
                &curve.control0().y,
                &curve.control1().x,
                &curve.control1().y,
                &curve.end().x,
                &curve.end().y,
            ]
        }))
        .chain(conics.iter().flat_map(|curve| {
            [
                &curve.start().x,
                &curve.start().y,
                &curve.control().x,
                &curve.control().y,
                curve.control_weight(),
                &curve.end().x,
                &curve.end().y,
            ]
        }));
    Real::exact_set_facts(values)
}

/// Summarize the emitted geometry including every homogeneous conic component, excluding
/// the algebraic candidate and envelope records.
fn fragment_exact_facts(
    lines: &[MixedLineArrangementFragment],
    arcs: &[ExplicitArcArrangementFragment],
    quadratics: &[QuadraticBezierRealFragment],
    cubics: &[CubicBezierRealFragment],
    conics: &[RationalQuadraticBezierRealFragment],
) -> RealExactSetFacts {
    let values = lines
        .iter()
        .flat_map(|fragment| {
            [
                &fragment.segment.start().x,
                &fragment.segment.start().y,
                &fragment.segment.end().x,
                &fragment.segment.end().y,
            ]
        })
        .chain(arcs.iter().flat_map(|fragment| {
            [
                &fragment.arc.center().x,
                &fragment.arc.center().y,
                fragment.arc.radius(),
                &fragment.arc.start().x,
                &fragment.arc.start().y,
                &fragment.arc.end().x,
                &fragment.arc.end().y,
            ]
        }))
        .chain(quadratics.iter().flat_map(|fragment| {
            [
                &fragment.curve.start().x,
                &fragment.curve.start().y,
                &fragment.curve.control().x,
                &fragment.curve.control().y,
                &fragment.curve.end().x,
                &fragment.curve.end().y,
            ]
        }))
        .chain(cubics.iter().flat_map(|fragment| {
            [
                &fragment.curve.start().x,
                &fragment.curve.start().y,
                &fragment.curve.control0().x,
                &fragment.curve.control0().y,
                &fragment.curve.control1().x,
                &fragment.curve.control1().y,
                &fragment.curve.end().x,
                &fragment.curve.end().y,
            ]
        }))
        .chain(conics.iter().flat_map(|fragment| {
            [
                &fragment.start_control.x,
                &fragment.start_control.y,
                &fragment.start_control.w,
                &fragment.control.x,
                &fragment.control.y,
                &fragment.control.w,
                &fragment.end_control.x,
                &fragment.end_control.y,
                &fragment.end_control.w,
            ]
        }));
    Real::exact_set_facts(values)
}
