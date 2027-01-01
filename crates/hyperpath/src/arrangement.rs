//! Retained exact arrangement for line segments and directed circular arcs.
//!
//! Split closed line segments and directed circular arcs at their pairwise
//! intersections. Each fragment retains its input index and endpoint
//! witnesses. The cell graph records incidence, cyclic order and face walks.
//! Filled-region selection is a separate operation.
//!
//! Each entry point visits every relevant unordered same-family pair. The
//! mixed entry point also visits every line/arc pair. Both policies require
//! certified pair classification and witness ordering before publishing a
//! graph. A missing face integral or undecided area sign stops the schedule.
//! Pair enumeration takes quadratic work before splitting. Output
//! storage includes an event even for each disjoint pair, plus the split
//! witnesses, fragments and graph.

use std::cmp::Ordering;

use hyperlimit::{
    Point2, PredicateOutcome, PredicatePolicy, PredicateRefinement, SegmentIntersection,
    classify_point_segment, classify_segment_intersection_with_facts, compare_reals,
    intersect_supporting_lines2, point2_equal,
};
use hyperreal::{Real, RealExactSetFacts};

use crate::arc::{
    ArcDirection, CircularArcError, ExplicitArcArrangementClass, ExplicitArcArrangementReport,
    ExplicitArcIntersectionClass, ExplicitArcPointClassification, ExplicitCircularArc,
    LineExplicitArcIntersectionClass,
};
use crate::curve_cell::{
    CurveArrangementCellError, CurveArrangementCellGraph, arrangement_buffer,
    build_explicit_arc_cell_graph, build_line_arc_cell_graph, fragment_buffer,
    push_arrangement_entry, retain_sources,
};
use crate::segment::{LinePathSegment, LinePathSegmentError};

/// Errors that prevent line arrangement cleanup from producing trusted splits.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineArrangementError {
    /// The intersection or overlap classification of two explicit arcs could not be certified.
    UndecidableArcPair {
        /// First input index.
        first: usize,
        /// Second input index.
        second: usize,
    },
    /// The finite segment and explicit arc intersection could not be decided.
    UndecidableLineArc {
        /// Index in the line slice.
        line: usize,
        /// Index in the arc slice.
        arc: usize,
    },
    /// A segment relation or the crossing determinant needs further proof.
    UndecidableLinePair {
        /// First input index.
        first: usize,
        /// Second input index.
        second: usize,
        /// Outstanding Hyperlimit request and the stage that issued it.
        refinement: PredicateRefinement,
    },
    /// A unique crossing could not be constructed because scalar arithmetic failed.
    LineIntersectionScalar {
        /// First input index.
        first: usize,
        /// Second input index.
        second: usize,
        /// Original failure during construction of the supporting-line point.
        source: hyperreal::Problem,
    },
    /// A decided contact lacks its required point or two distinct overlap ends.
    MissingLineWitness {
        /// First input index.
        first: usize,
        /// Second input index.
        second: usize,
        /// The segment relation that required the missing witness.
        intersection: SegmentIntersection,
    },
    /// The source arc used approximate evidence for endpoint incidence or full-turn selection.
    UncertifiedArc {
        /// Zero-based index in the input arc slice.
        arc: usize,
    },
    /// A retained line segment is degenerate and cannot induce a 1D parameter order.
    DegenerateSegment {
        /// Index of the input segment.
        segment: usize,
    },
    /// The candidate could not be classified on the selected line segment.
    UndecidableSegmentIncidence {
        /// Index in the input line slice.
        segment: usize,
    },
    /// A point used as a split witness did not lie on the referenced segment.
    SplitPointOffSegment {
        /// Index of the input segment.
        segment: usize,
    },
    /// Exact comparison of retained split parameters was undecidable.
    UndecidableParameterOrder {
        /// Index of the input segment.
        segment: usize,
    },
    /// The same geometric point could not be de-duplicated exactly.
    UndecidablePointEquality,
    /// The candidate could not be classified on the selected arc.
    UndecidableArcIncidence {
        /// Index in the input arc slice.
        arc: usize,
    },
    /// A candidate was proved outside the selected arc.
    SplitPointOffArc {
        /// Index of the input arc.
        arc: usize,
    },
    /// Exact ordering along an explicit arc sweep was undecidable.
    UndecidableArcOrder {
        /// Index of the input arc.
        arc: usize,
    },
    /// Exact angular ordering of incident line fragments was undecidable.
    UndecidableCellOrder {
        /// Index of the graph vertex whose outgoing half-edges were compared.
        vertex: usize,
    },
    /// The face area could not be certified for a walk containing this edge.
    UndecidableCellArea {
        /// Index of an edge on the affected face walk.
        edge: usize,
    },
    /// The endpoints of a positive overlap could not be ordered in both coordinates.
    OverlapConstruction {
        /// Segment whose traversal orients the shared interval.
        first: usize,
        /// Other segment covering the interval.
        second: usize,
        /// Failed construction of the overlap segment's bounds.
        source: LinePathSegmentError,
    },
    /// A split interval passed parameter ordering but failed segment construction.
    LineFragmentConstruction {
        /// Input segment containing the interval.
        segment: usize,
        /// Failed construction of the fragment's coordinate bounds.
        source: LinePathSegmentError,
    },
    /// A prefix used for split ordering or a retained sub-arc failed construction.
    ArcFragmentConstruction {
        /// Input arc containing the proposed sweep.
        arc: usize,
        /// Radius, incidence or chord decision that blocked construction.
        source: CircularArcError,
    },
    /// A line or line/arc arrangement could not reserve storage for sources,
    /// visits, events, fragments or the cell graph. Includes layout overflow.
    /// Retry the original inputs with more storage.
    StorageUnavailable,
}

impl std::fmt::Display for LineArrangementError {
    /// Identify the affected input pair or graph entity and any originating diagnostic.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::UndecidableLinePair {
                first,
                second,
                refinement,
            } => write!(f, "line pair {first}, {second}: {refinement}"),
            Self::LineIntersectionScalar {
                first,
                second,
                source,
            } => write!(f, "line crossing {first}, {second}: {source}"),
            Self::MissingLineWitness {
                first,
                second,
                intersection,
            } => write!(
                f,
                "line pair {first}, {second} lacks a witness for {intersection:?}"
            ),
            Self::UndecidableArcPair { first, second } => {
                write!(f, "undecided contact between arcs {first} and {second}")
            }
            Self::UndecidableLineArc { line, arc } => {
                write!(f, "undecided contact between line {line} and arc {arc}")
            }
            Self::UncertifiedArc { arc } => write!(f, "uncertified source arc {arc}"),
            Self::DegenerateSegment { segment } => write!(f, "degenerate segment {segment}"),
            Self::UndecidableSegmentIncidence { segment } => {
                write!(f, "undecided incidence on segment {segment}")
            }
            Self::SplitPointOffSegment { segment } => {
                write!(f, "split point lies off segment {segment}")
            }
            Self::UndecidableParameterOrder { segment } => {
                write!(f, "undecided split order on segment {segment}")
            }
            Self::UndecidablePointEquality => f.write_str("undecided split point equality"),
            Self::UndecidableArcIncidence { arc } => write!(f, "undecided incidence on arc {arc}"),
            Self::SplitPointOffArc { arc } => write!(f, "split point lies off arc {arc}"),
            Self::UndecidableArcOrder { arc } => write!(f, "undecided split order on arc {arc}"),
            Self::UndecidableCellOrder { vertex } => {
                write!(f, "undecided angular order at vertex {vertex}")
            }
            Self::UndecidableCellArea { edge } => {
                write!(f, "undecided area of face at edge {edge}")
            }
            Self::OverlapConstruction {
                first,
                second,
                source,
            } => {
                write!(f, "overlap of segments {first}, {second}: {source}")
            }
            Self::LineFragmentConstruction { segment, source } => {
                write!(f, "fragment of segment {segment}: {source}")
            }
            Self::ArcFragmentConstruction { arc, source } => {
                write!(f, "fragment of arc {arc}: {source}")
            }
            Self::StorageUnavailable => f.write_str("arrangement storage unavailable"),
        }
    }
}

impl std::error::Error for LineArrangementError {
    /// Expose the original line-pair predicate, scalar or constructor failure.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::UndecidableLinePair { refinement, .. } => Some(refinement),
            Self::LineIntersectionScalar { source, .. } => Some(source),
            Self::OverlapConstruction { source, .. }
            | Self::LineFragmentConstruction { source, .. } => Some(source),
            Self::ArcFragmentConstruction { source, .. } => Some(source),
            _ => None,
        }
    }
}

/// Errors that prevent explicit-arc arrangement cleanup from producing trusted splits.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ExplicitArcArrangementError {
    /// The intersection or overlap classification of two explicit arcs could not be certified.
    UndecidableArcPair {
        /// First input index.
        first: usize,
        /// Second input index.
        second: usize,
    },
    /// The source arc used approximate evidence for endpoint incidence or full-turn selection.
    UncertifiedArc {
        /// Zero-based index in the input arc slice.
        arc: usize,
    },
    /// The candidate could not be classified on the selected arc.
    UndecidableArcIncidence {
        /// Index in the input arc slice.
        arc: usize,
    },
    /// A candidate was proved outside the selected arc.
    SplitPointOffArc {
        /// Index of the input arc.
        arc: usize,
    },
    /// Exact ordering along an arc sweep was undecidable.
    UndecidableArcOrder {
        /// Index of the input arc.
        arc: usize,
    },
    /// The same geometric point could not be de-duplicated exactly.
    UndecidablePointEquality,
    /// Exact tangent ordering of incident explicit-arc fragments was undecidable.
    UndecidableCellOrder {
        /// Index of the graph vertex whose outgoing half-edges were compared.
        vertex: usize,
    },
    /// Exact curved face area replay was unavailable for a retained arc-cell edge.
    UndecidableCellArea {
        /// Index of an edge on the affected face walk.
        edge: usize,
    },
    /// A directed prefix or output fragment failed reconstruction.
    FragmentConstruction {
        /// Index in the original arc slice, including the closing interval of a full turn.
        arc: usize,
        /// Original failure from the circular arc constructor.
        source: CircularArcError,
    },
    /// An arc subdivision or curved cell graph buffer could not be reserved.
    /// Retry the original inputs with more storage.
    StorageUnavailable,
}

impl std::fmt::Display for ExplicitArcArrangementError {
    /// Use the same source indices and diagnostics as the mixed scheduler.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        std::fmt::Display::fmt(&line_arc_error_from_arc_error(*self), f)
    }
}

impl std::error::Error for ExplicitArcArrangementError {
    /// Return the constructor failure for a prefix or retained fragment.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::FragmentConstruction { source, .. } => Some(source),
            _ => None,
        }
    }
}

/// Exact event class for one retained line segment against one explicit arc.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineArcArrangementEventClass {
    /// The retained segment and arc are certified disjoint.
    Disjoint,
    /// The retained point is a double root of the supporting line/circle equation.
    Tangent,
    /// Only one transverse root lies on both finite objects.
    OneTransversePoint,
    /// Both transverse roots lie on the segment and arc.
    Secant,
}

/// Scalar representation counts, including repeated coordinates.
/// An empty scan has length zero and leaves `all_exact_rational` false.
#[derive(Clone, Debug, PartialEq)]
pub struct LineArrangementFacts {
    /// Four coordinates per input line, excluding any input arcs.
    pub endpoint_exact: RealExactSetFacts,
    /// Four coordinates per emitted line or arc fragment.
    pub fragment_exact: RealExactSetFacts,
}

/// Exact parameter and point witness on one input segment.
#[derive(Clone, Debug, PartialEq)]
pub struct LineArrangementBreakpoint {
    /// Input segment index.
    pub segment: usize,
    /// Exact point on the segment.
    pub point: Point2,
    /// Numerator of the retained parameter `dot(point-start, end-start) / |end-start|^2`.
    pub parameter_numerator: Real,
    /// Positive denominator of the retained parameter.
    pub parameter_denominator: Real,
}

/// Exact fragment produced by splitting one retained segment at all events.
#[derive(Clone, Debug, PartialEq)]
pub struct LineArrangementFragment {
    /// Input segment index.
    pub source_segment: usize,
    /// Fragment start witness on the source segment.
    pub start: LineArrangementBreakpoint,
    /// Fragment end witness on the source segment.
    pub end: LineArrangementBreakpoint,
    /// Retained exact line fragment.
    pub segment: LinePathSegment,
}

/// Exact vertex in the retained line arrangement cell graph.
///
/// The first endpoint proved equal supplies the coordinates. The graph
/// stores the representative and its incident edges. Equality decisions
/// are required during construction but their proofs are not stored here.
#[derive(Clone, Debug, PartialEq)]
pub struct LineArrangementCellVertex {
    /// Exact vertex coordinate.
    pub point: Point2,
    /// Outgoing half-edge indices in counterclockwise order from the positive x ray.
    pub outgoing_half_edges: Vec<usize>,
}

/// Exact undirected edge in the retained line arrangement cell graph.
///
/// Multiple source fragments may cover the same geometric open segment after
/// collinear overlap splitting. The graph stores one geometric edge and keeps
/// every contributing fragment index as replay provenance instead of emitting
/// duplicate cell boundaries.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LineArrangementCellEdge {
    /// Start vertex of the first contributing fragment.
    pub start: usize,
    /// End vertex of the first contributing fragment.
    pub end: usize,
    /// Indices in [`LineArrangementReport::fragments`] in discovery order, including reverse traversals.
    pub fragments: Vec<usize>,
}

/// Directed half-edge used for exact line-cell face walks.
///
/// At the destination, follow the clockwise predecessor of the twin
/// in the outgoing angular order. This keeps the face on the left.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LineArrangementHalfEdge {
    /// Undirected cell edge index.
    pub edge: usize,
    /// Origin vertex index.
    pub from: usize,
    /// Destination vertex index.
    pub to: usize,
    /// Opposite half-edge index.
    pub twin: usize,
    /// Successor after linking. At a degree-one vertex this is the twin,
    /// even when the resulting walk contributes no face.
    pub next: Option<usize>,
}

/// Classification for an exact line-cell face walk.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineArrangementCellFaceClass {
    /// A counter-clockwise positive-area bounded face.
    Bounded,
    /// The clockwise exterior walk around a connected component.
    Exterior,
}

/// Nonzero-area face walk in the retained line cell graph.
///
/// The shoelace sum is positive on bounded walks and negative on the
/// exterior walk of a component. A bridge may occur in both directions
/// within a walk. Walks with zero area are omitted. Nested disconnected
/// components keep separate walks without grouping holes or selecting fill.
#[derive(Clone, Debug, PartialEq)]
pub struct LineArrangementCellFace {
    /// Half-edges traversed in order.
    pub half_edges: Vec<usize>,
    /// Exact doubled signed area of the walk.
    pub signed_area_twice: Real,
    /// Whether the walk is bounded or exterior.
    pub class: LineArrangementCellFaceClass,
}

/// Retained exact cell graph induced by arranged line fragments.
///
/// This is the first planar-cell scheduling artifact for line arrangements. It
/// does not decide boolean interiors or fill rules. It gives downstream CAM
/// and PCB stages exact vertices, unique geometric edges, angular half-edge
/// order, and nonzero face walks that can be replayed without sampled
/// coordinates.
#[derive(Clone, Debug, PartialEq)]
pub struct LineArrangementCellGraph {
    /// Exact graph vertices.
    pub vertices: Vec<LineArrangementCellVertex>,
    /// Unique undirected geometric edges.
    pub edges: Vec<LineArrangementCellEdge>,
    /// Directed half-edges, two per unique edge.
    pub half_edges: Vec<LineArrangementHalfEdge>,
    /// Nonzero-area face walks discovered from exact half-edge traversal.
    pub faces: Vec<LineArrangementCellFace>,
}

/// Pairwise arrangement event between two retained line segments.
#[derive(Clone, Debug, PartialEq)]
pub struct LineArrangementEvent {
    /// First input segment index.
    pub first: usize,
    /// Second input segment index.
    pub second: usize,
    /// Certified relation of the two closed segments. A proper crossing
    /// additionally requires a unique supporting-line witness.
    pub class: SegmentIntersection,
    /// Single-point witness for proper crossings and endpoint touches.
    pub point: Option<Point2>,
    /// Positive-length overlap in the direction of the first input,
    /// including when identical segments have opposite traversal.
    pub overlap: Option<LinePathSegment>,
}

/// Pairwise arrangement event between one line segment and one explicit arc.
#[derive(Clone, Debug, PartialEq)]
pub struct LineArcArrangementEvent {
    /// Line segment index.
    pub line: usize,
    /// Explicit arc index.
    pub arc: usize,
    /// Certified line/arc event class.
    pub class: LineArcArrangementEventClass,
    /// Certified intersection points in line construction order.
    pub points: Vec<Point2>,
}

/// Exact breakpoint witness on one explicit arc.
#[derive(Clone, Debug, PartialEq)]
pub struct ExplicitArcArrangementBreakpoint {
    /// Explicit arc index.
    pub arc: usize,
    /// Exact point on the arc sweep.
    pub point: Point2,
}

/// Exact explicit-arc fragment induced by retained arc/arc events.
#[derive(Clone, Debug, PartialEq)]
pub struct ExplicitArcArrangementFragment {
    /// Input explicit arc index.
    pub source_arc: usize,
    /// Fragment start witness on the source arc.
    pub start: ExplicitArcArrangementBreakpoint,
    /// Fragment end witness on the source arc.
    pub end: ExplicitArcArrangementBreakpoint,
    /// Retained exact explicit sub-arc.
    pub arc: ExplicitCircularArc,
}

/// Pairwise retained event between two explicit circular arcs.
#[derive(Clone, Debug, PartialEq)]
pub struct ExplicitArcSetArrangementEvent {
    /// First explicit arc index.
    pub first: usize,
    /// Second explicit arc index.
    pub second: usize,
    /// Certified arrangement class from the retained arc predicate.
    pub class: ExplicitArcArrangementClass,
    /// Raw retained pair report.
    pub report: ExplicitArcArrangementReport,
    /// Certified point witnesses that should split one or both arcs.
    pub points: Vec<Point2>,
}

/// Retained line arrangement schedule and split fragments.
///
/// Each certified contact contributes endpoint or intersection witnesses.
/// Within each source, cross multiplication orders the projection ratios
/// without dividing the exact coordinates. An unresolved pair or failed
/// fragment or graph construction returns an error before publication.
#[derive(Clone, Debug, PartialEq)]
pub struct LineArrangementReport {
    /// Retained input segments.
    pub segments: Vec<LinePathSegment>,
    /// One event per unordered pair in lexicographic index order, including disjoint pairs.
    pub events: Vec<LineArrangementEvent>,
    /// Sorted breakpoints for every source segment in its directed parameter order.
    pub breakpoints: Vec<Vec<LineArrangementBreakpoint>>,
    /// Positive-length split fragments. Point fragments are intentionally omitted.
    pub fragments: Vec<LineArrangementFragment>,
    /// Exact retained cell graph induced by split line fragments.
    pub cell_graph: LineArrangementCellGraph,
    /// Cached exact facts for the retained arrangement schedule.
    pub facts: LineArrangementFacts,
}

/// Pair events, exact fragments and the cell graph of all retained lines and arcs.
/// General line/circle roots are clipped to both finite sources. Same-family
/// crossings and overlap boundaries split the same breakpoint tables as
/// mixed contacts. Full circles close the ordered sub-arcs at the authored seam.
#[derive(Clone, Debug, PartialEq)]
pub struct LineArcArrangementReport {
    /// Retained input line segments.
    pub lines: Vec<LinePathSegment>,
    /// Retained input explicit arcs.
    pub arcs: Vec<ExplicitCircularArc>,
    /// One event for each unordered pair of line indices, in input order.
    pub line_pair_events: Vec<LineArrangementEvent>,
    /// One event for each unordered pair of arc indices, in input order.
    pub arc_pair_events: Vec<ExplicitArcSetArrangementEvent>,
    /// Line/arc contacts in line-major, then arc-major order.
    pub events: Vec<LineArcArrangementEvent>,
    /// Sorted line breakpoints in directed order, including endpoints and all incident pair witnesses.
    pub line_breakpoints: Vec<Vec<LineArrangementBreakpoint>>,
    /// Sorted arc breakpoints in sweep order, including endpoints and all incident pair witnesses.
    pub arc_breakpoints: Vec<Vec<ExplicitArcArrangementBreakpoint>>,
    /// Positive-length line fragments between successive input and event witnesses.
    pub line_fragments: Vec<LineArrangementFragment>,
    /// Positive-length explicit-arc fragments between successive input and event witnesses.
    pub arc_fragments: Vec<ExplicitArcArrangementFragment>,
    /// Exact retained mixed line/arc cell graph induced by split fragments.
    pub cell_graph: CurveArrangementCellGraph,
    /// Scalar inventory of input line endpoints and all emitted line and arc fragment endpoints.
    pub facts: LineArrangementFacts,
}

/// Retained explicit-arc arrangement schedule, split fragments, and cells.
///
/// This is the arc-only companion to [`LineArrangementReport`]. It promotes
/// retained arc/arc predicate reports into exact breakpoints and sub-arcs
/// then feeds the positive-length sub-arcs into the retained curve-cell
/// scheduler. Different-circle tangent/secant events contribute exact point
/// witnesses from the retained radical-axis/tangent construction. Same-circle
/// positive overlaps contribute the endpoints that delimit the shared sweep.
/// Non-full arcs order visits by endpoint identity and directed prefix
/// containment. Full circles use the retained start point as a branch
/// cut and sort by directed half-turn and cross-product predicates.
/// The cell graph orders outgoing branches and requires a signed area
/// decision for every nontrivial walk. Zero-area walks add no face.
/// Loop containment can still be uncertain after the areas are known.
#[derive(Clone, Debug, PartialEq)]
pub struct ExplicitArcSetArrangementReport {
    /// Retained input explicit arcs.
    pub arcs: Vec<ExplicitCircularArc>,
    /// One certified event for each unordered arc pair.
    pub events: Vec<ExplicitArcSetArrangementEvent>,
    /// Sorted breakpoints for every source arc.
    pub breakpoints: Vec<Vec<ExplicitArcArrangementBreakpoint>>,
    /// Positive-length explicit sub-arcs. Point fragments are intentionally omitted.
    pub fragments: Vec<ExplicitArcArrangementFragment>,
    /// Exact retained curve cell graph induced by split explicit-arc fragments.
    pub cell_graph: CurveArrangementCellGraph,
    /// Exact-set facts across all emitted fragment endpoints.
    pub fragment_exact: RealExactSetFacts,
}

/// Arrange a retained set of line segments into exact pair events and fragments.
///
/// An empty input produces an empty graph. Each segment needs a certified
/// positive squared length for its projection ratios. Proper crossings use
/// the exact construction from `hyperlimit`. Touches and overlap ends reuse
/// source endpoints. Both policies require certified decisions.
///
/// # Errors
///
/// A proved zero length, failed incidence or unresolved pair, ordering,
/// equality or area decision stops the arrangement. A line-pair classification
/// or determinant refusal retains the kernel request. A failed scalar operation
/// or missing witness has its own diagnostic. Overlap and fragment bounds
/// failures retain the source indices and constructor error. A refused reservation
/// for sources, events, splits or graph lists returns
/// [`LineArrangementError::StorageUnavailable`] without a partial report.
/// This does not bound total memory or cover stable sort scratch, scalar
/// clones or allocations internal to predicate evaluation.
pub fn arrange_line_segments(
    segments: &[LinePathSegment],
    policy: PredicatePolicy,
) -> Result<LineArrangementReport, LineArrangementError> {
    let policy = policy.certified_only();
    for (index, segment) in segments.iter().enumerate() {
        if segment.facts().known_degenerate == Some(true) {
            return Err(LineArrangementError::DegenerateSegment { segment: index });
        }
        if matches!(
            compare_reals(&segment.length_squared(), &Real::zero(), policy).value(),
            Some(Ordering::Equal)
        ) {
            return Err(LineArrangementError::DegenerateSegment { segment: index });
        }
    }

    let mut breakpoints = seed_endpoint_breakpoints(segments, policy)?;
    let events = line_pair_events(segments, &mut breakpoints, policy)?;

    sort_and_dedup_breakpoints(&mut breakpoints, policy)?;
    let fragments = build_fragments(&breakpoints, policy)?;
    let cell_graph = build_line_cell_graph(&fragments, policy)?;
    let endpoint_refs = segments.iter().flat_map(line_coordinates);
    let fragment_refs = fragments
        .iter()
        .flat_map(|fragment| line_coordinates(&fragment.segment));
    let facts = LineArrangementFacts {
        endpoint_exact: Real::exact_set_facts(endpoint_refs),
        fragment_exact: Real::exact_set_facts(fragment_refs),
    };
    Ok(LineArrangementReport {
        segments: retain_sources(segments).map_err(line_error_from_curve_cell_error)?,
        events,
        breakpoints,
        fragments,
        cell_graph,
        facts,
    })
}

/// Arrange arbitrary directed line segments and explicit circular arcs in one graph.
///
/// Certified event witnesses are replayed on both source families. Line
/// fragments use exact segment parameters; arc fragments use the same exact
/// sweep-order predicates as [`arrange_explicit_arcs`], including retained
/// branch-cut ordering for full circles. A failed pair decision returns both
/// input indices in the corresponding arrangement error. Construction
/// errors retain the source index or overlap pair and the constructor's
/// diagnostic. An unavailable area integral or unresolved area sign returns
/// [`LineArrangementError::UndecidableCellArea`].
/// Refused reservations for either family's splits, pair events,
/// retained sources or the curved graph return
/// [`LineArrangementError::StorageUnavailable`]. The same limitations
/// on internal allocations apply as in [`arrange_line_segments`].
pub fn arrange_line_segments_with_explicit_arcs(
    lines: &[LinePathSegment],
    arcs: &[ExplicitCircularArc],
    policy: PredicatePolicy,
) -> Result<LineArcArrangementReport, LineArrangementError> {
    let policy = policy.certified_only();
    for (index, line) in lines.iter().enumerate() {
        if line.facts().known_degenerate == Some(true) {
            return Err(LineArrangementError::DegenerateSegment { segment: index });
        }
        if matches!(
            compare_reals(&line.length_squared(), &Real::zero(), policy).value(),
            Some(Ordering::Equal)
        ) {
            return Err(LineArrangementError::DegenerateSegment { segment: index });
        }
    }

    let mut line_breakpoints = seed_endpoint_breakpoints(lines, policy)?;
    let mut arc_breakpoints =
        seed_arc_endpoint_breakpoints(arcs, policy).map_err(line_arc_error_from_arc_error)?;
    let line_pair_events = line_pair_events(lines, &mut line_breakpoints, policy)?;
    let arc_pair_events = arc_pair_events(arcs, &mut arc_breakpoints, policy)
        .map_err(line_arc_error_from_arc_error)?;
    let mut events = Vec::new();
    for (line_index, line) in lines.iter().enumerate() {
        for (arc_index, arc) in arcs.iter().enumerate() {
            let event = classify_line_arc_arrangement_event(
                line_index,
                line,
                arc_index,
                arc,
                &mut line_breakpoints,
                &mut arc_breakpoints,
                policy,
            )?;
            push_arrangement_entry(&mut events, event).map_err(line_error_from_curve_cell_error)?;
        }
    }

    sort_and_dedup_breakpoints(&mut line_breakpoints, policy)?;
    sort_and_dedup_arc_breakpoints(&mut arc_breakpoints, arcs, policy)
        .map_err(line_arc_error_from_arc_error)?;
    let line_fragments = build_fragments(&line_breakpoints, policy)?;
    let arc_fragments = build_arc_fragments(arcs, &arc_breakpoints, policy)
        .map_err(line_arc_error_from_arc_error)?;
    let cell_graph = build_line_arc_cell_graph(&line_fragments, &arc_fragments, policy)
        .map_err(line_error_from_curve_cell_error)?;
    let endpoint_refs = lines.iter().flat_map(line_coordinates);
    let fragment_refs = line_fragments
        .iter()
        .flat_map(|fragment| line_coordinates(&fragment.segment));
    let fragment_refs = fragment_refs.chain(arc_fragments.iter().flat_map(|fragment| {
        [
            &fragment.arc.start().x,
            &fragment.arc.start().y,
            &fragment.arc.end().x,
            &fragment.arc.end().y,
        ]
    }));
    let facts = LineArrangementFacts {
        endpoint_exact: Real::exact_set_facts(endpoint_refs),
        fragment_exact: Real::exact_set_facts(fragment_refs),
    };
    Ok(LineArcArrangementReport {
        lines: retain_sources(lines).map_err(line_error_from_curve_cell_error)?,
        arcs: retain_sources(arcs).map_err(line_error_from_curve_cell_error)?,
        line_pair_events,
        arc_pair_events,
        events,
        line_breakpoints,
        arc_breakpoints,
        line_fragments,
        arc_fragments,
        cell_graph,
        facts,
    })
}

/// Arrange retained explicit circular arcs into pair events and sub-arc fragments.
///
/// Full-circle arcs use the retained coincident start/end point as a branch
/// cut. Non-full arcs keep their authored direction and all arcs are split
/// only at exact witnesses certified by existing arc/arc predicates.
/// A prefix or fragment construction failure identifies the input arc
/// and retains its constructor error. An unavailable integral or unresolved
/// area sign returns [`ExplicitArcArrangementError::UndecidableCellArea`].
/// A failed subdivision or graph reservation returns
/// [`ExplicitArcArrangementError::StorageUnavailable`] without
/// publishing a subset of the arcs. Predicate internals and scalar
/// allocations have separate resource contracts.
pub fn arrange_explicit_arcs(
    arcs: &[ExplicitCircularArc],
    policy: PredicatePolicy,
) -> Result<ExplicitArcSetArrangementReport, ExplicitArcArrangementError> {
    let policy = policy.certified_only();
    let mut breakpoints = seed_arc_endpoint_breakpoints(arcs, policy)?;
    let events = arc_pair_events(arcs, &mut breakpoints, policy)?;

    sort_and_dedup_arc_breakpoints(&mut breakpoints, arcs, policy)?;
    let fragments = build_arc_fragments(arcs, &breakpoints, policy)?;
    let cell_graph = build_explicit_arc_cell_graph(&fragments, policy)
        .map_err(arc_error_from_curve_cell_error)?;
    let fragment_refs = fragments.iter().flat_map(|fragment| {
        [
            &fragment.arc.start().x,
            &fragment.arc.start().y,
            &fragment.arc.end().x,
            &fragment.arc.end().y,
        ]
    });
    let fragment_exact = Real::exact_set_facts(fragment_refs);
    Ok(ExplicitArcSetArrangementReport {
        arcs: retain_sources(arcs).map_err(arc_error_from_curve_cell_error)?,
        events,
        breakpoints,
        fragments,
        cell_graph,
        fragment_exact,
    })
}

/// Borrow both endpoint pairs for the scalar scan in source traversal order.
pub(crate) fn line_coordinates(segment: &LinePathSegment) -> [&Real; 4] {
    [
        &segment.start().x,
        &segment.start().y,
        &segment.end().x,
        &segment.end().y,
    ]
}

/// Visit unordered line pairs in lexicographic source order. Grow the event
/// list as each pair decides so an early failure needs no later pair storage.
fn line_pair_events(
    segments: &[LinePathSegment],
    breakpoints: &mut [Vec<LineArrangementBreakpoint>],
    policy: PredicatePolicy,
) -> Result<Vec<LineArrangementEvent>, LineArrangementError> {
    let mut events = Vec::new();
    for first in 0..segments.len() {
        for second in first + 1..segments.len() {
            let event =
                classify_line_arrangement_event(first, second, segments, breakpoints, policy)?;
            push_arrangement_entry(&mut events, event).map_err(line_error_from_curve_cell_error)?;
        }
    }
    Ok(events)
}

/// Visit unordered arc pairs in lexicographic source order, retaining their contact and overlap witnesses.
fn arc_pair_events(
    arcs: &[ExplicitCircularArc],
    breakpoints: &mut [Vec<ExplicitArcArrangementBreakpoint>],
    policy: PredicatePolicy,
) -> Result<Vec<ExplicitArcSetArrangementEvent>, ExplicitArcArrangementError> {
    let mut events = Vec::new();
    for first in 0..arcs.len() {
        for second in first + 1..arcs.len() {
            let event =
                classify_explicit_arc_arrangement_event(first, second, arcs, breakpoints, policy)?;
            if event.class == ExplicitArcArrangementClass::Unknown {
                return Err(ExplicitArcArrangementError::UndecidableArcPair { first, second });
            }
            push_arrangement_entry(&mut events, event).map_err(arc_error_from_curve_cell_error)?;
        }
    }
    Ok(events)
}

/// Replay one circular pair and insert its isolated intersections or common-interval endpoints into the participating sweeps.
fn classify_explicit_arc_arrangement_event(
    first: usize,
    second: usize,
    arcs: &[ExplicitCircularArc],
    breakpoints: &mut [Vec<ExplicitArcArrangementBreakpoint>],
    policy: PredicatePolicy,
) -> Result<ExplicitArcSetArrangementEvent, ExplicitArcArrangementError> {
    let report = arcs[first].arrange_with(&arcs[second], policy);
    let mut points = Vec::new();
    match report.class {
        ExplicitArcArrangementClass::DifferentCircleOnePoint
        | ExplicitArcArrangementClass::DifferentCircleTwoPoints => {
            if let Some(intersection) = &report.intersection
                && matches!(
                    intersection.class,
                    ExplicitArcIntersectionClass::OnePoint
                        | ExplicitArcIntersectionClass::TwoPoints
                )
            {
                for point in &intersection.points {
                    push_unique_arc_point(&mut points, point.clone(), policy)?;
                    add_arc_breakpoint(breakpoints, first, &arcs[first], point.clone(), policy)?;
                    add_arc_breakpoint(breakpoints, second, &arcs[second], point.clone(), policy)?;
                }
            }
        }
        ExplicitArcArrangementClass::SameCircleEndpointTouch
        | ExplicitArcArrangementClass::SameCircleOverlap
        | ExplicitArcArrangementClass::SameCircleFirstCoversSecond
        | ExplicitArcArrangementClass::SameCircleSecondCoversFirst
        | ExplicitArcArrangementClass::SameCircleEqual => {
            let overlap_points = same_circle_overlap_breakpoints(arcs, first, second, policy)?;
            for point in overlap_points {
                push_unique_arc_point(&mut points, point.clone(), policy)?;
                if point_on_arc_bool_for_arrangement(first, &arcs[first], &point, policy)? {
                    add_arc_breakpoint(breakpoints, first, &arcs[first], point.clone(), policy)?;
                }
                if point_on_arc_bool_for_arrangement(second, &arcs[second], &point, policy)? {
                    add_arc_breakpoint(breakpoints, second, &arcs[second], point, policy)?;
                }
            }
        }
        ExplicitArcArrangementClass::SameCircleDisjoint
        | ExplicitArcArrangementClass::DifferentCircleDisjoint
        | ExplicitArcArrangementClass::DifferentCircleOutsideArcSweeps
        | ExplicitArcArrangementClass::Unknown => {}
    }
    Ok(ExplicitArcSetArrangementEvent {
        first,
        second,
        class: report.class,
        report,
        points,
    })
}

/// Preserve support contact multiplicity while inserting each finite witness into both source charts.
fn classify_line_arc_arrangement_event(
    line_index: usize,
    line: &LinePathSegment,
    arc_index: usize,
    arc: &ExplicitCircularArc,
    line_breakpoints: &mut [Vec<LineArrangementBreakpoint>],
    arc_breakpoints: &mut [Vec<ExplicitArcArrangementBreakpoint>],
    policy: PredicatePolicy,
) -> Result<LineArcArrangementEvent, LineArrangementError> {
    let report = arc.intersect_segment(line, policy);
    let class = match report.class {
        LineExplicitArcIntersectionClass::Disjoint => LineArcArrangementEventClass::Disjoint,
        LineExplicitArcIntersectionClass::Tangent => LineArcArrangementEventClass::Tangent,
        LineExplicitArcIntersectionClass::OneTransversePoint => {
            LineArcArrangementEventClass::OneTransversePoint
        }
        LineExplicitArcIntersectionClass::Secant => LineArcArrangementEventClass::Secant,
        LineExplicitArcIntersectionClass::Unknown => {
            return Err(LineArrangementError::UndecidableLineArc {
                line: line_index,
                arc: arc_index,
            });
        }
        LineExplicitArcIntersectionClass::PointOnArc => {
            return Err(LineArrangementError::DegenerateSegment {
                segment: line_index,
            });
        }
    };
    for point in &report.points {
        add_breakpoint(line_breakpoints, line_index, line, point.clone(), policy)?;
        add_arc_breakpoint(arc_breakpoints, arc_index, arc, point.clone(), policy)
            .map_err(line_arc_error_from_arc_error)?;
    }
    Ok(LineArcArrangementEvent {
        line: line_index,
        arc: arc_index,
        class,
        points: report.points,
    })
}

/// Translate a circular splitting failure into the mixed report’s error domain with its source indices.
fn line_arc_error_from_arc_error(error: ExplicitArcArrangementError) -> LineArrangementError {
    match error {
        ExplicitArcArrangementError::UndecidableArcPair { first, second } => {
            LineArrangementError::UndecidableArcPair { first, second }
        }
        ExplicitArcArrangementError::UncertifiedArc { arc } => {
            LineArrangementError::UncertifiedArc { arc }
        }
        ExplicitArcArrangementError::UndecidableArcIncidence { arc } => {
            LineArrangementError::UndecidableArcIncidence { arc }
        }
        ExplicitArcArrangementError::SplitPointOffArc { arc } => {
            LineArrangementError::SplitPointOffArc { arc }
        }
        ExplicitArcArrangementError::UndecidableArcOrder { arc } => {
            LineArrangementError::UndecidableArcOrder { arc }
        }
        ExplicitArcArrangementError::UndecidablePointEquality => {
            LineArrangementError::UndecidablePointEquality
        }
        ExplicitArcArrangementError::UndecidableCellOrder { vertex } => {
            LineArrangementError::UndecidableCellOrder { vertex }
        }
        ExplicitArcArrangementError::UndecidableCellArea { edge } => {
            LineArrangementError::UndecidableCellArea { edge }
        }
        ExplicitArcArrangementError::StorageUnavailable => LineArrangementError::StorageUnavailable,
        ExplicitArcArrangementError::FragmentConstruction { arc, source } => {
            LineArrangementError::ArcFragmentConstruction { arc, source }
        }
    }
}

/// Preserve the failed graph entity or shared buffer refusal for line and line/arc schedules.
/// Keep storage refusal distinct from an undecided predicate.
fn line_error_from_curve_cell_error(error: CurveArrangementCellError) -> LineArrangementError {
    match error {
        CurveArrangementCellError::UndecidablePointEquality => {
            LineArrangementError::UndecidablePointEquality
        }
        CurveArrangementCellError::UndecidableCellOrder { vertex } => {
            LineArrangementError::UndecidableCellOrder { vertex }
        }
        CurveArrangementCellError::UndecidableCellArea { edge } => {
            LineArrangementError::UndecidableCellArea { edge }
        }
        CurveArrangementCellError::StorageUnavailable => LineArrangementError::StorageUnavailable,
    }
}

/// Preserve the cell builder’s failed graph entity in the arc-only result.
/// Keep storage refusal distinct from an undecided predicate.
fn arc_error_from_curve_cell_error(
    error: CurveArrangementCellError,
) -> ExplicitArcArrangementError {
    match error {
        CurveArrangementCellError::UndecidablePointEquality => {
            ExplicitArcArrangementError::UndecidablePointEquality
        }
        CurveArrangementCellError::UndecidableCellOrder { vertex } => {
            ExplicitArcArrangementError::UndecidableCellOrder { vertex }
        }
        CurveArrangementCellError::UndecidableCellArea { edge } => {
            ExplicitArcArrangementError::UndecidableCellArea { edge }
        }
        CurveArrangementCellError::StorageUnavailable => {
            ExplicitArcArrangementError::StorageUnavailable
        }
    }
}

/// Require a classification under the caller's certified-only policy.
/// Keep unresolved decisions out of the event list and preserve the first
/// refinement request. Only proper crossings construct a new point.
/// Touches and overlaps reuse shared endpoints.
fn classify_line_arrangement_event(
    first: usize,
    second: usize,
    segments: &[LinePathSegment],
    breakpoints: &mut [Vec<LineArrangementBreakpoint>],
    policy: PredicatePolicy,
) -> Result<LineArrangementEvent, LineArrangementError> {
    let a = &segments[first];
    let b = &segments[second];
    let undecided = |needed, stage| LineArrangementError::UndecidableLinePair {
        first,
        second,
        refinement: PredicateRefinement { needed, stage },
    };
    let intersection = match classify_segment_intersection_with_facts(
        a.start(),
        a.end(),
        b.start(),
        b.end(),
        a.facts().segment,
        b.facts().segment,
        policy,
    ) {
        PredicateOutcome::Decided { value, .. } => value,
        PredicateOutcome::Unknown { needed, stage } => return Err(undecided(needed, stage)),
    };
    let missing = LineArrangementError::MissingLineWitness {
        first,
        second,
        intersection,
    };
    let (point, overlap) = match intersection {
        SegmentIntersection::Disjoint => (None, None),
        SegmentIntersection::Proper => {
            let outcome =
                intersect_supporting_lines2(a.start(), a.end(), b.start(), b.end(), policy)
                    .map_err(|source| LineArrangementError::LineIntersectionScalar {
                        first,
                        second,
                        source,
                    })?;
            let point = match outcome {
                PredicateOutcome::Decided { value, .. } => value.ok_or(missing)?,
                PredicateOutcome::Unknown { needed, stage } => {
                    return Err(undecided(needed, stage));
                }
            };
            add_breakpoint(breakpoints, first, a, point.clone(), policy)?;
            add_breakpoint(breakpoints, second, b, point.clone(), policy)?;
            (Some(point), None)
        }
        SegmentIntersection::EndpointTouch => {
            let point = collect_shared_points(segments, first, second, policy)?
                .into_iter()
                .next()
                .ok_or(missing)?;
            add_breakpoint(breakpoints, first, a, point.clone(), policy)?;
            add_breakpoint(breakpoints, second, b, point.clone(), policy)?;
            (Some(point), None)
        }
        SegmentIntersection::CollinearOverlap | SegmentIntersection::Identical => {
            let shared_points = collect_shared_points(segments, first, second, policy)?;
            let (start, end) =
                overlap_endpoints(shared_points, first, a, policy)?.ok_or(missing)?;
            add_breakpoint(breakpoints, first, a, start.clone(), policy)?;
            add_breakpoint(breakpoints, first, a, end.clone(), policy)?;
            add_breakpoint(breakpoints, second, b, start.clone(), policy)?;
            add_breakpoint(breakpoints, second, b, end.clone(), policy)?;
            let overlap = LinePathSegment::new(start, end, policy).map_err(|source| {
                LineArrangementError::OverlapConstruction {
                    first,
                    second,
                    source,
                }
            })?;
            (None, Some(overlap))
        }
    };
    Ok(LineArrangementEvent {
        first,
        second,
        class: intersection,
        point,
        overlap,
    })
}

/// Reserve one row per input. Check endpoint certification before
/// reserving both visits, including the repeated seam of a full turn.
fn seed_arc_endpoint_breakpoints(
    arcs: &[ExplicitCircularArc],
    policy: PredicatePolicy,
) -> Result<Vec<Vec<ExplicitArcArrangementBreakpoint>>, ExplicitArcArrangementError> {
    let mut rows = arrangement_buffer(arcs.len()).map_err(arc_error_from_curve_cell_error)?;
    for (index, arc) in arcs.iter().enumerate() {
        if !arc.facts().has_certified_endpoints() {
            return Err(ExplicitArcArrangementError::UncertifiedArc { arc: index });
        }
        let mut points = arrangement_buffer(2).map_err(arc_error_from_curve_cell_error)?;
        points.push(make_arc_breakpoint(
            index,
            arc,
            arc.start().clone(),
            policy,
        )?);
        points.push(make_arc_breakpoint(index, arc, arc.end().clone(), policy)?);
        rows.push(points);
    }
    Ok(rows)
}

/// Append a candidate only after replay on the selected input sweep.
fn add_arc_breakpoint(
    breakpoints: &mut [Vec<ExplicitArcArrangementBreakpoint>],
    arc_index: usize,
    arc: &ExplicitCircularArc,
    point: Point2,
    policy: PredicatePolicy,
) -> Result<(), ExplicitArcArrangementError> {
    let cut = make_arc_breakpoint(arc_index, arc, point, policy)?;
    push_arrangement_entry(&mut breakpoints[arc_index], cut)
        .map_err(arc_error_from_curve_cell_error)
}

/// Check membership on the closed arc and retain the originating input index.
fn make_arc_breakpoint(
    arc_index: usize,
    arc: &ExplicitCircularArc,
    point: Point2,
    policy: PredicatePolicy,
) -> Result<ExplicitArcArrangementBreakpoint, ExplicitArcArrangementError> {
    if !point_on_arc_bool_for_arrangement(arc_index, arc, &point, policy)? {
        return Err(ExplicitArcArrangementError::SplitPointOffArc { arc: arc_index });
    }
    Ok(ExplicitArcArrangementBreakpoint {
        arc: arc_index,
        point,
    })
}

/// Collect the distinct endpoints of either sweep that also belong to the other, in operand traversal order.
fn same_circle_overlap_breakpoints(
    arcs: &[ExplicitCircularArc],
    first: usize,
    second: usize,
    policy: PredicatePolicy,
) -> Result<Vec<Point2>, ExplicitArcArrangementError> {
    let mut points = Vec::new();
    for (source, target) in [(first, second), (second, first)] {
        for point in [arcs[source].start(), arcs[source].end()] {
            if point_on_arc_bool_for_arrangement(target, &arcs[target], point, policy)? {
                push_unique_arc_point(&mut points, point.clone(), policy)?;
            }
        }
    }
    Ok(points)
}

/// Build a sweep-ordered list for each source, consuming coincident visits once.
fn sort_and_dedup_arc_breakpoints(
    breakpoints: &mut [Vec<ExplicitArcArrangementBreakpoint>],
    arcs: &[ExplicitCircularArc],
    policy: PredicatePolicy,
) -> Result<(), ExplicitArcArrangementError> {
    for (arc_index, points) in breakpoints.iter_mut().enumerate() {
        let mut sorted = Vec::new();
        for point in std::mem::take(points) {
            insert_sorted_arc_breakpoint(&mut sorted, point, &arcs[arc_index], policy)?;
        }
        *points = sorted;
    }
    Ok(())
}

/// Find the first later visit on the same arc, or keep the existing equal visit.
fn insert_sorted_arc_breakpoint(
    sorted: &mut Vec<ExplicitArcArrangementBreakpoint>,
    point: ExplicitArcArrangementBreakpoint,
    arc: &ExplicitCircularArc,
    policy: PredicatePolicy,
) -> Result<(), ExplicitArcArrangementError> {
    for index in 0..sorted.len() {
        match compare_arc_breakpoints(&point, &sorted[index], arc, policy)? {
            Ordering::Less => {
                sorted
                    .try_reserve(1)
                    .map_err(|_| ExplicitArcArrangementError::StorageUnavailable)?;
                sorted.insert(index, point);
                return Ok(());
            }
            Ordering::Equal => return Ok(()),
            Ordering::Greater => {}
        }
    }
    push_arrangement_entry(sorted, point).map_err(arc_error_from_curve_cell_error)
}

/// Compare two certified visits using endpoint order, a directed prefix arc or the full-turn seam.
fn compare_arc_breakpoints(
    left: &ExplicitArcArrangementBreakpoint,
    right: &ExplicitArcArrangementBreakpoint,
    arc: &ExplicitCircularArc,
    policy: PredicatePolicy,
) -> Result<Ordering, ExplicitArcArrangementError> {
    match point2_equal(&left.point, &right.point, policy).value() {
        Some(true) => return Ok(Ordering::Equal),
        Some(false) => {}
        None => return Err(ExplicitArcArrangementError::UndecidablePointEquality),
    }
    if arc.facts().known_full_circle {
        return compare_full_circle_breakpoints(left, right, arc, policy);
    }
    if point2_equal(&left.point, arc.start(), policy).value() == Some(true)
        || point2_equal(&right.point, arc.end(), policy).value() == Some(true)
    {
        return Ok(Ordering::Less);
    }
    if point2_equal(&right.point, arc.start(), policy).value() == Some(true)
        || point2_equal(&left.point, arc.end(), policy).value() == Some(true)
    {
        return Ok(Ordering::Greater);
    }
    let prefix = ExplicitCircularArc::new(
        arc.center().clone(),
        arc.radius().clone(),
        arc.start().clone(),
        right.point.clone(),
        arc.direction(),
        policy,
    )
    .map_err(|source| ExplicitArcArrangementError::FragmentConstruction {
        arc: right.arc,
        source,
    })?;
    match prefix.classify_point(&left.point, policy) {
        ExplicitArcPointClassification::OnArc => Ok(Ordering::Less),
        ExplicitArcPointClassification::OnCircleOutsideSweep => Ok(Ordering::Greater),
        ExplicitArcPointClassification::OffCircle => {
            Err(ExplicitArcArrangementError::SplitPointOffArc { arc: left.arc })
        }
        ExplicitArcPointClassification::Unknown => {
            Err(ExplicitArcArrangementError::UndecidableArcOrder { arc: left.arc })
        }
    }
}

/// Place the seam first and compare the remaining radial vectors by directed half-turn and cross sign.
fn compare_full_circle_breakpoints(
    left: &ExplicitArcArrangementBreakpoint,
    right: &ExplicitArcArrangementBreakpoint,
    arc: &ExplicitCircularArc,
    policy: PredicatePolicy,
) -> Result<Ordering, ExplicitArcArrangementError> {
    // Full-circle ordering uses the retained start radial as a branch cut.
    // Points are first partitioned by exact directed half-turn, then ordered
    // inside a half-turn by an exact cross-product sign. This is the same
    // predicate-only discipline Yap advocates for EGC and mirrors the
    // circular-arc traits in CGAL: no angle sampling or tolerance sort is used.
    if point2_equal(&left.point, arc.start(), policy).value() == Some(true) {
        return Ok(Ordering::Less);
    }
    if point2_equal(&right.point, arc.start(), policy).value() == Some(true) {
        return Ok(Ordering::Greater);
    }
    let left_half = full_circle_half_turn_rank(arc, left, policy)?;
    let right_half = full_circle_half_turn_rank(arc, right, policy)?;
    match left_half.cmp(&right_half) {
        Ordering::Less | Ordering::Greater => return Ok(left_half.cmp(&right_half)),
        Ordering::Equal => {}
    }
    let left_radial = radial_vector(arc.center(), &left.point);
    let right_radial = radial_vector(arc.center(), &right.point);
    match compare_reals(
        &directed_cross(&left_radial, &right_radial, arc.direction()),
        &Real::zero(),
        policy,
    )
    .value()
    {
        Some(Ordering::Greater) => Ok(Ordering::Less),
        Some(Ordering::Less) => Ok(Ordering::Greater),
        Some(Ordering::Equal) | None => {
            Err(ExplicitArcArrangementError::UndecidableArcOrder { arc: left.arc })
        }
    }
}

/// Use the seam radius as the polar axis. The forward half-turn includes its antipode.
fn full_circle_half_turn_rank(
    arc: &ExplicitCircularArc,
    cut: &ExplicitArcArrangementBreakpoint,
    policy: PredicatePolicy,
) -> Result<u8, ExplicitArcArrangementError> {
    let branch = radial_vector(arc.center(), arc.start());
    let radial = radial_vector(arc.center(), &cut.point);
    let y = directed_cross(&branch, &radial, arc.direction());
    match compare_reals(&y, &Real::zero(), policy).value() {
        Some(Ordering::Greater) => Ok(0),
        Some(Ordering::Less) => Ok(1),
        Some(Ordering::Equal) => {
            let x = dot(&branch, &radial);
            match compare_reals(&x, &Real::zero(), policy).value() {
                Some(Ordering::Less) => Ok(0),
                Some(Ordering::Greater) => Ok(0),
                Some(Ordering::Equal) | None => {
                    Err(ExplicitArcArrangementError::UndecidableArcOrder { arc: cut.arc })
                }
            }
        }
        None => Err(ExplicitArcArrangementError::UndecidableArcOrder { arc: cut.arc }),
    }
}

/// Reserve one fragment per adjacent pair and one more for each
/// full turn, including an unsplit circle with a single seam visit.
/// Retain the authored traversal through the closing interval.
fn build_arc_fragments(
    arcs: &[ExplicitCircularArc],
    breakpoints: &[Vec<ExplicitArcArrangementBreakpoint>],
    policy: PredicatePolicy,
) -> Result<Vec<ExplicitArcArrangementFragment>, ExplicitArcArrangementError> {
    let count = breakpoints
        .iter()
        .try_fold(0usize, |total, points| {
            let closed = points
                .first()
                .is_some_and(|first| arcs[first.arc].facts().known_full_circle);
            total.checked_add(if closed {
                points.len()
            } else {
                points.windows(2).len()
            })
        })
        .ok_or(ExplicitArcArrangementError::StorageUnavailable)?;
    let mut fragments = arrangement_buffer(count).map_err(arc_error_from_curve_cell_error)?;
    for points in breakpoints {
        if points.len() == 1 && arcs[points[0].arc].facts().known_full_circle {
            let source = &arcs[points[0].arc];
            fragments.push(ExplicitArcArrangementFragment {
                source_arc: points[0].arc,
                start: points[0].clone(),
                end: points[0].clone(),
                arc: source.clone(),
            });
            continue;
        }
        for window in points.windows(2) {
            if point2_equal(&window[0].point, &window[1].point, policy).value() == Some(true) {
                continue;
            }
            let source = &arcs[window[0].arc];
            let fragment = ExplicitCircularArc::new(
                source.center().clone(),
                source.radius().clone(),
                window[0].point.clone(),
                window[1].point.clone(),
                source.direction(),
                policy,
            )
            .map_err(|source| ExplicitArcArrangementError::FragmentConstruction {
                arc: window[0].arc,
                source,
            })?;
            fragments.push(ExplicitArcArrangementFragment {
                source_arc: window[0].arc,
                start: window[0].clone(),
                end: window[1].clone(),
                arc: fragment,
            });
        }
        if points.len() > 1 && arcs[points[0].arc].facts().known_full_circle {
            let first = points.first().expect("len checked");
            let last = points.last().expect("len checked");
            let source = &arcs[first.arc];
            let fragment = ExplicitCircularArc::new(
                source.center().clone(),
                source.radius().clone(),
                last.point.clone(),
                first.point.clone(),
                source.direction(),
                policy,
            )
            .map_err(|source| ExplicitArcArrangementError::FragmentConstruction {
                arc: first.arc,
                source,
            })?;
            fragments.push(ExplicitArcArrangementFragment {
                source_arc: first.arc,
                start: last.clone(),
                end: first.clone(),
                arc: fragment,
            });
        }
    }
    Ok(fragments)
}

/// Test closed sweep membership and attribute undecided incidence to the input arc.
fn point_on_arc_bool_for_arrangement(
    arc_index: usize,
    arc: &ExplicitCircularArc,
    point: &Point2,
    policy: PredicatePolicy,
) -> Result<bool, ExplicitArcArrangementError> {
    match arc.classify_point(point, policy) {
        ExplicitArcPointClassification::OnArc => Ok(true),
        ExplicitArcPointClassification::OnCircleOutsideSweep
        | ExplicitArcPointClassification::OffCircle => Ok(false),
        ExplicitArcPointClassification::Unknown => {
            Err(ExplicitArcArrangementError::UndecidableArcIncidence { arc: arc_index })
        }
    }
}

/// Keep the first point of each proved equality class, returning an error on unresolved identity.
fn push_unique_arc_point(
    points: &mut Vec<Point2>,
    point: Point2,
    policy: PredicatePolicy,
) -> Result<(), ExplicitArcArrangementError> {
    for existing in points.iter() {
        match point2_equal(existing, &point, policy).value() {
            Some(true) => return Ok(()),
            Some(false) => {}
            None => return Err(ExplicitArcArrangementError::UndecidablePointEquality),
        }
    }
    push_arrangement_entry(points, point).map_err(arc_error_from_curve_cell_error)
}

/// Start each line chart with its two authored endpoints in traversal order.
fn seed_endpoint_breakpoints(
    segments: &[LinePathSegment],
    policy: PredicatePolicy,
) -> Result<Vec<Vec<LineArrangementBreakpoint>>, LineArrangementError> {
    let mut rows = arrangement_buffer(segments.len()).map_err(line_error_from_curve_cell_error)?;
    for (index, segment) in segments.iter().enumerate() {
        let mut points = arrangement_buffer(2).map_err(line_error_from_curve_cell_error)?;
        points.push(make_breakpoint(
            index,
            segment,
            segment.start().clone(),
            policy,
        )?);
        points.push(make_breakpoint(
            index,
            segment,
            segment.end().clone(),
            policy,
        )?);
        rows.push(points);
    }
    Ok(rows)
}

/// Replay a proposed line split and append its point and projection ratio to that source.
fn add_breakpoint(
    breakpoints: &mut [Vec<LineArrangementBreakpoint>],
    segment_index: usize,
    segment: &LinePathSegment,
    point: Point2,
    policy: PredicatePolicy,
) -> Result<(), LineArrangementError> {
    let cut = make_breakpoint(segment_index, segment, point, policy)?;
    push_arrangement_entry(&mut breakpoints[segment_index], cut)
        .map_err(line_error_from_curve_cell_error)
}

/// Require incidence and positive squared length, then store the projected displacement over that squared length.
fn make_breakpoint(
    segment_index: usize,
    segment: &LinePathSegment,
    point: Point2,
    policy: PredicatePolicy,
) -> Result<LineArrangementBreakpoint, LineArrangementError> {
    match classify_point_segment(segment.start(), segment.end(), &point, policy).value() {
        Some(location) if location.is_on_segment() => {}
        Some(_) => {
            return Err(LineArrangementError::SplitPointOffSegment {
                segment: segment_index,
            });
        }
        None => {
            return Err(LineArrangementError::UndecidableSegmentIncidence {
                segment: segment_index,
            });
        }
    }
    let direction = Point2::new(
        segment.end().x.clone() - segment.start().x.clone(),
        segment.end().y.clone() - segment.start().y.clone(),
    );
    let offset = Point2::new(
        point.x.clone() - segment.start().x.clone(),
        point.y.clone() - segment.start().y.clone(),
    );
    let denominator = squared_norm(&direction);
    match compare_reals(&denominator, &Real::zero(), policy).value() {
        Some(Ordering::Equal) => {
            return Err(LineArrangementError::DegenerateSegment {
                segment: segment_index,
            });
        }
        Some(Ordering::Greater) => {}
        Some(Ordering::Less) | None => {
            return Err(LineArrangementError::UndecidableParameterOrder {
                segment: segment_index,
            });
        }
    }
    Ok(LineArrangementBreakpoint {
        segment: segment_index,
        point,
        parameter_numerator: dot(&offset, &direction),
        parameter_denominator: denominator,
    })
}

/// Order each line’s visits by its parameter and merge points only after equal parameters replay.
fn sort_and_dedup_breakpoints(
    breakpoints: &mut [Vec<LineArrangementBreakpoint>],
    policy: PredicatePolicy,
) -> Result<(), LineArrangementError> {
    for points in breakpoints.iter_mut() {
        let mut sorted = Vec::new();
        for point in std::mem::take(points) {
            insert_sorted_breakpoint(&mut sorted, point, policy)?;
        }
        *points = sorted;
    }
    Ok(())
}

/// Insert a directed line visit, requiring equal parameter values to label the same point.
fn insert_sorted_breakpoint(
    sorted: &mut Vec<LineArrangementBreakpoint>,
    point: LineArrangementBreakpoint,
    policy: PredicatePolicy,
) -> Result<(), LineArrangementError> {
    for index in 0..sorted.len() {
        match compare_breakpoints(&point, &sorted[index], policy)? {
            Ordering::Less => {
                sorted
                    .try_reserve(1)
                    .map_err(|_| LineArrangementError::StorageUnavailable)?;
                sorted.insert(index, point);
                return Ok(());
            }
            Ordering::Equal => {
                if point2_equal(&point.point, &sorted[index].point, policy).value() != Some(true) {
                    return Err(LineArrangementError::UndecidablePointEquality);
                }
                return Ok(());
            }
            Ordering::Greater => {}
        }
    }
    if sorted
        .last()
        .and_then(|last| point2_equal(&point.point, &last.point, policy).value())
        == Some(true)
    {
        return Ok(());
    }
    if sorted.last().is_some()
        && compare_breakpoints(sorted.last().expect("checked"), &point, policy).is_err()
    {
        return Err(LineArrangementError::UndecidableParameterOrder {
            segment: point.segment,
        });
    }
    push_arrangement_entry(sorted, point).map_err(line_error_from_curve_cell_error)
}

/// Order two parameter numerators by cross multiplication with their certified positive denominators.
fn compare_breakpoints(
    left: &LineArrangementBreakpoint,
    right: &LineArrangementBreakpoint,
    policy: PredicatePolicy,
) -> Result<Ordering, LineArrangementError> {
    let left_scaled = left.parameter_numerator.clone() * right.parameter_denominator.clone();
    let right_scaled = right.parameter_numerator.clone() * left.parameter_denominator.clone();
    compare_reals(&left_scaled, &right_scaled, policy)
        .value()
        .ok_or(LineArrangementError::UndecidableParameterOrder {
            segment: left.segment,
        })
}

/// Emit positive-parameter intervals as segments carrying both breakpoint witnesses and their source index.
fn build_fragments(
    breakpoints: &[Vec<LineArrangementBreakpoint>],
    policy: PredicatePolicy,
) -> Result<Vec<LineArrangementFragment>, LineArrangementError> {
    let mut fragments = fragment_buffer(breakpoints).map_err(line_error_from_curve_cell_error)?;
    for points in breakpoints {
        for window in points.windows(2) {
            if compare_breakpoints(&window[0], &window[1], policy)? == Ordering::Equal {
                continue;
            }
            fragments.push(LineArrangementFragment {
                source_segment: window[0].segment,
                start: window[0].clone(),
                end: window[1].clone(),
                segment: LinePathSegment::new(
                    window[0].point.clone(),
                    window[1].point.clone(),
                    policy,
                )
                .map_err(|source| {
                    LineArrangementError::LineFragmentConstruction {
                        segment: window[0].segment,
                        source,
                    }
                })?,
            });
        }
    }
    Ok(fragments)
}

/// Merge equal endpoint images and undirected edges, then build directed twins, rotations and face walks.
fn build_line_cell_graph(
    fragments: &[LineArrangementFragment],
    policy: PredicatePolicy,
) -> Result<LineArrangementCellGraph, LineArrangementError> {
    let mut vertices = Vec::new();
    let mut edges: Vec<LineArrangementCellEdge> = Vec::new();

    for (fragment_index, fragment) in fragments.iter().enumerate() {
        let start = cell_vertex_index(&mut vertices, fragment.segment.start(), policy)?;
        let end = cell_vertex_index(&mut vertices, fragment.segment.end(), policy)?;
        if start == end {
            continue;
        }
        if let Some(edge) = edges.iter_mut().find(|edge| {
            (edge.start == start && edge.end == end) || (edge.start == end && edge.end == start)
        }) {
            push_arrangement_entry(&mut edge.fragments, fragment_index)
                .map_err(line_error_from_curve_cell_error)?;
        } else {
            let mut sources = arrangement_buffer(1).map_err(line_error_from_curve_cell_error)?;
            sources.push(fragment_index);
            push_arrangement_entry(
                &mut edges,
                LineArrangementCellEdge {
                    start,
                    end,
                    fragments: sources,
                },
            )
            .map_err(line_error_from_curve_cell_error)?;
        }
    }

    let count = edges
        .len()
        .checked_mul(2)
        .ok_or(LineArrangementError::StorageUnavailable)?;
    let mut half_edges = arrangement_buffer(count).map_err(line_error_from_curve_cell_error)?;
    for (edge_index, edge) in edges.iter().enumerate() {
        let forward = half_edges.len();
        let reverse = forward + 1;
        half_edges.push(LineArrangementHalfEdge {
            edge: edge_index,
            from: edge.start,
            to: edge.end,
            twin: reverse,
            next: None,
        });
        half_edges.push(LineArrangementHalfEdge {
            edge: edge_index,
            from: edge.end,
            to: edge.start,
            twin: forward,
            next: None,
        });
        push_arrangement_entry(&mut vertices[edge.start].outgoing_half_edges, forward)
            .map_err(line_error_from_curve_cell_error)?;
        push_arrangement_entry(&mut vertices[edge.end].outgoing_half_edges, reverse)
            .map_err(line_error_from_curve_cell_error)?;
    }

    for vertex in 0..vertices.len() {
        sort_outgoing_half_edges(vertex, &mut vertices, &half_edges, policy)?;
    }
    assign_half_edge_successors(&vertices, &mut half_edges);
    let faces = line_cell_faces(&vertices, &half_edges, policy)?;

    Ok(LineArrangementCellGraph {
        vertices,
        edges,
        half_edges,
        faces,
    })
}

/// Reuse the first vertex proved equal or append a new vertex after all comparisons decide distinctness.
fn cell_vertex_index(
    vertices: &mut Vec<LineArrangementCellVertex>,
    point: &Point2,
    policy: PredicatePolicy,
) -> Result<usize, LineArrangementError> {
    for (index, vertex) in vertices.iter().enumerate() {
        match point2_equal(&vertex.point, point, policy).value() {
            Some(true) => return Ok(index),
            Some(false) => {}
            None => return Err(LineArrangementError::UndecidablePointEquality),
        }
    }
    let index = vertices.len();
    push_arrangement_entry(
        vertices,
        LineArrangementCellVertex {
            point: point.clone(),
            outgoing_half_edges: Vec::new(),
        },
    )
    .map_err(line_error_from_curve_cell_error)?;
    Ok(index)
}

/// Certify each pairwise angular comparison at the vertex before sorting its outgoing edges.
fn sort_outgoing_half_edges(
    vertex: usize,
    vertices: &mut [LineArrangementCellVertex],
    half_edges: &[LineArrangementHalfEdge],
    policy: PredicatePolicy,
) -> Result<(), LineArrangementError> {
    let mut outgoing = std::mem::take(&mut vertices[vertex].outgoing_half_edges);
    for left in 0..outgoing.len() {
        for right in (left + 1)..outgoing.len() {
            compare_half_edge_angle(
                outgoing[left],
                outgoing[right],
                vertices,
                half_edges,
                policy,
            )
            .ok_or(LineArrangementError::UndecidableCellOrder { vertex })?;
        }
    }
    outgoing.sort_by(|left, right| {
        compare_half_edge_angle(*left, *right, vertices, half_edges, policy)
            .expect("cell half-edge order was certified before sorting")
    });
    vertices[vertex].outgoing_half_edges = outgoing;
    Ok(())
}

/// Order outgoing displacements by half-plane and determinant, retaining equal oriented directions as ties.
fn compare_half_edge_angle(
    left: usize,
    right: usize,
    vertices: &[LineArrangementCellVertex],
    half_edges: &[LineArrangementHalfEdge],
    policy: PredicatePolicy,
) -> Option<Ordering> {
    if left == right {
        return Some(Ordering::Equal);
    }
    let left_vector = half_edge_vector(left, vertices, half_edges);
    let right_vector = half_edge_vector(right, vertices, half_edges);
    let left_upper = direction_upper_half(&left_vector.0, &left_vector.1, policy)?;
    let right_upper = direction_upper_half(&right_vector.0, &right_vector.1, policy)?;
    match (left_upper, right_upper) {
        (true, false) => return Some(Ordering::Less),
        (false, true) => return Some(Ordering::Greater),
        _ => {}
    }
    let cross = left_vector.0 * right_vector.1 - left_vector.1 * right_vector.0;
    match compare_reals(&cross, &Real::zero(), policy).value()? {
        Ordering::Greater => Some(Ordering::Less),
        Ordering::Less => Some(Ordering::Greater),
        Ordering::Equal => Some(Ordering::Equal),
    }
}

/// Select positive y and the nonnegative horizontal ray for the first half of an angular traversal.
pub(crate) fn direction_upper_half(dx: &Real, dy: &Real, policy: PredicatePolicy) -> Option<bool> {
    match compare_reals(dy, &Real::zero(), policy).value()? {
        Ordering::Greater => Some(true),
        Ordering::Less => Some(false),
        Ordering::Equal => match compare_reals(dx, &Real::zero(), policy).value()? {
            Ordering::Less => Some(false),
            Ordering::Equal | Ordering::Greater => Some(true),
        },
    }
}

/// Subtract the origin vertex from the destination in the retained directed edge.
fn half_edge_vector(
    half_edge: usize,
    vertices: &[LineArrangementCellVertex],
    half_edges: &[LineArrangementHalfEdge],
) -> (Real, Real) {
    let edge = &half_edges[half_edge];
    let from = &vertices[edge.from].point;
    let to = &vertices[edge.to].point;
    (to.x.clone() - from.x.clone(), to.y.clone() - from.y.clone())
}

/// At the arrival vertex, follow the clockwise neighbor of the edge’s twin in angular order.
fn assign_half_edge_successors(
    vertices: &[LineArrangementCellVertex],
    half_edges: &mut [LineArrangementHalfEdge],
) {
    for half_edge in half_edges.iter_mut() {
        let twin = half_edge.twin;
        let vertex = half_edge.to;
        let outgoing = &vertices[vertex].outgoing_half_edges;
        let Some(position) = outgoing.iter().position(|candidate| *candidate == twin) else {
            continue;
        };
        let next_position = if position == 0 {
            outgoing.len() - 1
        } else {
            position - 1
        };
        half_edge.next = Some(outgoing[next_position]);
    }
}

/// Walk successors once per half-edge and classify closed nonzero-area cycles by their signed area.
fn line_cell_faces(
    vertices: &[LineArrangementCellVertex],
    half_edges: &[LineArrangementHalfEdge],
    policy: PredicatePolicy,
) -> Result<Vec<LineArrangementCellFace>, LineArrangementError> {
    let mut visited =
        arrangement_buffer(half_edges.len()).map_err(line_error_from_curve_cell_error)?;
    visited.resize(half_edges.len(), false);
    let mut faces = Vec::new();
    for start in 0..half_edges.len() {
        if visited[start] {
            continue;
        }
        let mut cycle = Vec::new();
        let mut current = start;
        loop {
            if visited[current] {
                break;
            }
            visited[current] = true;
            push_arrangement_entry(&mut cycle, current)
                .map_err(line_error_from_curve_cell_error)?;
            let Some(next) = half_edges[current].next else {
                break;
            };
            current = next;
            if current == start {
                break;
            }
        }
        if current != start || cycle.len() < 3 {
            continue;
        }
        let area = signed_face_area_twice(&cycle, vertices, half_edges);
        let class = match compare_reals(&area, &Real::zero(), policy).value() {
            Some(Ordering::Equal) => continue,
            Some(Ordering::Greater) => LineArrangementCellFaceClass::Bounded,
            Some(Ordering::Less) => LineArrangementCellFaceClass::Exterior,
            None => {
                return Err(LineArrangementError::UndecidableCellArea {
                    edge: half_edges[start].edge,
                });
            }
        };
        push_arrangement_entry(
            &mut faces,
            LineArrangementCellFace {
                half_edges: cycle,
                signed_area_twice: area,
                class,
            },
        )
        .map_err(line_error_from_curve_cell_error)?;
    }
    Ok(faces)
}

/// Accumulate the directed endpoint determinants of a closed walk in traversal order.
fn signed_face_area_twice(
    cycle: &[usize],
    vertices: &[LineArrangementCellVertex],
    half_edges: &[LineArrangementHalfEdge],
) -> Real {
    cycle.iter().fold(Real::zero(), |area, half_edge| {
        let from = &vertices[half_edges[*half_edge].from].point;
        let to = &vertices[half_edges[*half_edge].to].point;
        area + from.x.clone() * to.y.clone() - from.y.clone() * to.x.clone()
    })
}

/// Replay each source endpoint on its opposite segment and collect the distinct incident points.
fn collect_shared_points(
    segments: &[LinePathSegment],
    first: usize,
    second: usize,
    policy: PredicatePolicy,
) -> Result<Vec<Point2>, LineArrangementError> {
    let mut shared = Vec::new();
    for (source, target) in [(first, second), (second, first)] {
        let segment = &segments[target];
        for point in [segments[source].start(), segments[source].end()] {
            let location = classify_point_segment(segment.start(), segment.end(), point, policy)
                .value()
                .ok_or(LineArrangementError::UndecidableSegmentIncidence { segment: target })?;
            if location.is_on_segment() {
                push_unique_point(&mut shared, point.clone(), policy)?;
            }
        }
    }
    Ok(shared)
}

/// Append a line witness only after certifying its distinction from previous candidates.
fn push_unique_point(
    points: &mut Vec<Point2>,
    point: Point2,
    policy: PredicatePolicy,
) -> Result<(), LineArrangementError> {
    for existing in points.iter() {
        match point2_equal(existing, &point, policy).value() {
            Some(true) => return Ok(()),
            Some(false) => {}
            None => return Err(LineArrangementError::UndecidablePointEquality),
        }
    }
    push_arrangement_entry(points, point).map_err(line_error_from_curve_cell_error)
}

/// Project shared witnesses along the first source and return the extreme distinct visits.
fn overlap_endpoints(
    points: Vec<Point2>,
    segment_index: usize,
    reference: &LinePathSegment,
    policy: PredicatePolicy,
) -> Result<Option<(Point2, Point2)>, LineArrangementError> {
    if points.len() < 2 {
        return Ok(None);
    }
    let mut breakpoints =
        arrangement_buffer(points.len()).map_err(line_error_from_curve_cell_error)?;
    for point in points {
        breakpoints.push(make_breakpoint(segment_index, reference, point, policy)?);
    }
    sort_and_dedup_breakpoints(std::slice::from_mut(&mut breakpoints), policy)?;
    let [first, .., last] = breakpoints.as_slice() else {
        return Ok(None);
    };
    // Clone the witnesses so the overlap keeps the same scalar cache
    // behavior as the other retained endpoint constructions.
    Ok(Some((first.point.clone(), last.point.clone())))
}

/// Form the squared length used as the positive denominator in a line parameter chart.
fn squared_norm(vector: &Point2) -> Real {
    Real::signed_product_sum(
        [true, true],
        [[&vector.x, &vector.x], [&vector.y, &vector.y]],
    )
}

/// Translate a point to coordinates relative to the selected circle center.
fn radial_vector(center: &Point2, point: &Point2) -> Point2 {
    Point2::new(
        point.x.clone() - center.x.clone(),
        point.y.clone() - center.y.clone(),
    )
}

/// Compute the planar scalar product as a sum of signed products.
fn dot(first: &Point2, second: &Point2) -> Real {
    Real::signed_product_sum([true, true], [[&first.x, &second.x], [&first.y, &second.y]])
}

/// Orient the planar determinant to increase in the supplied arc traversal direction.
fn directed_cross(first: &Point2, second: &Point2, direction: ArcDirection) -> Real {
    let cross = first.x.clone() * second.y.clone() - first.y.clone() * second.x.clone();
    match direction {
        ArcDirection::Ccw => cross,
        ArcDirection::Cw => -cross,
    }
}

#[cfg(test)]
mod tests;
