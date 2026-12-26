//! Restrict cubic Béziers at line contacts. The predicate preserves
//! true cubic roots as algebraic selections. A successful promotion
//! inserts concrete visits even when the original class remains unknown.
//! Shared-support boundary evidence can split a cubic without resolving
//! its traversal. Only resolved visits permit face walks. Supply any
//! necessary line-line and cubic-cubic splits separately.

use std::cmp::Ordering;
use std::collections::BTreeMap;

use hyperlimit::{Point2, PredicatePolicy, compare_reals, point2_equal};
use hyperreal::{Real, RealExactSetFacts};
use hypersolve::{
    AlgebraicRootAffineTransformStatus, AlgebraicRootPolynomialImageReport,
    AlgebraicRootPolynomialImageStatus, AlgebraicRootRepresentation,
    transform_algebraic_root_affine, transform_algebraic_root_polynomial_image,
};

use crate::bezier::CubicBezier;
use crate::bezier_arrangement::solve_quadratic_roots;
use crate::bezier_arrangement::{
    BezierContactFailure, LineCubicAlgebraicPointDomain, LineCubicAlgebraicRootDomain,
    LineCubicBezierAlgebraicInverseRoot, LineCubicBezierAlgebraicPointImage,
    LineCubicBezierAlgebraicSupportRoot, LineCubicBezierIntersection,
    LineCubicBezierIntersectionClass, LineCubicBezierIntersectionReport,
    LineCubicBezierInverseBoundarySource, LineCubicBezierSupportOverlap, compare_contact_roots,
    derivative_cubic_real, image_in_closed_interval, intersect_line_cubic_bezier,
    transformed_image_representation,
};
use crate::curve_cell::{
    CurveArrangementCellError, CurveArrangementCellGraph, WalkMode, build_line_cubic_cell_graph,
};
use crate::mixed_conic_arrangement::certified_min_max;
use crate::mixed_conic_arrangement::real_in_closed_interval;
use crate::segment::{Axis, LinePathSegment};

/// Errors that prevent a trusted line/cubic-Bezier split schedule.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineCubicBezierArrangementError {
    /// The schedule requires an algebraic proof that could not be completed.
    ContactFailure(
        /// The resource refusal that interrupted the schedule.
        BezierContactFailure,
    ),
    /// A retained line segment is degenerate and cannot carry an ordered split set.
    DegenerateLine {
        /// Input segment index.
        line: usize,
    },
    /// Exact comparison of line split parameters was undecidable.
    UndecidableLineOrder {
        /// Input segment index.
        line: usize,
    },
    /// Exact comparison of cubic Bezier split parameters was undecidable.
    UndecidableCubicOrder {
        /// Input curve index.
        curve: usize,
    },
    /// The same geometric point could not be de-duplicated exactly.
    UndecidablePointEquality,
    /// Exact tangent ordering of incident mixed line/cubic fragments was undecidable.
    UndecidableCellOrder {
        /// Vertex index in the graph under construction.
        vertex: usize,
    },
    /// Exact polynomial Green-integral area replay was unavailable for a retained cell edge.
    UndecidableCellArea {
        /// Edge index in the graph under construction.
        edge: usize,
    },
    /// The curved cell graph could not reserve a required buffer.
    /// Retry the original inputs with more storage.
    StorageUnavailable,
}

/// Exact event between one retained line segment and one cubic Bezier.
#[derive(Clone, Debug, PartialEq)]
pub struct LineCubicBezierArrangementEvent {
    /// Line segment index.
    pub line: usize,
    /// Cubic Bezier index.
    pub curve: usize,
    /// Certified intersection class.
    pub class: LineCubicBezierIntersectionClass,
    /// Raw exact line/cubic-Bezier predicate report.
    pub intersection: LineCubicBezierIntersectionReport,
}

/// Retained same-support line/cubic overlap candidate.
///
/// These candidates are copied from the predicate report whenever a cubic
/// Bezier is certified to lie on an axis-aligned line support. They are
/// retained even when the event remains
/// [`LineCubicBezierIntersectionClass::Unknown`] because inverse-boundary
/// parameters are represented algebraic roots. The exact support, hodograph,
/// and inverse-root evidence stays available to later
/// cell-scheduling work instead of being replaced by sampled topology.
#[derive(Clone, Debug, PartialEq)]
pub struct LineCubicBezierSupportOverlapCandidate {
    /// Line segment index.
    pub line: usize,
    /// Cubic Bezier index.
    pub curve: usize,
    /// Retained same-support overlap evidence.
    pub overlap: LineCubicBezierSupportOverlap,
}

/// Certified domain status for a retained algebraic line/cubic breakpoint candidate.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineCubicBezierAlgebraicBreakpointDomain {
    /// Cubic parameter, point image, and line parameter are inside the retained pair domains.
    InsideLineAndCurve,
    /// At least one retained parameter/image is certified outside the pair domains.
    OutsideLineOrCurve,
    /// Exact image construction or interval comparison did not decide.
    Unknown,
}

/// A root of the cubic support equation with its point and normalized projection onto
/// the directed line. The arrangement keeps a candidate here only after certifying
/// both source domains. Membership refers to the selected values, so
/// the isolators can extend beyond the finite domains. A separate
/// promotion records whether native fragments can use the visit.
#[derive(Clone, Debug, PartialEq)]
pub struct LineCubicBezierAlgebraicBreakpoint {
    /// Line segment index.
    pub line: usize,
    /// Cubic Bezier index.
    pub curve: usize,
    /// Represented algebraic cubic parameter.
    pub cubic_parameter: AlgebraicRootRepresentation,
    /// Exact represented point image on the cubic.
    pub point_image: LineCubicBezierAlgebraicPointImage,
    /// Normalized line parameter. The projection polynomial is in the
    /// cubic parameter. An affine transport of a selected coordinate can
    /// supply its value when the rational image solver cannot use the map.
    pub line_parameter: AlgebraicRootPolynomialImageReport,
    /// Certified relation of the retained algebraic candidate to both source domains.
    pub domain: LineCubicBezierAlgebraicBreakpointDomain,
}

/// Certified domain status for a retained algebraic cubic overlap-boundary candidate.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineCubicBezierAlgebraicOverlapBreakpointDomain {
    /// Cubic parameter and line boundary source are certified inside the retained pair domains.
    InsideLineAndCurve,
    /// The retained cubic parameter is certified outside `[0, 1]`.
    OutsideCubic,
    /// Exact interval comparison did not decide.
    Unknown,
}

/// One inverse visit to a segment endpoint on a common axial support. Several cubic
/// parameters can give the same point. The report keeps each selection, including
/// extrapolated and undecided roots, with the endpoint that supplied the equation.
#[derive(Clone, Debug, PartialEq)]
pub struct LineCubicBezierAlgebraicOverlapBreakpoint {
    /// Line segment index.
    pub line: usize,
    /// Cubic Bezier index.
    pub curve: usize,
    /// Line endpoint that supplied the retained boundary value.
    pub boundary_source: LineCubicBezierInverseBoundarySource,
    /// Exact varying-coordinate boundary value on the line support.
    pub boundary_value: Real,
    /// Exact point on the retained line support.
    pub point: Point2,
    /// Exact line parameter for the retained endpoint boundary (`0` or `1`).
    pub line_parameter: Real,
    /// Represented algebraic cubic parameter.
    pub cubic_parameter: AlgebraicRootRepresentation,
    /// Certified relation of the represented cubic parameter to `[0, 1]`.
    pub cubic_parameter_domain: LineCubicAlgebraicRootDomain,
    /// Certified relation of the candidate to both source domains.
    pub domain: LineCubicBezierAlgebraicOverlapBreakpointDomain,
}

/// Certified order relation between two retained cubic overlap-boundary roots.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineCubicBezierAlgebraicOverlapBreakpointOrderClass {
    /// The left retained boundary root is certified before the right root.
    Before,
    /// The retained roots are certified equal.
    Equal,
    /// The left retained boundary root is certified after the right root.
    After,
    /// The available evidence did not establish order or equality.
    Unknown,
}

/// Order of two in-domain inverse visits on each shared source. Segment endpoints
/// have parameters zero or one. Cubic parameters may require root refinement. Two
/// visits can tie on the line and be strictly ordered on the cubic.
#[derive(Clone, Debug, PartialEq)]
pub struct LineCubicBezierAlgebraicOverlapBreakpointOrder {
    /// Index in [`LineCubicBezierArrangementReport::algebraic_overlap_breakpoints`].
    pub left: usize,
    /// Index in [`LineCubicBezierArrangementReport::algebraic_overlap_breakpoints`].
    pub right: usize,
    /// Same-cubic order, when both candidates came from the same cubic.
    pub cubic_order: Option<LineCubicBezierAlgebraicOverlapBreakpointOrderClass>,
    /// Same-line order, when both candidates came from the same line.
    pub line_order: Option<LineCubicBezierAlgebraicOverlapBreakpointOrderClass>,
}

/// Source parameter space for retained cubic overlap-boundary sequences.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineCubicBezierAlgebraicOverlapBreakpointSequenceSource {
    /// Breakpoints ordered by exact endpoint parameter on a retained line.
    Line(
        /// Input segment whose direction defines increasing parameter.
        usize,
    ),
    /// Breakpoints ordered by represented source parameter on a retained cubic.
    Curve(
        /// Input cubic whose traversal defines increasing parameter.
        usize,
    ),
}

/// Sequence readiness for retained cubic overlap-boundary roots.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineCubicBezierAlgebraicOverlapBreakpointSequenceClass {
    /// Every same-source pair had certified strict order, so `breakpoints` is sorted.
    Ordered,
    /// A pair was equal, missing, or undecidable; insertion order is retained.
    Ambiguous,
}

/// Exact blocker that prevents a retained cubic overlap-boundary sequence from being sorted.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum LineCubicBezierAlgebraicOverlapBreakpointSequenceBlocker {
    /// Same-source order evidence was not emitted for this pair.
    MissingOrder {
        /// First candidate index in the report.
        left: usize,
        /// Second candidate index in the report.
        right: usize,
    },
    /// Comparison on this source could not establish order or equality.
    UnknownOrder {
        /// First candidate index in the report.
        left: usize,
        /// Second candidate index in the report.
        right: usize,
    },
    /// Distinct retained candidates have the same source parameter.
    EqualOrder {
        /// First candidate index in the report.
        left: usize,
        /// Second candidate index in the report.
        right: usize,
    },
}

/// Indices into the overlap candidates for one source. Only certified in-domain
/// visits participate. Every pair must have strict order before sorting. A tie,
/// missing comparison or unknown order preserves discovery order and blocks spans for
/// this source.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LineCubicBezierAlgebraicOverlapBreakpointSequence {
    /// Source whose parameter orders this sequence.
    pub source: LineCubicBezierAlgebraicOverlapBreakpointSequenceSource,
    /// Breakpoint indices, sorted only when `class == Ordered`.
    pub breakpoints: Vec<usize>,
    /// Whether this source sequence is ready for exact algebraic split construction.
    pub class: LineCubicBezierAlgebraicOverlapBreakpointSequenceClass,
    /// Exact reasons that prevented sorting.
    pub blockers: Vec<LineCubicBezierAlgebraicOverlapBreakpointSequenceBlocker>,
}

/// Boundary of a retained cubic overlap-boundary source span.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineCubicBezierAlgebraicOverlapSourceSpanBoundary {
    /// The exact source parameter `0`.
    SourceStart,
    /// An index in [`LineCubicBezierArrangementReport::algebraic_overlap_breakpoints`].
    Breakpoint(
        /// Candidate index in the corresponding report list.
        usize,
    ),
    /// The exact source parameter `1`.
    SourceEnd,
}

/// Adjacent inverse boundaries on an ordered source, padded with zero and one. The
/// bounds enclose the two parameters and everything between them. A visit at a source
/// endpoint can produce a singleton span. These spans alone cannot establish overlap
/// traversal.
#[derive(Clone, Debug, PartialEq)]
pub struct LineCubicBezierAlgebraicOverlapSourceSpan {
    /// Source whose parameter space owns this span.
    pub source: LineCubicBezierAlgebraicOverlapBreakpointSequenceSource,
    /// Left adjacent boundary.
    pub left: LineCubicBezierAlgebraicOverlapSourceSpanBoundary,
    /// Right adjacent boundary.
    pub right: LineCubicBezierAlgebraicOverlapSourceSpanBoundary,
    /// Conservative lower source parameter bound.
    pub parameter_lower: Real,
    /// Conservative upper source parameter bound.
    pub parameter_upper: Real,
}

/// Box around a span between inverse visits or source endpoints. Cubic boxes also
/// include coordinate extrema in the closed parameter bounds. If any required
/// comparison fails the box is omitted. Use the stored span index to recover its
/// source.
#[derive(Clone, Debug, PartialEq)]
pub struct LineCubicBezierAlgebraicOverlapEndpointEnvelope {
    /// Index in [`LineCubicBezierArrangementReport::algebraic_overlap_source_spans`].
    pub span: usize,
    /// Conservative lower x-coordinate bound for the enclosed span.
    pub x_lower: Real,
    /// Conservative upper x-coordinate bound for the enclosed span.
    pub x_upper: Real,
    /// Conservative lower y-coordinate bound for the enclosed span.
    pub y_lower: Real,
    /// Conservative upper y-coordinate bound for the enclosed span.
    pub y_upper: Real,
}

/// Receipt for an in-domain inverse parameter with a point witness. The cubic
/// acquires a native cut unless already split there. The line already has the
/// endpoint. The overlap can still lack a certified traversal.
#[derive(Clone, Debug, PartialEq)]
pub struct LineCubicBezierExactAlgebraicOverlapBreakpointPromotion {
    /// Index in [`LineCubicBezierArrangementReport::algebraic_overlap_breakpoints`].
    pub algebraic_overlap_breakpoint: usize,
    /// Cubic Bezier index.
    pub curve: usize,
    /// Exact promoted cubic source parameter.
    pub parameter: Real,
    /// Exact point attached to the retained overlap boundary.
    pub point: Point2,
}

/// A native visit whose projected parameter and both coordinates passed their
/// retained image bounds. Each successful candidate keeps its own receipt even when
/// another visit already inserted the same split.
#[derive(Clone, Debug, PartialEq)]
pub struct LineCubicBezierExactAlgebraicBreakpointPromotion {
    /// Index in [`LineCubicBezierArrangementReport::algebraic_breakpoints`].
    pub algebraic_breakpoint: usize,
    /// Line segment index.
    pub line: usize,
    /// Cubic Bezier index.
    pub curve: usize,
    /// Exact promoted cubic source parameter.
    pub cubic_parameter: Real,
    /// Exact promoted normalized line parameter.
    pub line_parameter: Real,
    /// Exact point shared by the line and cubic at the promoted root.
    pub point: Point2,
}

/// Certified order relation between two represented line/cubic breakpoint candidates.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineCubicBezierAlgebraicBreakpointOrderClass {
    /// The left breakpoint parameter is certified before the right parameter.
    Before,
    /// The selections denote the same value, possibly without point witnesses.
    Equal,
    /// The left breakpoint parameter is certified after the right parameter.
    After,
    /// The available evidence did not establish order or equality.
    Unknown,
}

/// Comparison on each shared source. Cubic parameters order visits on the curve.
/// Normalized polynomial images order them along the directed segment. Touching or
/// overlapping isolators can still yield a proof by comparing the selected roots. An
/// absent field means the pair lacks that shared source.
#[derive(Clone, Debug, PartialEq)]
pub struct LineCubicBezierAlgebraicBreakpointOrder {
    /// Index in [`LineCubicBezierArrangementReport::algebraic_breakpoints`].
    pub left: usize,
    /// Index in [`LineCubicBezierArrangementReport::algebraic_breakpoints`].
    pub right: usize,
    /// Same-curve order, when both candidates came from the same cubic.
    pub cubic_order: Option<LineCubicBezierAlgebraicBreakpointOrderClass>,
    /// Same-line order, when both candidates came from the same line.
    pub line_order: Option<LineCubicBezierAlgebraicBreakpointOrderClass>,
}

/// Source parameter space for an ordered retained algebraic breakpoint sequence.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineCubicBezierAlgebraicBreakpointSequenceSource {
    /// Breakpoints ordered by normalized parameter on a retained line segment.
    Line(
        /// Input segment whose direction defines increasing parameter.
        usize,
    ),
    /// Breakpoints ordered by source parameter on a retained cubic Bezier.
    Curve(
        /// Input cubic whose traversal defines increasing parameter.
        usize,
    ),
}

/// Sequence readiness for represented algebraic line/cubic breakpoints.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineCubicBezierAlgebraicBreakpointSequenceClass {
    /// All pairwise comparisons for this source were certified, so `breakpoints` is sorted.
    Ordered,
    /// At least one pair was equal, missing, or undecidable; insertion order is retained.
    Ambiguous,
}

/// Exact blocker that prevents a retained algebraic breakpoint sequence from being sorted.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum LineCubicBezierAlgebraicBreakpointSequenceBlocker {
    /// Pairwise order evidence was not emitted for this same-source pair.
    MissingOrder {
        /// First candidate index in the report.
        left: usize,
        /// Second candidate index in the report.
        right: usize,
    },
    /// The recorded comparison could not establish order or equality.
    UnknownOrder {
        /// First candidate index in the report.
        left: usize,
        /// Second candidate index in the report.
        right: usize,
    },
    /// Distinct retained candidates collapsed to the same represented source parameter.
    EqualOrder {
        /// First candidate index in the report.
        left: usize,
        /// Second candidate index in the report.
        right: usize,
    },
}

/// Indices into the support candidates for one source. Strict pairwise order permits
/// sorting. Otherwise the indices remain in discovery order with all blockers. This
/// sequence is independent of the inverse visits on a shared support.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LineCubicBezierAlgebraicBreakpointSequence {
    /// Source whose parameter orders this sequence.
    pub source: LineCubicBezierAlgebraicBreakpointSequenceSource,
    /// Breakpoint indices, sorted only when `class == Ordered`.
    pub breakpoints: Vec<usize>,
    /// Whether this source sequence is ready for exact algebraic split construction.
    pub class: LineCubicBezierAlgebraicBreakpointSequenceClass,
    /// Exact reasons that prevented sorting.
    pub blockers: Vec<LineCubicBezierAlgebraicBreakpointSequenceBlocker>,
}

/// Boundary of a retained algebraic source span.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineCubicBezierAlgebraicSourceSpanBoundary {
    /// The exact source parameter `0`.
    SourceStart,
    /// An index in [`LineCubicBezierArrangementReport::algebraic_breakpoints`].
    Breakpoint(
        /// Candidate index in the corresponding report list.
        usize,
    ),
    /// The exact source parameter `1`.
    SourceEnd,
}

/// Pair of adjacent boundaries in an ordered sequence padded by the original
/// endpoints. Bounds run from the lower limit of the first selection to the upper
/// limit of the second. Neighboring spans may overlap and endpoint visits may produce
/// singleton spans. Outer bounds can extend beyond the unit domain
/// when selected values were compared directly with the endpoints.
#[derive(Clone, Debug, PartialEq)]
pub struct LineCubicBezierAlgebraicSourceSpan {
    /// Source whose parameter space owns this span.
    pub source: LineCubicBezierAlgebraicBreakpointSequenceSource,
    /// Left adjacent boundary.
    pub left: LineCubicBezierAlgebraicSourceSpanBoundary,
    /// Right adjacent boundary.
    pub right: LineCubicBezierAlgebraicSourceSpanBoundary,
    /// Conservative lower source parameter bound.
    pub parameter_lower: Real,
    /// Conservative upper source parameter bound.
    pub parameter_upper: Real,
}

/// Conservative box for a span on a line or cubic. The scheduler combines both
/// boundary images with any cubic coordinate extrema in the closed parameter bounds.
/// Missing evidence can leave gaps in the span indices.
#[derive(Clone, Debug, PartialEq)]
pub struct LineCubicBezierAlgebraicEndpointEnvelope {
    /// Index in [`LineCubicBezierArrangementReport::algebraic_source_spans`].
    pub span: usize,
    /// Conservative lower x-coordinate bound for the enclosed span.
    pub x_lower: Real,
    /// Conservative upper x-coordinate bound for the enclosed span.
    pub x_upper: Real,
    /// Conservative lower y-coordinate bound for the enclosed span.
    pub y_lower: Real,
    /// Conservative upper y-coordinate bound for the enclosed span.
    pub y_upper: Real,
}

/// Exact breakpoint on one arranged cubic Bezier.
#[derive(Clone, Debug, PartialEq)]
pub struct CubicBezierRealBreakpoint {
    /// Cubic Bezier index.
    pub curve: usize,
    /// Exact source parameter in `[0, 1]`.
    pub parameter: Real,
    /// Exact point image at `parameter`.
    pub point: Point2,
}

/// Exact line breakpoint used by the mixed line/cubic-Bezier scheduler.
#[derive(Clone, Debug, PartialEq)]
pub struct MixedCubicLineArrangementBreakpoint {
    /// Line segment index.
    pub line: usize,
    /// Exact point on the retained line segment.
    pub point: Point2,
    /// Numerator of the retained parameter `dot(point-start, end-start) / |end-start|^2`.
    pub parameter_numerator: Real,
    /// Positive denominator of the retained line parameter.
    pub parameter_denominator: Real,
}

/// Exact retained line fragment induced by mixed line/cubic-Bezier events.
#[derive(Clone, Debug, PartialEq)]
pub struct MixedCubicLineArrangementFragment {
    /// Source line segment index.
    pub source_line: usize,
    /// Fragment start witness.
    pub start: MixedCubicLineArrangementBreakpoint,
    /// Fragment end witness.
    pub end: MixedCubicLineArrangementBreakpoint,
    /// Retained exact line fragment.
    pub segment: LinePathSegment,
}

/// Exact restriction of an input cubic. The line/cubic scheduler
/// splits at native line contacts and promoted roots. A
/// [mixed schedule](crate::arrange_line_segments_with_mixed_curves)
/// can split again at stationary returns and coincident span limits.
/// Fragment indices are local to the report that emitted them.
#[derive(Clone, Debug, PartialEq)]
pub struct CubicBezierRealFragment {
    /// Source cubic Bezier index.
    pub source_curve: usize,
    /// Fragment start witness.
    pub start: CubicBezierRealBreakpoint,
    /// Fragment end witness.
    pub end: CubicBezierRealBreakpoint,
    /// Cubic on a local unit interval. Its parameter u maps to the
    /// source parameter `start.parameter + u * (end.parameter - start.parameter)`.
    pub curve: CubicBezier,
}

/// Cached exact facts for a mixed line/cubic-Bezier arrangement schedule.
#[derive(Clone, Debug, PartialEq)]
pub struct LineCubicBezierArrangementFacts {
    /// Exact-set facts across retained line endpoints and cubic controls.
    pub input_exact: RealExactSetFacts,
    /// Exact-set facts across emitted line and cubic fragment controls.
    pub fragment_exact: RealExactSetFacts,
}

/// Line and cubic restrictions split at direct contacts and successful promotions. The
/// event retains the initial classification. Isolated support roots must pass both domain
/// tests and the line parameter check before entering the breakpoint list. Overlap
/// evidence also retains roots outside the cubic domain.
#[derive(Clone, Debug, PartialEq)]
pub struct LineCubicBezierArrangementReport {
    /// Retained input line segments.
    pub lines: Vec<LinePathSegment>,
    /// Retained input cubic Beziers.
    pub curves: Vec<CubicBezier>,
    /// Certified or unknown pairwise events.
    pub events: Vec<LineCubicBezierArrangementEvent>,
    /// Retained same-support cubic overlap candidates.
    pub support_overlaps: Vec<LineCubicBezierSupportOverlapCandidate>,
    /// Algebraic breakpoint candidates retained from true cubic support roots.
    pub algebraic_breakpoints: Vec<LineCubicBezierAlgebraicBreakpoint>,
    /// Algebraic cubic breakpoint candidates retained from same-support overlap boundaries.
    pub algebraic_overlap_breakpoints: Vec<LineCubicBezierAlgebraicOverlapBreakpoint>,
    /// Pairwise exact order evidence for retained algebraic cubic overlap boundaries.
    pub algebraic_overlap_breakpoint_orders: Vec<LineCubicBezierAlgebraicOverlapBreakpointOrder>,
    /// Per-source retained cubic overlap-boundary sequences derived from exact order evidence.
    pub algebraic_overlap_breakpoint_sequences:
        Vec<LineCubicBezierAlgebraicOverlapBreakpointSequence>,
    /// Conservative source spans induced by certified cubic overlap-boundary sequences.
    pub algebraic_overlap_source_spans: Vec<LineCubicBezierAlgebraicOverlapSourceSpan>,
    /// Conservative coordinate envelopes for retained overlap source spans.
    pub algebraic_overlap_endpoint_envelopes: Vec<LineCubicBezierAlgebraicOverlapEndpointEnvelope>,
    /// Witnessed overlap-boundary roots promoted into native cubic split parameters.
    pub exact_algebraic_overlap_breakpoint_promotions:
        Vec<LineCubicBezierExactAlgebraicOverlapBreakpointPromotion>,
    /// Witnessed true-cubic support roots promoted into native split parameters.
    pub exact_algebraic_breakpoint_promotions:
        Vec<LineCubicBezierExactAlgebraicBreakpointPromotion>,
    /// Pairwise exact order evidence for retained algebraic breakpoints.
    pub algebraic_breakpoint_orders: Vec<LineCubicBezierAlgebraicBreakpointOrder>,
    /// Per-source retained algebraic breakpoint sequences derived from exact order evidence.
    pub algebraic_breakpoint_sequences: Vec<LineCubicBezierAlgebraicBreakpointSequence>,
    /// Conservative source spans induced by certified algebraic breakpoint sequences.
    pub algebraic_source_spans: Vec<LineCubicBezierAlgebraicSourceSpan>,
    /// Conservative coordinate envelopes for retained algebraic source spans.
    pub algebraic_endpoint_envelopes: Vec<LineCubicBezierAlgebraicEndpointEnvelope>,
    /// Sorted line breakpoints induced by line endpoints and certified events.
    pub line_breakpoints: Vec<Vec<MixedCubicLineArrangementBreakpoint>>,
    /// Sorted cubic breakpoints induced by curve endpoints and certified events.
    pub cubic_breakpoints: Vec<Vec<CubicBezierRealBreakpoint>>,
    /// Positive-length line fragments.
    pub line_fragments: Vec<MixedCubicLineArrangementFragment>,
    /// Cubic restrictions between distinct source parameters.
    pub cubic_fragments: Vec<CubicBezierRealFragment>,
    /// Native endpoint incidence. An unresolved pair leaves successors
    /// unset and face and role lists empty. A true cubic equation permits
    /// walks if all possible contacts have native promotions. An unknown
    /// overlap still needs a traversal decision.
    pub cell_graph: CurveArrangementCellGraph,
    /// Cached exact facts for the retained schedule.
    pub facts: LineCubicBezierArrangementFacts,
}

/// Arrange retained line segments against retained cubic Beziers.
///
/// Ordering and topology require certified comparisons even under a
/// permissive policy. Inspect pair events and algebraic promotions to
/// distinguish represented candidates from actual fragment boundaries.
/// A strict comparison may retain a crossing even when its enclosure
/// crosses a segment endpoint. A projection with nonrational coefficients
/// can reuse a certified coordinate image through an exact affine map.
/// Missing coordinate evidence or an unresolved projection can still
/// prevent a split. A possible contact without a native promotion blocks walks.
/// Degenerate lines, unresolved split ordering, point equality, local
/// directions or required face areas can prevent a report.
/// Denied solver work or unavailable checked storage for a contact
/// aborts the schedule before it can publish incomplete evidence.
pub fn arrange_line_segments_with_cubic_beziers(
    lines: &[LinePathSegment],
    curves: &[CubicBezier],
    policy: PredicatePolicy,
) -> Result<LineCubicBezierArrangementReport, LineCubicBezierArrangementError> {
    let policy = policy.certified_only();
    reject_degenerate_lines(lines, policy)?;
    let mut line_breakpoints = seed_line_breakpoints(lines);
    let mut cubic_breakpoints = seed_cubic_breakpoints(curves);
    let mut events = Vec::new();
    let mut support_overlaps = Vec::new();
    let mut algebraic_breakpoints = Vec::new();
    let mut algebraic_overlap_breakpoints = Vec::new();

    for (line_index, line) in lines.iter().enumerate() {
        for (curve_index, curve) in curves.iter().enumerate() {
            let intersection = intersect_line_cubic_bezier(line, curve, policy);
            if let LineCubicBezierIntersectionClass::ContactFailure(reason) = intersection.class {
                return Err(LineCubicBezierArrangementError::ContactFailure(reason));
            }
            if intersection.class != LineCubicBezierIntersectionClass::Unknown {
                for event in &intersection.intersections {
                    insert_line_breakpoint(
                        &mut line_breakpoints[line_index],
                        line_index,
                        line,
                        event.point.clone(),
                        policy,
                    )?;
                    insert_cubic_breakpoint(
                        &mut cubic_breakpoints[curve_index],
                        curve_index,
                        event,
                        policy,
                    )?;
                }
            }
            algebraic_breakpoints.extend(
                retained_algebraic_breakpoints(
                    line_index,
                    line,
                    curve_index,
                    curve,
                    &intersection,
                    policy,
                )
                .map_err(LineCubicBezierArrangementError::ContactFailure)?,
            );
            if let Some(overlap) = &intersection.support_overlap {
                algebraic_overlap_breakpoints.extend(retained_algebraic_cubic_overlap_breakpoints(
                    line_index,
                    curve_index,
                    overlap,
                ));
                support_overlaps.push(LineCubicBezierSupportOverlapCandidate {
                    line: line_index,
                    curve: curve_index,
                    overlap: overlap.clone(),
                });
            }
            events.push(LineCubicBezierArrangementEvent {
                line: line_index,
                curve: curve_index,
                class: intersection.class,
                intersection,
            });
        }
    }

    let exact_algebraic_overlap_breakpoint_promotions =
        promote_exact_algebraic_cubic_overlap_breakpoints(
            &mut cubic_breakpoints,
            &algebraic_overlap_breakpoints,
            policy,
        )?;
    let exact_algebraic_breakpoint_promotions = promote_exact_algebraic_cubic_breakpoints(
        &mut line_breakpoints,
        &mut cubic_breakpoints,
        lines,
        curves,
        &algebraic_breakpoints,
        policy,
    )?;
    sort_and_dedup_line_breakpoints(&mut line_breakpoints, policy)?;
    sort_and_dedup_cubic_breakpoints(&mut cubic_breakpoints, policy)?;
    let algebraic_breakpoint_orders =
        algebraic_cubic_breakpoint_orders(&algebraic_breakpoints, policy)
            .map_err(LineCubicBezierArrangementError::ContactFailure)?;
    let algebraic_breakpoint_sequences =
        algebraic_cubic_breakpoint_sequences(&algebraic_breakpoints, &algebraic_breakpoint_orders);
    let algebraic_source_spans =
        algebraic_cubic_source_spans(&algebraic_breakpoints, &algebraic_breakpoint_sequences);
    let algebraic_overlap_breakpoint_orders =
        algebraic_cubic_overlap_breakpoint_orders(&algebraic_overlap_breakpoints, policy)
            .map_err(LineCubicBezierArrangementError::ContactFailure)?;
    let algebraic_overlap_breakpoint_sequences = algebraic_cubic_overlap_breakpoint_sequences(
        &algebraic_overlap_breakpoints,
        &algebraic_overlap_breakpoint_orders,
    );
    let algebraic_overlap_source_spans = algebraic_cubic_overlap_source_spans(
        &algebraic_overlap_breakpoints,
        &algebraic_overlap_breakpoint_sequences,
    );
    let algebraic_overlap_endpoint_envelopes = algebraic_cubic_overlap_endpoint_envelopes(
        lines,
        curves,
        &algebraic_overlap_breakpoints,
        &algebraic_overlap_source_spans,
        policy,
    );
    let algebraic_endpoint_envelopes = algebraic_cubic_endpoint_envelopes(
        lines,
        curves,
        &algebraic_breakpoints,
        &algebraic_source_spans,
        policy,
    );
    let line_fragments = build_line_fragments(&line_breakpoints, policy)?;
    let cubic_fragments = build_cubic_fragments(&cubic_breakpoints, curves, policy)?;
    let walk_mode = if cubic_events_allow_walks(&events, &exact_algebraic_breakpoint_promotions) {
        WalkMode::RequireAvailable
    } else {
        WalkMode::IncidenceOnly
    };
    let cell_graph =
        build_line_cubic_cell_graph(&line_fragments, &cubic_fragments, walk_mode, policy)
            .map_err(line_cubic_error_from_curve_cell_error)?;
    let facts = LineCubicBezierArrangementFacts {
        input_exact: input_exact_facts(lines, curves),
        fragment_exact: fragment_exact_facts(&line_fragments, &cubic_fragments),
    };

    Ok(LineCubicBezierArrangementReport {
        lines: lines.to_vec(),
        curves: curves.to_vec(),
        events,
        support_overlaps,
        algebraic_breakpoints,
        algebraic_overlap_breakpoints,
        algebraic_overlap_breakpoint_orders,
        algebraic_overlap_breakpoint_sequences,
        algebraic_overlap_source_spans,
        algebraic_overlap_endpoint_envelopes,
        exact_algebraic_overlap_breakpoint_promotions,
        exact_algebraic_breakpoint_promotions,
        algebraic_breakpoint_orders,
        algebraic_breakpoint_sequences,
        algebraic_source_spans,
        algebraic_endpoint_envelopes,
        line_breakpoints,
        cubic_breakpoints,
        line_fragments,
        cubic_fragments,
        cell_graph,
        facts,
    })
}

/// An unresolved pair can supply isolated contacts through a complete
/// true-cubic root list. Each root still capable of meeting the segment
/// needs its own promotion on both charts. The scheduler emits at most
/// one such receipt per root, in event order. Same-support inverses have
/// separate receipts and cannot establish the overlap itinerary.
pub(crate) fn cubic_events_allow_walks(
    events: &[LineCubicBezierArrangementEvent],
    promotions: &[LineCubicBezierExactAlgebraicBreakpointPromotion],
) -> bool {
    let mut receipts = promotions.iter();
    for event in events {
        if matches!(
            event.class,
            LineCubicBezierIntersectionClass::ContactFailure(_)
        ) {
            return false;
        }
        if event.class != LineCubicBezierIntersectionClass::Unknown {
            continue;
        }
        let roots = &event.intersection.algebraic_support_roots;
        if roots.is_empty() {
            return false;
        }
        for root in roots {
            if root.parameter_domain == LineCubicAlgebraicRootDomain::OutsideUnitInterval
                || root.point_image.segment_domain
                    == LineCubicAlgebraicPointDomain::OutsideSegmentBounds
            {
                continue;
            }
            if !receipts
                .next()
                .is_some_and(|p| p.line == event.line && p.curve == event.curve)
            {
                return false;
            }
        }
    }
    receipts.next().is_none()
}

/// Keep the graph index of any failed local ordering or area calculation.
/// Keep storage refusal distinct from an undecided predicate.
fn line_cubic_error_from_curve_cell_error(
    error: CurveArrangementCellError,
) -> LineCubicBezierArrangementError {
    match error {
        CurveArrangementCellError::UndecidablePointEquality => {
            LineCubicBezierArrangementError::UndecidablePointEquality
        }
        CurveArrangementCellError::UndecidableCellOrder { vertex } => {
            LineCubicBezierArrangementError::UndecidableCellOrder { vertex }
        }
        CurveArrangementCellError::UndecidableCellArea { edge } => {
            LineCubicBezierArrangementError::UndecidableCellArea { edge }
        }
        CurveArrangementCellError::StorageUnavailable => {
            LineCubicBezierArrangementError::StorageUnavailable
        }
    }
}

/// Refuse the first line with proved zero squared length or known coincident endpoints.
fn reject_degenerate_lines(
    lines: &[LinePathSegment],
    policy: PredicatePolicy,
) -> Result<(), LineCubicBezierArrangementError> {
    for (index, line) in lines.iter().enumerate() {
        if line.facts().known_degenerate == Some(true)
            || compare_reals(&line.length_squared(), &Real::zero(), policy).value()
                == Some(Ordering::Equal)
        {
            return Err(LineCubicBezierArrangementError::DegenerateLine { line: index });
        }
    }
    Ok(())
}

/// Start each line chart with the original endpoints and projection ratios.
fn seed_line_breakpoints(
    lines: &[LinePathSegment],
) -> Vec<Vec<MixedCubicLineArrangementBreakpoint>> {
    lines
        .iter()
        .enumerate()
        .map(|(line_index, line)| {
            vec![
                line_breakpoint(line_index, line, line.start().clone()),
                line_breakpoint(line_index, line, line.end().clone()),
            ]
        })
        .collect()
}

/// Retain parameters zero and one separately even when the cubic closes.
fn seed_cubic_breakpoints(curves: &[CubicBezier]) -> Vec<Vec<CubicBezierRealBreakpoint>> {
    curves
        .iter()
        .enumerate()
        .map(|(curve_index, curve)| {
            vec![
                CubicBezierRealBreakpoint {
                    curve: curve_index,
                    parameter: Real::zero(),
                    point: curve.start().clone(),
                },
                CubicBezierRealBreakpoint {
                    curve: curve_index,
                    parameter: Real::one(),
                    point: curve.end().clone(),
                },
            ]
        })
        .collect()
}

/// Project each selected visit onto the line and retain certified joint-domain
/// candidates. Check for a refused projection before excluding any visit.
fn retained_algebraic_breakpoints(
    line_index: usize,
    line: &LinePathSegment,
    curve_index: usize,
    curve: &CubicBezier,
    intersection: &LineCubicBezierIntersectionReport,
    policy: PredicatePolicy,
) -> Result<Vec<LineCubicBezierAlgebraicBreakpoint>, BezierContactFailure> {
    let mut retained = Vec::new();
    for root in &intersection.algebraic_support_roots {
        let Some(line_parameter) = algebraic_line_parameter_image(line, curve, root, policy) else {
            continue;
        };
        BezierContactFailure::check_image(&line_parameter)?;
        let domain = classify_algebraic_breakpoint_domain(root, &line_parameter, policy)?;
        if domain == LineCubicBezierAlgebraicBreakpointDomain::InsideLineAndCurve {
            retained.push(LineCubicBezierAlgebraicBreakpoint {
                line: line_index,
                curve: curve_index,
                cubic_parameter: root.parameter.clone(),
                point_image: root.point_image.clone(),
                line_parameter,
                domain,
            });
        }
    }
    Ok(retained)
}

/// Expand each endpoint equation in discovery order. Attach the fixed point and
/// directed line parameter to every inverse root, preserving even those outside the
/// cubic.
fn retained_algebraic_cubic_overlap_breakpoints(
    line_index: usize,
    curve_index: usize,
    overlap: &LineCubicBezierSupportOverlap,
) -> Vec<LineCubicBezierAlgebraicOverlapBreakpoint> {
    let mut retained = Vec::new();
    for boundary in &overlap.inverse_boundary_roots {
        let point = point_from_axis(overlap.axis, overlap.fixed.clone(), boundary.value.clone());
        let line_parameter = match boundary.source {
            LineCubicBezierInverseBoundarySource::SegmentStart => Real::zero(),
            LineCubicBezierInverseBoundarySource::SegmentEnd => Real::one(),
        };
        for root in &boundary.roots {
            retained.push(LineCubicBezierAlgebraicOverlapBreakpoint {
                line: line_index,
                curve: curve_index,
                boundary_source: boundary.source,
                boundary_value: boundary.value.clone(),
                point: point.clone(),
                line_parameter: line_parameter.clone(),
                cubic_parameter: root.parameter.clone(),
                cubic_parameter_domain: root.parameter_domain,
                domain: classify_algebraic_cubic_overlap_breakpoint_domain(root),
            });
        }
    }
    retained
}

/// The line endpoint belongs to the segment by construction. Transfer only the inverse
/// parameter decision.
fn classify_algebraic_cubic_overlap_breakpoint_domain(
    root: &LineCubicBezierAlgebraicInverseRoot,
) -> LineCubicBezierAlgebraicOverlapBreakpointDomain {
    match root.parameter_domain {
        LineCubicAlgebraicRootDomain::InsideUnitInterval => {
            LineCubicBezierAlgebraicOverlapBreakpointDomain::InsideLineAndCurve
        }
        LineCubicAlgebraicRootDomain::OutsideUnitInterval => {
            LineCubicBezierAlgebraicOverlapBreakpointDomain::OutsideCubic
        }
        LineCubicAlgebraicRootDomain::Unknown => {
            LineCubicBezierAlgebraicOverlapBreakpointDomain::Unknown
        }
    }
}

/// Place the varying coordinate on its certified axial support.
fn point_from_axis(axis: Axis, fixed: Real, varying: Real) -> Point2 {
    match axis {
        Axis::X => Point2::new(varying, fixed),
        Axis::Y => Point2::new(fixed, varying),
    }
}

/// Replay only in-domain point witnesses. Their line endpoints are already present. Keep
/// one receipt per successful insertion or duplicate.
fn promote_exact_algebraic_cubic_overlap_breakpoints(
    cubic_breakpoints: &mut [Vec<CubicBezierRealBreakpoint>],
    algebraic_overlap_breakpoints: &[LineCubicBezierAlgebraicOverlapBreakpoint],
    policy: PredicatePolicy,
) -> Result<
    Vec<LineCubicBezierExactAlgebraicOverlapBreakpointPromotion>,
    LineCubicBezierArrangementError,
> {
    let mut promotions = Vec::new();
    for (index, breakpoint) in algebraic_overlap_breakpoints.iter().enumerate() {
        if breakpoint.domain != LineCubicBezierAlgebraicOverlapBreakpointDomain::InsideLineAndCurve
        {
            continue;
        }
        let Some(parameter) = breakpoint.cubic_parameter.interval.exact_root.clone() else {
            continue;
        };
        insert_exact_cubic_breakpoint(
            &mut cubic_breakpoints[breakpoint.curve],
            breakpoint.curve,
            parameter.clone(),
            breakpoint.point.clone(),
            policy,
        )?;
        promotions.push(LineCubicBezierExactAlgebraicOverlapBreakpointPromotion {
            algebraic_overlap_breakpoint: index,
            curve: breakpoint.curve,
            parameter,
            point: breakpoint.point.clone(),
        });
    }
    Ok(promotions)
}

/// Try each in-domain root once in report order. Require the native line parameter and
/// both point coordinates to lie within the retained image bounds before splitting both
/// sources.
fn promote_exact_algebraic_cubic_breakpoints(
    line_breakpoints: &mut [Vec<MixedCubicLineArrangementBreakpoint>],
    cubic_breakpoints: &mut [Vec<CubicBezierRealBreakpoint>],
    lines: &[LinePathSegment],
    curves: &[CubicBezier],
    algebraic_breakpoints: &[LineCubicBezierAlgebraicBreakpoint],
    policy: PredicatePolicy,
) -> Result<Vec<LineCubicBezierExactAlgebraicBreakpointPromotion>, LineCubicBezierArrangementError>
{
    let mut promotions = Vec::new();
    for (index, breakpoint) in algebraic_breakpoints.iter().enumerate() {
        if breakpoint.domain != LineCubicBezierAlgebraicBreakpointDomain::InsideLineAndCurve {
            continue;
        }
        let Some(cubic_parameter) = breakpoint.cubic_parameter.exact_point_witness().cloned()
        else {
            continue;
        };
        let Some(line_parameter) = exact_cubic_line_parameter(
            &lines[breakpoint.line],
            &curves[breakpoint.curve],
            &cubic_parameter,
        ) else {
            continue;
        };
        if !exact_value_inside_transformed_image(
            &breakpoint.line_parameter,
            &line_parameter,
            policy,
        ) {
            continue;
        }
        let point = eval_cubic_real(&curves[breakpoint.curve], &cubic_parameter);
        if !exact_point_inside_algebraic_image(&breakpoint.point_image, &point, policy) {
            continue;
        }

        insert_line_breakpoint(
            &mut line_breakpoints[breakpoint.line],
            breakpoint.line,
            &lines[breakpoint.line],
            point.clone(),
            policy,
        )?;
        insert_exact_cubic_breakpoint(
            &mut cubic_breakpoints[breakpoint.curve],
            breakpoint.curve,
            cubic_parameter.clone(),
            point.clone(),
            policy,
        )?;
        promotions.push(LineCubicBezierExactAlgebraicBreakpointPromotion {
            algebraic_breakpoint: index,
            line: breakpoint.line,
            curve: breakpoint.curve,
            cubic_parameter,
            line_parameter,
            point,
        });
    }
    Ok(promotions)
}

/// Evaluate the normalized projection polynomial, declining unavailable coefficients.
fn exact_cubic_line_parameter(
    line: &LinePathSegment,
    curve: &CubicBezier,
    parameter: &Real,
) -> Option<Real> {
    let coefficients = cubic_line_parameter_polynomial(line, curve)?;
    Some(evaluate_real_polynomial(&coefficients, parameter))
}

/// Apply Horner evaluation to ascending powers. The empty list represents zero.
fn evaluate_real_polynomial(coefficients: &[Real], value: &Real) -> Real {
    coefficients
        .iter()
        .rev()
        .fold(Real::zero(), |accumulator, coefficient| {
            accumulator * value.clone() + coefficient.clone()
        })
}

/// Require both coordinate bounds to contain the evaluated native point.
fn exact_point_inside_algebraic_image(
    point_image: &LineCubicBezierAlgebraicPointImage,
    point: &Point2,
    policy: PredicatePolicy,
) -> bool {
    exact_value_inside_transformed_image(&point_image.x, &point.x, policy)
        && exact_value_inside_transformed_image(&point_image.y, &point.y, policy)
}

/// Require a successful polynomial image and check its enclosing interval.
fn exact_value_inside_transformed_image(
    image: &AlgebraicRootPolynomialImageReport,
    value: &Real,
    policy: PredicatePolicy,
) -> bool {
    let Some(representation) = transformed_image_representation(image) else {
        return false;
    };
    exact_value_inside_interval(
        value,
        &representation.interval.lower,
        &representation.interval.upper,
        policy,
    )
}

/// Test inclusive bounds and decline either unresolved comparison.
fn exact_value_inside_interval(
    value: &Real,
    lower_bound: &Real,
    upper_bound: &Real,
    policy: PredicatePolicy,
) -> bool {
    let lower = compare_reals(value, lower_bound, policy).value();
    let upper = compare_reals(value, upper_bound, policy).value();
    matches!(lower, Some(Ordering::Equal | Ordering::Greater))
        && matches!(upper, Some(Ordering::Equal | Ordering::Less))
}

/// Compare each pair of in-domain inverse visits once. Record both orders if they
/// share both sources and omit pairs with neither source in common.
fn algebraic_cubic_overlap_breakpoint_orders(
    breakpoints: &[LineCubicBezierAlgebraicOverlapBreakpoint],
    policy: PredicatePolicy,
) -> Result<Vec<LineCubicBezierAlgebraicOverlapBreakpointOrder>, BezierContactFailure> {
    let mut orders = Vec::new();
    for left in 0..breakpoints.len() {
        for right in (left + 1)..breakpoints.len() {
            if !algebraic_cubic_overlap_breakpoint_is_in_domain(&breakpoints[left])
                || !algebraic_cubic_overlap_breakpoint_is_in_domain(&breakpoints[right])
            {
                continue;
            }
            let cubic_order = (breakpoints[left].curve == breakpoints[right].curve)
                .then(|| {
                    compare_algebraic_cubic_overlap_parameters(
                        &breakpoints[left].cubic_parameter,
                        &breakpoints[right].cubic_parameter,
                        policy,
                    )
                })
                .transpose()?;
            let line_order = (breakpoints[left].line == breakpoints[right].line).then(|| {
                compare_exact_cubic_overlap_line_parameters(
                    &breakpoints[left].line_parameter,
                    &breakpoints[right].line_parameter,
                    policy,
                )
            });
            if cubic_order.is_some() || line_order.is_some() {
                orders.push(LineCubicBezierAlgebraicOverlapBreakpointOrder {
                    left,
                    right,
                    cubic_order,
                    line_order,
                });
            }
        }
    }
    Ok(orders)
}

/// Admit only visits proved to lie on the finite cubic and segment.
fn algebraic_cubic_overlap_breakpoint_is_in_domain(
    breakpoint: &LineCubicBezierAlgebraicOverlapBreakpoint,
) -> bool {
    breakpoint.domain == LineCubicBezierAlgebraicOverlapBreakpointDomain::InsideLineAndCurve
}

/// Group admitted inverse indices by source. Emit cubic groups then line groups in
/// ascending input index, preserving discovery order within each until certified.
fn algebraic_cubic_overlap_breakpoint_sequences(
    breakpoints: &[LineCubicBezierAlgebraicOverlapBreakpoint],
    orders: &[LineCubicBezierAlgebraicOverlapBreakpointOrder],
) -> Vec<LineCubicBezierAlgebraicOverlapBreakpointSequence> {
    let mut curve_breakpoints: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    let mut line_breakpoints: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (index, breakpoint) in breakpoints.iter().enumerate() {
        if !algebraic_cubic_overlap_breakpoint_is_in_domain(breakpoint) {
            continue;
        }
        curve_breakpoints
            .entry(breakpoint.curve)
            .or_default()
            .push(index);
        line_breakpoints
            .entry(breakpoint.line)
            .or_default()
            .push(index);
    }

    let mut sequences = Vec::new();
    for (curve, indices) in curve_breakpoints {
        sequences.push(algebraic_cubic_overlap_breakpoint_sequence_for_source(
            LineCubicBezierAlgebraicOverlapBreakpointSequenceSource::Curve(curve),
            indices,
            orders,
        ));
    }
    for (line, indices) in line_breakpoints {
        sequences.push(algebraic_cubic_overlap_breakpoint_sequence_for_source(
            LineCubicBezierAlgebraicOverlapBreakpointSequenceSource::Line(line),
            indices,
            orders,
        ));
    }
    sequences
}

/// Check every inverse pair for missing, unknown or equal order. Sort by the recorded
/// comparisons only when no pair blocks the sequence.
fn algebraic_cubic_overlap_breakpoint_sequence_for_source(
    source: LineCubicBezierAlgebraicOverlapBreakpointSequenceSource,
    mut indices: Vec<usize>,
    orders: &[LineCubicBezierAlgebraicOverlapBreakpointOrder],
) -> LineCubicBezierAlgebraicOverlapBreakpointSequence {
    let mut blockers = Vec::new();
    for left_index in 0..indices.len() {
        for right_index in (left_index + 1)..indices.len() {
            let left = indices[left_index];
            let right = indices[right_index];
            match algebraic_cubic_overlap_order_between(source, left, right, orders) {
                Some(LineCubicBezierAlgebraicOverlapBreakpointOrderClass::Before)
                | Some(LineCubicBezierAlgebraicOverlapBreakpointOrderClass::After) => {}
                Some(LineCubicBezierAlgebraicOverlapBreakpointOrderClass::Equal) => {
                    blockers.push(
                        LineCubicBezierAlgebraicOverlapBreakpointSequenceBlocker::EqualOrder {
                            left,
                            right,
                        },
                    );
                }
                Some(LineCubicBezierAlgebraicOverlapBreakpointOrderClass::Unknown) => {
                    blockers.push(
                        LineCubicBezierAlgebraicOverlapBreakpointSequenceBlocker::UnknownOrder {
                            left,
                            right,
                        },
                    );
                }
                None => {
                    blockers.push(
                        LineCubicBezierAlgebraicOverlapBreakpointSequenceBlocker::MissingOrder {
                            left,
                            right,
                        },
                    );
                }
            }
        }
    }

    let class = if blockers.is_empty() {
        indices.sort_by(|left, right| {
            algebraic_cubic_overlap_ordering_for_sort(source, *left, *right, orders)
                .expect("algebraic overlap source order was certified before sorting")
        });
        LineCubicBezierAlgebraicOverlapBreakpointSequenceClass::Ordered
    } else {
        LineCubicBezierAlgebraicOverlapBreakpointSequenceClass::Ambiguous
    };

    LineCubicBezierAlgebraicOverlapBreakpointSequence {
        source,
        breakpoints: indices,
        class,
        blockers,
    }
}

/// Translate a directed inverse comparison for sorting. An index equals itself.
/// Missing or undecided evidence cannot supply a comparator.
fn algebraic_cubic_overlap_ordering_for_sort(
    source: LineCubicBezierAlgebraicOverlapBreakpointSequenceSource,
    left: usize,
    right: usize,
    orders: &[LineCubicBezierAlgebraicOverlapBreakpointOrder],
) -> Option<Ordering> {
    if left == right {
        return Some(Ordering::Equal);
    }
    match algebraic_cubic_overlap_order_between(source, left, right, orders)? {
        LineCubicBezierAlgebraicOverlapBreakpointOrderClass::Before => Some(Ordering::Less),
        LineCubicBezierAlgebraicOverlapBreakpointOrderClass::After => Some(Ordering::Greater),
        LineCubicBezierAlgebraicOverlapBreakpointOrderClass::Equal => Some(Ordering::Equal),
        LineCubicBezierAlgebraicOverlapBreakpointOrderClass::Unknown => None,
    }
}

/// Search the inverse pair records in either direction and orient the result from
/// left to right. An absent source order remains absent.
fn algebraic_cubic_overlap_order_between(
    source: LineCubicBezierAlgebraicOverlapBreakpointSequenceSource,
    left: usize,
    right: usize,
    orders: &[LineCubicBezierAlgebraicOverlapBreakpointOrder],
) -> Option<LineCubicBezierAlgebraicOverlapBreakpointOrderClass> {
    let direct = orders
        .iter()
        .find(|order| order.left == left && order.right == right)
        .and_then(|order| algebraic_cubic_overlap_order_for_source(source, order));
    if direct.is_some() {
        return direct;
    }
    orders
        .iter()
        .find(|order| order.left == right && order.right == left)
        .and_then(|order| algebraic_cubic_overlap_order_for_source(source, order))
        .map(reverse_algebraic_cubic_overlap_order)
}

/// Pick the line endpoint order or the cubic inverse order for this sequence.
fn algebraic_cubic_overlap_order_for_source(
    source: LineCubicBezierAlgebraicOverlapBreakpointSequenceSource,
    order: &LineCubicBezierAlgebraicOverlapBreakpointOrder,
) -> Option<LineCubicBezierAlgebraicOverlapBreakpointOrderClass> {
    match source {
        LineCubicBezierAlgebraicOverlapBreakpointSequenceSource::Line(_) => order.line_order,
        LineCubicBezierAlgebraicOverlapBreakpointSequenceSource::Curve(_) => order.cubic_order,
    }
}

/// Swap strict directions while preserving ties and uncertainty on a reversed lookup.
fn reverse_algebraic_cubic_overlap_order(
    order: LineCubicBezierAlgebraicOverlapBreakpointOrderClass,
) -> LineCubicBezierAlgebraicOverlapBreakpointOrderClass {
    match order {
        LineCubicBezierAlgebraicOverlapBreakpointOrderClass::Before => {
            LineCubicBezierAlgebraicOverlapBreakpointOrderClass::After
        }
        LineCubicBezierAlgebraicOverlapBreakpointOrderClass::After => {
            LineCubicBezierAlgebraicOverlapBreakpointOrderClass::Before
        }
        LineCubicBezierAlgebraicOverlapBreakpointOrderClass::Equal => {
            LineCubicBezierAlgebraicOverlapBreakpointOrderClass::Equal
        }
        LineCubicBezierAlgebraicOverlapBreakpointOrderClass::Unknown => {
            LineCubicBezierAlgebraicOverlapBreakpointOrderClass::Unknown
        }
    }
}

/// Pad each strictly ordered inverse sequence with the source endpoints. Retain outer
/// parameter bounds for each adjacent pair with both selections available.
fn algebraic_cubic_overlap_source_spans(
    breakpoints: &[LineCubicBezierAlgebraicOverlapBreakpoint],
    sequences: &[LineCubicBezierAlgebraicOverlapBreakpointSequence],
) -> Vec<LineCubicBezierAlgebraicOverlapSourceSpan> {
    let mut spans = Vec::new();
    for sequence in sequences {
        if sequence.class != LineCubicBezierAlgebraicOverlapBreakpointSequenceClass::Ordered {
            continue;
        }
        let mut boundaries = Vec::with_capacity(sequence.breakpoints.len() + 2);
        boundaries.push(LineCubicBezierAlgebraicOverlapSourceSpanBoundary::SourceStart);
        boundaries.extend(
            sequence
                .breakpoints
                .iter()
                .copied()
                .map(LineCubicBezierAlgebraicOverlapSourceSpanBoundary::Breakpoint),
        );
        boundaries.push(LineCubicBezierAlgebraicOverlapSourceSpanBoundary::SourceEnd);

        for pair in boundaries.windows(2) {
            let Some((parameter_lower, _)) =
                algebraic_cubic_overlap_boundary_interval(sequence.source, pair[0], breakpoints)
            else {
                continue;
            };
            let Some((_, parameter_upper)) =
                algebraic_cubic_overlap_boundary_interval(sequence.source, pair[1], breakpoints)
            else {
                continue;
            };
            spans.push(LineCubicBezierAlgebraicOverlapSourceSpan {
                source: sequence.source,
                left: pair[0],
                right: pair[1],
                parameter_lower,
                parameter_upper,
            });
        }
    }
    spans
}

/// Use singleton bounds for source and line endpoints and the selected isolator for a
/// cubic inverse. Missing indices yield no interval.
fn algebraic_cubic_overlap_boundary_interval(
    source: LineCubicBezierAlgebraicOverlapBreakpointSequenceSource,
    boundary: LineCubicBezierAlgebraicOverlapSourceSpanBoundary,
    breakpoints: &[LineCubicBezierAlgebraicOverlapBreakpoint],
) -> Option<(Real, Real)> {
    match boundary {
        LineCubicBezierAlgebraicOverlapSourceSpanBoundary::SourceStart => {
            Some((Real::zero(), Real::zero()))
        }
        LineCubicBezierAlgebraicOverlapSourceSpanBoundary::SourceEnd => {
            Some((Real::one(), Real::one()))
        }
        LineCubicBezierAlgebraicOverlapSourceSpanBoundary::Breakpoint(index) => match source {
            LineCubicBezierAlgebraicOverlapBreakpointSequenceSource::Curve(_) => {
                let interval = &breakpoints.get(index)?.cubic_parameter.interval;
                Some((interval.lower.clone(), interval.upper.clone()))
            }
            LineCubicBezierAlgebraicOverlapBreakpointSequenceSource::Line(_) => {
                let parameter = &breakpoints.get(index)?.line_parameter;
                Some((parameter.clone(), parameter.clone()))
            }
        },
    }
}

/// Enclose each pair of endpoint images and all relevant cubic stationary points.
/// Skip only spans whose references or required comparisons fail.
fn algebraic_cubic_overlap_endpoint_envelopes(
    lines: &[LinePathSegment],
    curves: &[CubicBezier],
    breakpoints: &[LineCubicBezierAlgebraicOverlapBreakpoint],
    spans: &[LineCubicBezierAlgebraicOverlapSourceSpan],
    policy: PredicatePolicy,
) -> Vec<LineCubicBezierAlgebraicOverlapEndpointEnvelope> {
    spans
        .iter()
        .enumerate()
        .filter_map(|(span_index, span)| {
            let left = algebraic_cubic_overlap_boundary_point_interval(
                span.source,
                span.left,
                lines,
                curves,
                breakpoints,
            )?;
            let right = algebraic_cubic_overlap_boundary_point_interval(
                span.source,
                span.right,
                lines,
                curves,
                breakpoints,
            )?;
            let mut points = vec![left, right];
            if let LineCubicBezierAlgebraicOverlapBreakpointSequenceSource::Curve(curve_index) =
                span.source
            {
                points.extend(algebraic_cubic_interval_interior_extrema(
                    curves.get(curve_index)?,
                    &span.parameter_lower,
                    &span.parameter_upper,
                    policy,
                )?);
            }
            let (x_lower, x_upper, y_lower, y_upper) =
                certified_point_interval_bounds(&points, policy)?;
            Some(LineCubicBezierAlgebraicOverlapEndpointEnvelope {
                span: span_index,
                x_lower,
                x_upper,
                y_lower,
                y_upper,
            })
        })
        .collect()
}

/// Recover a singleton from the referenced source endpoint or the segment endpoint
/// that generated the inverse equation. Invalid indices yield no box.
fn algebraic_cubic_overlap_boundary_point_interval(
    source: LineCubicBezierAlgebraicOverlapBreakpointSequenceSource,
    boundary: LineCubicBezierAlgebraicOverlapSourceSpanBoundary,
    lines: &[LinePathSegment],
    curves: &[CubicBezier],
    breakpoints: &[LineCubicBezierAlgebraicOverlapBreakpoint],
) -> Option<CubicPointInterval> {
    match boundary {
        LineCubicBezierAlgebraicOverlapSourceSpanBoundary::SourceStart => match source {
            LineCubicBezierAlgebraicOverlapBreakpointSequenceSource::Line(line) => {
                point_exact_interval(lines.get(line)?.start())
            }
            LineCubicBezierAlgebraicOverlapBreakpointSequenceSource::Curve(curve) => {
                point_exact_interval(curves.get(curve)?.start())
            }
        },
        LineCubicBezierAlgebraicOverlapSourceSpanBoundary::SourceEnd => match source {
            LineCubicBezierAlgebraicOverlapBreakpointSequenceSource::Line(line) => {
                point_exact_interval(lines.get(line)?.end())
            }
            LineCubicBezierAlgebraicOverlapBreakpointSequenceSource::Curve(curve) => {
                point_exact_interval(curves.get(curve)?.end())
            }
        },
        LineCubicBezierAlgebraicOverlapSourceSpanBoundary::Breakpoint(index) => {
            point_exact_interval(&breakpoints.get(index)?.point)
        }
    }
}

/// Map the selected visit to dot(B(t)−A,D)/dot(D,D). Keep the
/// projection polynomial even when its coefficients require a different
/// proof. On an unsupported scalar map, use the support incidence
/// and one varying coordinate to transport its selected root. Failed
/// coefficient division yields no report. No resource refusal is retried.
fn algebraic_line_parameter_image(
    line: &LinePathSegment,
    curve: &CubicBezier,
    root: &LineCubicBezierAlgebraicSupportRoot,
    policy: PredicatePolicy,
) -> Option<AlgebraicRootPolynomialImageReport> {
    let coefficients = cubic_line_parameter_polynomial(line, curve)?;
    let projection =
        transform_algebraic_root_polynomial_image(&root.parameter, &coefficients, policy);
    if projection.status != AlgebraicRootPolynomialImageStatus::UnsupportedScalarRepresentation {
        return Some(projection);
    }

    // The support equation proves B(t) = A + sD at this selection.
    // A single varying coordinate therefore gives the very same s,
    // including when the segment runs backwards. The coordinate image
    // carries the original root identifiers through the affine transport.
    let (image, start, end) = match line.facts().axis_aligned {
        Some(Axis::Y) => (&root.point_image.y, &line.start().y, &line.end().y),
        Some(Axis::X) | None => (&root.point_image.x, &line.start().x, &line.end().x),
    };
    let Some(coordinate) = transformed_image_representation(image) else {
        return Some(projection);
    };
    let Ok(scale) = Real::one() / (end - start) else {
        return Some(projection);
    };
    let offset = -start * &scale;
    let affine = transform_algebraic_root_affine(coordinate, scale, offset, policy);
    use AlgebraicRootAffineTransformStatus as Affine;
    use AlgebraicRootPolynomialImageStatus as Image;
    let status = match affine.status {
        Affine::Transformed => Image::Transformed,
        Affine::StorageUnavailable => Image::StorageUnavailable,
        Affine::BudgetExhausted => Image::BudgetExhausted,
        Affine::InvalidEvidence => Image::InvalidEvidence,
        Affine::InvalidTransformedEvidence => Image::InvalidTransformedEvidence,
        Affine::Undecided | Affine::ZeroScale => Image::Undecided,
    };
    Some(AlgebraicRootPolynomialImageReport {
        status,
        image_coefficients: projection.image_coefficients,
        representation: affine.representation,
        message: affine.message,
    })
}

/// For direction D and origin A form dot(B(t)−A,D)/dot(D,D) in ascending powers.
/// Decline any failed division by the squared length.
fn cubic_line_parameter_polynomial(
    line: &LinePathSegment,
    curve: &CubicBezier,
) -> Option<Vec<Real>> {
    let dx = line.end().x.clone() - line.start().x.clone();
    let dy = line.end().y.clone() - line.start().y.clone();
    let denominator = dx.clone() * dx.clone() + dy.clone() * dy.clone();
    let x = cubic_coordinate_power_coefficients(
        &curve.start().x,
        &curve.control0().x,
        &curve.control1().x,
        &curve.end().x,
    );
    let y = cubic_coordinate_power_coefficients(
        &curve.start().y,
        &curve.control0().y,
        &curve.control1().y,
        &curve.end().y,
    );
    let mut numerator = Vec::with_capacity(4);
    for index in 0..4 {
        let x_coefficient = if index == 0 {
            x[index].clone() - line.start().x.clone()
        } else {
            x[index].clone()
        };
        let y_coefficient = if index == 0 {
            y[index].clone() - line.start().y.clone()
        } else {
            y[index].clone()
        };
        numerator.push(x_coefficient * dx.clone() + y_coefficient * dy.clone());
    }
    numerator
        .into_iter()
        .map(|coefficient| coefficient / denominator.clone())
        .collect::<Result<Vec<_>, _>>()
        .ok()
}

/// Convert four Bernstein ordinates to ascending power coefficients for the
/// projection.
fn cubic_coordinate_power_coefficients(p0: &Real, p1: &Real, p2: &Real, p3: &Real) -> [Real; 4] {
    [
        p0.clone(),
        Real::from(3) * (p1.clone() - p0.clone()),
        Real::from(3) * p0.clone() - Real::from(6) * p1.clone() + Real::from(3) * p2.clone(),
        -p0.clone() + Real::from(3) * p1.clone() - Real::from(3) * p2.clone() + p3.clone(),
    ]
}

/// Require curve parameter, point image and projected parameter to agree on inclusion. Any
/// proved exclusion rules out a visit.
fn classify_algebraic_breakpoint_domain(
    root: &LineCubicBezierAlgebraicSupportRoot,
    line_parameter: &AlgebraicRootPolynomialImageReport,
    policy: PredicatePolicy,
) -> Result<LineCubicBezierAlgebraicBreakpointDomain, BezierContactFailure> {
    let line_domain = match transformed_image_representation(line_parameter) {
        Some(root) => image_in_closed_interval(root, &Real::zero(), &Real::one(), policy)?,
        None => None,
    };
    let domain = match (
        root.parameter_domain,
        root.point_image.segment_domain,
        line_domain,
    ) {
        (
            LineCubicAlgebraicRootDomain::InsideUnitInterval,
            LineCubicAlgebraicPointDomain::InsideSegmentBounds,
            Some(true),
        ) => LineCubicBezierAlgebraicBreakpointDomain::InsideLineAndCurve,
        (LineCubicAlgebraicRootDomain::OutsideUnitInterval, _, _)
        | (_, LineCubicAlgebraicPointDomain::OutsideSegmentBounds, _)
        | (_, _, Some(false)) => LineCubicBezierAlgebraicBreakpointDomain::OutsideLineOrCurve,
        _ => LineCubicBezierAlgebraicBreakpointDomain::Unknown,
    };
    Ok(domain)
}

/// Visit each support pair once. Compare shared cubic parameters and shared line
/// projections independently, omitting pairs on unrelated sources.
fn algebraic_cubic_breakpoint_orders(
    breakpoints: &[LineCubicBezierAlgebraicBreakpoint],
    policy: PredicatePolicy,
) -> Result<Vec<LineCubicBezierAlgebraicBreakpointOrder>, BezierContactFailure> {
    let mut orders = Vec::new();
    for left in 0..breakpoints.len() {
        for right in (left + 1)..breakpoints.len() {
            let cubic_order = (breakpoints[left].curve == breakpoints[right].curve)
                .then(|| {
                    compare_algebraic_cubic_parameters(
                        &breakpoints[left].cubic_parameter,
                        &breakpoints[right].cubic_parameter,
                        policy,
                    )
                })
                .transpose()?;
            let line_order = (breakpoints[left].line == breakpoints[right].line)
                .then(|| {
                    compare_algebraic_polynomial_images(
                        &breakpoints[left].line_parameter,
                        &breakpoints[right].line_parameter,
                        policy,
                    )
                })
                .transpose()?;
            if cubic_order.is_some() || line_order.is_some() {
                orders.push(LineCubicBezierAlgebraicBreakpointOrder {
                    left,
                    right,
                    cubic_order,
                    line_order,
                });
            }
        }
    }
    Ok(orders)
}

/// Collect support indices by input cubic, then by input line. Each group begins in
/// discovery order and has its own ordering decision.
fn algebraic_cubic_breakpoint_sequences(
    breakpoints: &[LineCubicBezierAlgebraicBreakpoint],
    orders: &[LineCubicBezierAlgebraicBreakpointOrder],
) -> Vec<LineCubicBezierAlgebraicBreakpointSequence> {
    let mut curve_breakpoints: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    let mut line_breakpoints: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (index, breakpoint) in breakpoints.iter().enumerate() {
        curve_breakpoints
            .entry(breakpoint.curve)
            .or_default()
            .push(index);
        line_breakpoints
            .entry(breakpoint.line)
            .or_default()
            .push(index);
    }

    let mut sequences = Vec::new();
    for (curve, indices) in curve_breakpoints {
        sequences.push(algebraic_cubic_breakpoint_sequence_for_source(
            LineCubicBezierAlgebraicBreakpointSequenceSource::Curve(curve),
            indices,
            orders,
        ));
    }
    for (line, indices) in line_breakpoints {
        sequences.push(algebraic_cubic_breakpoint_sequence_for_source(
            LineCubicBezierAlgebraicBreakpointSequenceSource::Line(line),
            indices,
            orders,
        ));
    }
    sequences
}

/// Accumulate all ties and unresolved comparisons before sorting. A single blocker
/// preserves the entire original support sequence.
fn algebraic_cubic_breakpoint_sequence_for_source(
    source: LineCubicBezierAlgebraicBreakpointSequenceSource,
    mut indices: Vec<usize>,
    orders: &[LineCubicBezierAlgebraicBreakpointOrder],
) -> LineCubicBezierAlgebraicBreakpointSequence {
    let mut blockers = Vec::new();
    for left_index in 0..indices.len() {
        for right_index in (left_index + 1)..indices.len() {
            let left = indices[left_index];
            let right = indices[right_index];
            match algebraic_cubic_order_between(source, left, right, orders) {
                Some(LineCubicBezierAlgebraicBreakpointOrderClass::Before)
                | Some(LineCubicBezierAlgebraicBreakpointOrderClass::After) => {}
                Some(LineCubicBezierAlgebraicBreakpointOrderClass::Equal) => {
                    blockers.push(
                        LineCubicBezierAlgebraicBreakpointSequenceBlocker::EqualOrder {
                            left,
                            right,
                        },
                    );
                }
                Some(LineCubicBezierAlgebraicBreakpointOrderClass::Unknown) => {
                    blockers.push(
                        LineCubicBezierAlgebraicBreakpointSequenceBlocker::UnknownOrder {
                            left,
                            right,
                        },
                    );
                }
                None => {
                    blockers.push(
                        LineCubicBezierAlgebraicBreakpointSequenceBlocker::MissingOrder {
                            left,
                            right,
                        },
                    );
                }
            }
        }
    }

    let class = if blockers.is_empty() {
        indices.sort_by(|left, right| {
            algebraic_cubic_ordering_for_sort(source, *left, *right, orders)
                .expect("algebraic source order was certified before sorting")
        });
        LineCubicBezierAlgebraicBreakpointSequenceClass::Ordered
    } else {
        LineCubicBezierAlgebraicBreakpointSequenceClass::Ambiguous
    };

    LineCubicBezierAlgebraicBreakpointSequence {
        source,
        breakpoints: indices,
        class,
        blockers,
    }
}

/// Map the recorded support order to a comparator, handling identity directly and
/// refusing absent or undecided evidence.
fn algebraic_cubic_ordering_for_sort(
    source: LineCubicBezierAlgebraicBreakpointSequenceSource,
    left: usize,
    right: usize,
    orders: &[LineCubicBezierAlgebraicBreakpointOrder],
) -> Option<Ordering> {
    if left == right {
        return Some(Ordering::Equal);
    }
    match algebraic_cubic_order_between(source, left, right, orders)? {
        LineCubicBezierAlgebraicBreakpointOrderClass::Before => Some(Ordering::Less),
        LineCubicBezierAlgebraicBreakpointOrderClass::After => Some(Ordering::Greater),
        LineCubicBezierAlgebraicBreakpointOrderClass::Equal => Some(Ordering::Equal),
        LineCubicBezierAlgebraicBreakpointOrderClass::Unknown => None,
    }
}

/// Find a support pair in either orientation and return its order on the requested
/// source, reversing a backward match.
fn algebraic_cubic_order_between(
    source: LineCubicBezierAlgebraicBreakpointSequenceSource,
    left: usize,
    right: usize,
    orders: &[LineCubicBezierAlgebraicBreakpointOrder],
) -> Option<LineCubicBezierAlgebraicBreakpointOrderClass> {
    let direct = orders
        .iter()
        .find(|order| order.left == left && order.right == right)
        .and_then(|order| algebraic_cubic_order_for_source(source, order));
    if direct.is_some() {
        return direct;
    }
    orders
        .iter()
        .find(|order| order.left == right && order.right == left)
        .and_then(|order| algebraic_cubic_order_for_source(source, order))
        .map(reverse_algebraic_cubic_order)
}

/// Choose projected line order or cubic parameter order according to the sequence
/// owner.
fn algebraic_cubic_order_for_source(
    source: LineCubicBezierAlgebraicBreakpointSequenceSource,
    order: &LineCubicBezierAlgebraicBreakpointOrder,
) -> Option<LineCubicBezierAlgebraicBreakpointOrderClass> {
    match source {
        LineCubicBezierAlgebraicBreakpointSequenceSource::Line(_) => order.line_order,
        LineCubicBezierAlgebraicBreakpointSequenceSource::Curve(_) => order.cubic_order,
    }
}

/// Invert the direction of a strict comparison. Equality and uncertainty are
/// symmetric.
fn reverse_algebraic_cubic_order(
    order: LineCubicBezierAlgebraicBreakpointOrderClass,
) -> LineCubicBezierAlgebraicBreakpointOrderClass {
    match order {
        LineCubicBezierAlgebraicBreakpointOrderClass::Before => {
            LineCubicBezierAlgebraicBreakpointOrderClass::After
        }
        LineCubicBezierAlgebraicBreakpointOrderClass::After => {
            LineCubicBezierAlgebraicBreakpointOrderClass::Before
        }
        LineCubicBezierAlgebraicBreakpointOrderClass::Equal => {
            LineCubicBezierAlgebraicBreakpointOrderClass::Equal
        }
        LineCubicBezierAlgebraicBreakpointOrderClass::Unknown => {
            LineCubicBezierAlgebraicBreakpointOrderClass::Unknown
        }
    }
}

/// Bracket each ordered group with zero and one. Emit the outer bounds of consecutive
/// selections, skipping pairs with missing intervals.
fn algebraic_cubic_source_spans(
    breakpoints: &[LineCubicBezierAlgebraicBreakpoint],
    sequences: &[LineCubicBezierAlgebraicBreakpointSequence],
) -> Vec<LineCubicBezierAlgebraicSourceSpan> {
    let mut spans = Vec::new();
    for sequence in sequences {
        if sequence.class != LineCubicBezierAlgebraicBreakpointSequenceClass::Ordered {
            continue;
        }
        let mut boundaries = Vec::with_capacity(sequence.breakpoints.len() + 2);
        boundaries.push(LineCubicBezierAlgebraicSourceSpanBoundary::SourceStart);
        boundaries.extend(
            sequence
                .breakpoints
                .iter()
                .copied()
                .map(LineCubicBezierAlgebraicSourceSpanBoundary::Breakpoint),
        );
        boundaries.push(LineCubicBezierAlgebraicSourceSpanBoundary::SourceEnd);

        for pair in boundaries.windows(2) {
            let Some((parameter_lower, _)) =
                algebraic_cubic_boundary_interval(sequence.source, pair[0], breakpoints)
            else {
                continue;
            };
            let Some((_, parameter_upper)) =
                algebraic_cubic_boundary_interval(sequence.source, pair[1], breakpoints)
            else {
                continue;
            };
            spans.push(LineCubicBezierAlgebraicSourceSpan {
                source: sequence.source,
                left: pair[0],
                right: pair[1],
                parameter_lower,
                parameter_upper,
            });
        }
    }
    spans
}

/// Bound a source endpoint exactly or read the selected cubic or projected line
/// isolator. A missing index or failed projection gives no interval.
fn algebraic_cubic_boundary_interval(
    source: LineCubicBezierAlgebraicBreakpointSequenceSource,
    boundary: LineCubicBezierAlgebraicSourceSpanBoundary,
    breakpoints: &[LineCubicBezierAlgebraicBreakpoint],
) -> Option<(Real, Real)> {
    match boundary {
        LineCubicBezierAlgebraicSourceSpanBoundary::SourceStart => {
            Some((Real::zero(), Real::zero()))
        }
        LineCubicBezierAlgebraicSourceSpanBoundary::SourceEnd => Some((Real::one(), Real::one())),
        LineCubicBezierAlgebraicSourceSpanBoundary::Breakpoint(index) => match source {
            LineCubicBezierAlgebraicBreakpointSequenceSource::Curve(_) => {
                let interval = &breakpoints.get(index)?.cubic_parameter.interval;
                Some((interval.lower.clone(), interval.upper.clone()))
            }
            LineCubicBezierAlgebraicBreakpointSequenceSource::Line(_) => {
                let representation =
                    transformed_image_representation(&breakpoints.get(index)?.line_parameter)?;
                Some((
                    representation.interval.lower.clone(),
                    representation.interval.upper.clone(),
                ))
            }
        },
    }
}

/// Bound each span with available endpoint images and certified coordinate extrema.
/// Keep its original index even if earlier boxes were unavailable.
fn algebraic_cubic_endpoint_envelopes(
    lines: &[LinePathSegment],
    curves: &[CubicBezier],
    breakpoints: &[LineCubicBezierAlgebraicBreakpoint],
    spans: &[LineCubicBezierAlgebraicSourceSpan],
    policy: PredicatePolicy,
) -> Vec<LineCubicBezierAlgebraicEndpointEnvelope> {
    spans
        .iter()
        .enumerate()
        .filter_map(|(span_index, span)| {
            let left = algebraic_cubic_boundary_point_interval(
                span.source,
                span.left,
                lines,
                curves,
                breakpoints,
            )?;
            let right = algebraic_cubic_boundary_point_interval(
                span.source,
                span.right,
                lines,
                curves,
                breakpoints,
            )?;
            let mut points = vec![left, right];
            if let LineCubicBezierAlgebraicBreakpointSequenceSource::Curve(curve_index) =
                span.source
            {
                points.extend(algebraic_cubic_span_interior_extrema(
                    curves.get(curve_index)?,
                    span,
                    policy,
                )?);
            }
            let (x_lower, x_upper, y_lower, y_upper) =
                certified_point_interval_bounds(&points, policy)?;
            Some(LineCubicBezierAlgebraicEndpointEnvelope {
                span: span_index,
                x_lower,
                x_upper,
                y_lower,
                y_upper,
            })
        })
        .collect()
}

/// Use the outer bounds of both selections so uncertainty about endpoint positions
/// can only enlarge the search for stationary points.
fn algebraic_cubic_span_interior_extrema(
    curve: &CubicBezier,
    span: &LineCubicBezierAlgebraicSourceSpan,
    policy: PredicatePolicy,
) -> Option<Vec<CubicPointInterval>> {
    algebraic_cubic_interval_interior_extrema(
        curve,
        &span.parameter_lower,
        &span.parameter_upper,
        policy,
    )
}

/// Evaluate both coordinates at all isolated derivative roots in the closed bounds.
/// Any undecided degree, root calculation or membership withholds the entire list.
fn algebraic_cubic_interval_interior_extrema(
    curve: &CubicBezier,
    parameter_lower: &Real,
    parameter_upper: &Real,
    policy: PredicatePolicy,
) -> Option<Vec<CubicPointInterval>> {
    // Retained algebraic spans use interval endpoints, so an extrema root is
    // admitted only when exact comparison proves it lies inside the retained
    // parameter interval. If membership is undecidable, the whole envelope is
    // withheld instead of publishing a possibly incomplete box. This is the
    // conservative construction boundary required by Yap (1997).
    let mut extrema = Vec::new();
    for root in cubic_derivative_roots(curve, CubicCoordinate::X, policy)? {
        if real_in_closed_interval(&root, parameter_lower, parameter_upper, policy)? {
            extrema.push(point_exact_interval(&eval_cubic_real(curve, &root))?);
        }
    }
    for root in cubic_derivative_roots(curve, CubicCoordinate::Y, policy)? {
        if real_in_closed_interval(&root, parameter_lower, parameter_upper, policy)? {
            extrema.push(point_exact_interval(&eval_cubic_real(curve, &root))?);
        }
    }
    Some(extrema)
}

/// Closed coordinate bounds for one boundary image or stationary point.
#[derive(Clone, Debug)]
struct CubicPointInterval {
    /// Left limit of the point enclosure.
    x_lower: Real,
    /// Right limit of the point enclosure.
    x_upper: Real,
    /// Bottom limit of the point enclosure.
    y_lower: Real,
    /// Top limit of the point enclosure.
    y_upper: Real,
}

/// Use singleton source endpoints or both transformed coordinate intervals. Missing
/// references and failed images leave the boundary unboxed.
fn algebraic_cubic_boundary_point_interval(
    source: LineCubicBezierAlgebraicBreakpointSequenceSource,
    boundary: LineCubicBezierAlgebraicSourceSpanBoundary,
    lines: &[LinePathSegment],
    curves: &[CubicBezier],
    breakpoints: &[LineCubicBezierAlgebraicBreakpoint],
) -> Option<CubicPointInterval> {
    match boundary {
        LineCubicBezierAlgebraicSourceSpanBoundary::SourceStart => match source {
            LineCubicBezierAlgebraicBreakpointSequenceSource::Line(line) => {
                point_exact_interval(lines.get(line)?.start())
            }
            LineCubicBezierAlgebraicBreakpointSequenceSource::Curve(curve) => {
                point_exact_interval(curves.get(curve)?.start())
            }
        },
        LineCubicBezierAlgebraicSourceSpanBoundary::SourceEnd => match source {
            LineCubicBezierAlgebraicBreakpointSequenceSource::Line(line) => {
                point_exact_interval(lines.get(line)?.end())
            }
            LineCubicBezierAlgebraicBreakpointSequenceSource::Curve(curve) => {
                point_exact_interval(curves.get(curve)?.end())
            }
        },
        LineCubicBezierAlgebraicSourceSpanBoundary::Breakpoint(index) => {
            let point_image = &breakpoints.get(index)?.point_image;
            let x = transformed_image_representation(&point_image.x)?;
            let y = transformed_image_representation(&point_image.y)?;
            Some(CubicPointInterval {
                x_lower: x.interval.lower.clone(),
                x_upper: x.interval.upper.clone(),
                y_lower: y.interval.lower.clone(),
                y_upper: y.interval.upper.clone(),
            })
        }
    }
}

/// Wrap a known point as a singleton box for the same optional pipeline as algebraic
/// images. This case always succeeds.
fn point_exact_interval(point: &Point2) -> Option<CubicPointInterval> {
    Some(CubicPointInterval {
        x_lower: point.x.clone(),
        x_upper: point.x.clone(),
        y_lower: point.y.clone(),
        y_upper: point.y.clone(),
    })
}

/// Fold nonempty point enclosures into left, right, bottom and top limits. Any
/// undecided extremum comparison withholds the box.
fn certified_point_interval_bounds(
    points: &[CubicPointInterval],
    policy: PredicatePolicy,
) -> Option<(Real, Real, Real, Real)> {
    let first = points.first()?;
    let mut x_lower = first.x_lower.clone();
    let mut x_upper = first.x_upper.clone();
    let mut y_lower = first.y_lower.clone();
    let mut y_upper = first.y_upper.clone();
    for point in points.iter().skip(1) {
        let x = certified_min_max(&x_lower, &x_upper, &point.x_lower, &point.x_upper, policy)?;
        x_lower = x.0;
        x_upper = x.1;
        let y = certified_min_max(&y_lower, &y_upper, &point.y_lower, &point.y_upper, policy)?;
        y_lower = y.0;
        y_upper = y.1;
    }
    Some((x_lower, x_upper, y_lower, y_upper))
}

/// Axis whose stationary parameters may enlarge a span box.
#[derive(Clone, Copy)]
enum CubicCoordinate {
    /// Locate horizontal extent using zeros of dx/dt.
    X,
    /// Locate vertical extent using zeros of dy/dt.
    Y,
}

/// Solve 3at²+2bt+c for all stationary parameters of one coordinate before clipping
/// to a span.
fn cubic_derivative_roots(
    curve: &CubicBezier,
    coordinate: CubicCoordinate,
    policy: PredicatePolicy,
) -> Option<Vec<Real>> {
    let (a, b, c, _) = cubic_extrema_coordinate_power_coefficients(curve, coordinate);
    let qa = Real::from(3) * a;
    let qb = Real::from(2) * b;
    solve_quadratic_or_linear_roots(qa, qb, c, policy)
}

/// Return descending power coefficients of the chosen coordinate, with the constant
/// last so differentiation can drop it.
fn cubic_extrema_coordinate_power_coefficients(
    curve: &CubicBezier,
    coordinate: CubicCoordinate,
) -> (Real, Real, Real, Real) {
    let p0 = cubic_coordinate(curve.start(), coordinate);
    let p1 = cubic_coordinate(curve.control0(), coordinate);
    let p2 = cubic_coordinate(curve.control1(), coordinate);
    let p3 = cubic_coordinate(curve.end(), coordinate);
    let a = -p0.clone() + Real::from(3) * p1.clone() - Real::from(3) * p2.clone() + p3;
    let b = Real::from(3) * p0.clone() - Real::from(6) * p1.clone() + Real::from(3) * p2;
    let c = Real::from(3) * (p1 - p0.clone());
    (a, b, c, p0)
}

/// Read the selected ordinate of a control or endpoint without numerical conversion.
fn cubic_coordinate(point: &Point2, coordinate: CubicCoordinate) -> Real {
    match coordinate {
        CubicCoordinate::X => point.x.clone(),
        CubicCoordinate::Y => point.y.clone(),
    }
}

/// Certify the derivative degree before choosing the linear or quadratic solve.
/// Propagate any undecided sign or failed root construction.
fn solve_quadratic_or_linear_roots(
    a: Real,
    b: Real,
    c: Real,
    policy: PredicatePolicy,
) -> Option<Vec<Real>> {
    match compare_reals(&a, &Real::zero(), policy).value()? {
        Ordering::Equal => solve_linear_roots(b, c, policy),
        Ordering::Less | Ordering::Greater => solve_quadratic_roots(a, b, c, policy),
    }
}

/// Solve bt+c=0 if division is possible. A constant derivative has no isolated
/// stationary parameters even when identically zero.
fn solve_linear_roots(b: Real, c: Real, policy: PredicatePolicy) -> Option<Vec<Real>> {
    match compare_reals(&b, &Real::zero(), policy).value()? {
        Ordering::Equal => Some(Vec::new()),
        Ordering::Less | Ordering::Greater => Some(vec![(-c / b).ok()?]),
    }
}

/// Translate a certified selected-root comparison to a support order, keeping failed
/// comparison distinct from equality.
fn compare_algebraic_cubic_parameters(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Result<LineCubicBezierAlgebraicBreakpointOrderClass, BezierContactFailure> {
    use LineCubicBezierAlgebraicBreakpointOrderClass as Order;
    Ok(match compare_contact_roots(left, right, policy)? {
        Some(Ordering::Less) => Order::Before,
        Some(Ordering::Equal) => Order::Equal,
        Some(Ordering::Greater) => Order::After,
        None => Order::Unknown,
    })
}

/// Use the same selected-root comparison for inverse visits and preserve its
/// uncertainty in the overlap report.
fn compare_algebraic_cubic_overlap_parameters(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Result<LineCubicBezierAlgebraicOverlapBreakpointOrderClass, BezierContactFailure> {
    use LineCubicBezierAlgebraicBreakpointOrderClass as Contact;
    use LineCubicBezierAlgebraicOverlapBreakpointOrderClass as Overlap;
    Ok(
        match compare_algebraic_cubic_parameters(left, right, policy)? {
            Contact::Before => Overlap::Before,
            Contact::Equal => Overlap::Equal,
            Contact::After => Overlap::After,
            Contact::Unknown => Overlap::Unknown,
        },
    )
}

/// Order endpoint parameters on the oriented segment. Preserve a tie even when the
/// visits differ on the cubic.
fn compare_exact_cubic_overlap_line_parameters(
    left: &Real,
    right: &Real,
    policy: PredicatePolicy,
) -> LineCubicBezierAlgebraicOverlapBreakpointOrderClass {
    match compare_reals(left, right, policy).value() {
        Some(Ordering::Less) => LineCubicBezierAlgebraicOverlapBreakpointOrderClass::Before,
        Some(Ordering::Equal) => LineCubicBezierAlgebraicOverlapBreakpointOrderClass::Equal,
        Some(Ordering::Greater) => LineCubicBezierAlgebraicOverlapBreakpointOrderClass::After,
        None => LineCubicBezierAlgebraicOverlapBreakpointOrderClass::Unknown,
    }
}

/// Compare successful normalized projections by selected root. A failed
/// transformation cannot order the two visits on the line.
fn compare_algebraic_polynomial_images(
    left: &AlgebraicRootPolynomialImageReport,
    right: &AlgebraicRootPolynomialImageReport,
    policy: PredicatePolicy,
) -> Result<LineCubicBezierAlgebraicBreakpointOrderClass, BezierContactFailure> {
    let Some(left_representation) = transformed_image_representation(left) else {
        return Ok(LineCubicBezierAlgebraicBreakpointOrderClass::Unknown);
    };
    let Some(right_representation) = transformed_image_representation(right) else {
        return Ok(LineCubicBezierAlgebraicBreakpointOrderClass::Unknown);
    };
    compare_algebraic_cubic_parameters(left_representation, right_representation, policy)
}

/// Append a projection only for a new point on this line. Undecided point equality
/// stops the schedule before duplicate cuts can escape.
fn insert_line_breakpoint(
    breakpoints: &mut Vec<MixedCubicLineArrangementBreakpoint>,
    line_index: usize,
    line: &LinePathSegment,
    point: Point2,
    policy: PredicatePolicy,
) -> Result<(), LineCubicBezierArrangementError> {
    for existing in breakpoints.iter() {
        match point2_equal(&existing.point, &point, policy).value() {
            Some(true) => return Ok(()),
            Some(false) => {}
            None => return Err(LineCubicBezierArrangementError::UndecidablePointEquality),
        }
    }
    breakpoints.push(line_breakpoint(line_index, line, point));
    Ok(())
}

/// Transfer a direct event into the same parameter-indexed list used by promoted
/// visits.
fn insert_cubic_breakpoint(
    breakpoints: &mut Vec<CubicBezierRealBreakpoint>,
    curve_index: usize,
    event: &LineCubicBezierIntersection,
    policy: PredicatePolicy,
) -> Result<(), LineCubicBezierArrangementError> {
    insert_exact_cubic_breakpoint(
        breakpoints,
        curve_index,
        event.parameter.clone(),
        event.point.clone(),
        policy,
    )
}

/// Deduplicate by cubic parameter, preserving distinct visits to one point. Report an
/// undecidable comparison with the source index.
fn insert_exact_cubic_breakpoint(
    breakpoints: &mut Vec<CubicBezierRealBreakpoint>,
    curve_index: usize,
    parameter: Real,
    point: Point2,
    policy: PredicatePolicy,
) -> Result<(), LineCubicBezierArrangementError> {
    for existing in breakpoints.iter() {
        match compare_reals(&existing.parameter, &parameter, policy).value() {
            Some(Ordering::Equal) => return Ok(()),
            Some(Ordering::Less | Ordering::Greater) => {}
            None => {
                return Err(LineCubicBezierArrangementError::UndecidableCubicOrder {
                    curve: curve_index,
                });
            }
        }
    }
    breakpoints.push(CubicBezierRealBreakpoint {
        curve: curve_index,
        parameter,
        point,
    });
    Ok(())
}

/// Store the dot product from the line origin and the squared line length so later
/// comparisons can avoid division.
fn line_breakpoint(
    line_index: usize,
    line: &LinePathSegment,
    point: Point2,
) -> MixedCubicLineArrangementBreakpoint {
    let dx = line.end().x.clone() - line.start().x.clone();
    let dy = line.end().y.clone() - line.start().y.clone();
    let px = point.x.clone() - line.start().x.clone();
    let py = point.y.clone() - line.start().y.clone();
    let parameter_numerator = px * dx.clone() + py * dy.clone();
    let parameter_denominator = dx.clone() * dx + dy.clone() * dy;
    MixedCubicLineArrangementBreakpoint {
        line: line_index,
        point,
        parameter_numerator,
        parameter_denominator,
    }
}

/// Preflight all projected orders per line, then sort and merge adjacent equal
/// points. Fail if a required order or equality cannot be certified.
fn sort_and_dedup_line_breakpoints(
    breakpoints: &mut [Vec<MixedCubicLineArrangementBreakpoint>],
    policy: PredicatePolicy,
) -> Result<(), LineCubicBezierArrangementError> {
    for (line_index, points) in breakpoints.iter_mut().enumerate() {
        certify_line_orders(points, line_index, policy)?;
        points.sort_by(|left, right| {
            compare_line_parameters(left, right, policy)
                .expect("line breakpoint order was certified before sorting")
        });
        let mut deduped: Vec<MixedCubicLineArrangementBreakpoint> = Vec::new();
        for point in points.drain(..) {
            if let Some(last) = deduped.last() {
                match point2_equal(&last.point, &point.point, policy).value() {
                    Some(true) => continue,
                    Some(false) => {}
                    None => {
                        return Err(LineCubicBezierArrangementError::UndecidablePointEquality);
                    }
                }
            }
            deduped.push(point);
        }
        *points = deduped;
    }
    Ok(())
}

/// Compare every unordered pair before sorting. The first unavailable comparison
/// identifies the offending input line.
fn certify_line_orders(
    points: &[MixedCubicLineArrangementBreakpoint],
    line_index: usize,
    policy: PredicatePolicy,
) -> Result<(), LineCubicBezierArrangementError> {
    for left in 0..points.len() {
        for right in (left + 1)..points.len() {
            compare_line_parameters(&points[left], &points[right], policy).ok_or(
                LineCubicBezierArrangementError::UndecidableLineOrder { line: line_index },
            )?;
        }
    }
    Ok(())
}

/// Cross multiply normalized projections with positive squared-length denominators.
/// Return no order on an undecidable comparison.
fn compare_line_parameters(
    left: &MixedCubicLineArrangementBreakpoint,
    right: &MixedCubicLineArrangementBreakpoint,
    policy: PredicatePolicy,
) -> Option<Ordering> {
    compare_reals(
        &(left.parameter_numerator.clone() * right.parameter_denominator.clone()),
        &(right.parameter_numerator.clone() * left.parameter_denominator.clone()),
        policy,
    )
    .value()
}

/// Verify all parameter pairs before sorting each curve. Merge adjacent equal
/// parameters and propagate any undecided comparison.
fn sort_and_dedup_cubic_breakpoints(
    breakpoints: &mut [Vec<CubicBezierRealBreakpoint>],
    policy: PredicatePolicy,
) -> Result<(), LineCubicBezierArrangementError> {
    for (curve_index, points) in breakpoints.iter_mut().enumerate() {
        certify_cubic_orders(points, curve_index, policy)?;
        points.sort_by(|left, right| {
            compare_reals(&left.parameter, &right.parameter, policy)
                .value()
                .expect("cubic breakpoint order was certified before sorting")
        });
        let mut deduped: Vec<CubicBezierRealBreakpoint> = Vec::new();
        for point in points.drain(..) {
            if let Some(last) = deduped.last() {
                match compare_reals(&last.parameter, &point.parameter, policy).value() {
                    Some(Ordering::Equal) => continue,
                    Some(Ordering::Less | Ordering::Greater) => {}
                    None => {
                        return Err(LineCubicBezierArrangementError::UndecidableCubicOrder {
                            curve: curve_index,
                        });
                    }
                }
            }
            deduped.push(point);
        }
        *points = deduped;
    }
    Ok(())
}

/// Check all pairs on one cubic before relying on a total parameter comparator.
/// Identify that curve on failure.
fn certify_cubic_orders(
    points: &[CubicBezierRealBreakpoint],
    curve_index: usize,
    policy: PredicatePolicy,
) -> Result<(), LineCubicBezierArrangementError> {
    for left in 0..points.len() {
        for right in (left + 1)..points.len() {
            compare_reals(&points[left].parameter, &points[right].parameter, policy)
                .value()
                .ok_or(LineCubicBezierArrangementError::UndecidableCubicOrder {
                    curve: curve_index,
                })?;
        }
    }
    Ok(())
}

/// Connect consecutive sorted cuts, skipping equal projections. Translate segment
/// construction failure to an undecided endpoint equality.
fn build_line_fragments(
    breakpoints: &[Vec<MixedCubicLineArrangementBreakpoint>],
    policy: PredicatePolicy,
) -> Result<Vec<MixedCubicLineArrangementFragment>, LineCubicBezierArrangementError> {
    let mut fragments = Vec::new();
    for points in breakpoints {
        for window in points.windows(2) {
            if compare_line_parameters(&window[0], &window[1], policy) == Some(Ordering::Equal) {
                continue;
            }
            fragments.push(MixedCubicLineArrangementFragment {
                source_line: window[0].line,
                start: window[0].clone(),
                end: window[1].clone(),
                segment: LinePathSegment::new(
                    window[0].point.clone(),
                    window[1].point.clone(),
                    policy,
                )
                .map_err(|_| LineCubicBezierArrangementError::UndecidablePointEquality)?,
            });
        }
    }
    Ok(fragments)
}

/// Restrict the original cubic between adjacent distinct parameters. Keep the source
/// visits and reject undecided parameter equality.
fn build_cubic_fragments(
    breakpoints: &[Vec<CubicBezierRealBreakpoint>],
    curves: &[CubicBezier],
    policy: PredicatePolicy,
) -> Result<Vec<CubicBezierRealFragment>, LineCubicBezierArrangementError> {
    let mut fragments = Vec::new();
    for points in breakpoints {
        for window in points.windows(2) {
            match compare_reals(&window[0].parameter, &window[1].parameter, policy).value() {
                Some(Ordering::Equal) => continue,
                Some(Ordering::Less | Ordering::Greater) => {}
                None => {
                    return Err(LineCubicBezierArrangementError::UndecidableCubicOrder {
                        curve: window[0].curve,
                    });
                }
            }
            let source = &curves[window[0].curve];
            fragments.push(CubicBezierRealFragment {
                source_curve: window[0].curve,
                start: window[0].clone(),
                end: window[1].clone(),
                curve: cubic_subcurve_real(source, &window[0].parameter, &window[1].parameter),
            });
        }
    }
    Ok(fragments)
}

/// Reparameterize the interval from a to b onto the unit interval. The inner controls
/// are B(a)+(b−a)B′(a)/3 and B(b)−(b−a)B′(b)/3.
fn cubic_subcurve_real(curve: &CubicBezier, start: &Real, end: &Real) -> CubicBezier {
    let start_point = eval_cubic_real(curve, start);
    let end_point = eval_cubic_real(curve, end);
    restrict_cubic_with_endpoints(curve, start, end, start_point, end_point)
}

/// Restrict an increasing parameter interval using its certified endpoint
/// images. Inverse visits can reuse a known point even when evaluating
/// the cubic at a radical expression would obscure that equality.
pub(crate) fn restrict_cubic_with_endpoints(
    curve: &CubicBezier,
    start: &Real,
    end: &Real,
    start_point: Point2,
    end_point: Point2,
) -> CubicBezier {
    let delta = end.clone() - start.clone();
    let start_derivative = derivative_cubic_real(curve, start);
    let end_derivative = derivative_cubic_real(curve, end);
    let third = Real::from(3);
    let control0 = Point2::new(
        start_point.x.clone()
            + (delta.clone() * start_derivative.x / third.clone()).expect("nonzero three"),
        start_point.y.clone()
            + (delta.clone() * start_derivative.y / third.clone()).expect("nonzero three"),
    );
    let control1 = Point2::new(
        end_point.x.clone()
            - (delta.clone() * end_derivative.x / third.clone()).expect("nonzero three"),
        end_point.y.clone() - (delta * end_derivative.y / third).expect("nonzero three"),
    );
    CubicBezier::new(start_point, control0, control1, end_point)
}

/// Evaluate both Bernstein coordinates at a native scalar. The caller selects the
/// domain and this polynomial performs no clamping.
fn eval_cubic_real(curve: &CubicBezier, parameter: &Real) -> Point2 {
    let one_minus_t = Real::one() - parameter.clone();
    let omt2 = one_minus_t.clone() * one_minus_t.clone();
    let omt3 = omt2.clone() * one_minus_t.clone();
    let t2 = parameter.clone() * parameter.clone();
    let t3 = t2.clone() * parameter.clone();
    let control0_weight = Real::from(3) * omt2 * parameter.clone();
    let control1_weight = Real::from(3) * one_minus_t * t2;
    Point2::new(
        curve.start().x.clone() * omt3.clone()
            + curve.control0().x.clone() * control0_weight.clone()
            + curve.control1().x.clone() * control1_weight.clone()
            + curve.end().x.clone() * t3.clone(),
        curve.start().y.clone() * omt3
            + curve.control0().y.clone() * control0_weight
            + curve.control1().y.clone() * control1_weight
            + curve.end().y.clone() * t3,
    )
}

/// Summarize the scalar representations of all input endpoint and control
/// coordinates, excluding derived root and parameter records.
fn input_exact_facts(lines: &[LinePathSegment], curves: &[CubicBezier]) -> RealExactSetFacts {
    let mut values = Vec::new();
    for line in lines {
        values.extend([
            &line.start().x,
            &line.start().y,
            &line.end().x,
            &line.end().y,
        ]);
    }
    for curve in curves {
        values.extend([
            &curve.start().x,
            &curve.start().y,
            &curve.control0().x,
            &curve.control0().y,
            &curve.control1().x,
            &curve.control1().y,
            &curve.end().x,
            &curve.end().y,
        ]);
    }
    Real::exact_set_facts(values)
}

/// Summarize endpoint and control coordinates after restriction. A repeated vertex
/// contributes once per occurrence in the fragments.
fn fragment_exact_facts(
    lines: &[MixedCubicLineArrangementFragment],
    curves: &[CubicBezierRealFragment],
) -> RealExactSetFacts {
    let mut values = Vec::new();
    for fragment in lines {
        values.extend([
            &fragment.segment.start().x,
            &fragment.segment.start().y,
            &fragment.segment.end().x,
            &fragment.segment.end().y,
        ]);
    }
    for fragment in curves {
        values.extend([
            &fragment.curve.start().x,
            &fragment.curve.start().y,
            &fragment.curve.control0().x,
            &fragment.curve.control0().y,
            &fragment.curve.control1().x,
            &fragment.curve.control1().y,
            &fragment.curve.end().x,
            &fragment.curve.end().y,
        ]);
    }
    Real::exact_set_facts(values)
}
