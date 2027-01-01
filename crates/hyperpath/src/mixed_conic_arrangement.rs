//! Schedule line contacts with rational quadratics of nonnegative middle
//! weight. A line point can correspond to several curve parameters. Keep
//! each visit and restrict the homogeneous polynomial at native parameters.
//! Represented inverse roots have separate domain, order and promotion
//! records. Any unresolved pair limits the graph to endpoint incidence.
//! Callers supply any necessary line-line and conic-conic splits.

use std::cmp::Ordering;

use hyperlimit::{Point2, PredicatePolicy, compare_reals, point2_equal};
use hyperreal::{Real, RealExactSetFacts};
use hypersolve::AlgebraicRootRepresentation;

use crate::arrangement::line_coordinates;
use crate::bezier::RationalQuadraticBezier;
use crate::bezier_arrangement::{
    BezierContactFailure, HomogeneousPoint2, LineRationalQuadraticBezierIntersection,
    LineRationalQuadraticBezierIntersectionClass, LineRationalQuadraticBezierIntersectionReport,
    LineRationalQuadraticBezierInverseBoundaryRoots,
    LineRationalQuadraticBezierInverseBoundarySource, LineRationalQuadraticBezierInverseRootDomain,
    LineRationalQuadraticBezierSupportOverlap, compare_contact_roots, homogeneous_derivative_real,
    intersect_line_rational_quadratic_bezier,
};
use crate::curve_cell::{
    CurveArrangementCellError, CurveArrangementCellGraph, WalkMode, arrangement_buffer,
    build_line_rational_quadratic_cell_graph, dedup_visits, endpoint_rows, fragment_buffer,
    push_arrangement_entry, recorded_pair, reserve_inverse_visits, retain_sources,
    source_sequences, span_boundaries, span_buffer,
};
use crate::segment::{Axis, LinePathSegment};

/// Errors that prevent a trusted line/rational-quadratic split schedule.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineRationalQuadraticBezierArrangementError {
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
    /// Exact comparison of conic split parameters was undecidable.
    UndecidableConicOrder {
        /// Input curve index.
        curve: usize,
    },
    /// A point comparison failed, or the endpoints of a new line
    /// fragment could not be ordered to construct its bounds.
    UndecidablePointEquality,
    /// Exact tangent ordering around a retained cell vertex was undecidable.
    UndecidableCellOrder {
        /// Vertex index in the graph under construction.
        vertex: usize,
    },
    /// Exact curved face-area replay was unavailable for a retained edge.
    UndecidableCellArea {
        /// Edge index in the graph under construction.
        edge: usize,
    },
    /// A required buffer for endpoints, events, native splits, algebraic
    /// evidence, retained sources or the curved graph could not be reserved.
    /// Includes layout overflow.
    /// Retry the original inputs with more storage.
    StorageUnavailable,
}

/// Exact event between one retained line segment and one rational quadratic.
#[derive(Clone, Debug, PartialEq)]
pub struct LineRationalQuadraticBezierArrangementEvent {
    /// Line segment index.
    pub line: usize,
    /// Rational quadratic index.
    pub curve: usize,
    /// Direct classification, including unresolved support overlaps.
    pub class: LineRationalQuadraticBezierIntersectionClass,
    /// Raw exact line/conic predicate report.
    pub intersection: LineRationalQuadraticBezierIntersectionReport,
}

/// Retained same-support line/conic overlap candidate.
///
/// These candidates are copied from the predicate report whenever a rational
/// quadratic conic is certified to lie on an axis-aligned line support. They
/// are retained even when monotonicity is non-certified and the event remains
/// [`LineRationalQuadraticBezierIntersectionClass::Unknown`]. This keeps the
/// exact homogeneous support and hodograph-numerator evidence available to
/// later algebraic ordering work. Inspect each inverse boundary's
/// [status](LineRationalQuadraticBezierInverseBoundaryRoots::status).
/// An empty visit list can reflect failed isolation. An independent
/// range proof can still certify separation.
#[derive(Clone, Debug, PartialEq)]
pub struct LineRationalQuadraticBezierSupportOverlapCandidate {
    /// Line segment index.
    pub line: usize,
    /// Rational quadratic conic index.
    pub curve: usize,
    /// Retained same-support overlap evidence.
    pub overlap: LineRationalQuadraticBezierSupportOverlap,
}

/// Certified domain status for a retained algebraic line/conic breakpoint candidate.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineRationalQuadraticBezierAlgebraicBreakpointDomain {
    /// Conic parameter and line boundary source are certified inside the retained pair domains.
    InsideLineAndCurve,
    /// The retained conic parameter is certified outside `[0, 1]`.
    OutsideConic,
    /// Exact interval comparison did not decide.
    Unknown,
}

/// A root of the varying-coordinate equation `N(t) − value W(t) = 0` attached to the line
/// endpoint that supplied the value. The root list includes extrapolations and unresolved
/// domains. Only in-domain entries can participate in source sequences. An exact root
/// witness also permits native splitting. See
/// [promotions](LineRationalQuadraticBezierArrangementReport::exact_algebraic_breakpoint_promotions)
/// for the mapping.
#[derive(Clone, Debug, PartialEq)]
pub struct LineRationalQuadraticBezierAlgebraicBreakpoint {
    /// Line segment index.
    pub line: usize,
    /// Rational quadratic conic index.
    pub curve: usize,
    /// Line endpoint that supplied the retained boundary value.
    pub boundary_source: LineRationalQuadraticBezierInverseBoundarySource,
    /// Exact varying-coordinate boundary value on the line support.
    pub boundary_value: Real,
    /// Exact point on the retained line support.
    pub point: Point2,
    /// Exact line parameter for the retained endpoint boundary (`0` or `1`).
    pub line_parameter: Real,
    /// Represented algebraic conic parameter.
    pub conic_parameter: AlgebraicRootRepresentation,
    /// Certified relation of the represented conic parameter to `[0, 1]`.
    pub conic_parameter_domain: LineRationalQuadraticBezierInverseRootDomain,
    /// Certified relation of the candidate to both source domains.
    pub domain: LineRationalQuadraticBezierAlgebraicBreakpointDomain,
}

/// Certified order relation between two represented conic breakpoint candidates.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineRationalQuadraticBezierAlgebraicBreakpointOrderClass {
    /// The left breakpoint parameter is certified before the right parameter.
    Before,
    /// The represented parameters are certified equal.
    Equal,
    /// The left breakpoint parameter is certified after the right parameter.
    After,
    /// Comparison could not certify order or equality.
    Unknown,
}

/// Comparison of two candidates on the same conic, including candidates outside the
/// source. For overlapping isolators the solver can still certify a shared
/// selection or distinguish the roots by refinement and exact comparison.
/// Native splitting has a separate witness requirement.
#[derive(Clone, Debug, PartialEq)]
pub struct LineRationalQuadraticBezierAlgebraicBreakpointOrder {
    /// Rational quadratic conic index shared by both candidates.
    pub curve: usize,
    /// Index in [`LineRationalQuadraticBezierArrangementReport::algebraic_breakpoints`].
    pub left: usize,
    /// Index in [`LineRationalQuadraticBezierArrangementReport::algebraic_breakpoints`].
    pub right: usize,
    /// Certified order relation between the represented conic parameters.
    pub order: LineRationalQuadraticBezierAlgebraicBreakpointOrderClass,
}

/// Source parameter space for a retained line/conic algebraic breakpoint sequence.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource {
    /// Breakpoints ordered by exact retained line parameter.
    Line(
        /// Input line index.
        usize,
    ),
    /// Breakpoints ordered by represented rational-quadratic source parameter.
    Curve(
        /// Input conic index.
        usize,
    ),
}

/// Sequence readiness for retained algebraic line/conic breakpoints.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineRationalQuadraticBezierAlgebraicBreakpointSequenceClass {
    /// Every same-source pair had certified strict order, so `breakpoints` is sorted.
    Ordered,
    /// A pair was equal, missing or undecidable. The group retains discovery order.
    Ambiguous,
}

/// Exact blocker that prevents a retained conic algebraic sequence from being sorted.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum LineRationalQuadraticBezierAlgebraicBreakpointSequenceBlocker {
    /// Same-curve represented-parameter order was not emitted for this pair.
    MissingOrder {
        /// First candidate index in the report.
        left: usize,
        /// Second candidate index in the report.
        right: usize,
    },
    /// The comparison of the two selected parameters remained undecided.
    UnknownOrder {
        /// First candidate index in the report.
        left: usize,
        /// Second candidate index in the report.
        right: usize,
    },
    /// Distinct retained candidates have the same source parameter on this sequence.
    EqualOrder {
        /// First candidate index in the report.
        left: usize,
        /// Second candidate index in the report.
        right: usize,
    },
}

/// Indices of candidates certified inside both domains. Curve sequences compare
/// represented roots. Line sequences compare the inducing endpoint parameters, so two
/// visits to one endpoint block strict line order even if the curve order is known. An
/// ordered sequence can supply spans without supplying native splits.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LineRationalQuadraticBezierAlgebraicBreakpointSequence {
    /// Source whose parameter orders this sequence.
    pub source: LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource,
    /// Breakpoint indices, sorted only when `class == Ordered`.
    pub breakpoints: Vec<usize>,
    /// Whether every candidate pair has strict order on this source.
    pub class: LineRationalQuadraticBezierAlgebraicBreakpointSequenceClass,
    /// Exact reasons that prevented sorting.
    pub blockers: Vec<LineRationalQuadraticBezierAlgebraicBreakpointSequenceBlocker>,
}

/// Boundary of a retained line/conic algebraic source span.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineRationalQuadraticBezierAlgebraicSourceSpanBoundary {
    /// The exact source parameter `0`.
    SourceStart,
    /// An index in [`LineRationalQuadraticBezierArrangementReport::algebraic_breakpoints`].
    Breakpoint(
        /// Candidate index before domain filtering.
        usize,
    ),
    /// The exact source parameter `1`.
    SourceEnd,
}

/// Outer parameter bounds for adjacent entries of an ordered sequence padded with zero and
/// one. A breakpoint can coincide with a source endpoint, yielding a singleton span. The
/// isolating intervals of represented roots can make neighboring spans overlap.
#[derive(Clone, Debug, PartialEq)]
pub struct LineRationalQuadraticBezierAlgebraicSourceSpan {
    /// Source whose parameter space owns this span.
    pub source: LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource,
    /// Left adjacent boundary.
    pub left: LineRationalQuadraticBezierAlgebraicSourceSpanBoundary,
    /// Right adjacent boundary.
    pub right: LineRationalQuadraticBezierAlgebraicSourceSpanBoundary,
    /// Conservative lower source parameter bound.
    pub parameter_lower: Real,
    /// Conservative upper source parameter bound.
    pub parameter_upper: Real,
}

/// Coordinate bounds for a span between selected boundaries. The scheduler combines the
/// exact endpoint positions with both coordinates at every stationary parameter inside the
/// outer parameter interval. This can include extra extrema near an isolated root. A
/// failed comparison, root calculation or projection omits the envelope. Use the span
/// index to match records.
#[derive(Clone, Debug, PartialEq)]
pub struct LineRationalQuadraticBezierAlgebraicEndpointEnvelope {
    /// Index in [`LineRationalQuadraticBezierArrangementReport::algebraic_source_spans`].
    pub span: usize,
    /// Conservative lower x-coordinate bound for the selected span.
    pub x_lower: Real,
    /// Conservative upper x-coordinate bound for the selected span.
    pub x_upper: Real,
    /// Conservative lower y-coordinate bound for the selected span.
    pub y_lower: Real,
    /// Conservative upper y-coordinate bound for the selected span.
    pub y_upper: Real,
}

/// An in-domain inverse root carried an exact parameter. Each promotion refers back to its
/// candidate even when insertion reused a source endpoint or an earlier split. A promotion
/// alone cannot classify an overlap.
#[derive(Clone, Debug, PartialEq)]
pub struct LineRationalQuadraticBezierExactAlgebraicBreakpointPromotion {
    /// Index in [`LineRationalQuadraticBezierArrangementReport::algebraic_breakpoints`].
    pub algebraic_breakpoint: usize,
    /// Rational quadratic conic index.
    pub curve: usize,
    /// Exact promoted source parameter.
    pub parameter: Real,
    /// Exact point attached to the retained overlap boundary.
    pub point: Point2,
}

/// Exact breakpoint on one arranged rational quadratic conic.
#[derive(Clone, Debug, PartialEq)]
pub struct RationalQuadraticBezierRealBreakpoint {
    /// Rational quadratic index.
    pub curve: usize,
    /// Exact source parameter in `[0, 1]`.
    pub parameter: Real,
    /// Exact affine point image at `parameter`.
    pub point: Point2,
}

/// Exact line breakpoint used by the mixed line/conic scheduler.
#[derive(Clone, Debug, PartialEq)]
pub struct MixedConicLineArrangementBreakpoint {
    /// Line segment index.
    pub line: usize,
    /// Exact point on the retained line segment.
    pub point: Point2,
    /// Numerator of the retained parameter `dot(point-start, end-start) / |end-start|^2`.
    pub parameter_numerator: Real,
    /// Positive denominator of the retained line parameter.
    pub parameter_denominator: Real,
}

/// Exact retained line fragment induced by mixed line/conic events.
#[derive(Clone, Debug, PartialEq)]
pub struct MixedConicLineArrangementFragment {
    /// Source line segment index.
    pub source_line: usize,
    /// Fragment start witness.
    pub start: MixedConicLineArrangementBreakpoint,
    /// Fragment end witness.
    pub end: MixedConicLineArrangementBreakpoint,
    /// Retained exact line fragment.
    pub segment: LinePathSegment,
}

/// Restriction to a positive parameter interval. The endpoint values and scaled initial
/// derivative determine all three homogeneous Bernstein controls. Equal affine endpoints
/// can enclose a retraced arc.
#[derive(Clone, Debug, PartialEq)]
pub struct RationalQuadraticBezierRealFragment {
    /// Source rational quadratic index.
    pub source_curve: usize,
    /// Fragment start witness.
    pub start: RationalQuadraticBezierRealBreakpoint,
    /// Fragment end witness.
    pub end: RationalQuadraticBezierRealBreakpoint,
    /// Homogeneous start control.
    pub start_control: HomogeneousPoint2,
    /// Homogeneous middle control.
    pub control: HomogeneousPoint2,
    /// Homogeneous end control.
    pub end_control: HomogeneousPoint2,
}

/// Cached exact facts for a mixed line/conic arrangement schedule.
#[derive(Clone, Debug, PartialEq)]
pub struct LineRationalQuadraticBezierArrangementFacts {
    /// Exact-set facts across retained line endpoints and conic controls/weights.
    pub input_exact: RealExactSetFacts,
    /// Exact-set facts across emitted line and homogeneous conic fragment controls.
    pub fragment_exact: RealExactSetFacts,
}

/// Retained mixed line/rational-quadratic arrangement schedule.
#[derive(Clone, Debug, PartialEq)]
pub struct LineRationalQuadraticBezierArrangementReport {
    /// Retained input line segments.
    pub lines: Vec<LinePathSegment>,
    /// Retained input rational quadratic conics.
    pub curves: Vec<RationalQuadraticBezier>,
    /// One event per line/curve pair in line-major order, including unresolved pairs.
    pub events: Vec<LineRationalQuadraticBezierArrangementEvent>,
    /// Retained same-support conic overlap candidates.
    pub support_overlaps: Vec<LineRationalQuadraticBezierSupportOverlapCandidate>,
    /// All represented inverse visits when strict monotonicity was
    /// not certified, including extrapolations and undecided domains.
    /// The overlap index retains statuses even for equations without visits.
    pub algebraic_breakpoints: Vec<LineRationalQuadraticBezierAlgebraicBreakpoint>,
    /// Pairwise exact order evidence for retained algebraic conic breakpoints.
    pub algebraic_breakpoint_orders: Vec<LineRationalQuadraticBezierAlgebraicBreakpointOrder>,
    /// In-domain candidate indices grouped by curve and then by line.
    pub algebraic_breakpoint_sequences: Vec<LineRationalQuadraticBezierAlgebraicBreakpointSequence>,
    /// Conservative source spans induced by certified algebraic breakpoint sequences.
    pub algebraic_source_spans: Vec<LineRationalQuadraticBezierAlgebraicSourceSpan>,
    /// Conservative endpoint coordinate envelopes for retained algebraic source spans.
    pub algebraic_endpoint_envelopes: Vec<LineRationalQuadraticBezierAlgebraicEndpointEnvelope>,
    /// Exact algebraic roots promoted into native conic breakpoints.
    pub exact_algebraic_breakpoint_promotions:
        Vec<LineRationalQuadraticBezierExactAlgebraicBreakpointPromotion>,
    /// Sorted line breakpoints induced by line endpoints and certified events.
    pub line_breakpoints: Vec<Vec<MixedConicLineArrangementBreakpoint>>,
    /// Sorted conic breakpoints induced by endpoints and certified events.
    pub conic_breakpoints: Vec<Vec<RationalQuadraticBezierRealBreakpoint>>,
    /// Positive-length line fragments.
    pub line_fragments: Vec<MixedConicLineArrangementFragment>,
    /// Homogeneous restrictions between consecutive native parameters.
    pub conic_fragments: Vec<RationalQuadraticBezierRealFragment>,
    /// Incidence of native fragments. An unknown pair leaves every
    /// half-edge successor unset and both face and role lists empty.
    /// Linked walks with unavailable area or sign appear in
    /// [`CurveArrangementCellGraph::unresolved_walks`] and block bounded roles.
    pub cell_graph: CurveArrangementCellGraph,
    /// Cached exact facts for the retained schedule.
    pub facts: LineRationalQuadraticBezierArrangementFacts,
}

/// Arrange retained line segments against retained rational quadratic conics.
///
/// Ordering and topology require certified comparisons even under a
/// permissive policy. Inspect pair events and algebraic promotions to
/// distinguish represented candidates from actual fragment boundaries.
/// A known degenerate line, unresolved native split order, vertex
/// equality or outgoing order can fail the schedule.
/// Denied solver work or unavailable checked storage for a contact
/// aborts the schedule before it can publish incomplete evidence.
///
/// Pairwise order evidence can occupy quadratic space. Each lookup
/// in the recorded pairs uses binary search on visit indices. A tie
/// or missing proof blocks spans for that source. An undecided extremum
/// can withhold an envelope without invalidating its span.
///
/// Refusal of a source, event, breakpoint, promotion, order, sequence,
/// blocker, span, envelope, fragment or graph table
/// returns [`LineRationalQuadraticBezierArrangementError::StorageUnavailable`].
/// The policy imposes no total memory bound. This check excludes
/// native stable sort scratch, extrema calculations and allocations
/// inside predicates and individual root, image and scalar clones.
pub fn arrange_line_segments_with_rational_quadratic_beziers(
    lines: &[LinePathSegment],
    curves: &[RationalQuadraticBezier],
    policy: PredicatePolicy,
) -> Result<LineRationalQuadraticBezierArrangementReport, LineRationalQuadraticBezierArrangementError>
{
    let policy = policy.certified_only();
    reject_degenerate_lines(lines, policy)?;
    let mut line_breakpoints = seed_line_breakpoints(lines)
        .map_err(line_rational_quadratic_error_from_curve_cell_error)?;
    let mut conic_breakpoints = seed_conic_breakpoints(curves)
        .map_err(line_rational_quadratic_error_from_curve_cell_error)?;
    let mut events = Vec::new();
    let mut support_overlaps = Vec::new();
    let mut algebraic_breakpoints = Vec::new();

    for (line_index, line) in lines.iter().enumerate() {
        for (curve_index, curve) in curves.iter().enumerate() {
            let intersection = intersect_line_rational_quadratic_bezier(line, curve, policy);
            if let LineRationalQuadraticBezierIntersectionClass::ContactFailure(reason) =
                intersection.class
            {
                return Err(LineRationalQuadraticBezierArrangementError::ContactFailure(
                    reason,
                ));
            }
            if intersection.class != LineRationalQuadraticBezierIntersectionClass::Unknown {
                for event in &intersection.intersections {
                    insert_line_breakpoint(
                        &mut line_breakpoints[line_index],
                        line_index,
                        line,
                        event.point.clone(),
                        policy,
                    )?;
                    insert_conic_breakpoint(
                        &mut conic_breakpoints[curve_index],
                        curve_index,
                        event,
                        policy,
                    )?;
                }
            }
            if let Some(overlap) = &intersection.support_overlap {
                push_arrangement_entry(
                    &mut support_overlaps,
                    LineRationalQuadraticBezierSupportOverlapCandidate {
                        line: line_index,
                        curve: curve_index,
                        overlap: retain_support_overlap(overlap)
                            .map_err(line_rational_quadratic_error_from_curve_cell_error)?,
                    },
                )
                .map_err(line_rational_quadratic_error_from_curve_cell_error)?;
                retain_algebraic_conic_breakpoints(
                    &mut algebraic_breakpoints,
                    line_index,
                    curve_index,
                    overlap,
                )
                .map_err(line_rational_quadratic_error_from_curve_cell_error)?;
            }
            push_arrangement_entry(
                &mut events,
                LineRationalQuadraticBezierArrangementEvent {
                    line: line_index,
                    curve: curve_index,
                    class: intersection.class,
                    intersection,
                },
            )
            .map_err(line_rational_quadratic_error_from_curve_cell_error)?;
        }
    }

    let exact_algebraic_breakpoint_promotions = promote_exact_algebraic_conic_breakpoints(
        &mut conic_breakpoints,
        &algebraic_breakpoints,
        policy,
    )?;
    sort_and_dedup_line_breakpoints(&mut line_breakpoints, policy)?;
    sort_and_dedup_conic_breakpoints(&mut conic_breakpoints, policy)?;
    let algebraic_breakpoint_orders =
        algebraic_conic_breakpoint_orders(&algebraic_breakpoints, policy)?;
    let algebraic_breakpoint_sequences = algebraic_conic_breakpoint_sequences(
        &algebraic_breakpoints,
        &algebraic_breakpoint_orders,
        policy,
    )
    .map_err(line_rational_quadratic_error_from_curve_cell_error)?;
    let algebraic_source_spans =
        algebraic_conic_source_spans(&algebraic_breakpoints, &algebraic_breakpoint_sequences)
            .map_err(line_rational_quadratic_error_from_curve_cell_error)?;
    let algebraic_endpoint_envelopes = algebraic_conic_endpoint_envelopes(
        lines,
        curves,
        &algebraic_breakpoints,
        &algebraic_source_spans,
        policy,
    )
    .map_err(line_rational_quadratic_error_from_curve_cell_error)?;
    let line_fragments = build_line_fragments(&line_breakpoints, policy)?;
    let conic_fragments = build_conic_fragments(&conic_breakpoints, curves, policy)?;
    let walk_mode = if conic_events_allow_walks(&events) {
        WalkMode::RetainUnresolved
    } else {
        WalkMode::IncidenceOnly
    };
    let cell_graph = build_line_rational_quadratic_cell_graph(
        &line_fragments,
        &conic_fragments,
        walk_mode,
        policy,
    )
    .map_err(line_rational_quadratic_error_from_curve_cell_error)?;
    let facts = LineRationalQuadraticBezierArrangementFacts {
        input_exact: input_exact_facts(lines, curves),
        fragment_exact: fragment_exact_facts(&line_fragments, &conic_fragments),
    };

    Ok(LineRationalQuadraticBezierArrangementReport {
        lines: retain_sources(lines)
            .map_err(line_rational_quadratic_error_from_curve_cell_error)?,
        curves: retain_sources(curves)
            .map_err(line_rational_quadratic_error_from_curve_cell_error)?,
        events,
        support_overlaps,
        algebraic_breakpoints,
        algebraic_breakpoint_orders,
        algebraic_breakpoint_sequences,
        algebraic_source_spans,
        algebraic_endpoint_envelopes,
        exact_algebraic_breakpoint_promotions,
        line_breakpoints,
        conic_breakpoints,
        line_fragments,
        conic_fragments,
        cell_graph,
        facts,
    })
}

/// Inverse roots can supply individual splits without classifying the
/// traversals of a shared support. Require a decision for every pair.
pub(crate) fn conic_events_allow_walks(
    events: &[LineRationalQuadraticBezierArrangementEvent],
) -> bool {
    events.iter().all(|e| {
        !matches!(
            e.class,
            LineRationalQuadraticBezierIntersectionClass::Unknown
                | LineRationalQuadraticBezierIntersectionClass::ContactFailure(_)
        )
    })
}

/// Preserve the graph location when attributing a failure to the conic scheduler.
/// Keep storage refusal distinct from an undecided predicate.
fn line_rational_quadratic_error_from_curve_cell_error(
    error: CurveArrangementCellError,
) -> LineRationalQuadraticBezierArrangementError {
    match error {
        CurveArrangementCellError::UndecidablePointEquality => {
            LineRationalQuadraticBezierArrangementError::UndecidablePointEquality
        }
        CurveArrangementCellError::UndecidableCellOrder { vertex } => {
            LineRationalQuadraticBezierArrangementError::UndecidableCellOrder { vertex }
        }
        CurveArrangementCellError::UndecidableCellArea { edge } => {
            LineRationalQuadraticBezierArrangementError::UndecidableCellArea { edge }
        }
        CurveArrangementCellError::StorageUnavailable => {
            LineRationalQuadraticBezierArrangementError::StorageUnavailable
        }
    }
}

/// Reject the first line proved collapsed by cached facts or a zero squared length. An
/// undecided comparison leaves later ordering checks responsible for admission.
fn reject_degenerate_lines(
    lines: &[LinePathSegment],
    policy: PredicatePolicy,
) -> Result<(), LineRationalQuadraticBezierArrangementError> {
    for (index, line) in lines.iter().enumerate() {
        if line.facts().known_degenerate == Some(true)
            || compare_reals(&line.length_squared(), &Real::zero(), policy).value()
                == Some(Ordering::Equal)
        {
            return Err(
                LineRationalQuadraticBezierArrangementError::DegenerateLine { line: index },
            );
        }
    }
    Ok(())
}

/// Project both endpoints into the chart of each original segment.
fn seed_line_breakpoints(
    lines: &[LinePathSegment],
) -> Result<Vec<Vec<MixedConicLineArrangementBreakpoint>>, CurveArrangementCellError> {
    endpoint_rows(lines, |line_index, line| {
        [
            line_breakpoint(line_index, line, line.start().clone()),
            line_breakpoint(line_index, line, line.end().clone()),
        ]
    })
}

/// Keep both endpoint parameters even if they have the same affine image.
fn seed_conic_breakpoints(
    curves: &[RationalQuadraticBezier],
) -> Result<Vec<Vec<RationalQuadraticBezierRealBreakpoint>>, CurveArrangementCellError> {
    endpoint_rows(curves, |curve_index, curve| {
        [
            RationalQuadraticBezierRealBreakpoint {
                curve: curve_index,
                parameter: Real::zero(),
                point: curve.start().clone(),
            },
            RationalQuadraticBezierRealBreakpoint {
                curve: curve_index,
                parameter: Real::one(),
                point: curve.end().clone(),
            },
        ]
    })
}

/// Copy the event's boundary and inverse-root rows into the support
/// index, preserving each status and the solver’s root order. The
/// individual root clones still own their coefficient allocations.
fn retain_support_overlap(
    overlap: &LineRationalQuadraticBezierSupportOverlap,
) -> Result<LineRationalQuadraticBezierSupportOverlap, CurveArrangementCellError> {
    let mut inverse_boundary_roots = arrangement_buffer(overlap.inverse_boundary_roots.len())?;
    for boundary in &overlap.inverse_boundary_roots {
        inverse_boundary_roots.push(LineRationalQuadraticBezierInverseBoundaryRoots {
            source: boundary.source,
            value: boundary.value.clone(),
            status: boundary.status.clone(),
            roots: retain_sources(&boundary.roots)?,
        });
    }
    Ok(LineRationalQuadraticBezierSupportOverlap {
        axis: overlap.axis,
        fixed: overlap.fixed.clone(),
        hodograph_numerator_controls: overlap.hodograph_numerator_controls.clone(),
        monotonicity: overlap.monotonicity,
        inverse_boundary_roots,
    })
}

/// Attach every inverse root to the inducing endpoint, preserving boundary order and all
/// domain outcomes for replay.
fn retain_algebraic_conic_breakpoints(
    retained: &mut Vec<LineRationalQuadraticBezierAlgebraicBreakpoint>,
    line_index: usize,
    curve_index: usize,
    overlap: &LineRationalQuadraticBezierSupportOverlap,
) -> Result<(), CurveArrangementCellError> {
    reserve_inverse_visits(
        retained,
        overlap.inverse_boundary_roots.iter().map(|b| b.roots.len()),
    )?;
    for boundary in &overlap.inverse_boundary_roots {
        let point = point_from_axis(overlap.axis, overlap.fixed.clone(), boundary.value.clone());
        let line_parameter = match boundary.source {
            LineRationalQuadraticBezierInverseBoundarySource::SegmentStart => Real::zero(),
            LineRationalQuadraticBezierInverseBoundarySource::SegmentEnd => Real::one(),
        };
        for root in &boundary.roots {
            retained.push(LineRationalQuadraticBezierAlgebraicBreakpoint {
                line: line_index,
                curve: curve_index,
                boundary_source: boundary.source,
                boundary_value: boundary.value.clone(),
                point: point.clone(),
                line_parameter: line_parameter.clone(),
                conic_parameter: root.parameter.clone(),
                conic_parameter_domain: root.parameter_domain,
                domain: classify_algebraic_conic_breakpoint_domain(root.parameter_domain),
            });
        }
    }
    Ok(())
}

/// Lift the curve decision to the pair. The inducing line endpoint is already in range.
fn classify_algebraic_conic_breakpoint_domain(
    conic_domain: LineRationalQuadraticBezierInverseRootDomain,
) -> LineRationalQuadraticBezierAlgebraicBreakpointDomain {
    match conic_domain {
        LineRationalQuadraticBezierInverseRootDomain::InsideUnitInterval => {
            LineRationalQuadraticBezierAlgebraicBreakpointDomain::InsideLineAndCurve
        }
        LineRationalQuadraticBezierInverseRootDomain::OutsideUnitInterval => {
            LineRationalQuadraticBezierAlgebraicBreakpointDomain::OutsideConic
        }
        LineRationalQuadraticBezierInverseRootDomain::Unknown => {
            LineRationalQuadraticBezierAlgebraicBreakpointDomain::Unknown
        }
    }
}

/// Restore the fixed support coordinate alongside the varying boundary value.
fn point_from_axis(axis: Axis, fixed: Real, varying: Real) -> Point2 {
    match axis {
        Axis::X => Point2::new(varying, fixed),
        Axis::Y => Point2::new(fixed, varying),
    }
}

/// Insert in-domain point witnesses and record each origin. Refuse undecided equality with
/// an existing native parameter.
fn promote_exact_algebraic_conic_breakpoints(
    conic_breakpoints: &mut [Vec<RationalQuadraticBezierRealBreakpoint>],
    algebraic_breakpoints: &[LineRationalQuadraticBezierAlgebraicBreakpoint],
    policy: PredicatePolicy,
) -> Result<
    Vec<LineRationalQuadraticBezierExactAlgebraicBreakpointPromotion>,
    LineRationalQuadraticBezierArrangementError,
> {
    let mut promotions = Vec::new();
    for (index, breakpoint) in algebraic_breakpoints.iter().enumerate() {
        if breakpoint.domain
            != LineRationalQuadraticBezierAlgebraicBreakpointDomain::InsideLineAndCurve
        {
            continue;
        }
        let Some(parameter) = breakpoint.conic_parameter.interval.exact_root.clone() else {
            continue;
        };
        insert_exact_conic_breakpoint(
            &mut conic_breakpoints[breakpoint.curve],
            breakpoint.curve,
            parameter.clone(),
            breakpoint.point.clone(),
            policy,
        )?;
        push_arrangement_entry(
            &mut promotions,
            LineRationalQuadraticBezierExactAlgebraicBreakpointPromotion {
                algebraic_breakpoint: index,
                curve: breakpoint.curve,
                parameter,
                point: breakpoint.point.clone(),
            },
        )
        .map_err(line_rational_quadratic_error_from_curve_cell_error)?;
    }
    Ok(promotions)
}

/// Compare every same-curve candidate pair once in report order, before domain filtering.
fn algebraic_conic_breakpoint_orders(
    breakpoints: &[LineRationalQuadraticBezierAlgebraicBreakpoint],
    policy: PredicatePolicy,
) -> Result<
    Vec<LineRationalQuadraticBezierAlgebraicBreakpointOrder>,
    LineRationalQuadraticBezierArrangementError,
> {
    let mut orders = Vec::new();
    for left in 0..breakpoints.len() {
        for right in (left + 1)..breakpoints.len() {
            if breakpoints[left].curve != breakpoints[right].curve {
                continue;
            }
            push_arrangement_entry(
                &mut orders,
                LineRationalQuadraticBezierAlgebraicBreakpointOrder {
                    curve: breakpoints[left].curve,
                    left,
                    right,
                    order: compare_algebraic_conic_parameters(
                        &breakpoints[left].conic_parameter,
                        &breakpoints[right].conic_parameter,
                        policy,
                    )
                    .map_err(LineRationalQuadraticBezierArrangementError::ContactFailure)?,
                },
            )
            .map_err(line_rational_quadratic_error_from_curve_cell_error)?;
        }
    }
    Ok(orders)
}

/// Group only joint-domain candidates without renumbering the underlying evidence. Emit
/// all curve groups before the line groups.
fn algebraic_conic_breakpoint_sequences(
    breakpoints: &[LineRationalQuadraticBezierAlgebraicBreakpoint],
    orders: &[LineRationalQuadraticBezierAlgebraicBreakpointOrder],
    policy: PredicatePolicy,
) -> Result<Vec<LineRationalQuadraticBezierAlgebraicBreakpointSequence>, CurveArrangementCellError>
{
    source_sequences(
        breakpoints,
        |b| {
            (b.domain == LineRationalQuadraticBezierAlgebraicBreakpointDomain::InsideLineAndCurve)
                .then_some((b.curve, b.line))
        },
        LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource::Curve,
        LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource::Line,
        |source, indices| {
            algebraic_conic_breakpoint_sequence_for_source(
                source,
                indices,
                breakpoints,
                orders,
                policy,
            )
        },
    )
}

/// Collect every pair blocking strict order. Sort only after a clean preflight, assuming
/// the same comparisons remain decidable during sorting.
fn algebraic_conic_breakpoint_sequence_for_source(
    source: LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource,
    mut indices: Vec<usize>,
    breakpoints: &[LineRationalQuadraticBezierAlgebraicBreakpoint],
    orders: &[LineRationalQuadraticBezierAlgebraicBreakpointOrder],
    policy: PredicatePolicy,
) -> Result<LineRationalQuadraticBezierAlgebraicBreakpointSequence, CurveArrangementCellError> {
    let mut blockers = Vec::new();
    for left_index in 0..indices.len() {
        for right_index in (left_index + 1)..indices.len() {
            let left = indices[left_index];
            let right = indices[right_index];
            let blocker = match algebraic_conic_order_between(
                source,
                left,
                right,
                breakpoints,
                orders,
                policy,
            ) {
                Some(LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::Before)
                | Some(LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::After) => continue,
                Some(LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::Equal) => {
                    LineRationalQuadraticBezierAlgebraicBreakpointSequenceBlocker::EqualOrder {
                        left,
                        right,
                    }
                }
                Some(LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::Unknown) => {
                    LineRationalQuadraticBezierAlgebraicBreakpointSequenceBlocker::UnknownOrder {
                        left,
                        right,
                    }
                }
                None => {
                    LineRationalQuadraticBezierAlgebraicBreakpointSequenceBlocker::MissingOrder {
                        left,
                        right,
                    }
                }
            };
            push_arrangement_entry(&mut blockers, blocker)?;
        }
    }

    let class = if blockers.is_empty() {
        indices.sort_unstable_by(|left, right| {
            algebraic_conic_ordering_for_sort(source, *left, *right, breakpoints, orders, policy)
                .expect("algebraic conic source order was certified before sorting")
        });
        LineRationalQuadraticBezierAlgebraicBreakpointSequenceClass::Ordered
    } else {
        LineRationalQuadraticBezierAlgebraicBreakpointSequenceClass::Ambiguous
    };

    Ok(LineRationalQuadraticBezierAlgebraicBreakpointSequence {
        source,
        breakpoints: indices,
        class,
        blockers,
    })
}

/// Compare preflighted indices, treating self-comparison as equal. Missing or unresolved
/// evidence returns no order.
fn algebraic_conic_ordering_for_sort(
    source: LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource,
    left: usize,
    right: usize,
    breakpoints: &[LineRationalQuadraticBezierAlgebraicBreakpoint],
    orders: &[LineRationalQuadraticBezierAlgebraicBreakpointOrder],
    policy: PredicatePolicy,
) -> Option<Ordering> {
    if left == right {
        return Some(Ordering::Equal);
    }
    match algebraic_conic_order_between(source, left, right, breakpoints, orders, policy)? {
        LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::Before => Some(Ordering::Less),
        LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::After => Some(Ordering::Greater),
        LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::Equal => Some(Ordering::Equal),
        LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::Unknown => None,
    }
}

/// Use exact line endpoint parameters or the stored represented-root comparison for the
/// selected chart.
fn algebraic_conic_order_between(
    source: LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource,
    left: usize,
    right: usize,
    breakpoints: &[LineRationalQuadraticBezierAlgebraicBreakpoint],
    orders: &[LineRationalQuadraticBezierAlgebraicBreakpointOrder],
    policy: PredicatePolicy,
) -> Option<LineRationalQuadraticBezierAlgebraicBreakpointOrderClass> {
    match source {
        LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource::Line(_) => {
            compare_exact_conic_line_parameters(
                &breakpoints[left].line_parameter,
                &breakpoints[right].line_parameter,
                policy,
            )
        }
        LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource::Curve(curve) => {
            algebraic_conic_curve_order_between(curve, left, right, orders)
        }
    }
}

/// Compare zero or one in the inducing segment's direction, returning no order on
/// predicate failure.
fn compare_exact_conic_line_parameters(
    left: &Real,
    right: &Real,
    policy: PredicatePolicy,
) -> Option<LineRationalQuadraticBezierAlgebraicBreakpointOrderClass> {
    Some(match compare_reals(left, right, policy).value()? {
        Ordering::Less => LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::Before,
        Ordering::Equal => LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::Equal,
        Ordering::Greater => LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::After,
    })
}

/// Look up the requested pair in either orientation. Reverse the relation for a swapped
/// match.
fn algebraic_conic_curve_order_between(
    curve: usize,
    left: usize,
    right: usize,
    orders: &[LineRationalQuadraticBezierAlgebraicBreakpointOrder],
) -> Option<LineRationalQuadraticBezierAlgebraicBreakpointOrderClass> {
    let pair = recorded_pair(orders, left, right, |o| (o.left, o.right))?;
    let order = (pair.curve == curve).then_some(pair.order)?;
    Some(if left < right {
        order
    } else {
        reverse_algebraic_conic_order(order)
    })
}

/// Exchange strict directions and preserve equality and uncertainty.
fn reverse_algebraic_conic_order(
    order: LineRationalQuadraticBezierAlgebraicBreakpointOrderClass,
) -> LineRationalQuadraticBezierAlgebraicBreakpointOrderClass {
    match order {
        LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::Before => {
            LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::After
        }
        LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::After => {
            LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::Before
        }
        LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::Equal => {
            LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::Equal
        }
        LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::Unknown => {
            LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::Unknown
        }
    }
}

/// Pair adjacent boundaries of strictly ordered sequences with the outer limits of their
/// isolators. Skip unavailable references.
fn algebraic_conic_source_spans(
    breakpoints: &[LineRationalQuadraticBezierAlgebraicBreakpoint],
    sequences: &[LineRationalQuadraticBezierAlgebraicBreakpointSequence],
) -> Result<Vec<LineRationalQuadraticBezierAlgebraicSourceSpan>, CurveArrangementCellError> {
    use LineRationalQuadraticBezierAlgebraicSourceSpanBoundary as Boundary;
    let ordered = sequences.iter().filter(|s| {
        s.class == LineRationalQuadraticBezierAlgebraicBreakpointSequenceClass::Ordered
    });
    let mut spans = span_buffer(ordered.clone().map(|s| s.breakpoints.len()))?;
    for sequence in ordered {
        for (left, right) in span_boundaries(
            &sequence.breakpoints,
            Boundary::SourceStart,
            Boundary::Breakpoint,
            Boundary::SourceEnd,
        ) {
            let Some((parameter_lower, _)) =
                algebraic_conic_boundary_interval(sequence.source, left, breakpoints)
            else {
                continue;
            };
            let Some((_, parameter_upper)) =
                algebraic_conic_boundary_interval(sequence.source, right, breakpoints)
            else {
                continue;
            };
            spans.push(LineRationalQuadraticBezierAlgebraicSourceSpan {
                source: sequence.source,
                left,
                right,
                parameter_lower,
                parameter_upper,
            });
        }
    }
    Ok(spans)
}

/// Return singleton bounds for endpoints and line parameters, or the represented conic
/// root's isolator. Missing indices yield no bounds.
fn algebraic_conic_boundary_interval(
    source: LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource,
    boundary: LineRationalQuadraticBezierAlgebraicSourceSpanBoundary,
    breakpoints: &[LineRationalQuadraticBezierAlgebraicBreakpoint],
) -> Option<(Real, Real)> {
    match boundary {
        LineRationalQuadraticBezierAlgebraicSourceSpanBoundary::SourceStart => {
            Some((Real::zero(), Real::zero()))
        }
        LineRationalQuadraticBezierAlgebraicSourceSpanBoundary::SourceEnd => {
            Some((Real::one(), Real::one()))
        }
        LineRationalQuadraticBezierAlgebraicSourceSpanBoundary::Breakpoint(index) => match source {
            LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource::Curve(_) => {
                let interval = &breakpoints.get(index)?.conic_parameter.interval;
                Some((interval.lower.clone(), interval.upper.clone()))
            }
            LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource::Line(_) => {
                let parameter = breakpoints.get(index)?.line_parameter.clone();
                Some((parameter.clone(), parameter))
            }
        },
    }
}

/// Enclose each span independently and retain its original index across skipped envelopes.
fn algebraic_conic_endpoint_envelopes(
    lines: &[LinePathSegment],
    curves: &[RationalQuadraticBezier],
    breakpoints: &[LineRationalQuadraticBezierAlgebraicBreakpoint],
    spans: &[LineRationalQuadraticBezierAlgebraicSourceSpan],
    policy: PredicatePolicy,
) -> Result<Vec<LineRationalQuadraticBezierAlgebraicEndpointEnvelope>, CurveArrangementCellError> {
    let mut envelopes = arrangement_buffer(spans.len())?;
    envelopes.extend(spans.iter().enumerate().filter_map(|(span_index, span)| {
        let left = algebraic_conic_boundary_point_interval(
            span.source,
            span.left,
            lines,
            curves,
            breakpoints,
        )?;
        let right = algebraic_conic_boundary_point_interval(
            span.source,
            span.right,
            lines,
            curves,
            breakpoints,
        )?;
        let extrema = if let LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource::Curve(
            curve_index,
        ) = span.source
        {
            algebraic_conic_span_interior_extrema(curves.get(curve_index)?, span, policy)?
        } else {
            Vec::new()
        };
        let PointInterval {
            x_lower,
            x_upper,
            y_lower,
            y_upper,
        } = left.enclose(&right, &extrema, policy)?;
        Some(LineRationalQuadraticBezierAlgebraicEndpointEnvelope {
            span: span_index,
            x_lower,
            x_upper,
            y_lower,
            y_upper,
        })
    }));
    Ok(envelopes)
}

/// Project stationary points of both coordinates in the closed outer interval. An unknown
/// decision withholds the entire list.
fn algebraic_conic_span_interior_extrema(
    curve: &RationalQuadraticBezier,
    span: &LineRationalQuadraticBezierAlgebraicSourceSpan,
    policy: PredicatePolicy,
) -> Option<Vec<PointInterval>> {
    // A retained algebraic span is an interval certificate, not a materialized
    // sub-conic. We therefore admit quotient-derivative extrema only when
    // exact comparison proves the derivative root is inside the retained
    // source interval. Undecidable membership withholds the envelope instead
    // of approximating, matching Yap's EGC construction boundary.
    let mut extrema = Vec::new();
    for root in rational_quadratic_derivative_roots(curve, ConicCoordinate::X, policy)? {
        if real_in_closed_interval(&root, &span.parameter_lower, &span.parameter_upper, policy)? {
            extrema.push(affine_conic_point_exact_interval(curve, &root, policy)?);
        }
    }
    for root in rational_quadratic_derivative_roots(curve, ConicCoordinate::Y, policy)? {
        if real_in_closed_interval(&root, &span.parameter_lower, &span.parameter_upper, policy)? {
            extrema.push(affine_conic_point_exact_interval(curve, &root, policy)?);
        }
    }
    Some(extrema)
}

/// Fetch the exact source endpoint or inducing line point, declining an invalid index.
fn algebraic_conic_boundary_point_interval(
    source: LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource,
    boundary: LineRationalQuadraticBezierAlgebraicSourceSpanBoundary,
    lines: &[LinePathSegment],
    curves: &[RationalQuadraticBezier],
    breakpoints: &[LineRationalQuadraticBezierAlgebraicBreakpoint],
) -> Option<PointInterval> {
    match boundary {
        LineRationalQuadraticBezierAlgebraicSourceSpanBoundary::SourceStart => match source {
            LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource::Line(line) => {
                Some(PointInterval::exact(lines.get(line)?.start()))
            }
            LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource::Curve(curve) => {
                Some(PointInterval::exact(curves.get(curve)?.start()))
            }
        },
        LineRationalQuadraticBezierAlgebraicSourceSpanBoundary::SourceEnd => match source {
            LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource::Line(line) => {
                Some(PointInterval::exact(lines.get(line)?.end()))
            }
            LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource::Curve(curve) => {
                Some(PointInterval::exact(curves.get(curve)?.end()))
            }
        },
        LineRationalQuadraticBezierAlgebraicSourceSpanBoundary::Breakpoint(index) => {
            Some(PointInterval::exact(&breakpoints.get(index)?.point))
        }
    }
}

/// Closed coordinate bounds for a cubic or conic boundary image or
/// stationary point. A represented image can have nonzero extent.
#[derive(Clone, Debug)]
pub(crate) struct PointInterval {
    /// Lower bound on x.
    pub(crate) x_lower: Real,
    /// Upper bound on x.
    pub(crate) x_upper: Real,
    /// Lower bound on y.
    pub(crate) y_lower: Real,
    /// Upper bound on y.
    pub(crate) y_upper: Real,
}

impl PointInterval {
    /// Use singleton coordinate bounds for an already available point.
    pub(crate) fn exact(point: &Point2) -> Self {
        Self {
            x_lower: point.x.clone(),
            x_upper: point.x.clone(),
            y_lower: point.y.clone(),
            y_upper: point.y.clone(),
        }
    }

    /// Extend the left endpoint box with the right endpoint, then the
    /// stationary images in discovery order. Withhold the whole box on
    /// an undecided comparison. No temporary point list is needed.
    pub(crate) fn enclose(
        mut self,
        right: &Self,
        extrema: &[Self],
        policy: PredicatePolicy,
    ) -> Option<Self> {
        for point in std::iter::once(right).chain(extrema) {
            (self.x_lower, self.x_upper) = certified_min_max(
                &self.x_lower,
                &self.x_upper,
                &point.x_lower,
                &point.x_upper,
                policy,
            )?;
            (self.y_lower, self.y_upper) = certified_min_max(
                &self.y_lower,
                &self.y_upper,
                &point.y_lower,
                &point.y_upper,
                policy,
            )?;
        }
        Some(self)
    }
}

/// Project the homogeneous evaluation only after proving a nonzero weight. Failed division
/// withholds the point.
fn affine_conic_point_exact_interval(
    curve: &RationalQuadraticBezier,
    parameter: &Real,
    policy: PredicatePolicy,
) -> Option<PointInterval> {
    let homogeneous = homogeneous_eval_real(curve, parameter);
    match compare_reals(&homogeneous.w, &Real::zero(), policy).value()? {
        Ordering::Equal => None,
        Ordering::Less | Ordering::Greater => {
            let x = (homogeneous.x / homogeneous.w.clone()).ok()?;
            let y = (homogeneous.y / homogeneous.w).ok()?;
            Some(PointInterval::exact(&Point2::new(x, y)))
        }
    }
}

/// Enclose two ordered intervals by the smaller lower and larger upper bound. A failed
/// comparison withholds both bounds.
fn certified_min_max(
    left_lower: &Real,
    left_upper: &Real,
    right_lower: &Real,
    right_upper: &Real,
    policy: PredicatePolicy,
) -> Option<(Real, Real)> {
    let lower = match compare_reals(left_lower, right_lower, policy).value()? {
        Ordering::Less | Ordering::Equal => left_lower.clone(),
        Ordering::Greater => right_lower.clone(),
    };
    let upper = match compare_reals(left_upper, right_upper, policy).value()? {
        Ordering::Less | Ordering::Equal => right_upper.clone(),
        Ordering::Greater => left_upper.clone(),
    };
    Some((lower, upper))
}

/// Select a scalar coordinate for an independent extrema calculation.
#[derive(Clone, Copy)]
enum ConicCoordinate {
    /// Horizontal component.
    X,
    /// Vertical component.
    Y,
}

/// Expand N′W − NW′. The cubic terms cancel, leaving at most two isolated stationary
/// parameters before clipping.
fn rational_quadratic_derivative_roots(
    curve: &RationalQuadraticBezier,
    coordinate: ConicCoordinate,
    policy: PredicatePolicy,
) -> Option<Vec<Real>> {
    let numerator = rational_quadratic_coordinate_power_coefficients(curve, coordinate);
    let denominator = rational_quadratic_weight_power_coefficients(curve);
    let a = numerator[1].clone() * denominator[0].clone()
        - numerator[0].clone() * denominator[1].clone();
    let b = Real::from(2)
        * (numerator[2].clone() * denominator[0].clone()
            - numerator[0].clone() * denominator[2].clone());
    let c = numerator[2].clone() * denominator[1].clone()
        - numerator[1].clone() * denominator[2].clone();
    solve_conic_quadratic_or_linear_roots(c, b, a, policy)
}

/// Convert the weighted coordinate numerator to ascending powers using unit endpoint
/// weights.
fn rational_quadratic_coordinate_power_coefficients(
    curve: &RationalQuadraticBezier,
    coordinate: ConicCoordinate,
) -> [Real; 3] {
    let p0 = conic_coordinate(curve.start(), coordinate);
    let p1 = conic_coordinate(curve.control(), coordinate) * curve.control_weight().clone();
    let p2 = conic_coordinate(curve.end(), coordinate);
    [
        p0.clone(),
        Real::from(2) * (p1.clone() - p0.clone()),
        p0 - Real::from(2) * p1 + p2,
    ]
}

/// Expand the denominator with Bernstein weights (1,w,1) into ascending powers.
fn rational_quadratic_weight_power_coefficients(curve: &RationalQuadraticBezier) -> [Real; 3] {
    let w = curve.control_weight().clone();
    [
        Real::one(),
        Real::from(2) * (w.clone() - Real::one()),
        Real::one() - Real::from(2) * w + Real::one(),
    ]
}

/// Copy the chosen affine component before applying its Bernstein weight.
fn conic_coordinate(point: &Point2, coordinate: ConicCoordinate) -> Real {
    match coordinate {
        ConicCoordinate::X => point.x.clone(),
        ConicCoordinate::Y => point.y.clone(),
    }
}

/// Select the derivative degree by a certified leading coefficient sign. An unknown degree
/// withholds all roots.
fn solve_conic_quadratic_or_linear_roots(
    a: Real,
    b: Real,
    c: Real,
    policy: PredicatePolicy,
) -> Option<Vec<Real>> {
    match compare_reals(&a, &Real::zero(), policy).value()? {
        Ordering::Equal => solve_conic_linear_roots(b, c, policy),
        Ordering::Less | Ordering::Greater => solve_conic_quadratic_roots(a, b, c, policy),
    }
}

/// Solve bt + c = 0 by division. A constant derivative numerator has no isolated
/// stationary events, including when it vanishes everywhere.
fn solve_conic_linear_roots(b: Real, c: Real, policy: PredicatePolicy) -> Option<Vec<Real>> {
    match compare_reals(&b, &Real::zero(), policy).value()? {
        Ordering::Equal => Some(Vec::new()),
        Ordering::Less | Ordering::Greater => Some(vec![(-c / b).ok()?]),
    }
}

/// Use the discriminant for nonzero leading coefficient and emit a repeated root once.
/// Decline failed square roots, divisions or comparisons.
fn solve_conic_quadratic_roots(
    a: Real,
    b: Real,
    c: Real,
    policy: PredicatePolicy,
) -> Option<Vec<Real>> {
    let discriminant = b.clone() * b.clone() - Real::from(4) * a.clone() * c;
    match compare_reals(&discriminant, &Real::zero(), policy).value()? {
        Ordering::Less => Some(Vec::new()),
        Ordering::Equal => Some(vec![((-b) / (Real::from(2) * a)).ok()?]),
        Ordering::Greater => {
            let root = discriminant.sqrt().ok()?;
            let denominator = Real::from(2) * a;
            let first = ((-b.clone() - root.clone()) / denominator.clone()).ok()?;
            let second = ((-b + root) / denominator).ok()?;
            Some(vec![first, second])
        }
    }
}

/// Require both bound comparisons to decide membership, including equality at either end.
pub(crate) fn real_in_closed_interval(
    value: &Real,
    lower: &Real,
    upper: &Real,
    policy: PredicatePolicy,
) -> Option<bool> {
    let lower_cmp = compare_reals(value, lower, policy).value()?;
    let upper_cmp = compare_reals(value, upper, policy).value()?;
    Some(
        matches!(lower_cmp, Ordering::Equal | Ordering::Greater)
            && matches!(upper_cmp, Ordering::Equal | Ordering::Less),
    )
}

/// Preserve direct or refined order evidence for inverse visits on a single conic.
fn compare_algebraic_conic_parameters(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Result<LineRationalQuadraticBezierAlgebraicBreakpointOrderClass, BezierContactFailure> {
    use LineRationalQuadraticBezierAlgebraicBreakpointOrderClass as Order;
    Ok(match compare_contact_roots(left, right, policy)? {
        Some(Ordering::Less) => Order::Before,
        Some(Ordering::Equal) => Order::Equal,
        Some(Ordering::Greater) => Order::After,
        None => Order::Unknown,
    })
}

/// Merge equal line images and reject an undecided point test before appending the
/// projected witness.
fn insert_line_breakpoint(
    breakpoints: &mut Vec<MixedConicLineArrangementBreakpoint>,
    line_index: usize,
    line: &LinePathSegment,
    point: Point2,
    policy: PredicatePolicy,
) -> Result<(), LineRationalQuadraticBezierArrangementError> {
    for existing in breakpoints.iter() {
        match point2_equal(&existing.point, &point, policy).value() {
            Some(true) => return Ok(()),
            Some(false) => {}
            None => {
                return Err(LineRationalQuadraticBezierArrangementError::UndecidablePointEquality);
            }
        }
    }
    push_arrangement_entry(breakpoints, line_breakpoint(line_index, line, point))
        .map_err(line_rational_quadratic_error_from_curve_cell_error)
}

/// Insert the parameter and affine image already certified by the direct predicate.
fn insert_conic_breakpoint(
    breakpoints: &mut Vec<RationalQuadraticBezierRealBreakpoint>,
    curve_index: usize,
    event: &LineRationalQuadraticBezierIntersection,
    policy: PredicatePolicy,
) -> Result<(), LineRationalQuadraticBezierArrangementError> {
    insert_exact_conic_breakpoint(
        breakpoints,
        curve_index,
        event.parameter.clone(),
        event.point.clone(),
        policy,
    )
}

/// Deduplicate parameters while retaining distinct visits to the same point. Report the
/// curve on comparison failure.
fn insert_exact_conic_breakpoint(
    breakpoints: &mut Vec<RationalQuadraticBezierRealBreakpoint>,
    curve_index: usize,
    parameter: Real,
    point: Point2,
    policy: PredicatePolicy,
) -> Result<(), LineRationalQuadraticBezierArrangementError> {
    for existing in breakpoints.iter() {
        match compare_reals(&existing.parameter, &parameter, policy).value() {
            Some(Ordering::Equal) => return Ok(()),
            Some(Ordering::Less | Ordering::Greater) => {}
            None => {
                return Err(
                    LineRationalQuadraticBezierArrangementError::UndecidableConicOrder {
                        curve: curve_index,
                    },
                );
            }
        }
    }
    push_arrangement_entry(
        breakpoints,
        RationalQuadraticBezierRealBreakpoint {
            curve: curve_index,
            parameter,
            point,
        },
    )
    .map_err(line_rational_quadratic_error_from_curve_cell_error)
}

/// Store a dot product over squared length, avoiding division by the segment scale.
fn line_breakpoint(
    line_index: usize,
    line: &LinePathSegment,
    point: Point2,
) -> MixedConicLineArrangementBreakpoint {
    let dx = line.end().x.clone() - line.start().x.clone();
    let dy = line.end().y.clone() - line.start().y.clone();
    let px = point.x.clone() - line.start().x.clone();
    let py = point.y.clone() - line.start().y.clone();
    let parameter_numerator = px * dx.clone() + py * dy.clone();
    let parameter_denominator = dx.clone() * dx + dy.clone() * dy;
    MixedConicLineArrangementBreakpoint {
        line: line_index,
        point,
        parameter_numerator,
        parameter_denominator,
    }
}

/// Check all pairs before sorting by projection, then merge neighboring equal points.
/// Sorting assumes stable comparison results.
fn sort_and_dedup_line_breakpoints(
    breakpoints: &mut [Vec<MixedConicLineArrangementBreakpoint>],
    policy: PredicatePolicy,
) -> Result<(), LineRationalQuadraticBezierArrangementError> {
    for (line_index, points) in breakpoints.iter_mut().enumerate() {
        certify_line_orders(points, line_index, policy)?;
        points.sort_by(|left, right| {
            compare_line_parameters(left, right, policy)
                .expect("line breakpoint order was certified before sorting")
        });
        dedup_visits(points, |last, point| {
            point2_equal(&last.point, &point.point, policy)
                .value()
                .ok_or(LineRationalQuadraticBezierArrangementError::UndecidablePointEquality)
        })?;
    }
    Ok(())
}

/// Refuse a line at its first incomparable pair of projected visits.
fn certify_line_orders(
    points: &[MixedConicLineArrangementBreakpoint],
    line_index: usize,
    policy: PredicatePolicy,
) -> Result<(), LineRationalQuadraticBezierArrangementError> {
    for left in 0..points.len() {
        for right in (left + 1)..points.len() {
            compare_line_parameters(&points[left], &points[right], policy).ok_or(
                LineRationalQuadraticBezierArrangementError::UndecidableLineOrder {
                    line: line_index,
                },
            )?;
        }
    }
    Ok(())
}

/// Cross multiply projected numerators by the opposite positive squared lengths before
/// comparing.
fn compare_line_parameters(
    left: &MixedConicLineArrangementBreakpoint,
    right: &MixedConicLineArrangementBreakpoint,
    policy: PredicatePolicy,
) -> Option<Ordering> {
    compare_reals(
        &(left.parameter_numerator.clone() * right.parameter_denominator.clone()),
        &(right.parameter_numerator.clone() * left.parameter_denominator.clone()),
        policy,
    )
    .value()
}

/// Preflight all parameter comparisons, sort assuming stable decisions and coalesce only
/// equal source parameters.
fn sort_and_dedup_conic_breakpoints(
    breakpoints: &mut [Vec<RationalQuadraticBezierRealBreakpoint>],
    policy: PredicatePolicy,
) -> Result<(), LineRationalQuadraticBezierArrangementError> {
    for (curve_index, points) in breakpoints.iter_mut().enumerate() {
        certify_conic_orders(points, curve_index, policy)?;
        points.sort_by(|left, right| {
            compare_reals(&left.parameter, &right.parameter, policy)
                .value()
                .expect("conic breakpoint order was certified before sorting")
        });
        dedup_visits(points, |last, point| {
            compare_reals(&last.parameter, &point.parameter, policy)
                .value()
                .map(|order| order == Ordering::Equal)
                .ok_or(
                    LineRationalQuadraticBezierArrangementError::UndecidableConicOrder {
                        curve: curve_index,
                    },
                )
        })?;
    }
    Ok(())
}

/// Check every native pair on each curve and identify the source of the first undecided
/// comparison.
fn certify_conic_orders(
    points: &[RationalQuadraticBezierRealBreakpoint],
    curve_index: usize,
    policy: PredicatePolicy,
) -> Result<(), LineRationalQuadraticBezierArrangementError> {
    for left in 0..points.len() {
        for right in (left + 1)..points.len() {
            compare_reals(&points[left].parameter, &points[right].parameter, policy)
                .value()
                .ok_or(
                    LineRationalQuadraticBezierArrangementError::UndecidableConicOrder {
                        curve: curve_index,
                    },
                )?;
        }
    }
    Ok(())
}

/// Convert consecutive distinct projected points to segments. Construction failure maps to
/// unresolved point equality.
fn build_line_fragments(
    breakpoints: &[Vec<MixedConicLineArrangementBreakpoint>],
    policy: PredicatePolicy,
) -> Result<Vec<MixedConicLineArrangementFragment>, LineRationalQuadraticBezierArrangementError> {
    let mut fragments = fragment_buffer(breakpoints)
        .map_err(line_rational_quadratic_error_from_curve_cell_error)?;
    for points in breakpoints {
        for window in points.windows(2) {
            if compare_line_parameters(&window[0], &window[1], policy).ok_or(
                LineRationalQuadraticBezierArrangementError::UndecidableLineOrder {
                    line: window[0].line,
                },
            )? == Ordering::Equal
            {
                continue;
            }
            fragments.push(MixedConicLineArrangementFragment {
                source_line: window[0].line,
                start: window[0].clone(),
                end: window[1].clone(),
                segment: LinePathSegment::new(
                    window[0].point.clone(),
                    window[1].point.clone(),
                    policy,
                )
                .map_err(|_| {
                    LineRationalQuadraticBezierArrangementError::UndecidablePointEquality
                })?,
            });
        }
    }
    Ok(fragments)
}

/// Restrict each source between consecutive parameters, skipping equality and refusing
/// undecided order.
fn build_conic_fragments(
    breakpoints: &[Vec<RationalQuadraticBezierRealBreakpoint>],
    curves: &[RationalQuadraticBezier],
    policy: PredicatePolicy,
) -> Result<Vec<RationalQuadraticBezierRealFragment>, LineRationalQuadraticBezierArrangementError> {
    let mut fragments = fragment_buffer(breakpoints)
        .map_err(line_rational_quadratic_error_from_curve_cell_error)?;
    for points in breakpoints {
        for window in points.windows(2) {
            match compare_reals(&window[0].parameter, &window[1].parameter, policy).value() {
                Some(Ordering::Equal) => continue,
                Some(Ordering::Less | Ordering::Greater) => {}
                None => {
                    return Err(
                        LineRationalQuadraticBezierArrangementError::UndecidableConicOrder {
                            curve: window[0].curve,
                        },
                    );
                }
            }
            let fragment =
                rational_quadratic_subcurve_real(&curves[window[0].curve], &window[0], &window[1]);
            fragments.push(fragment);
        }
    }
    Ok(fragments)
}

/// Reparameterize H on `[a,b]` to the unit interval. Its middle control is H(a) +
/// (b−a)H′(a)/2 by the initial derivative identity.
fn rational_quadratic_subcurve_real(
    curve: &RationalQuadraticBezier,
    start: &RationalQuadraticBezierRealBreakpoint,
    end: &RationalQuadraticBezierRealBreakpoint,
) -> RationalQuadraticBezierRealFragment {
    let start_control = homogeneous_eval_real(curve, &start.parameter);
    let end_control = homogeneous_eval_real(curve, &end.parameter);
    let delta = end.parameter.clone() - start.parameter.clone();
    let derivative = homogeneous_derivative_real(curve, &start.parameter);
    let half = Real::from(2);
    let control = HomogeneousPoint2 {
        x: start_control.x.clone()
            + (delta.clone() * derivative.x / half.clone()).expect("nonzero two"),
        y: start_control.y.clone()
            + (delta.clone() * derivative.y / half.clone()).expect("nonzero two"),
        w: start_control.w.clone() + (delta * derivative.w / half).expect("nonzero two"),
    };
    RationalQuadraticBezierRealFragment {
        source_curve: start.curve,
        start: start.clone(),
        end: end.clone(),
        start_control,
        control,
        end_control,
    }
}

/// Evaluate all three Bernstein components without projecting the weight.
fn homogeneous_eval_real(curve: &RationalQuadraticBezier, parameter: &Real) -> HomogeneousPoint2 {
    let one_minus_t = Real::one() - parameter.clone();
    let b0 = one_minus_t.clone() * one_minus_t.clone();
    let b1 = Real::from(2) * one_minus_t * parameter.clone();
    let b2 = parameter.clone() * parameter.clone();
    let weighted_b1 = b1 * curve.control_weight().clone();
    HomogeneousPoint2 {
        x: curve.start().x.clone() * b0.clone()
            + curve.control().x.clone() * weighted_b1.clone()
            + curve.end().x.clone() * b2.clone(),
        y: curve.start().y.clone() * b0.clone()
            + curve.control().y.clone() * weighted_b1.clone()
            + curve.end().y.clone() * b2.clone(),
        w: b0 + weighted_b1 + b2,
    }
}

/// Summarize scalar representations across line endpoints, affine conic controls and
/// middle weights.
fn input_exact_facts(
    lines: &[LinePathSegment],
    curves: &[RationalQuadraticBezier],
) -> RealExactSetFacts {
    let endpoints = lines.iter().flat_map(line_coordinates);
    let controls = curves.iter().flat_map(|curve| {
        [
            &curve.start().x,
            &curve.start().y,
            &curve.control().x,
            &curve.control().y,
            &curve.end().x,
            &curve.end().y,
            curve.control_weight(),
        ]
    });
    Real::exact_set_facts(endpoints.chain(controls))
}

/// Summarize emitted line endpoints and all three components of every restricted
/// homogeneous control. Exclude parameter and root evidence.
fn fragment_exact_facts(
    lines: &[MixedConicLineArrangementFragment],
    curves: &[RationalQuadraticBezierRealFragment],
) -> RealExactSetFacts {
    let endpoints = lines
        .iter()
        .flat_map(|fragment| line_coordinates(&fragment.segment));
    let controls = curves.iter().flat_map(|fragment| {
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
    });
    Real::exact_set_facts(endpoints.chain(controls))
}
