//! Exact orthogonal polygon PCB pad predicates.
//!
//! Non-convex orthogonal pads cover castellated/custom SMD copper, thermal
//! islands, and footprint artwork that cannot be represented by the convex pad
//! carrier. This module keeps those pads as retained path-domain polygon
//! records: it validates a simple rectilinear boundary, then certifies trace
//! and board clearance by exact edge predicates. It deliberately does not
//! triangulate, union copper, clip to boards, or materialize meshes. Imported
//! geometry remains a precise
//! object until exact predicates decide whether a candidate route is valid. The
//! containment test is an exact rectilinear specialization of Shimrat's
//! crossing test and Haines' "Point in Polygon Strategies" (*Graphics Gems IV*,
//! 1994), avoiding tolerance rays or sampled fill rules.

use std::cmp::Ordering;

use hyperlimit::{
    Point2, PredicatePolicy, SegmentIntersection, classify_segment_intersection_with_facts,
    compare_reals, point2_equal,
};
use hyperreal::{Real, RealExactSetFacts};

use crate::pcb::{
    BoardContourError, BoardContourOrientation, ClearanceStatus, PadBoardClearanceReport,
    PcbBoardOutline, PcbTrace, TraceClearanceReport,
};
use crate::pcb_shared::{
    classify_swept_distance, edge_cross, pad_margin_report, polygon_edges,
    polygon_signed_area_twice, segment_segment_distance_squared, unknown_pad_board_report,
    unknown_trace_report, update_minimum_distance, vertex_extrema,
};
use crate::segment::LinePathSegment;

/// Cached facts for an exact orthogonal polygon PCB pad.
#[derive(Clone, Debug, PartialEq)]
pub struct PcbOrthogonalPadFacts {
    /// Exact-set facts across all retained vertex coordinates.
    pub exact: RealExactSetFacts,
    /// Certified winding orientation.
    pub orientation: BoardContourOrientation,
}

/// Exact simple orthogonal PCB pad.
///
/// The pad may be non-convex, but every edge must be horizontal or vertical and
/// the boundary must be simple. Keeping this footprint as an ordered polygon
/// lets route predicates reason about notches and tabs while avoiding copper
/// boolean execution in `hyperpath`.
#[derive(Clone, Debug, PartialEq)]
pub struct PcbOrthogonalPad {
    /// Electrical connectivity identifier used to exempt same-net copper from pair spacing.
    net: crate::pcb::NetId,
    /// Copper layer used to select participating traces and pads.
    layer: crate::pcb::TraceLayer,
    /// Boundary in traversal order, with the closing edge implicit.
    vertices: Vec<Point2>,
    /// Representation and geometric facts established when this shape was constructed.
    facts: PcbOrthogonalPadFacts,
}

impl PcbOrthogonalPad {
    /// Construct an orthogonal polygon pad under an explicit predicate policy.
    pub fn new(
        net: crate::pcb::NetId,
        layer: crate::pcb::TraceLayer,
        vertices: Vec<Point2>,
        policy: PredicatePolicy,
    ) -> Result<Self, BoardContourError> {
        let policy = policy.certified_only();
        if vertices.len() < 4 {
            return Err(BoardContourError::TooFewVertices);
        }
        let signed_area_twice = polygon_signed_area_twice(&vertices);
        let orientation = match compare_reals(&signed_area_twice, &Real::zero(), policy).value() {
            Some(Ordering::Greater) => BoardContourOrientation::CounterClockwise,
            Some(Ordering::Less) => BoardContourOrientation::Clockwise,
            Some(Ordering::Equal) => return Err(BoardContourError::DegenerateArea),
            None => return Err(BoardContourError::UnknownOrientation),
        };
        validate_orthogonal_edges(&vertices, policy)?;
        validate_simple_polygon(&vertices, policy)?;
        let refs = vertices
            .iter()
            .flat_map(|point| [&point.x, &point.y])
            .collect::<Vec<_>>();
        let facts = PcbOrthogonalPadFacts {
            exact: Real::exact_set_facts(refs),
            orientation,
        };
        Ok(Self {
            net,
            layer,
            vertices,
            facts,
        })
    }

    /// Return pad net.
    pub const fn net(&self) -> crate::pcb::NetId {
        self.net
    }

    /// Return pad layer.
    pub const fn layer(&self) -> crate::pcb::TraceLayer {
        self.layer
    }

    /// Return retained vertices in winding order.
    pub fn vertices(&self) -> &[Point2] {
        &self.vertices
    }

    /// Return certified winding orientation.
    pub const fn orientation(&self) -> BoardContourOrientation {
        self.facts.orientation
    }

    /// Return cached exact facts.
    pub const fn facts(&self) -> &PcbOrthogonalPadFacts {
        &self.facts
    }
}

/// Check same-layer different-net clearance between a trace and an orthogonal pad.
///
/// Endpoint containment and edge intersections certify contact exactly.
/// Otherwise the minimum squared distance between the trace centerline and
/// every retained pad edge is compared against the swept trace width plus the
/// requested clearance.
pub fn check_trace_orthogonal_pad_clearance(
    trace: &PcbTrace,
    pad: &PcbOrthogonalPad,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> TraceClearanceReport {
    let policy = policy.certified_only();
    if trace.layer() != pad.layer() || trace.net() == pad.net() {
        return TraceClearanceReport {
            status: ClearanceStatus::NotApplicable,
            centerline_intersection: None,
            axis_gap: None,
        };
    }
    let Some(distance_squared) =
        segment_orthogonal_polygon_distance_squared(trace.swept().centerline(), pad, policy)
    else {
        return unknown_trace_report();
    };
    classify_swept_distance(
        distance_squared,
        trace.swept().width(),
        required_clearance,
        policy,
    )
}

/// Check exact clearance from an orthogonal pad to a rectangular board.
///
/// For an axis-aligned board envelope, pad-to-edge clearance is decided by the
/// exact extrema of the retained polygon vertices. This reports manufacturing
/// fit only; it does not clip the pad to the board or execute a copper boolean.
pub fn check_orthogonal_pad_board_clearance(
    pad: &PcbOrthogonalPad,
    board: &PcbBoardOutline,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> PadBoardClearanceReport {
    let policy = policy.certified_only();
    let Some((min_x, max_x, min_y, max_y)) = vertex_extrema(pad.vertices(), policy) else {
        return unknown_pad_board_report();
    };
    let margins = [
        min_x - board.min().x.clone(),
        board.max().x.clone() - max_x,
        min_y - board.min().y.clone(),
        board.max().y.clone() - max_y,
    ];
    pad_margin_report(&margins, required_clearance, policy)
}

/// Test containment and edge intersection before minimizing the exterior distance over the rectilinear boundary.
fn segment_orthogonal_polygon_distance_squared(
    segment: &LinePathSegment,
    pad: &PcbOrthogonalPad,
    policy: PredicatePolicy,
) -> Option<Real> {
    if point_inside_orthogonal_polygon(segment.start(), pad.vertices(), policy)?
        || point_inside_orthogonal_polygon(segment.end(), pad.vertices(), policy)?
    {
        return Some(Real::zero());
    }
    let edges = polygon_edges(pad.vertices(), policy)?;
    let mut minimum = None;
    for edge in &edges {
        let intersection = classify_segment_intersection_with_facts(
            segment.start(),
            segment.end(),
            edge.start(),
            edge.end(),
            segment.facts().segment,
            edge.facts().segment,
            policy,
        )
        .value()?;
        if !matches!(intersection, SegmentIntersection::Disjoint) {
            return Some(Real::zero());
        }
        update_minimum_distance(
            &mut minimum,
            segment_segment_distance_squared(segment, edge, policy)?,
            policy,
        )?;
    }
    minimum
}

/// Include points on the boundary and classify other points by the parity of half-open vertical edge crossings.
pub(crate) fn point_inside_orthogonal_polygon(
    point: &Point2,
    vertices: &[Point2],
    policy: PredicatePolicy,
) -> Option<bool> {
    let mut crossings = 0usize;
    for index in 0..vertices.len() {
        let start = &vertices[index];
        let end = &vertices[(index + 1) % vertices.len()];
        if point_on_closed_segment(point, start, end, policy)? {
            return Some(true);
        }
        if compare_reals(&start.x, &end.x, policy).value()? != Ordering::Equal {
            continue;
        }
        let (min_y, max_y) = ordered_pair(&start.y, &end.y, policy)?;
        let above_low = compare_reals(&min_y, &point.y, policy).value()?;
        let below_high = compare_reals(&point.y, &max_y, policy).value()?;
        if !matches!(above_low, Ordering::Less | Ordering::Equal)
            || !matches!(below_high, Ordering::Less)
        {
            continue;
        }
        if compare_reals(&point.x, &start.x, policy).value()? == Ordering::Less {
            crossings += 1;
        }
    }
    Some(crossings % 2 == 1)
}

/// Check collinearity and both coordinate ranges to include exactly the finite segment.
fn point_on_closed_segment(
    point: &Point2,
    start: &Point2,
    end: &Point2,
    policy: PredicatePolicy,
) -> Option<bool> {
    let cross_value = edge_cross(start, end, point);
    if compare_reals(&cross_value, &Real::zero(), policy).value()? != Ordering::Equal {
        return Some(false);
    }
    let (min_x, max_x) = ordered_pair(&start.x, &end.x, policy)?;
    let (min_y, max_y) = ordered_pair(&start.y, &end.y, policy)?;
    Some(
        matches!(
            compare_reals(&min_x, &point.x, policy).value()?,
            Ordering::Less | Ordering::Equal
        ) && matches!(
            compare_reals(&point.x, &max_x, policy).value()?,
            Ordering::Less | Ordering::Equal
        ) && matches!(
            compare_reals(&min_y, &point.y, policy).value()?,
            Ordering::Less | Ordering::Equal
        ) && matches!(
            compare_reals(&point.y, &max_y, policy).value()?,
            Ordering::Less | Ordering::Equal
        ),
    )
}

/// Require every consecutive pair, including the closing edge, to define a nonzero horizontal or vertical segment.
/// A structural displacement can lack a zero proof even when the endpoints
/// are ordered. Query equality only for that case, under the caller's
/// certified policy. An unresolved comparison cannot prove collapse.
pub(crate) fn validate_orthogonal_edges(
    vertices: &[Point2],
    policy: PredicatePolicy,
) -> Result<(), BoardContourError> {
    for edge in polygon_edges(vertices, policy).ok_or(BoardContourError::UnknownOrientation)? {
        if edge.facts().axis_aligned.is_none() {
            return Err(BoardContourError::NonOrthogonal);
        }
        let collapsed = edge
            .facts()
            .known_degenerate
            .or_else(|| point2_equal(edge.start(), edge.end(), policy).value());
        if collapsed.ok_or(BoardContourError::UnknownOrientation)? {
            return Err(BoardContourError::CollinearEdge);
        }
    }
    Ok(())
}

/// Test every nonadjacent edge pair of the closed walk for certified disjointness.
fn validate_simple_polygon(
    vertices: &[Point2],
    policy: PredicatePolicy,
) -> Result<(), BoardContourError> {
    let edges = polygon_edges(vertices, policy).ok_or(BoardContourError::UnknownOrientation)?;
    for first_index in 0..edges.len() {
        for second_index in (first_index + 1)..edges.len() {
            if adjacent_edges(first_index, second_index, edges.len()) {
                continue;
            }
            let first = &edges[first_index];
            let second = &edges[second_index];
            let relation = classify_segment_intersection_with_facts(
                first.start(),
                first.end(),
                second.start(),
                second.end(),
                first.facts().segment,
                second.facts().segment,
                policy,
            )
            .value()
            .ok_or(BoardContourError::UnknownOrientation)?;
            if !matches!(relation, SegmentIntersection::Disjoint) {
                return Err(BoardContourError::SelfIntersecting);
            }
        }
    }
    Ok(())
}

/// Test consecutive indices in cyclic order, with the smaller index supplied first.
fn adjacent_edges(first: usize, second: usize, len: usize) -> bool {
    first + 1 == second || (first == 0 && second + 1 == len)
}

/// Return coordinate endpoints in increasing order when their order can be decided.
fn ordered_pair(first: &Real, second: &Real, policy: PredicatePolicy) -> Option<(Real, Real)> {
    match compare_reals(first, second, policy).value()? {
        Ordering::Less | Ordering::Equal => Some((first.clone(), second.clone())),
        Ordering::Greater => Some((second.clone(), first.clone())),
    }
}
