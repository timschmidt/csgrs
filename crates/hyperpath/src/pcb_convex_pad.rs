//! Exact convex polygon PCB pad predicates.
//!
//! Convex polygon pads cover chamfered, diamond, trapezoid, and other
//! non-rectangular footprint copper without making `hyperpath` a copper boolean
//! engine. The retained pad is a simple strictly convex polygon; clearance
//! predicates replay exact segment/edge and squared-distance tests.

use std::cmp::Ordering;

use hyperlimit::{Point2, PredicatePolicy, compare_reals};
use hyperreal::{Real, RealExactSetFacts};

use crate::pcb::{
    BoardContourError, BoardContourOrientation, ClearanceStatus, PadBoardClearanceReport,
    PcbBoardOutline, PcbTrace, TraceClearanceReport,
};
use crate::pcb_shared::{
    edge_cross, pad_margin_report, polygon_pad_spacing, polygon_signed_area_twice,
    unknown_pad_board_report, vertex_extrema,
};

/// Cached facts for an exact convex polygon PCB pad.
#[derive(Clone, Debug, PartialEq)]
pub struct PcbConvexPadFacts {
    /// Exact-set facts across all retained vertex coordinates.
    pub exact: RealExactSetFacts,
    /// Certified winding orientation.
    pub orientation: BoardContourOrientation,
}

/// Exact strictly convex polygonal PCB pad.
///
/// This retained footprint carrier represents polygon copper directly as
/// authored vertices, not as a triangulated mesh or post-union shape. The
/// constructor accepts only strictly convex polygons with certified winding,
/// and the trace predicate certifies overlap or spacing by exact
/// segment/segment predicates plus squared distances. Candidate routes and
/// footprint imports become trusted only after
/// exact object validation and exact predicate replay. The point-in-polygon
/// half-plane test is the convex specialization of the crossing/winding tests
/// surveyed by Haines, "Point in Polygon Strategies," *Graphics Gems IV*
/// (1994), avoiding a tolerance ray cast for this pad family.
#[derive(Clone, Debug, PartialEq)]
pub struct PcbConvexPad {
    /// Electrical connectivity identifier used to exempt same-net copper from pair spacing.
    net: crate::pcb::NetId,
    /// Copper layer used to select participating traces and pads.
    layer: crate::pcb::TraceLayer,
    /// Boundary in traversal order, with the closing edge implicit.
    vertices: Vec<Point2>,
    /// Representation and geometric facts established when this shape was constructed.
    facts: PcbConvexPadFacts,
}

impl PcbConvexPad {
    /// Admit a simple copper boundary with strictly consistent turns and certified winding.
    /// Require at least three vertices with implicit closure. Reject zero area,
    /// collinear turns and undecided orientation. Four or more vertices
    /// require pairwise nonadjacent edge checks, even with consistent turns.
    pub fn new(
        net: crate::pcb::NetId,
        layer: crate::pcb::TraceLayer,
        vertices: Vec<Point2>,
        policy: PredicatePolicy,
    ) -> Result<Self, BoardContourError> {
        let policy = policy.certified_only();
        if vertices.len() < 3 {
            return Err(BoardContourError::TooFewVertices);
        }
        let signed_area_twice = polygon_signed_area_twice(&vertices);
        let orientation = match compare_reals(&signed_area_twice, &Real::zero(), policy).value() {
            Some(Ordering::Greater) => BoardContourOrientation::CounterClockwise,
            Some(Ordering::Less) => BoardContourOrientation::Clockwise,
            Some(Ordering::Equal) => return Err(BoardContourError::DegenerateArea),
            None => return Err(BoardContourError::UnknownOrientation),
        };
        validate_strict_convexity(&vertices, orientation, policy)?;
        if vertices.len() > 3 {
            crate::pcb::validate_simple_polygon_edges(&vertices, policy)?;
        }
        let refs = vertices
            .iter()
            .flat_map(|point| [&point.x, &point.y])
            .collect::<Vec<_>>();
        let facts = PcbConvexPadFacts {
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
    pub const fn facts(&self) -> &PcbConvexPadFacts {
        &self.facts
    }
}

/// Check same-layer different-net clearance between a trace and a convex pad.
///
/// A contained endpoint or an edge intersection proves contact. For exterior
/// traces, compare centerline distance with half the trace width, then with
/// that radius plus the nonnegative spacing. Tangency shorts copper. Positive
/// gaps may equal the rule. Distances need not be mutually ordered when each
/// comparison with the limits is decisive. An unresolved possible short keeps
/// the result unknown unless another candidate proves contact.
pub fn check_trace_convex_pad_clearance(
    trace: &PcbTrace,
    pad: &PcbConvexPad,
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
    polygon_pad_spacing(
        trace,
        pad.vertices(),
        |point| point_inside_convex_polygon(point, pad.vertices(), pad.orientation(), policy),
        required_clearance,
        policy,
    )
}

/// Check exact clearance from a convex pad to an axis-aligned rectangular board.
///
/// Supply a nonnegative spacing. Each margin at a vertex extremum must
/// meet or equal it. Undecided extrema give an unknown status. Otherwise
/// any failing margin proves a violation and the report can omit a minimum
/// when the margins cannot be ordered.
pub fn check_convex_pad_board_clearance(
    pad: &PcbConvexPad,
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

/// Check membership in every oriented closed half-plane of the validated convex pad.
fn point_inside_convex_polygon(
    point: &Point2,
    vertices: &[Point2],
    orientation: BoardContourOrientation,
    policy: PredicatePolicy,
) -> Option<bool> {
    for index in 0..vertices.len() {
        let edge_start = &vertices[index];
        let edge_end = &vertices[(index + 1) % vertices.len()];
        let side = oriented_edge_side(edge_start, edge_end, point, orientation);
        if compare_reals(&side, &Real::zero(), policy).value()? == Ordering::Less {
            return Some(false);
        }
    }
    Some(true)
}

/// Require a nonzero turn matching the winding at every vertex. Simplicity is checked separately.
fn validate_strict_convexity(
    vertices: &[Point2],
    orientation: BoardContourOrientation,
    policy: PredicatePolicy,
) -> Result<(), BoardContourError> {
    for index in 0..vertices.len() {
        let previous = &vertices[index];
        let current = &vertices[(index + 1) % vertices.len()];
        let next = &vertices[(index + 2) % vertices.len()];
        let cross_value = edge_cross(previous, current, next);
        let expected = match orientation {
            BoardContourOrientation::CounterClockwise => Ordering::Greater,
            BoardContourOrientation::Clockwise => Ordering::Less,
        };
        match compare_reals(&cross_value, &Real::zero(), policy).value() {
            Some(Ordering::Equal) => return Err(BoardContourError::CollinearEdge),
            Some(ordering) if ordering == expected => {}
            Some(_) => return Err(BoardContourError::NonConvex),
            None => return Err(BoardContourError::UnknownOrientation),
        }
    }
    Ok(())
}

/// Return the edge determinant with sign chosen so a point strictly inside the supporting half-plane has positive value.
fn oriented_edge_side(
    edge_start: &Point2,
    edge_end: &Point2,
    point: &Point2,
    orientation: BoardContourOrientation,
) -> Real {
    let cross_value = edge_cross(edge_start, edge_end, point);
    match orientation {
        BoardContourOrientation::CounterClockwise => cross_value,
        BoardContourOrientation::Clockwise => -cross_value,
    }
}
