//! Exact oriented PCB pad predicates.
//!
//! Retain the unit width direction and derive a perpendicular height direction.
//! Both the board envelope and the trace checks use the exact rotated corners.

use std::cmp::Ordering;

use hyperlimit::{Point2, PredicatePolicy, compare_reals};
use hyperreal::{Real, RealExactSetFacts};

use crate::pcb::{
    ClearanceStatus, PadBoardClearanceReport, PcbBoardOutline, PcbTrace, RectPadCheck,
    RectPadError, TraceClearanceReport, TraceWidthClass, rect_extents,
};
use crate::pcb_shared::{
    PadSpacing, classify_swept_distance, dot, pad_margin_report, squared_norm,
    unknown_pad_board_report, unknown_trace_report,
};
use crate::segment::LinePathSegment;

/// Cached facts for an exact oriented rectangular pad.
#[derive(Clone, Debug, PartialEq)]
pub struct PcbOrientedRectPadFacts {
    /// Exact-set facts across center, extents, and local X-axis coordinates.
    pub exact: RealExactSetFacts,
    /// Width sign class.
    pub width_class: TraceWidthClass,
    /// Height sign class.
    pub height_class: TraceWidthClass,
    /// Exact unit-length certificate value for the retained local X axis.
    pub local_x_length_squared: Real,
}

/// Exact arbitrary-angle rectangular PCB pad with a retained unit local axis.
///
/// The orientation is stored as an exact unit vector `local_x`; `local_y` is
/// derived by the exact perpendicular `(-y, x)`. Construction rejects
/// non-unit vectors instead of normalizing them through a square root. The
/// clearance predicate then checks the retained centerline against the four
/// exact pad edges and compares exact squared distances. Heuristic route
/// generation may propose a segment, but exact object
/// facts and predicates decide whether the candidate is accepted. It also
/// preserves the Lee/Hightower routing split between candidate paths and final
/// geometric certification.
#[derive(Clone, Debug, PartialEq)]
pub struct PcbOrientedRectPad {
    /// Electrical connectivity identifier used to exempt same-net copper from pair spacing.
    net: crate::pcb::NetId,
    /// Copper layer used to select participating traces and pads.
    layer: crate::pcb::TraceLayer,
    /// Exact center in board coordinates.
    center: Point2,
    /// Full extent along the first local axis before any rotation.
    width: Real,
    /// Full extent along the second local axis before any rotation.
    height: Real,
    /// Certified unit direction of the local width axis in board coordinates.
    local_x: Point2,
    /// Representation and geometric facts established when this shape was constructed.
    facts: PcbOrientedRectPadFacts,
}

impl PcbOrientedRectPad {
    /// Require nonnegative width and height, then a unit local width axis.
    /// Even a point pad needs a valid frame. The first [failure](RectPadError)
    /// distinguishes a disproved condition from an unresolved predicate.
    pub fn new(
        net: crate::pcb::NetId,
        layer: crate::pcb::TraceLayer,
        center: Point2,
        width: Real,
        height: Real,
        local_x: Point2,
        policy: PredicatePolicy,
    ) -> Result<Self, RectPadError> {
        let policy = policy.certified_only();
        let (width_class, height_class) = rect_extents(&width, &height, policy)?;
        let local_x_length_squared = squared_norm(&local_x);
        RectPadCheck::unit_axis(&local_x_length_squared, policy)?;
        let facts = PcbOrientedRectPadFacts {
            exact: Real::exact_set_facts([
                &center.x, &center.y, &width, &height, &local_x.x, &local_x.y,
            ]),
            width_class,
            height_class,
            local_x_length_squared,
        };
        Ok(Self {
            net,
            layer,
            center,
            width,
            height,
            local_x,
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

    /// Return exact center.
    pub const fn center(&self) -> &Point2 {
        &self.center
    }

    /// Return exact full local-X width.
    pub const fn width(&self) -> &Real {
        &self.width
    }

    /// Return exact full local-Y height.
    pub const fn height(&self) -> &Real {
        &self.height
    }

    /// Return retained exact local X unit vector.
    pub const fn local_x(&self) -> &Point2 {
        &self.local_x
    }

    /// Return derived exact local Y unit vector.
    pub fn local_y(&self) -> Point2 {
        Point2::new(-self.local_x.y.clone(), self.local_x.x.clone())
    }

    /// Return cached exact facts.
    pub const fn facts(&self) -> &PcbOrientedRectPadFacts {
        &self.facts
    }
}

/// Check a trace against an exact oriented rectangular pad.
///
/// Exempt same-net and different-layer pairs. Either endpoint inside the
/// closed pad or a centerline crossing proves contact. Otherwise compare
/// the edge projections with the trace radius and that radius plus the
/// nonnegative clearance. Tangency shorts copper. A positive gap equal
/// to the rule passes. An unresolved projection cannot mask a proved
/// contact, but prevents certification of separation.
pub fn check_trace_oriented_rect_pad_clearance(
    trace: &PcbTrace,
    pad: &PcbOrientedRectPad,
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
    let Some(corners) = oriented_rect_corners(pad) else {
        return unknown_trace_report();
    };
    let segment = trace.swept().centerline();
    let mut spacing = PadSpacing::new(policy, |d| {
        classify_swept_distance(d, trace.swept().width(), required_clearance, policy)
    });
    if spacing.contains_endpoint(segment, |point| {
        point_inside_oriented_rect(point, pad, policy)
    }) {
        return spacing.contact();
    }
    let Some(edges) = oriented_rect_edges(&corners, policy) else {
        return unknown_trace_report();
    };
    for edge in &edges {
        if spacing.intersects(segment, edge) {
            return spacing.contact();
        }
    }
    let mut minimum = None;
    for edge in &edges {
        spacing.projections(&mut minimum, segment, edge);
    }
    spacing.finish(minimum)
}

/// Check exact clearance from an oriented rectangular pad to a rectangular board.
///
/// Construct the four corners and compare their coordinate extrema with
/// the board bounds. Supply a nonnegative clearance. Equality passes.
/// Missing corner or extremum evidence leaves the rule unknown. Once the
/// bounds are established, a failing margin suffices for rejection.
pub fn check_oriented_rect_pad_board_clearance(
    pad: &PcbOrientedRectPad,
    board: &PcbBoardOutline,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> PadBoardClearanceReport {
    let policy = policy.certified_only();
    let Some(corners) = oriented_rect_corners(pad) else {
        return unknown_pad_board_report();
    };
    let Some((min_x, max_x, min_y, max_y)) = corner_extrema(&corners, policy) else {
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

/// Compare both absolute local coordinates with the pad half-extents, including boundary points.
fn point_inside_oriented_rect(
    point: &Point2,
    pad: &PcbOrientedRectPad,
    policy: PredicatePolicy,
) -> Option<bool> {
    let half_width = (pad.width().clone() / Real::from(2)).ok()?;
    let half_height = (pad.height().clone() / Real::from(2)).ok()?;
    let delta = Point2::new(
        point.x.clone() - pad.center().x.clone(),
        point.y.clone() - pad.center().y.clone(),
    );
    let local_x = dot(&delta, pad.local_x());
    let local_y = dot(&delta, &pad.local_y());
    Some(
        !matches!(
            compare_reals(&abs_real(&local_x, policy)?, &half_width, policy).value()?,
            Ordering::Greater
        ) && !matches!(
            compare_reals(&abs_real(&local_y, policy)?, &half_height, policy).value()?,
            Ordering::Greater
        ),
    )
}

/// Combine the center and signed half-extents along the two exact local axes to construct the four corners.
fn oriented_rect_corners(pad: &PcbOrientedRectPad) -> Option<[Point2; 4]> {
    let half_width = (pad.width().clone() / Real::from(2)).ok()?;
    let half_height = (pad.height().clone() / Real::from(2)).ok()?;
    let local_y = pad.local_y();
    let ux = pad.local_x().x.clone() * half_width.clone();
    let uy = pad.local_x().y.clone() * half_width;
    let vx = local_y.x * half_height.clone();
    let vy = local_y.y * half_height;
    Some([
        Point2::new(
            pad.center().x.clone() - ux.clone() - vx.clone(),
            pad.center().y.clone() - uy.clone() - vy.clone(),
        ),
        Point2::new(
            pad.center().x.clone() + ux.clone() - vx.clone(),
            pad.center().y.clone() + uy.clone() - vy.clone(),
        ),
        Point2::new(
            pad.center().x.clone() + ux.clone() + vx.clone(),
            pad.center().y.clone() + uy.clone() + vy.clone(),
        ),
        Point2::new(
            pad.center().x.clone() - ux + vx,
            pad.center().y.clone() - uy + vy,
        ),
    ])
}

/// Connect the four transformed corners in boundary order, propagating unresolved endpoint order.
fn oriented_rect_edges(
    corners: &[Point2; 4],
    policy: PredicatePolicy,
) -> Option<[LinePathSegment; 4]> {
    Some([
        LinePathSegment::new(corners[0].clone(), corners[1].clone(), policy).ok()?,
        LinePathSegment::new(corners[1].clone(), corners[2].clone(), policy).ok()?,
        LinePathSegment::new(corners[2].clone(), corners[3].clone(), policy).ok()?,
        LinePathSegment::new(corners[3].clone(), corners[0].clone(), policy).ok()?,
    ])
}

/// Find the four axial support coordinates of the oriented rectangle from its transformed corners.
fn corner_extrema(
    corners: &[Point2; 4],
    policy: PredicatePolicy,
) -> Option<(Real, Real, Real, Real)> {
    let mut min_x = corners[0].x.clone();
    let mut max_x = corners[0].x.clone();
    let mut min_y = corners[0].y.clone();
    let mut max_y = corners[0].y.clone();
    for corner in corners.iter().skip(1) {
        if compare_reals(&corner.x, &min_x, policy).value()? == Ordering::Less {
            min_x = corner.x.clone();
        }
        if compare_reals(&corner.x, &max_x, policy).value()? == Ordering::Greater {
            max_x = corner.x.clone();
        }
        if compare_reals(&corner.y, &min_y, policy).value()? == Ordering::Less {
            min_y = corner.y.clone();
        }
        if compare_reals(&corner.y, &max_y, policy).value()? == Ordering::Greater {
            max_y = corner.y.clone();
        }
    }
    Some((min_x, max_x, min_y, max_y))
}

/// Select a signed projection or its negation from a decided sign, returning no magnitude on uncertainty.
fn abs_real(value: &Real, policy: PredicatePolicy) -> Option<Real> {
    match compare_reals(value, &Real::zero(), policy).value()? {
        Ordering::Less => Some(-value.clone()),
        Ordering::Equal | Ordering::Greater => Some(value.clone()),
    }
}
