//! Exact oriented PCB pad predicates.
//!
//! This module covers the first arbitrary-angle rectangular PCB pad carrier in
//! `hyperpath`. It deliberately remains a retained path/CAM/PCB record plus
//! exact clearance predicates: copper union, board clipping, and solid
//! materialization stay in `hypermesh`.

use std::cmp::Ordering;

use hyperlimit::{
    Point2, PredicatePolicy, SegmentIntersection, Sign, classify_real_sign,
    classify_segment_intersection_with_facts, compare_reals,
};
use hyperreal::{Real, RealExactSetFacts};

use crate::pcb::{
    ClearanceStatus, PadBoardClearanceReport, PcbBoardOutline, PcbTrace, TraceClearanceReport,
    TraceWidthClass,
};
use crate::pcb_shared::{
    dot, pad_margin_report, point_segment_distance_squared, squared_norm, unknown_pad_board_report,
    update_minimum_distance,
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
    /// Construct an oriented rectangular pad.
    pub fn new(
        net: crate::pcb::NetId,
        layer: crate::pcb::TraceLayer,
        center: Point2,
        width: Real,
        height: Real,
        local_x: Point2,
        policy: PredicatePolicy,
    ) -> Result<Self, &'static str> {
        let policy = policy.certified_only();
        let width_class = classify_nonnegative_extent(&width, "oriented rect pad width", policy)?;
        let height_class =
            classify_nonnegative_extent(&height, "oriented rect pad height", policy)?;
        let local_x_length_squared = squared_norm(&local_x);
        if !matches!(
            compare_reals(&local_x_length_squared, &Real::from(1), policy).value(),
            Some(Ordering::Equal)
        ) {
            return Err("oriented rect pad local x axis must be exact unit length");
        }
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
/// The test first replays exact segment/edge intersection against the retained
/// pad corners. If there is no contact, it computes the minimum of all exact
/// endpoint-to-opposite-segment squared distances. Interior foot distances use
/// the standard denominator-cleared projection formula `cross^2 / |edge|^2`;
/// endpoint branches use exact dot-product comparisons, avoiding square roots
/// and primitive tolerances.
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
    let Some(distance_squared) =
        segment_oriented_rect_distance_squared(trace.swept().centerline(), pad, policy)
    else {
        return TraceClearanceReport {
            status: ClearanceStatus::Unknown,
            centerline_intersection: None,
            axis_gap: None,
        };
    };
    classify_swept_distance_squared(
        distance_squared,
        trace.swept().width(),
        required_clearance,
        policy,
    )
}

/// Check exact clearance from an oriented rectangular pad to a rectangular board.
///
/// For an axis-aligned board envelope, pad-to-edge clearance is decided by the
/// exact extrema of the four retained oriented pad corners. This is not board
/// clipping or copper boolean execution; it is a path-domain manufacturing
/// predicate that reports whether the retained source pad fits the retained
/// rectangular board by the requested gap.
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

/// Classify a full pad dimension as zero or positive, distinguishing negative extents from undecided signs.
fn classify_nonnegative_extent(
    value: &Real,
    label: &'static str,
    policy: PredicatePolicy,
) -> Result<TraceWidthClass, &'static str> {
    match classify_real_sign(value, policy).value() {
        Some(Sign::Negative) if label == "oriented rect pad width" => {
            Err("oriented rect pad width must be nonnegative")
        }
        Some(Sign::Negative) => Err("oriented rect pad height must be nonnegative"),
        Some(Sign::Zero) => Ok(TraceWidthClass::Zero),
        Some(Sign::Positive) => Ok(TraceWidthClass::Positive),
        None => Err("oriented rect pad extent sign is unresolved"),
    }
}

/// Compare the squared separation against contact and then the requested spacing of the swept centerline.
fn classify_swept_distance_squared(
    distance_squared: Real,
    trace_width: &Real,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> TraceClearanceReport {
    let four_distance_squared = distance_squared * Real::from(4);
    let overlap_limit_squared = trace_width.clone() * trace_width.clone();
    let clearance_limit = trace_width.clone() + required_clearance.clone() * Real::from(2);
    let clearance_limit_squared = clearance_limit.clone() * clearance_limit;
    let status = match compare_reals(&four_distance_squared, &overlap_limit_squared, policy).value()
    {
        Some(Ordering::Less | Ordering::Equal) => ClearanceStatus::NoShortViolation,
        Some(Ordering::Greater) => {
            match compare_reals(&four_distance_squared, &clearance_limit_squared, policy).value() {
                Some(Ordering::Less) => ClearanceStatus::ClearanceViolation,
                Some(Ordering::Equal | Ordering::Greater) => ClearanceStatus::CertifiedClear,
                None => ClearanceStatus::Unknown,
            }
        }
        None => ClearanceStatus::Unknown,
    };
    TraceClearanceReport {
        status,
        centerline_intersection: None,
        axis_gap: None,
    }
}

/// Check containment and contact with the four pad edges before selecting an exterior squared distance.
fn segment_oriented_rect_distance_squared(
    segment: &LinePathSegment,
    pad: &PcbOrientedRectPad,
    policy: PredicatePolicy,
) -> Option<Real> {
    let corners = oriented_rect_corners(pad)?;
    if point_inside_oriented_rect(segment.start(), pad, policy)?
        || point_inside_oriented_rect(segment.end(), pad, policy)?
    {
        return Some(Real::zero());
    }
    let edges = oriented_rect_edges(&corners, policy)?;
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
    }
    let mut minimum = None;
    for edge in &edges {
        update_minimum_distance(
            &mut minimum,
            point_segment_distance_squared(segment.start(), edge, policy)?,
            policy,
        )?;
        update_minimum_distance(
            &mut minimum,
            point_segment_distance_squared(segment.end(), edge, policy)?,
            policy,
        )?;
        update_minimum_distance(
            &mut minimum,
            point_segment_distance_squared(edge.start(), segment, policy)?,
            policy,
        )?;
        update_minimum_distance(
            &mut minimum,
            point_segment_distance_squared(edge.end(), segment, policy)?,
            policy,
        )?;
    }
    minimum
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
