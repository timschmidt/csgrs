//! Exact obround PCB board predicates.
//!
//! Obround and capsule-shaped boards occur in sensors, USB dongles, tags, and
//! mechanical keep-in regions. This module retains that curved non-circular
//! board geometry as a spine segment plus diameter. It deliberately does not
//! clip copper, union pads, or construct solids; `hypermesh` owns those later
//! materialization steps. The predicates below only decide whether retained
//! path-domain copper objects fit inside the retained board with exact
//! clearance evidence.

use std::cmp::Ordering;

use hyperlimit::{Point2, PredicatePolicy, compare_reals};
use hyperreal::{Real, RealExactSetFacts};

use crate::pcb::squared_distance_points;
use crate::pcb::{
    ClearanceStatus, PadBoardClearanceReport, PcbCircularPad, PcbTrace, TraceClearanceReport,
    TraceWidthClass,
};
use crate::pcb_shared::{
    classify_radial_containment, edge_cross, point_segment_distance_squared, within_radial_limit,
};
use crate::segment::LinePathSegment;
use crate::swept::DimensionError;

/// Cached facts for an exact obround PCB board outline.
#[derive(Clone, Debug, PartialEq)]
pub struct PcbObroundBoardOutlineFacts {
    /// Exact-set facts across spine endpoints and board diameter.
    pub exact: RealExactSetFacts,
    /// Certified zero or positive diameter, recorded at admission.
    pub diameter_class: TraceWidthClass,
    /// Cached displacement evidence for a point spine. A missing structural
    /// decision leaves this field unset even when endpoint order is known.
    pub degenerate_spine: Option<bool>,
}

/// Exact obround/capsule PCB board outline.
///
/// The board is the Minkowski sum of a retained spine segment and a disk of
/// `diameter / 2`. A trace or circular pad is certified inside the board by
/// eroding the board diameter by the copper diameter plus twice the required clearance,
/// then checking exact point-to-spine squared distances for the retained
/// centerline endpoints or pad center.
///
/// Lossy polygonal approximations and primitive-float tolerances are not
/// topology evidence. The endpoint-only trace containment
/// check is valid because capsules are convex; see the standard convex-set
/// containment property used in Preparata and Shamos, *Computational Geometry:
/// An Introduction* (1985). Thus a straight centerline segment whose endpoints
/// lie in the eroded capsule lies wholly in that eroded capsule.
#[derive(Clone, Debug, PartialEq)]
pub struct PcbObroundBoardOutline {
    /// Segment swept by the circular cross-section, including both end-cap centers.
    spine: LinePathSegment,
    /// Full transverse diameter, admitted with a certified nonnegative sign.
    diameter: Real,
    /// Representation and geometric facts established when this shape was constructed.
    facts: PcbObroundBoardOutlineFacts,
}

impl PcbObroundBoardOutline {
    /// Retain a certified nonnegative diameter. Zero width gives the spine itself and
    /// coincident endpoints give a disk. Negative and unresolved diameters return
    /// distinct errors under either policy.
    /// [`DimensionError::Unresolved`] retains the requested refinement and stage.
    pub fn new(
        spine: LinePathSegment,
        diameter: Real,
        policy: PredicatePolicy,
    ) -> Result<Self, DimensionError> {
        let diameter_class = TraceWidthClass::from_dimension(&diameter, policy)?;
        let facts = PcbObroundBoardOutlineFacts {
            exact: Real::exact_set_facts([
                &spine.start().x,
                &spine.start().y,
                &spine.end().x,
                &spine.end().y,
                &diameter,
            ]),
            diameter_class,
            degenerate_spine: spine.facts().known_degenerate,
        };
        Ok(Self {
            spine,
            diameter,
            facts,
        })
    }

    /// Return exact retained board spine.
    pub const fn spine(&self) -> &LinePathSegment {
        &self.spine
    }

    /// Return exact board diameter.
    pub const fn diameter(&self) -> &Real {
        &self.diameter
    }

    /// Return cached exact facts.
    pub const fn facts(&self) -> &PcbObroundBoardOutlineFacts {
        &self.facts
    }
}

/// Check exact clearance from a trace to an obround board outline.
///
/// The board is first eroded by `trace_width / 2 + required_clearance`. The
/// trace centerline is certified inside that eroded board by checking both
/// exact endpoints against the retained spine. The squared-distance replay is
/// `4*d^2 <= (board_diameter - trace_width - 2*clearance)^2`, with the
/// remaining diameter required to be nonnegative for success. A distance
/// above the squared limit proves failure even if the sign is unresolved.
/// Supply a nonnegative clearance.
/// Either endpoint can establish a violation even if the other is unresolved.
/// If the closest point is unresolved, either end disk can prove containment.
/// A point too far from the supporting line or the certified spine box
/// proves a violation. Remaining uncertainty yields an unknown status.
/// The report omits the gap and intersection witnesses.
pub fn check_trace_obround_board_clearance(
    trace: &PcbTrace,
    board: &PcbObroundBoardOutline,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> TraceClearanceReport {
    let policy = policy.certified_only();
    let required_doubled =
        trace.swept().width().clone() + required_clearance.clone() * Real::from(2);
    let status = classify_points_inside_eroded_obround_board(
        [
            trace.swept().centerline().start(),
            trace.swept().centerline().end(),
        ],
        board,
        &required_doubled,
        policy,
    );
    TraceClearanceReport {
        status,
        centerline_intersection: None,
        axis_gap: None,
    }
}

/// Check exact clearance from a circular pad to an obround board outline.
///
/// This is the non-circular curved-board counterpart of circular-board pad
/// clearance. The retained circular pad contributes its exact diameter to the
/// board erosion budget, and the pad center is checked against the eroded
/// capsule without triangulating the board arcs. Supply a nonnegative clearance.
/// Tangency satisfies the rule. A negative remaining diameter or a failed
/// squared distance test proves a violation. Both comparisons must pass to
/// certify containment. As in [`check_trace_obround_board_clearance`], an
/// endpoint disk, supporting line or spine box can settle an ambiguous projection.
/// The report carries the status without a radial gap.
pub fn check_circular_pad_obround_board_clearance(
    pad: &PcbCircularPad,
    board: &PcbObroundBoardOutline,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> PadBoardClearanceReport {
    let policy = policy.certified_only();
    let required_doubled = pad.diameter().clone() + required_clearance.clone() * Real::from(2);
    let status = classify_points_inside_eroded_obround_board(
        [pad.center()],
        board,
        &required_doubled,
        policy,
    );
    PadBoardClearanceReport {
        status,
        copper_gap: None,
    }
}

/// Require each supplied center to lie within the remaining capsule radius of the spine, accepting tangency and rejecting a negative remaining radius.
fn classify_points_inside_eroded_obround_board<'a>(
    points: impl IntoIterator<Item = &'a Point2>,
    board: &PcbObroundBoardOutline,
    required_doubled: &Real,
    policy: PredicatePolicy,
) -> ClearanceStatus {
    let allowable_doubled = board.diameter().clone() - required_doubled.clone();
    classify_radial_containment(allowable_doubled, points, policy, |point, limit, policy| {
        within_spine_radius(point, board.spine(), limit, policy)
    })
}

/// Test the nearest point first. If it cannot be located or compared,
/// either endpoint supplies an upper bound on the minimum distance.
/// The supporting line supplies a lower bound. For spine vector `v`
/// and point displacement `w`, strict exclusion follows from
/// `4 cross(v,w)² > limit_squared * |v|²`. This inequality cannot
/// hold on a point spine. Equality alone does not prove containment
/// because the perpendicular foot might lie beyond a cap.
/// If that comparison is inconclusive, a positive coordinate gap to
/// the spine box bounds the distance from below. The caller checks
/// the remaining diameter sign separately under a certified-only policy.
fn within_spine_radius(
    point: &Point2,
    spine: &LinePathSegment,
    limit_squared: &Real,
    policy: PredicatePolicy,
) -> Option<bool> {
    if let Some(inside) = point_segment_distance_squared(point, spine, policy)
        .and_then(|distance| within_radial_limit(distance, limit_squared, policy))
    {
        return Some(inside);
    }
    for end in [spine.start(), spine.end()] {
        if within_radial_limit(squared_distance_points(point, end), limit_squared, policy)
            == Some(true)
        {
            return Some(true);
        }
    }
    let area = edge_cross(spine.start(), spine.end(), point);
    let bound = limit_squared * spine.length_squared();
    if within_radial_limit(&area * &area, &bound, policy) == Some(false) {
        return Some(false);
    }
    // A short spine can make both sides of the strip test too small
    // to order. Each side of its certified box gives another lower bound.
    let lo = spine.bounds_min();
    let hi = spine.bounds_max();
    for (lower, value, upper) in [(&lo.x, &point.x, &hi.x), (&lo.y, &point.y, &hi.y)] {
        for gap in [lower - value, value - upper] {
            if compare_reals(&gap, &Real::zero(), policy).value() == Some(Ordering::Greater)
                && within_radial_limit(&gap * &gap, limit_squared, policy) == Some(false)
            {
                return Some(false);
            }
        }
    }
    None
}
