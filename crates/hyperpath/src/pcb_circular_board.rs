//! Exact circular PCB board predicates.
//!
//! Circular and disk-like board outlines show up in wearables, sensors, and
//! panelized subassemblies. This module keeps that curved board geometry as a
//! retained hyperpath record with exact clearance predicates. It does not clip
//! copper, union shapes, or build meshes; those acceptance/materialization
//! stages remain owned by `hypermesh`.

use std::cmp::Ordering;

use hyperlimit::{Point2, PredicatePolicy, Sign, classify_real_sign, compare_reals};
use hyperreal::{Real, RealExactSetFacts};

use crate::pcb::{
    PadBoardClearanceReport, PcbCircularPad, PcbTrace, TraceClearanceReport, TraceWidthClass,
};

use crate::pcb_shared::classify_radial_containment;

/// Cached facts for an exact circular PCB board outline.
#[derive(Clone, Debug, PartialEq)]
pub struct PcbCircularBoardOutlineFacts {
    /// Exact-set facts across center coordinates and radius.
    pub exact: RealExactSetFacts,
    /// Certified zero or positive radius, recorded at admission.
    pub radius_class: TraceWidthClass,
}

/// Exact circular PCB board outline.
///
/// The board is retained as center plus radius, not as a polygonal
/// approximation. Clearance predicates compare exact squared distances against
/// exact squared allowable radii, avoiding square roots and primitive
/// tolerances. Path search may propose candidates, but exact object records and
/// exact predicates decide acceptance. For a
/// straight trace segment inside a disk, endpoint checks are sufficient because
/// squared distance to the disk center is convex along the segment.
#[derive(Clone, Debug, PartialEq)]
pub struct PcbCircularBoardOutline {
    /// Exact center in board coordinates.
    center: Point2,
    /// Distance from the disk center to the board boundary.
    radius: Real,
    /// Representation and geometric facts established when this shape was constructed.
    facts: PcbCircularBoardOutlineFacts,
}

impl PcbCircularBoardOutline {
    /// Admit a point board at zero radius and a closed disk at positive radius.
    /// Negative and unresolved radii return distinct errors under either policy.
    pub fn new(
        center: Point2,
        radius: Real,
        policy: PredicatePolicy,
    ) -> Result<Self, &'static str> {
        let policy = policy.certified_only();
        let radius_class = match classify_real_sign(&radius, policy).value() {
            Some(Sign::Negative) => return Err("circular board radius must be nonnegative"),
            Some(Sign::Zero) => TraceWidthClass::Zero,
            Some(Sign::Positive) => TraceWidthClass::Positive,
            None => return Err("circular board radius sign is unresolved"),
        };
        let facts = PcbCircularBoardOutlineFacts {
            exact: Real::exact_set_facts([&center.x, &center.y, &radius]),
            radius_class,
        };
        Ok(Self {
            center,
            radius,
            facts,
        })
    }

    /// Return exact board center.
    pub const fn center(&self) -> &Point2 {
        &self.center
    }

    /// Return exact board radius.
    pub const fn radius(&self) -> &Real {
        &self.radius
    }

    /// Return cached exact facts.
    pub const fn facts(&self) -> &PcbCircularBoardOutlineFacts {
        &self.facts
    }
}

/// Check exact clearance from a trace to a circular board outline.
///
/// The predicate certifies that the entire swept straight trace stays inside
/// the disk by at least `required_clearance`. It compares the larger endpoint
/// center distance against `radius - trace_width/2 - clearance`, represented as
/// `4*d^2 <= (2*radius - trace_width - 2*clearance)^2`. The sign of the
/// allowable doubled radius is checked before squaring so an impossible
/// clearance budget cannot be accepted by a positive square. If neither endpoint can
/// be proved farther, each is tested against the limit. One proved violation suffices.
/// Supply a nonnegative clearance. The report leaves the gap and intersection unspecified.
pub fn check_trace_circular_board_clearance(
    trace: &PcbTrace,
    board: &PcbCircularBoardOutline,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> TraceClearanceReport {
    let policy = policy.certified_only();
    let centerline = trace.swept().centerline();
    let start = squared_distance(centerline.start(), board.center());
    let end = squared_distance(centerline.end(), board.center());
    let (first, second) = match compare_reals(&start, &end, policy).value() {
        Some(Ordering::Less | Ordering::Equal) => (end, None),
        Some(Ordering::Greater) => (start, None),
        None => (start, Some(end)),
    };
    let required_doubled =
        trace.swept().width().clone() + required_clearance.clone() * Real::from(2);
    let status = classify_radial_containment(
        board.radius().clone() * Real::from(2) - required_doubled,
        std::iter::once(first).chain(second).map(Some),
        policy,
    );
    TraceClearanceReport {
        status,
        centerline_intersection: None,
        axis_gap: None,
    }
}

/// Check exact clearance from a circular pad to a circular board outline.
///
/// This is the curved-board counterpart of rectangular pad board clearance:
/// the retained pad and retained board are both circles, and the decision is
/// `center_distance + pad_diameter/2 + clearance <= board_radius`. The
/// implementation compares squared exact distances after validating the
/// retained allowable doubled radius sign. Supply a nonnegative clearance. Equality
/// is clear, an unresolved required comparison yields an unknown status, and the
/// report leaves the radial copper gap unmaterialized.
pub fn check_circular_pad_circular_board_clearance(
    pad: &PcbCircularPad,
    board: &PcbCircularBoardOutline,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> PadBoardClearanceReport {
    let policy = policy.certified_only();
    let center_distance_squared = squared_distance(pad.center(), board.center());
    let required_doubled = pad.diameter().clone() + required_clearance.clone() * Real::from(2);
    let status = classify_radial_containment(
        board.radius().clone() * Real::from(2) - required_doubled,
        [Some(center_distance_squared)],
        policy,
    );
    PadBoardClearanceReport {
        status,
        copper_gap: None,
    }
}

/// Sum the squared coordinate differences between a board center and a candidate point.
fn squared_distance(first: &Point2, second: &Point2) -> Real {
    let dx = first.x.clone() - second.x.clone();
    let dy = first.y.clone() - second.y.clone();
    Real::signed_product_sum([true, true], [[&dx, &dx], [&dy, &dy]])
}
