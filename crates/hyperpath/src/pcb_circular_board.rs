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
    ClearanceStatus, PadBoardClearanceReport, PcbCircularPad, PcbTrace, TraceClearanceReport,
    TraceWidthClass,
};

/// Cached facts for an exact circular PCB board outline.
#[derive(Clone, Debug, PartialEq)]
pub struct PcbCircularBoardOutlineFacts {
    /// Exact-set facts across center coordinates and radius.
    pub exact: RealExactSetFacts,
    /// Radius sign class.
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
    /// Construct a circular board outline with an explicit predicate policy.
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
/// clearance budget cannot be accepted by a positive square.
pub fn check_trace_circular_board_clearance(
    trace: &PcbTrace,
    board: &PcbCircularBoardOutline,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> TraceClearanceReport {
    let policy = policy.certified_only();
    let Some(max_distance_squared) = max_trace_endpoint_distance_squared(trace, board, policy)
    else {
        return unknown_trace_report();
    };
    let required_doubled =
        trace.swept().width().clone() + required_clearance.clone() * Real::from(2);
    let status = classify_inside_circular_board(
        max_distance_squared,
        board.radius(),
        &required_doubled,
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
/// retained allowable doubled radius sign.
pub fn check_circular_pad_circular_board_clearance(
    pad: &PcbCircularPad,
    board: &PcbCircularBoardOutline,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> PadBoardClearanceReport {
    let policy = policy.certified_only();
    let center_distance_squared = squared_distance(pad.center(), board.center());
    let required_doubled = pad.diameter().clone() + required_clearance.clone() * Real::from(2);
    let status = classify_inside_circular_board(
        center_distance_squared,
        board.radius(),
        &required_doubled,
        policy,
    );
    PadBoardClearanceReport {
        status,
        copper_gap: None,
    }
}

/// Select the farther squared distance from the board center to the two trace endpoints.
fn max_trace_endpoint_distance_squared(
    trace: &PcbTrace,
    board: &PcbCircularBoardOutline,
    policy: PredicatePolicy,
) -> Option<Real> {
    let start_distance = squared_distance(trace.swept().centerline().start(), board.center());
    let end_distance = squared_distance(trace.swept().centerline().end(), board.center());
    match compare_reals(&start_distance, &end_distance, policy).value()? {
        Ordering::Less | Ordering::Equal => Some(end_distance),
        Ordering::Greater => Some(start_distance),
    }
}

/// Check the eroded radius sign before testing the squared radial limit, including tangency.
fn classify_inside_circular_board(
    distance_squared: Real,
    board_radius: &Real,
    required_doubled: &Real,
    policy: PredicatePolicy,
) -> ClearanceStatus {
    let allowable_doubled = board_radius.clone() * Real::from(2) - required_doubled.clone();
    match compare_reals(&allowable_doubled, &Real::zero(), policy).value() {
        Some(Ordering::Less) => return ClearanceStatus::ClearanceViolation,
        Some(Ordering::Equal | Ordering::Greater) => {}
        None => return ClearanceStatus::Unknown,
    }
    let lhs = distance_squared * Real::from(4);
    let rhs = allowable_doubled.clone() * allowable_doubled;
    match compare_reals(&lhs, &rhs, policy).value() {
        Some(Ordering::Less | Ordering::Equal) => ClearanceStatus::CertifiedClear,
        Some(Ordering::Greater) => ClearanceStatus::ClearanceViolation,
        None => ClearanceStatus::Unknown,
    }
}

/// Report an undecided trace check without a distance or intersection witness.
fn unknown_trace_report() -> TraceClearanceReport {
    TraceClearanceReport {
        status: ClearanceStatus::Unknown,
        centerline_intersection: None,
        axis_gap: None,
    }
}

/// Sum the squared coordinate differences between a board center and a candidate point.
fn squared_distance(first: &Point2, second: &Point2) -> Real {
    let dx = first.x.clone() - second.x.clone();
    let dy = first.y.clone() - second.y.clone();
    Real::signed_product_sum([true, true], [[&dx, &dx], [&dy, &dy]])
}
