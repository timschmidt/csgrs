//! Exact obround PCB board predicates.
//!
//! Obround and capsule-shaped boards occur in sensors, USB dongles, tags, and
//! mechanical keep-in regions. This module retains that curved non-circular
//! board geometry as a spine segment plus diameter. It deliberately does not
//! clip copper, union pads, or construct solids; `hypermesh` owns those later
//! materialization steps. The predicates below only decide whether retained
//! path-domain copper objects fit inside the retained board with exact
//! clearance evidence.

use hyperlimit::{Point2, PredicatePolicy, Sign, classify_real_sign};
use hyperreal::{Real, RealExactSetFacts};

use crate::pcb::{
    ClearanceStatus, PadBoardClearanceReport, PcbCircularPad, PcbTrace, TraceClearanceReport,
    TraceWidthClass,
};
use crate::pcb_shared::{classify_radial_containment, point_segment_distance_squared};
use crate::segment::LinePathSegment;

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
    pub fn new(
        spine: LinePathSegment,
        diameter: Real,
        policy: PredicatePolicy,
    ) -> Result<Self, &'static str> {
        let policy = policy.certified_only();
        let diameter_class = match classify_real_sign(&diameter, policy).value() {
            Some(Sign::Negative) => return Err("obround board diameter must be nonnegative"),
            Some(Sign::Zero) => TraceWidthClass::Zero,
            Some(Sign::Positive) => TraceWidthClass::Positive,
            None => return Err("obround board diameter sign is unresolved"),
        };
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
/// The report leaves the gap and centerline intersection unspecified.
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
/// certify containment. The report carries the status without a radial gap.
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
    classify_radial_containment(
        allowable_doubled,
        points
            .into_iter()
            .map(|point| point_segment_distance_squared(point, board.spine(), policy)),
        policy,
    )
}
