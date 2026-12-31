//! Exact obround PCB pad predicates.
//!
//! Obround pads are common for slotted or leaded footprints. In `hyperpath`
//! they are retained as a spine segment plus diameter and certified with exact
//! path predicates. Copper unions, clipping, and solid materialization remain
//! `hypermesh` responsibilities.

use std::cmp::Ordering;

use hyperlimit::{PredicatePolicy, Sign, classify_real_sign, compare_reals};
use hyperreal::{Real, RealExactSetFacts};

use crate::pcb::real_max;
use crate::pcb::real_min;
use crate::pcb::{
    ClearanceStatus, PadBoardClearanceReport, PcbBoardOutline, PcbTrace, TraceClearanceReport,
    TraceWidthClass,
};
use crate::pcb_shared::{PadSpacing, pad_margin_report, unknown_pad_board_report};
use crate::segment::LinePathSegment;

/// Cached facts for an exact obround PCB pad.
#[derive(Clone, Debug, PartialEq)]
pub struct PcbObroundPadFacts {
    /// Exact-set facts across spine endpoints and diameter.
    pub exact: RealExactSetFacts,
    /// Diameter sign class.
    pub diameter_class: TraceWidthClass,
    /// Structural displacement evidence for a point spine. The cached value
    /// may be absent even when endpoint order is certified.
    pub degenerate_spine: Option<bool>,
}

/// Exact obround/capsule PCB pad.
///
/// The pad is the Minkowski sum of a retained spine segment and a disk of
/// `diameter / 2`. Clearance to a swept trace is therefore decided by the
/// exact squared distance between the two retained spine/centerline segments
/// compared against exact squared swept diameters. This follows Yap, "Towards
/// Exact Geometric Computation," *Computational Geometry* 7.1-2 (1997):
/// candidate routing may be heuristic, but object construction and clearance
/// acceptance are exact and report-bearing. Degenerate spines are allowed and
/// represent round pads without losing their source family.
#[derive(Clone, Debug, PartialEq)]
pub struct PcbObroundPad {
    /// Electrical connectivity identifier used to exempt same-net copper from pair spacing.
    net: crate::pcb::NetId,
    /// Copper layer used to select participating traces and pads.
    layer: crate::pcb::TraceLayer,
    /// Segment swept by the circular cross-section, including both end-cap centers.
    spine: LinePathSegment,
    /// Full transverse diameter, admitted with a certified nonnegative sign.
    diameter: Real,
    /// Representation and geometric facts established when this shape was constructed.
    facts: PcbObroundPadFacts,
}

impl PcbObroundPad {
    /// Sweep a disk along the closed spine. Zero diameter retains the spine.
    /// Reject a negative or unresolved diameter with distinct errors even
    /// when the caller permits terminal approximation.
    pub fn new(
        net: crate::pcb::NetId,
        layer: crate::pcb::TraceLayer,
        spine: LinePathSegment,
        diameter: Real,
        policy: PredicatePolicy,
    ) -> Result<Self, &'static str> {
        let policy = policy.certified_only();
        let diameter_class = match classify_real_sign(&diameter, policy).value() {
            Some(Sign::Negative) => return Err("obround pad diameter must be nonnegative"),
            Some(Sign::Zero) => TraceWidthClass::Zero,
            Some(Sign::Positive) => TraceWidthClass::Positive,
            None => return Err("obround pad diameter sign is unresolved"),
        };
        let facts = PcbObroundPadFacts {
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
            net,
            layer,
            spine,
            diameter,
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

    /// Return exact retained spine.
    pub const fn spine(&self) -> &LinePathSegment {
        &self.spine
    }

    /// Return exact pad diameter.
    pub const fn diameter(&self) -> &Real {
        &self.diameter
    }

    /// Return cached exact facts.
    pub const fn facts(&self) -> &PcbObroundPadFacts {
        &self.facts
    }
}

/// Check same-layer different-net clearance between a trace and an obround pad.
///
/// A spine intersection or any endpoint projection within the combined
/// radii proves contact, including tangency. A positive gap must meet the
/// nonnegative spacing. Unordered candidates can be checked separately.
/// Missing distance or incidence evidence blocks clearance even if another
/// projection passes. A proved short takes precedence.
pub fn check_trace_obround_pad_clearance(
    trace: &PcbTrace,
    pad: &PcbObroundPad,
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
    let segment = trace.swept().centerline();
    let mut spacing = PadSpacing::new(policy, |d| {
        classify_swept_segment_distance(
            d,
            trace.swept().width(),
            pad.diameter(),
            required_clearance,
            policy,
        )
    });
    if spacing.intersects(segment, pad.spine()) {
        return spacing.contact();
    }
    let mut minimum = None;
    spacing.projections(&mut minimum, segment, pad.spine());
    spacing.finish(minimum)
}

/// Check exact clearance from an obround pad to an axis-aligned rectangular board.
///
/// Expand the spine coordinate extrema by half the diameter. Compare
/// each resulting margin with the nonnegative clearance. Equality passes.
/// A failing margin proves a violation even if another margin is unresolved.
/// If the expanded bounds cannot be proved, the result is unknown.
pub fn check_obround_pad_board_clearance(
    pad: &PcbObroundPad,
    board: &PcbBoardOutline,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> PadBoardClearanceReport {
    let policy = policy.certified_only();
    let Some((min_x, max_x, min_y, max_y)) = obround_outer_bounds(pad, policy) else {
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

/// Compare the squared spine separation with the combined diameters for copper contact and requested spacing.
fn classify_swept_segment_distance(
    distance_squared: Real,
    trace_width: &Real,
    pad_diameter: &Real,
    required_clearance: &Real,
    policy: PredicatePolicy,
) -> TraceClearanceReport {
    let four_distance_squared = distance_squared * Real::from(4);
    let overlap_limit = trace_width.clone() + pad_diameter.clone();
    let overlap_limit_squared = overlap_limit.clone() * overlap_limit;
    let clearance_limit =
        trace_width.clone() + pad_diameter.clone() + required_clearance.clone() * Real::from(2);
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

/// Expand the spine's coordinate extrema by half the capsule diameter on both axes.
fn obround_outer_bounds(
    pad: &PcbObroundPad,
    policy: PredicatePolicy,
) -> Option<(Real, Real, Real, Real)> {
    let radius = (pad.diameter().clone() / Real::from(2)).ok()?;
    let min_x =
        real_min(&pad.spine().start().x, &pad.spine().end().x, policy)?.clone() - radius.clone();
    let max_x =
        real_max(&pad.spine().start().x, &pad.spine().end().x, policy)?.clone() + radius.clone();
    let min_y =
        real_min(&pad.spine().start().y, &pad.spine().end().y, policy)?.clone() - radius.clone();
    let max_y = real_max(&pad.spine().start().y, &pad.spine().end().y, policy)?.clone() + radius;
    Some((min_x, max_x, min_y, max_y))
}
