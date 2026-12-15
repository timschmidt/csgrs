//! Copper spacing expectations on the signed byte grid.

use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{ClearanceStatus, LinePathSegment, NetId, PcbTrace, SweptLineSegment, TraceLayer};

use super::routing_inputs::r;

/// Stay on the pad layer for even selectors, otherwise advance cyclically.
/// The pad already reduced the original byte to a layer in 0..8.
pub(super) fn trace_layer(layer: TraceLayer, selector: u8) -> TraceLayer {
    TraceLayer((layer.0 + u16::from(selector & 1)) % 8)
}

/// Sweep a segment, including a point, by the given nonnegative full width.
pub(super) fn trace(net: u8, layer: TraceLayer, a: Point2, b: Point2, width: i64) -> PcbTrace {
    let policy = PredicatePolicy::STRICT;
    let line = LinePathSegment::new(a, b, policy).expect("exact grid segment");
    let swept = SweptLineSegment::new(line, r(width), policy).expect("nonnegative width");
    PcbTrace::new(NetId(u32::from(net)), layer, swept, policy)
}

/// Only different nets on the same layer require a geometric decision.
/// Every grid case must be decidable under the strict policy.
pub(super) fn check_participation(status: &ClearanceStatus, selector: u8, net: u8) {
    assert_ne!(*status, ClearanceStatus::Unknown);
    assert_eq!(
        *status == ClearanceStatus::NotApplicable,
        selector & 1 == 1 || net == 2
    );
}

/// A board margin may equal the requested spacing, even at zero.
pub(super) fn board_status(fits: bool) -> ClearanceStatus {
    if fits {
        ClearanceStatus::CertifiedClear
    } else {
        ClearanceStatus::ClearanceViolation
    }
}

/// Classify an axial sweep against a rectangle dilated by a disk. Use
/// doubled grid distances so odd widths and diameters stay exact. The
/// first two arguments are nonnegative coordinate gaps from the centerline
/// to the undilated rectangle, each already doubled. A point core gives a
/// circle. Tangency shorts copper even when the requested spacing is zero.
pub(super) fn spacing(dx: i64, dy: i64, diameter_sum: i64, clearance: i64) -> ClearanceStatus {
    let distance_squared = dx * dx + dy * dy;
    if distance_squared <= diameter_sum.pow(2) {
        ClearanceStatus::NoShortViolation
    } else if distance_squared < (diameter_sum + 2 * clearance).pow(2) {
        ClearanceStatus::ClearanceViolation
    } else {
        ClearanceStatus::CertifiedClear
    }
}
