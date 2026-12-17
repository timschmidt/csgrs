//! Exact integer spacing expectations for small grid fixtures. Inputs
//! must keep doubled distances and their squared sums within i64.

use hyperpath::ClearanceStatus;

/// Classify an axial sweep against a rectangle dilated by a disk. Use
/// doubled grid distances so odd widths and diameters stay exact. The
/// first two arguments are nonnegative coordinate gaps from the centerline
/// to the undilated rectangle, each already doubled. A point core gives a
/// circle. Tangency shorts copper even when the requested spacing is zero.
pub(crate) fn spacing(dx: i64, dy: i64, diameter_sum: i64, clearance: i64) -> ClearanceStatus {
    let distance_squared = dx * dx + dy * dy;
    if distance_squared <= diameter_sum.pow(2) {
        ClearanceStatus::NoShortViolation
    } else if distance_squared < (diameter_sum + 2 * clearance).pow(2) {
        ClearanceStatus::ClearanceViolation
    } else {
        ClearanceStatus::CertifiedClear
    }
}
