//! Expected local membership for regularized region Booleans.

use hypercurve::RegionPointLocation::{self, Boundary, Inside, Outside};

/// Predict union, intersection, left difference and XOR in that order.
/// Away from a boundary the corresponding operand is locally constant.
/// Two incident boundaries require more information about the adjacent
/// sectors, so the fixture must supply its own expectation there.
pub(super) fn expected_locations(
    left: RegionPointLocation,
    right: RegionPointLocation,
) -> Option<[RegionPointLocation; 4]> {
    Some(match (left, right) {
        (Boundary, Boundary) => return None,
        (Inside, Inside) => [Inside, Inside, Outside, Outside],
        (Inside, Outside) => [Inside, Outside, Inside, Inside],
        (Outside, Inside) => [Inside, Outside, Outside, Inside],
        (Inside, Boundary) => [Inside, Boundary, Boundary, Boundary],
        (Boundary, Inside) => [Inside, Boundary, Outside, Boundary],
        (Boundary, Outside) => [Boundary, Outside, Boundary, Boundary],
        (Outside, Boundary) => [Boundary, Outside, Outside, Boundary],
        (Outside, Outside) => [Outside; 4],
    })
}
