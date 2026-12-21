//! Certified batch queries shared by generated and benchmark region fixtures.

use crate::support::{self, IntoCertified};
use hypercurve::{
    BooleanOp, CurveRegionBooleanResults2, Point2, PredicatePolicy, RegionPointLocation,
};

/// Four regularized operations compared against the shared batch arrangement.
pub(super) const BOOLEAN_OPERATIONS: [BooleanOp; 4] = [
    BooleanOp::Union,
    BooleanOp::Intersection,
    BooleanOp::Difference,
    BooleanOp::Xor,
];

/// Require the four regularized results to classify the same exact probe in
/// union, intersection, left difference and XOR order. A blocker or approximate
/// receipt fails the case even when other operations classify the probe.
pub(super) fn check_locations(
    batch: &CurveRegionBooleanResults2,
    probe: &Point2,
    expected: [RegionPointLocation; 4],
) -> Result<(), String> {
    let query = probe.clone().into();
    for (op, expected) in BOOLEAN_OPERATIONS.into_iter().zip(expected) {
        let actual = support::under(&PredicatePolicy::STRICT, || {
            batch.region(op).classify_point(&query)
        })
        .map_err(|error| format!("{op:?} at {probe:?}: {error}"))?
        .into_certified();
        if actual != expected {
            return Err(format!(
                "{op:?} at {probe:?}: expected {expected:?}, got {actual:?}"
            ));
        }
    }
    Ok(())
}
