//! Normalized stroke extrusion through the public STEP and native modeling interfaces.

#[path = "support/region_extrusion.rs"]
mod acceptance;

use hypercurve::OffsetCap;

/// Verify the rectangular butt-cap extrusion after STEP import, native replay and Boolean operations.
#[test]
fn butt_region_completes_exact_step_and_native_continuation() {
    acceptance::round_trip(OffsetCap::Butt, false).unwrap();
}

/// Run the butt-cap fixture with its source segment traversed in reverse.
#[test]
fn reversed_butt_region_completes_exact_step_and_native_continuation() {
    acceptance::round_trip(OffsetCap::Butt, true).unwrap();
}

/// Verify the round-cap extrusion including analytic volume, end-cap membership and repeated modeling.
#[test]
fn round_region_completes_exact_step_and_native_continuation() {
    acceptance::round_trip(OffsetCap::Round, false).unwrap();
}

/// Run the round-cap fixture with reversed source traversal and the same filled region expectations.
#[test]
fn reversed_round_region_completes_exact_step_and_native_continuation() {
    acceptance::round_trip(OffsetCap::Round, true).unwrap();
}
