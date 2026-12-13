//! STEP continuation of repeated cuts and reconstruction from complementary halves.

/// Fixtures for recutting and joining seam-aligned torus and frustum halves.
#[path = "support/coplanar_export.rs"]
mod acceptance;

/// Exchange both the retained half and reconstructed solid after native archive replay.
#[test]
fn repeated_curved_booleans_complete_exchange_and_recover() {
    acceptance::exchange_and_recovery();
}
