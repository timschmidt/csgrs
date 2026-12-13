//! STEP continuation of seam-aligned torus and frustum intersections.

/// Shared seam fixtures and the STEP export, replay and subdivision checks.
#[path = "support/seam_export.rs"]
mod acceptance;

/// Check the material side of each retained half after exchange and native subdivision.
#[test]
fn seam_cut_exchange_preserves_exact_geometry_and_recovers() {
    acceptance::exchange_and_recovery();
}
