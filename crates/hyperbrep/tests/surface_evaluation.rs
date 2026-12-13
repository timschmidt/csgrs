//! Integration tests for selected UV points and their spatial surface images.

#[path = "support/surface_evaluation.rs"]
mod acceptance;

/// Check selected-point incidence through affine maps, sweeps and archive replay.
#[test]
fn joint_plane_images_compose_and_replay() {
    acceptance::joint_plane_images_compose_and_replay();
}

/// Check finite chart endpoints, periodic axes and rejection of damaged source records.
#[test]
fn selected_domains_and_archive_admission() {
    acceptance::selected_domains_and_archive_admission();
}

/// Verify the certainty receipt and retry a solver-limited reconstruction.
#[test]
fn selected_surface_policy_and_recovery() {
    acceptance::selected_surface_policy_and_recovery();
}
