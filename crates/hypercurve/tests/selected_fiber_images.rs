//! Integration tests for affine coordinates of a selected polynomial fiber.

#[path = "support/selected_fiber_images.rs"]
mod support;

/// Check composition and source retention against an independently isolated sum.
#[test]
fn mixed_affine_parameters_replay_and_compose() {
    support::mixed_affine_parameters_replay_and_compose();
}

/// Check a transformed endpoint, rebuild its definition and retry after denial.
#[test]
fn conjugate_selection_similarity_and_policy_recovery() {
    support::conjugate_selection_similarity_and_policy_recovery();
}
