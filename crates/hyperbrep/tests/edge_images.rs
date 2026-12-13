//! Public complete-image validation on analytic surface charts, including strict failure propagation.

// Rustdoc follows the staged model’s nested geometry while deriving auto traits.
#![cfg_attr(doc, recursion_limit = "256")]

#[path = "support/edge_image_queries.rs"]
mod queries;
#[path = "support/edge_images.rs"]
mod support;

/// Validate each analytic isocircle through exact trims, frame changes and reversed uses.
#[test]
fn complete_circle_images_preserve_frames_trims_and_both_directions() {
    support::parameterizations();
}

/// Reject reflected or tilted frames even when the ambient policy permits approximation.
#[test]
fn complete_circle_images_reject_wrong_phase_and_plane_under_ambient_approximation() {
    support::faults();
}

/// Require agreement in radius, phase, direction and angular span.
#[test]
fn circle_image_radius_and_angular_rate_are_independent_requirements() {
    queries::parameter_and_radius_failures();
}

/// Keep the angle-addition refusal distinct from certified equality and proved separation.
#[test]
fn image_query_keeps_unresolved_proofs_strict_across_policy_reuse() {
    queries::unresolved_is_not_success();
}

/// Check the two distinct errors for a chord against a quarter ellipse.
#[test]
fn image_query_distinguishes_unsupported_from_wrong_correspondence() {
    queries::unsupported_is_not_endpoint_agreement();
}
