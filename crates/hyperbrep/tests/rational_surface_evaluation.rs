//! Joint-UV evaluation, transformation and replay of rational surface images.

#[path = "support/rational_surface_evaluation.rs"]
/// Shared tensor fixtures, exact expectations and archive checks.
mod support;

/// Check certainty across policy changes and reject invalid or over-budget surface archives.
#[test]
fn rational_surface_policy_and_admission() {
    support::rational_surface_policy_and_admission();
}

/// Carry tensor images through exact queries, transforms, edge construction and replay.
#[test]
fn joint_tensor_images_compose_transform_and_replay() {
    support::joint_tensor_images_compose_transform_and_replay();
}

/// Evaluate three extrusion profiles and a selected point at an internal NURBS knot.
#[test]
fn selected_rational_extrusions_and_knot_boundaries() {
    support::selected_rational_extrusions_and_knot_boundaries();
}

/// Check nonunit knot coordinates, the second span and closed upper endpoint ownership.
#[test]
fn nurbs_second_span_and_final_endpoint() {
    support::nurbs_second_span_and_final_endpoint();
}
