//! Spatial section derivatives, retained vector comparisons and tangent limits.

/// Independent polynomial fixtures and native model replay checks.
#[path = "support/section_differentials.rs"]
mod support;

/// Check the first three circle-section derivatives through restriction, reversal, affine transport and native reload.
#[test]
fn regular_sections_restriction_transform_and_replay() {
    support::regular_sections_restriction_transform_and_replay();
}
/// Evaluate Bézier, NURBS and implicit section vectors at a selected cubic root, including a shifted knot chart.
#[test]
fn selected_parameters_and_native_spatial_vectors() {
    support::selected_parameters_and_native_spatial_vectors();
}
/// Compare derivatives through order three for a cubic graph and its weighted rational image.
#[test]
fn cubic_and_projective_section_jets() {
    support::cubic_and_projective_section_jets();
}
/// Check oriented tangent limits at vertical endpoints and typed refusals at nodes, cusps and collapsed images.
#[test]
fn smooth_vertical_events_and_singular_frontiers() {
    support::smooth_vertical_events_and_singular_frontiers();
}
/// Exercise zero-work retry, invalid orders and parameters, a zero denominator and a stationary tangent.
#[test]
fn resource_domain_guards_and_policy_recovery() {
    support::resource_domain_guards_and_policy_recovery();
}

/// Certify opposite parallel traversal signs at a selected parameter and preserve them on native reload.
#[test]
fn selected_parallel_vector_signs() {
    support::selected_parallel_vector_signs();
}
