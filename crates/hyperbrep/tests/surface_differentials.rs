//! Exact surface derivatives, orientation and replay at represented and selected parameters.

/// Surface differential fixtures behind the registered integration tests.
#[path = "support/surface_differentials.rs"]
mod support;

/// Check branch normals and the two lifted pcurve velocities before and after trimming, reversal and surface replay.
#[test]
fn complete_circle_extrusions_and_both_pcurve_consumers() {
    support::complete_circle_extrusions_and_both_pcurve_consumers();
}
/// Verify the section chain rule for v³ = u with constant and nonconstant homogeneous weights.
#[test]
fn cubic_and_projective_chain_rules() {
    support::cubic_and_projective_chain_rules();
}
/// Compare normals and independently scaled partials on Bézier and shifted-knot charts at a joint UV selection.
#[test]
fn selected_tensors_normals_and_native_knot_charts() {
    support::selected_tensors_normals_and_native_knot_charts();
}
/// Evaluate cubic velocity and acceleration at a selected root and compare their affine images and extrusion partials.
#[test]
fn native_vector_algebra_affine_transport_and_replay() {
    support::native_vector_algebra_affine_transport_and_replay();
}
/// Check both orientations of a parallel extrusion normal and the diagnostic for its selected radical speed.
#[test]
fn selected_parallel_oriented_unit_normals() {
    support::selected_parallel_oriented_unit_normals();
}
/// Exercise cusp, zero-vector, out-of-domain, policy and cold-versus-warm work outcomes.
#[test]
fn singular_domains_policy_and_budget_recovery() {
    support::singular_domains_policy_and_budget_recovery();
}

/// Check right-hand derivatives at a slope break, both neighboring spans and reflected cross-product orientation.
#[test]
fn nonsmooth_knot_ownership_and_reflected_surface_normals() {
    support::nonsmooth_knot_ownership_and_reflected_surface_normals();
}
