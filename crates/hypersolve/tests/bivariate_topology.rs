//! Regression cases for closed-domain incidence, isolated events and typed topology limits.
#[path = "support/bivariate_topology.rs"]
mod support;

/// Check counts and rational witnesses on circle slices, invalid slices, resource limits and retry.
#[test]
fn source_bound_slices_limits_and_recovery() {
    support::source_bound_slices_limits_and_recovery();
}

/// Recover a loop with no boundary seed and distinguish empty fibers from empty geometry.
#[test]
fn complete_interior_loop_and_empty_fibers() {
    support::complete_interior_loop_and_empty_fibers();
}

/// Check disconnected ovals with algebraic ordinates and a quartic with four algebraic projection extrema.
#[test]
fn algebraic_fiber_events_and_quartic_projection_loops() {
    support::algebraic_fiber_events_and_quartic_projection_loops();
}

/// Require both loops and the four incident half-branches at the figure-eight node.
#[test]
fn irreducible_nodal_quartic_keeps_both_loops() {
    support::irreducible_nodal_quartic_keeps_both_loops();
}

/// Distinguish critical points on two circles sharing both projection extrema.
#[test]
fn covertical_critical_points_and_disconnected_loops() {
    support::covertical_critical_points_and_disconnected_loops();
}

/// Check side-by-side branch counts at a node, cusp and isolated real point.
#[test]
fn singular_nodes_cusps_and_isolated_contacts_keep_incidence() {
    support::singular_nodes_cusps_and_isolated_contacts_keep_incidence();
}

/// Count clipped branches at crossed corners and one-sided tangent contacts.
#[test]
fn trim_boundary_crossings_tangencies_and_corners() {
    support::trim_boundary_crossings_tangencies_and_corners();
}

/// Retain disconnected hyperbola branches and selected irrational projection extrema.
#[test]
fn degree_drop_and_algebraic_projection_events() {
    support::degree_drop_and_algebraic_projection_events();
}

/// Preserve the interior loop of the patch pullback under chart changes and a smaller radius.
#[test]
fn original_brep_patch_pullback_and_chart_changes() {
    support::original_brep_patch_pullback_and_chart_changes();
}

/// Distinguish full-dimensional, vertical, repeated and horizontal loci from invalid inputs and exhausted work.
#[test]
fn explicit_dimension_degeneracy_budget_and_recovery() {
    support::explicit_dimension_degeneracy_budget_and_recovery();
}
