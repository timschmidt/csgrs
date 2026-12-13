//! Run the plane-contact acceptance cases individually through the public spatial API.

/// Shared geometry, independent expectations and archive checks for these tests.
#[path = "support/plane_contacts.rs"]
mod acceptance;

/// Check the selected root of 2t³−1 for both unit and unequal weights, including its location after reversal and archive validation.
#[test]
fn cubic_contacts_retain_original_source_and_certify_independent_equations() {
    acceptance::cubic_contacts_retain_original_source_and_certify_independent_equations();
}

/// Check the complete parameter lists for three simple roots, a triple root, endpoint contacts and two visits to the same spatial point.
#[test]
fn complete_root_sets_keep_repeated_roots_endpoints_and_distinct_visits() {
    acceptance::complete_root_sets_keep_repeated_roots_endpoints_and_distinct_visits();
}

/// Distinguish empty and contained quintics from the unique selected positive root of 32t⁵−2t−1.
#[test]
fn high_degree_empty_and_contained_results_are_complete() {
    acceptance::high_degree_empty_and_contained_results_are_complete();
}

/// Locate a cubic contact in the authored knot interval from two to five and replay its selected NURBS point.
#[test]
fn nonunit_nurbs_contacts_use_original_curve_parameters() {
    acceptance::nonunit_nurbs_contacts_use_original_curve_parameters();
}

/// Check both end overlaps and the interior crossing of the nonuniform spline, then check how adjacent coincident spans merge.
#[test]
fn nurbs_coincidence_keeps_all_ranges_and_isolated_contacts() {
    acceptance::nurbs_coincidence_keeps_all_ranges_and_isolated_contacts();
}

/// Preserve a stationary one-sided derivative at a joint and propagate an ambiguous discontinuous knot in either traversal.
#[test]
fn nurbs_joint_classification_preserves_each_incident_span() {
    acceptance::nurbs_joint_classification_preserves_each_incident_span();
}

/// Check a restricted and reversed normal parallel in two plane frames, then test its horizontal tangency and a refused nonuniform pcurve map.
#[test]
fn parallel_plane_contacts_preserve_reversal_frame_and_tangency() {
    acceptance::parallel_plane_contacts_preserve_reversal_frame_and_tangency();
}

/// Compare both overlap intervals and the isolated crossing before and after trimming a lifted nonuniform spline.
#[test]
fn planar_nurbs_overlaps_use_authored_spans_before_spatial_transport() {
    acceptance::planar_nurbs_overlaps_use_authored_spans_before_spatial_transport();
}

/// Translate geometry by exact decimal heights down to 10⁻¹⁰⁰⁰ and distinguish the translated plane from the original.
#[test]
fn plane_contacts_keep_tiny_exact_separations() {
    acceptance::plane_contacts_keep_tiny_exact_separations();
}

/// Split a shared solid edge at its selected plane contact, replay the uses, then check subsequent Boolean and affine operations.
#[test]
fn contact_parameters_split_shared_edges_and_replay_solid_operations() {
    acceptance::contact_parameters_split_shared_edges_and_replay_solid_operations();
}

/// Check a zero-work refusal and the certified result of fresh cubic queries under both predicate policies.
#[test]
fn plane_contact_policies_exhaustion_and_recovery_preserve_certainty() {
    acceptance::plane_contact_policies_exhaustion_and_recovery_preserve_certainty();
}

/// Reject a signed-weight pole inside the consumed interval and recover exact results on the finite restriction in both orientations.
#[test]
fn plane_contacts_reject_poles_before_empty_or_contained_shortcuts() {
    acceptance::plane_contacts_reject_poles_before_empty_or_contained_shortcuts();
}

/// Distinguish a constant curve from a spline with a constant first span and a separate isolated endpoint.
#[test]
fn collapsed_planar_spans_keep_parameter_components() {
    acceptance::collapsed_planar_spans_keep_parameter_components();
}

/// Check that opposite-nappe clipping leaves a boundary contact at the apex and the upper generator is contained.
#[test]
fn finite_cone_boundary_contacts_are_not_claimed_as_equation_roots() {
    acceptance::finite_cone_boundary_contacts_are_not_claimed_as_equation_roots();
}
