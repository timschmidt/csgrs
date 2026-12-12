//! End-to-end STEP fixtures for circular edges, angular units and exact native continuation.

#[path = "support/analytic_cylinder.rs"]
mod fixture;

/// Check analytic cylinder topology, material, total area and volume.
#[test]
fn exact_closed_circular_edges_import_as_an_analytic_cylinder() {
    fixture::closed_circle();
}

/// Verify directed full-turn parameters and distinct UV coordinates for one shared seam edge.
#[test]
fn circular_source_parameters_and_shared_seam_uses_remain_distinct() {
    fixture::parameters();
}

/// Verify circle partitions, reversed uses and alternative frames against the same cylinder.
#[test]
fn partial_arcs_frames_senses_and_loop_order_keep_the_same_exact_solid() {
    fixture::representations();
}

/// Compare an oblique rational frame and a radical frame through native replay.
#[test]
fn oblique_and_radical_frames_preserve_exact_geometry_and_native_replay() {
    fixture::oblique_frames();
}

/// Check declared length and angle scaling independently for volume and angular sweep.
#[test]
fn angular_units_are_independent_of_length_and_names_do_not_infer_pi() {
    fixture::units();
}

/// Consume the geometry in subsequent splits, reflection, archive replay and Booleans.
#[test]
fn analytic_import_edits_replays_and_composes_through_empty_results() {
    fixture::composition();
}

/// Require honest rejection of unsupported geometry and exact failures of incidence and topology.
#[test]
fn invalid_and_unsupported_analytic_sources_never_become_successful_models() {
    fixture::failures();
}

/// Verify body-local keys, source accounting and the exact edge-use budget boundary.
#[test]
fn analytic_import_ownership_accounting_limits_and_recovery_are_explicit() {
    fixture::admission();
}
