//! Supplied STEP pcurve correspondence and source-identity regressions.

#[allow(dead_code)]
#[path = "support/analytic_cylinder.rs"]
mod cylinder;
#[path = "support/supplied_pcurves.rs"]
mod fixture;

/// Verify all source identities and directed parameter maps for both edge senses and each legal master.
#[test]
fn supplied_circles_and_cylinder_lines_preserve_every_source_map() {
    fixture::source_maps();
}

/// Check half circles, reordered topology and independently scaled length and angle parameters.
#[test]
fn supplied_pcurves_preserve_partial_arcs_senses_units_and_loop_order() {
    fixture::representations();
}

/// Exercise native splits, reflection, archive replay, Boolean separation and empty recovery.
#[test]
fn supplied_pcurve_models_edit_replay_reflect_and_compose_through_empty() {
    fixture::composition();
}

/// Require each supplied representation to agree in support and sense, including both seam lifts.
#[test]
fn every_alternate_and_seam_constraint_is_checked_before_publication() {
    fixture::failures();
}

/// Verify interpreted IDs and typed edge-use exhaustion with a subsequent successful import.
#[test]
fn supplied_pcurves_preserve_source_accounting_limits_and_recovery() {
    fixture::admission();
}
