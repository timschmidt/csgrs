//! STEP acceptance and modeling continuations for planar and circular extrusions.

/// Native fixtures, dimensional oracles and selected exchange assertions.
#[allow(dead_code)]
#[path = "support/prism_export.rs"]
mod acceptance;

/// Exchange the cut cylinder in two frames and verify its retained side.
#[test]
fn exact_prism_extrusions_export_reimport_and_continue() {
    acceptance::same_height();
}

/// Check the inner cylinder orientation and exact radial membership through replay.
#[test]
fn circular_holes_preserve_inward_orientation_and_exact_replay() {
    acceptance::holes();
}

/// Require distinct refusals for a reversed face and an off-carrier circular edge.
#[test]
fn malformed_prism_exchange_stays_invalid_and_can_be_retried() {
    acceptance::malformed();
}

/// Compare archived and freshly written STEP solids for four planar cuts.
#[test]
fn preserved_planar_step_prisms_replay_with_exact_material() {
    acceptance::planar_controls();
}

/// Reject an inward annular shell and retry the original outward shell.
#[test]
fn inward_analytic_prism_shell_is_rejected() {
    acceptance::inward_shell_is_rejected();
}

/// Reimport circular cuts, subdivide an edge and subtract the cutter again.
#[test]
fn covering_circular_cuts_export_replay_and_recut_exactly() {
    acceptance::encodable_covering_cuts();
}

/// Require the 45-degree cut to retain its nonrational STEP refusal.
#[test]
fn irrational_covering_cut_declines_exact_exchange() {
    acceptance::irrational_covering_cut();
}
