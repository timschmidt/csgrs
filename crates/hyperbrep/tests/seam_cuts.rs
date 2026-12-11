//! Exact seam-aligned Boolean and trace-provenance regressions.
/// Native fixture recipes shared with the STEP exchange and cost workloads.
#[allow(dead_code)]
#[path = "support/seam_cuts.rs"]
mod acceptance;
/// Cut the ring across its equator and check both retained sides.
#[test]
fn torus_axial_half_on_existing_seams() {
    acceptance::original(0);
}
/// Cut the ring along a meridian pair and verify its split and replay expectations.
#[test]
fn torus_longitudinal_half_on_existing_seams() {
    acceptance::original(1);
}
/// Check both half-frusta with the exact sloping-face and cap measures.
#[test]
fn cone_longitudinal_half_on_existing_seams() {
    acceptance::original(2);
}
/// Run 54 directed operations across three scales and two orientations.
#[test]
fn seams_are_invariant_under_exact_similarities() {
    assert_eq!(acceptance::transforms(), 54);
}

/// Check source-bound UV correspondences on all 16 axial-cut boundary traces.
#[test]
fn existing_seam_proofs_borrow_their_actual_source_revisions() {
    assert_eq!(acceptance::boundary_provenance(), 16);
}

/// Replay both closed-cylinder traversals after locating an unsplit latitude.
#[test]
fn complete_periodic_boundary_traces_keep_a_single_seam_vertex() {
    assert_eq!(acceptance::closed_boundary_provenance(), 2);
}
