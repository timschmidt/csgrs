//! Recut, empty recovery and reconstruction of torus and cone-frustum halves.

#[allow(dead_code)]
#[path = "support/coplanar.rs"]
mod acceptance;

/// Complete all 54 scaled and optionally reflected Boolean workflows.
#[test]
fn curved_coplanar_composition_under_exact_similarities() {
    assert_eq!(acceptance::transforms().0, 54);
}

/// Check the eight existing boundary traces supplied by the two planar caps.
#[test]
fn circular_boundary_proofs_retain_native_charts_and_source_revisions() {
    assert_eq!(acceptance::circular_boundary_provenance(), 8);
}

/// Admit equivalent torus carrier records after replay and reject the displaced copy.
#[test]
fn torus_duplicate_carrier_replay() {
    acceptance::duplicate_carriers(0);
}

/// Admit equivalent cone carrier records after replay and reject the displaced apex.
#[test]
fn cone_duplicate_carrier_replay() {
    acceptance::duplicate_carriers(2);
}

/// Intersect the axial torus half with its original cutter in both orders.
#[test]
fn torus_axial_recut() {
    acceptance::original(0, 0);
}
/// Subtract the original cutter from the axial torus half and recover the half by union with the empty result.
#[test]
fn torus_axial_clear_and_recover() {
    acceptance::original(0, 1);
}
/// Reunite the complementary axial torus halves in both orders and check the full solid.
#[test]
fn torus_axial_reconstruct() {
    acceptance::original(0, 2);
}
/// Intersect the longitudinal torus half with its original cutter in both orders.
#[test]
fn torus_longitudinal_recut() {
    acceptance::original(1, 0);
}
/// Subtract the original cutter from the longitudinal torus half and recover the half by union with the empty result.
#[test]
fn torus_longitudinal_clear_and_recover() {
    acceptance::original(1, 1);
}
/// Reunite the complementary longitudinal torus halves in both orders and check the full solid.
#[test]
fn torus_longitudinal_reconstruct() {
    acceptance::original(1, 2);
}
/// Intersect the longitudinal cone-frustum half with its original cutter in both orders.
#[test]
fn cone_longitudinal_recut() {
    acceptance::original(2, 0);
}
/// Subtract the original cutter from the longitudinal cone-frustum half and recover the half by union with the empty result.
#[test]
fn cone_longitudinal_clear_and_recover() {
    acceptance::original(2, 1);
}
/// Reunite the complementary longitudinal cone-frustum halves in both orders and check the full solid.
#[test]
fn cone_longitudinal_reconstruct() {
    acceptance::original(2, 2);
}
