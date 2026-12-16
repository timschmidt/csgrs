//! Continue seam cuts into quarters and bands, then reassemble the parent half.

/// Share the exact expectations and replay checks with the sectors benchmark.
#[allow(dead_code)]
#[path = "support/sectors.rs"]
mod acceptance;

/// Quarter the axially halved torus across y = 0 and reconstruct the half.
#[test]
fn torus_axial_quarter() {
    acceptance::original(0);
}

/// Quarter the longitudinally halved torus across y = 0 and reconstruct the half.
#[test]
fn torus_longitudinal_quarter() {
    acceptance::original(1);
}

/// Quarter the longitudinally halved frustum across y = 0 and reconstruct the half.
#[test]
fn cone_longitudinal_quarter() {
    acceptance::original(2);
}

/// Check both bands of the torus half cut at z = 1, including the new planar faces.
#[test]
fn torus_longitudinal_band() {
    acceptance::original(3);
}

/// Check both frustum bands at the height where the radius is 9/2.
#[test]
fn cone_longitudinal_band() {
    acceptance::original(4);
}

/// Require all 30 combinations of fixture, scale and handedness to complete.
#[test]
fn sector_composition_under_exact_similarities() {
    assert_eq!(acceptance::transforms().0, 30);
}

/// Require one trace per radial cut and byte-stable annular partitions under reversed input.
#[test]
fn public_annular_partition_preserves_source_evidence() {
    acceptance::annular_partition();
}
