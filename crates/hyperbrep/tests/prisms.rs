//! Exact cylinder and annular cuts with replay and further Boolean operations.

/// Share the exact expectations and replay checks with the prisms benchmark.
#[allow(dead_code)]
#[path = "support/prisms.rs"]
mod acceptance;

/// Verify complementary half-cylinders and recombination with exactly aligned caps.
#[test]
fn circular_region_extrusion_preserves_measurement_and_continuation() {
    acceptance::same_height_cylinder();
}

/// Check four full-height slab placements in three rotations, including near-coincident
/// caps.
#[test]
fn covering_slabs_preserve_exact_circular_composition() {
    acceptance::covering_cylinders();
}

/// Require continued Boolean operations and correct hole membership after drilling and
/// replay.
#[test]
fn covering_bores_preserve_holes_and_repeated_composition() {
    acceptance::covering_bores();
}

/// Check both radial walls and recovery of the full annulus from complementary halves.
#[test]
fn covering_cut_preserves_annular_material() {
    acceptance::annular_cut();
}

/// Preserve thin caps and distinguish touching and separated slabs from cuts through the
/// interior.
#[test]
fn partial_and_nearly_covering_slabs_keep_their_exact_domain() {
    acceptance::slab_boundaries();
}
