//! Exercise rotated-frustum Boolean chains, archived trims and exact contact images.
/// Full-size Boolean, replay and contact witnesses shared with the sector benchmark.
#[allow(dead_code)]
#[path = "support/cone_continuation.rs"]
mod acceptance;
/// Exact fixture coordinates and strict scalar comparisons used by the cone witnesses.
#[allow(dead_code)]
#[path = "support/seam_cuts.rs"]
mod seam;

/// Check the positive half-frustum through an axial cut, split, replay and two reconstruction cycles.
#[test]
fn rationally_rotated_cone_band_continues() {
    acceptance::band();
}

/// Reconstruct the frustum with its positive half as the first union operand.
#[test]
fn rationally_rotated_cone_reconstruction_continues() {
    acceptance::reconstruction(false);
}

/// Reconstruct the same solid with the two union operands exchanged throughout.
#[test]
fn swapped_rationally_rotated_cone_reconstruction_continues() {
    acceptance::reconstruction(true);
}

/// Validate the partitioned positive half, its retained split and byte-identical JSON replay.
#[test]
fn original_rejected_cone_partition_replays_cold() {
    acceptance::original_partition();
}

/// Check each imported half-frustum interval against its own measures and material before reunion.
#[test]
fn imported_cone_sections_keep_their_individual_height_ranges() {
    acceptance::imported_parts();
}

/// Verify that a point on the supporting circle lies outside the captured bounded arc.
#[test]
fn captured_cone_circle_point_query_replays_cold() {
    acceptance::captured_circle_query();
}

/// Check both oriented ends of an overlap against the original sector boundary.
#[test]
fn cone_overlap_contacts_keep_boundary_endpoint_images() {
    acceptance::overlap_contacts();
}
