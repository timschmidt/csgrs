//! Replay and recut a torus reconstructed from complementary pieces.

/// Rotated cutter, torus classifications, exact measures and repeated Boolean workflow.
#[allow(dead_code)]
#[path = "support/rotated_reconstruction.rs"]
mod acceptance;
/// Exact point, ratio and equality helpers shared with the seam-cut cases.
#[allow(dead_code)]
#[path = "support/seam_cuts.rs"]
mod seam;

/// Rejoin the intersection and difference in their original order, then split, reload and recut.
#[test]
fn rationally_rotated_torus_reconstruction_continues() {
    acceptance::workflow(false);
}

/// Repeat each reassembly with its union operands exchanged.
#[test]
fn swapped_rationally_rotated_torus_reconstruction_continues() {
    acceptance::workflow(true);
}
