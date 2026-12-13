//! Exercise cylinder–cuboid cuts through trace construction, shell selection and native replay.

/// Shared constructions and exact expectations for axial intersections.
#[allow(dead_code)]
#[path = "support/axial_cuts.rs"]
mod acceptance;

/// Admit the lower, upper and middle partial-depth differences after validating both partitions.
#[test]
fn partial_depth_cuts_retain_traces_partition_and_select_before_shell_admission() {
    acceptance::partial_stages();
}
/// Map trimmed lines through both face charts for secants and tangency, and check the exterior gap.
#[test]
fn axial_traces_respect_shifted_periodic_charts_reversal_tangency_and_tiny_gaps() {
    acceptance::periodic_traces();
}
/// A cutter touching the top cap leaves a cylinder that can be split and reassembled.
#[test]
fn touching_tool_difference_composes_and_replays_exactly() {
    acceptance::unchanged_cut(false);
}
/// An exact positive gap preserves the cylinder through replay and subsequent Booleans.
#[test]
fn disjoint_tool_difference_composes_and_replays_exactly() {
    acceptance::unchanged_cut(true);
}
