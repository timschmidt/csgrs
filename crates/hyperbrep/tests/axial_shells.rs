//! Exercise analytic axial shells through replay, transformed cuts and Boolean reconstruction.

/// Construct full-circle caps and distinct uses of the cylindrical seam.
#[allow(dead_code)]
#[path = "support/closed_cylinder.rs"]
mod closed_cylinder;
/// Share expected material locations and shell reconstruction with the exchange tests.
#[path = "support/axial_shells.rs"]
mod support;
/// Recover the partial-depth cut with the seam shifted by ±100 turns and cap traversal reversed in one case.
#[test]
fn axial_shell_shifted_periodic_seams() {
    support::periodic_workflow(
        closed_cylinder::build(hyperbrep::Real::zero(), -100, false).unwrap(),
    );
    support::periodic_workflow(closed_cylinder::build(hyperbrep::Real::zero(), 100, true).unwrap());
}
/// Check the scaled notch, its replay and the square and cube scaling laws for area and volume.
#[test]
fn axial_shell_scaled_cold_continuation() {
    support::scaled_workflow();
}
/// Retain the thin top layer when the tool ends just below the cap.
#[test]
fn axial_shell_upper_thin_layer() {
    support::workflow(0, false);
}
/// Retain the thin bottom layer when the tool begins just above the base.
#[test]
fn axial_shell_lower_thin_layer() {
    support::workflow(1, false);
}
/// Track both material transitions of a cut between z = 2 and z = 4.
#[test]
fn axial_shell_interior_notch() {
    support::workflow(2, false);
}
/// Subtract the cylinder from the covering box and verify material outside the cylindrical wall.
#[test]
fn axial_shell_reversed_covering_difference() {
    support::workflow(3, false);
}
/// Classify the retained top layer in the reflected coordinate frame.
#[test]
fn axial_shell_reflected_upper() {
    support::workflow(0, true);
}
/// Classify the retained bottom layer in the reflected coordinate frame.
#[test]
fn axial_shell_reflected_lower() {
    support::workflow(1, true);
}
/// Preserve both ends of the interior notch through reflection and continued cuts.
#[test]
fn axial_shell_reflected_interior() {
    support::workflow(2, true);
}
/// Preserve material around the cylindrical cut in the reflected box.
#[test]
fn axial_shell_reflected_reverse() {
    support::workflow(3, true);
}
