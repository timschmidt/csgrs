//! Check STEP exchange of four axial differences in both orientations.

/// Shared native-to-STEP exchange and Boolean continuation.
#[path = "support/axial_shells.rs"]
mod acceptance;
/// Exchange the thin top layer in the rotated frame and verify the imported solid.
#[test]
fn axial_shell_step_0_false() {
    acceptance::round_trip(0, false).unwrap();
}
/// Exchange the thin top layer in the reflected frame and verify the imported solid.
#[test]
fn axial_shell_step_0_true() {
    acceptance::round_trip(0, true).unwrap();
}
/// Exchange the thin bottom layer in the rotated frame and verify the imported solid.
#[test]
fn axial_shell_step_1_false() {
    acceptance::round_trip(1, false).unwrap();
}
/// Exchange the thin bottom layer in the reflected frame and verify the imported solid.
#[test]
fn axial_shell_step_1_true() {
    acceptance::round_trip(1, true).unwrap();
}
/// Exchange the interior notch in the rotated frame and verify the imported solid.
#[test]
fn axial_shell_step_2_false() {
    acceptance::round_trip(2, false).unwrap();
}
/// Exchange the interior notch in the reflected frame and verify the imported solid.
#[test]
fn axial_shell_step_2_true() {
    acceptance::round_trip(2, true).unwrap();
}
/// Exchange the box with the cylinder removed in the rotated frame and verify the imported solid.
#[test]
fn axial_shell_step_3_false() {
    acceptance::round_trip(3, false).unwrap();
}
/// Exchange the box with the cylinder removed in the reflected frame and verify the imported solid.
#[test]
fn axial_shell_step_3_true() {
    acceptance::round_trip(3, true).unwrap();
}
