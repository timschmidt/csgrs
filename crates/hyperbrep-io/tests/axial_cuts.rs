//! Exchange axial Boolean results through STEP and use the imported solid in further Booleans.

/// Shared exchange workflow with exact expectations in transformed coordinates.
#[path = "support/axial_cuts.rs"]
mod acceptance;

/// Exchange the rotated and translated cylinder after a cutter touches its top cap.
#[test]
fn touching_axial_tool_result_completes_step_and_continued_modeling() {
    acceptance::round_trip(false, false).unwrap();
}
/// Preserve the cylinder across exchange when the cutter has a positive axial gap.
#[test]
fn disjoint_axial_tool_result_completes_step_and_continued_modeling() {
    acceptance::round_trip(true, false).unwrap();
}
/// Keep the reflected touching-cut result usable as an oriented solid after import.
#[test]
fn reflected_touching_result_completes_step_and_continued_modeling() {
    acceptance::round_trip(false, true).unwrap();
}
/// Keep the reflected disjoint-cut result usable as an oriented solid after import.
#[test]
fn reflected_disjoint_result_completes_step_and_continued_modeling() {
    acceptance::round_trip(true, true).unwrap();
}
