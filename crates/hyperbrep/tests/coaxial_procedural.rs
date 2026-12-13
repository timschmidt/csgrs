//! Boolean continuation on procedural profiles revolved about a common axis.

/// Radial-band, profile, archive replay and classification fixtures.
#[path = "support/coaxial_procedural.rs"]
mod support;

/// Check overlap membership after union in both operand orders and after symmetric difference.
#[test]
fn coaxial_parallel_union_and_xor_overlap() {
    support::coaxial_parallel_union_and_xor_overlap();
}

/// Cut and reassemble the revolved cap with its complete parallel profile.
#[test]
fn full_parallel_revolution_boolean_continues() {
    support::full_parallel_revolution_boolean_continues();
}

/// Repeat the radial cut and reassembly on a cap with a selected profile interval.
#[test]
fn selected_parallel_revolution_boolean_continues() {
    support::selected_parallel_revolution_boolean_continues();
}

/// Exercise radial Boolean cuts with circular and NURBS meridians.
#[test]
fn coaxial_native_arc_and_nurbs_profiles_continue() {
    support::coaxial_native_arc_and_nurbs_profiles_continue();
}
/// Compare classification across axis reversal, similarities and narrowly separated boundaries.
#[test]
fn coaxial_selected_axes_similarities_and_exact_gaps() {
    support::coaxial_selected_axes_similarities_and_exact_gaps();
}
/// Check cavity ownership and recovery from a canonical empty Boolean result.
#[test]
fn coaxial_procedural_cavities_xor_and_empty_recover() {
    support::coaxial_procedural_cavities_xor_and_empty_recover();
}
/// Split a reloaded meridian at its selected contact and intersect the result again.
#[test]
fn coaxial_selected_split_output_continues() {
    support::coaxial_selected_split_output_continues();
}
/// Check zero-budget refusal, certified retries under both policies and rejection of an offset axis.
#[test]
fn coaxial_procedural_certainty_budget_and_axis_rejection() {
    support::coaxial_procedural_certainty_budget_and_axis_rejection();
}
