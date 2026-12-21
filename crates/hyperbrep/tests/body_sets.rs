//! Exercise regularized volume composition through the public model-bound API.

/// Exact fixtures and independent membership, measurement and replay checks.
#[path = "support/body_sets.rs"]
mod cases;

/// Reuse canonical empty results in subsequent modeling operations.
#[test]
fn empty_identities_continue() {
    cases::empty_identities_continue();
}
/// Check split and merge behavior when a bridge joins disconnected bodies.
#[test]
fn disconnected_accumulation_removal_and_bridge() {
    cases::disconnected_accumulation_removal_and_bridge();
}
/// Check overlapping selections against an independent integer-grid oracle.
#[test]
fn overlapping_selections_follow_union_semantics() {
    cases::overlapping_selections_follow_union_semantics();
}
/// Collect only the participating solids when building a disjoint union.
#[test]
fn unselected_bodies_never_reappear() {
    cases::unselected_bodies_never_reappear();
}
/// Distinguish selected material from the complete revision saved by an identity result.
#[test]
fn identity_preserves_selection_but_archives_whole_model() {
    cases::identity_preserves_selection_but_archives_whole_model();
}
/// Track holes and cavities under Boolean composition and exact translation.
#[test]
fn holes_symbolic_coordinates_and_cavities() {
    cases::holes_symbolic_coordinates_and_cavities();
}
/// Consume an algebraically split edge again after collection and native replay.
#[test]
fn selected_parameters_survive_collection() {
    cases::selected_parameters_survive_collection();
}
/// Keep failed admission and failed Boolean evaluation atomic.
#[test]
fn failures_are_atomic_and_empty_does_not_admit_raw_models() {
    cases::failures_are_atomic_and_empty_does_not_admit_raw_models();
}
/// Preserve both cuboids across a lower-dimensional contact.
#[test]
fn edge_and_point_contacts_keep_both_solids() {
    cases::edge_and_point_contacts_keep_both_solids();
}
/// Retain a narrow open gap under a surrounding provisional policy.
#[test]
fn exact_gap_and_ambient_policy_survive_composition() {
    cases::exact_gap_and_ambient_policy_survive_composition();
}

/// Exercise identity dispatch on a rational swept solid.
#[test]
fn selection_identity_covers_curved_sweeps() {
    cases::selection_identity_covers_curved_sweeps();
}
