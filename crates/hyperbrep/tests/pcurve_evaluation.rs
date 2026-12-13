//! Acceptance tests for evaluating both surface traces at a selected cubic root.

/// Shared section construction and exact image, replay and budget assertions.
#[path = "support/pcurve_evaluation.rs"]
mod acceptance;

/// Exercise both parameter-space images before and after section edits and archive replay.
#[test]
fn selected_section_pcurves_preserve_images_and_replay() {
    acceptance::selected_section_pcurves_preserve_images_and_replay();
}

/// Check that a zero-work refusal permits certified reevaluation across predicate policies.
#[test]
fn selected_evaluation_policy_budget_and_recovery() {
    acceptance::selected_evaluation_policy_budget_and_recovery();
}
