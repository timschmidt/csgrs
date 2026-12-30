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

/// Verify selected pcurves in an independent host process.
#[cfg(not(target_arch = "wasm32"))]
#[path = "support/model_replay.rs"]
mod model_replay;

/// Materialize the two cubic charts on a selected interval and check their directed parameters.
#[test]
fn selected_section_carriers() {
    acceptance::selected_section_carriers();
}

/// Reload all eight restricted UV curves without any live source or root cache.
#[cfg(not(target_arch = "wasm32"))]
#[test]
fn selected_carrier_replay() {
    model_replay::in_both(
        "selected_carrier_replay",
        "HYPERBREP_SELECTED_CARRIER_CHILD",
        acceptance::carrier_archive,
        acceptance::check_carrier_archive,
    );
}
