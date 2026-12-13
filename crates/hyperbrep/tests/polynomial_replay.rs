//! Polynomial graph definitions, exact selected fibers and native archive replay.

#[path = "support/polynomial_replay.rs"]
mod support;

/// Verify both circle branches across splits, reversal, similarity, repeated replay and a spatial shear.
#[test]
fn complete_branches_compose_and_replay() {
    support::complete_branches_compose_and_replay();
}

/// Check the cubic fiber at a selected square root, then use the restored points as sweep origins.
#[test]
fn selected_noncircular_restrictions_and_source_controls() {
    support::selected_noncircular_restrictions_and_source_controls();
}

/// Check nodal and cusp incidence, disconnected fibers and the exact radius of a tiny replayed circle.
#[test]
fn singular_disconnected_and_tiny_branches_replay() {
    support::singular_disconnected_and_tiny_branches_replay();
}

/// Reject invalid graph selectors, trims, transforms and construction data, and check limits before scalar decoding.
#[test]
fn untrusted_branch_definitions_and_predecode_limits() {
    support::untrusted_branch_definitions_and_predecode_limits();
}

/// Keep distinct evaluation controls for equal equations and check exact replay across budget and policy changes.
#[test]
fn branch_replay_policy_budget_and_recovery() {
    support::branch_replay_policy_budget_and_recovery();
}
