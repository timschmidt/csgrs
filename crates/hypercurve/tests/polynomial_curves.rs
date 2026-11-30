//! Named integration cases for selected polynomial branches, exact line sections and filled-region admission.

/// Selected-point evaluation, restriction, replay and resource fixtures.
#[path = "support/polynomial_curves.rs"]
mod support;

/// Check branch selection, tangent vectors and the source shared by the two semicircles.
#[test]
fn closed_loop_evaluation_split_reverse_and_source_identity() {
    support::closed_loop_evaluation_split_reverse_and_source_identity();
}
/// Select a cube root over an algebraic abscissa and replay both coordinates together.
#[test]
fn algebraic_slice_keeps_correlated_noncircular_fiber() {
    support::algebraic_slice_keeps_correlated_noncircular_fiber();
}
/// Evaluate a transformed circle arc after retaining its original source chart.
#[test]
fn similarity_and_point_replay_keep_source_chart() {
    support::similarity_and_point_replay_keep_source_chart();
}
/// Count origin incidence for an isolated point, a node and a cusp alongside empty controls.
#[test]
fn isolated_empty_and_singular_contacts_remain_distinct() {
    support::isolated_empty_and_singular_contacts_remain_distinct();
}
/// Check invalid root selectors independently of counted exhaustion and retry.
#[test]
fn forged_selector_rejection_and_budget_recovery() {
    support::forged_selector_rejection_and_budget_recovery();
}

/// Track selected radical endpoints and distinguish the halves of a tiny circle.
#[test]
fn algebraic_events_and_tiny_loops_preserve_selected_endpoints() {
    support::algebraic_events_and_tiny_loops_preserve_selected_endpoints();
}

/// Compare rationally transformed branch points and near neighbors in either argument order.
#[test]
fn every_similarity_branch_keeps_exact_coordinate_comparisons() {
    support::every_similarity_branch_keeps_exact_coordinate_comparisons();
}

/// Check range and traversal through restrictions of polynomial graph sources.
#[test]
fn public_source_restrictions_keep_polynomial_bounds_and_traversal() {
    support::public_source_restrictions_keep_polynomial_bounds_and_traversal();
}

/// Finite-line contacts with graph branches and their selected images.
#[path = "support/polynomial_sections.rs"]
mod sections;

/// Intersect the increasing quintic with a vertical line and consume both split operands again.
#[test]
fn quintic_section_splits_both_operands_and_continues() {
    sections::quintic_section_splits_both_operands_and_continues();
}

/// Restrict the finite line and polynomial domains around an isolated quintic contact.
#[test]
fn quintic_sections_respect_both_active_domains() {
    sections::quintic_sections_respect_both_active_domains();
}

/// Preserve unclassified singular tangent evidence at events and signed crossings on regular branches.
#[test]
fn vertical_tangent_and_cusp_events_are_not_transverse() {
    sections::vertical_tangent_and_cusp_events_are_not_transverse();
}

/// Admit the two bounded parabola branches and their closing line into the shared region arrangement.
#[test]
fn polynomial_pair_sections_and_region_admission() {
    sections::polynomial_pair_sections_and_region_admission();
}

/// Check the mapped quintic contact against the original branch and line parameters.
#[test]
fn mapped_quintic_line_sections_keep_source_parameters() {
    sections::mapped_quintic_line_sections_keep_source_parameters();
}

/// Evaluate the shifted line at a selected parameter from the original quintic fiber.
#[test]
fn selected_line_parameters_replay_their_transformed_fiber() {
    sections::selected_line_parameters_replay_their_transformed_fiber();
}

/// Track tangent and cusp incidence through a rational similarity.
#[test]
fn mapped_sections_preserve_singular_and_tangent_contacts() {
    sections::mapped_sections_preserve_singular_and_tangent_contacts();
}

/// Retry mapped sections after work denial and check their policy receipts.
#[test]
fn mapped_sections_survive_budget_retry_and_policy_changes() {
    sections::mapped_sections_survive_budget_retry_and_policy_changes();
}

/// Consume the section after the original context drops and under changed budgets and policies.
#[test]
fn sections_survive_context_drop_budgets_and_policies() {
    sections::sections_survive_context_drop_budgets_and_policies();
}

/// Split the polynomial branch and its sloped section line at the selected contact.
#[test]
fn sloped_section_splits_both_operands_and_continues() {
    sections::sloped_section_splits_both_operands_and_continues();
}

/// Filter horizontal section roots against the chosen graph branch.
#[test]
fn horizontal_section_keeps_only_its_own_branch_roots() {
    sections::horizontal_section_keeps_only_its_own_branch_roots();
}

/// Distinguish isolated tangent contact, coincident line overlap and transverse crossing.
#[test]
fn tangent_lines_and_line_components_keep_their_meaning() {
    sections::tangent_lines_and_line_components_keep_their_meaning();
}
