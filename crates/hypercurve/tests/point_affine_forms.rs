//! Exercise affine queries and injectivity on selected exact curves.

/// Shared constructions and exact geometric expectations.
#[path = "support/point_affine_forms.rs"]
mod acceptance;

/// Check a singleton affine image and the same constant π on two different sources.
#[test]
fn authored_and_constant_forms_preserve_exact_values() {
    acceptance::authored_and_constant_forms_preserve_exact_values();
}
/// Verify 2y = 1, a strictly positive decimal perturbation and inverse similarity on the selected cubic.
#[test]
fn selected_forms_preserve_root_correlation_and_cancellation() {
    acceptance::selected_forms_preserve_root_correlation_and_cancellation();
}
/// Enclose the affine value and recheck the defining identity through strict, approximate and strict policies.
#[test]
fn selected_form_bounds_and_policy_reuse_keep_exact_meaning() {
    acceptance::selected_form_bounds_and_policy_reuse_keep_exact_meaning();
}
/// Compare the two signed parallels at one source parameter against the line x + y = 3.
#[test]
fn analytic_form_incidence_preserves_the_positive_normal_sheet() {
    acceptance::analytic_form_incidence_preserves_the_positive_normal_sheet();
}
/// Cancel π terms on the selected cubic and enclose the remaining square-root term.
#[test]
fn symbolic_forms_keep_correlated_coefficients() {
    acceptance::symbolic_forms_keep_correlated_coefficients();
}
/// Check restrictions and reversal, then distinguish a monotone unit interval from a larger interval containing a node.
#[test]
fn parallel_injectivity_requires_the_consumed_range() {
    acceptance::parallel_injectivity_requires_the_consumed_range();
}
