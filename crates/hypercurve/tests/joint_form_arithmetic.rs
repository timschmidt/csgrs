//! Public-API regressions for exact arithmetic across selected point representations.
/// Supplies the defining polynomials, branch selections and arithmetic checks.
#[path = "support/joint_form_arithmetic.rs"]
mod support;

/// Transport jointly selected coordinates through rational and similarity maps.
#[test]
fn polynomial_images_and_original_source_arithmetic() {
    support::polynomial_images_and_original_source_arithmetic();
}
/// Combine cubic positions and tangents that depend on the same selected parameter.
#[test]
fn native_parameter_fields_share_rational_queries() {
    support::native_parameter_fields_share_rational_queries();
}
/// Preserve original denominator guards while combining constants with selected coordinates.
#[test]
fn constants_divisors_and_authority_guards() {
    support::constants_divisors_and_authority_guards();
}
/// Distinguish the positive and negative roots over one base during arithmetic and replay.
#[test]
fn different_fiber_selectors_do_not_merge() {
    support::different_fiber_selectors_do_not_merge();
}
/// Exercise repeated products and retry after denied promotion or refinement.
#[test]
fn policy_budget_and_finite_composition_recover() {
    support::policy_budget_and_finite_composition_recover();
}

/// Check polynomial degree after repeated addition with one denominator.
#[test]
fn common_denominator_composition_retains_bounded_degree() {
    support::common_denominator_composition_retains_bounded_degree();
}

/// Keep formatting a shared sequence of doublings bounded on the fixture.
#[test]
fn shared_operand_debug_does_not_expand_the_dag() {
    support::shared_operand_debug_does_not_expand_the_dag();
}
