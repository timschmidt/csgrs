//! Integration entry points for scalar rational queries over exact planar points.

#[path = "support/rational_point_forms.rs"]
/// Shared selected-point constructions and independent expectations.
mod support;

/// Recover a fiber coordinate from an affine image and its reconstructed definition.
#[test]
fn scalar_chart_images_keep_their_joint_source() {
    support::scalar_chart_images_keep_their_joint_source();
}

/// Exercise signed quotients, strict order and the original denominator guards on a joint fiber.
#[test]
fn joint_identities_and_original_poles() {
    support::joint_identities_and_original_poles();
}

/// Transport a squared-distance query through a similarity and compare fresh source selections.
#[test]
fn rational_queries_preserve_similarity_and_cold_sources() {
    support::rational_queries_preserve_similarity_and_cold_sources();
}

/// Compare a rational query at a selected Bézier parameter with an exact authored point query.
#[test]
fn rational_curve_source_and_authored_values() {
    support::rational_curve_source_and_authored_values();
}

/// Exercise policy changes, typed budget refusal and a successful bounds retry.
#[test]
fn rational_queries_recover_after_budget_refusal() {
    support::rational_queries_recover_after_budget_refusal();
}

/// Reconstruct an intersection of independent algebraic supports and verify both coordinate relations.
#[test]
fn independent_support_fields_keep_rational_identities() {
    support::independent_support_fields_keep_rational_identities();
}
