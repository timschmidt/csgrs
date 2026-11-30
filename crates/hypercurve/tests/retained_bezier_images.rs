//! Register the shared native-image witnesses with the ordinary Cargo test harness.
/// Exact root selection, substitution and traversal expectations.
#[path = "support/retained_bezier_images.rs"]
mod acceptance;

/// Replay both roots of the parabola trim and compare its controls and oriented chart against x².
#[test]
fn selected_quadratic_image_keeps_the_complete_curve_and_original_roots() {
    acceptance::selected_quadratic_image_keeps_the_complete_curve_and_original_roots();
}

/// Evaluate a reversing quartic on its restricted chart against its expanded source parameterization.
#[test]
fn nonmonotone_native_image_preserves_its_entire_parameterized_polynomial() {
    acceptance::nonmonotone_native_image_preserves_its_entire_parameterized_polynomial();
}

/// Require an unsupported image for an unmaterialized cubic root and preserve its source range.
#[test]
fn unavailable_higher_degree_views_do_not_replace_selected_evidence() {
    acceptance::unavailable_higher_degree_views_do_not_replace_selected_evidence();
}

/// Check both orientations of a selected rational cubic against its homogeneous power polynomials.
#[test]
fn selected_weighted_curve_images_preserve_exact_quotients() {
    acceptance::selected_weighted_curve_images_preserve_exact_quotients();
}
