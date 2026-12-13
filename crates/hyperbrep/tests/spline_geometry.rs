//! Integration checks for native spline views and their surface parameter charts.

#[path = "support/spline_geometry.rs"]
mod acceptance;

/// Inspect both spline families, reverse the homogeneous weights, and retain the selected
/// start of a trimmed chart.
#[test]
fn spline_views_retain_weights_knots_and_reversed_subcurve_charts() {
    acceptance::spline_views_retain_weights_knots_and_reversed_subcurve_charts();
}

/// Check both pcurve endpoint lifts on an oblique plane frame and reject a bowed spline
/// with coplanar endpoints.
#[test]
fn planar_pcurves_prove_whole_image_and_retain_parameter_correspondence() {
    acceptance::planar_pcurves_prove_whole_image_and_retain_parameter_correspondence();
}

/// Recover a rational midspan point and its signed extrusion coefficient for axial and
/// oblique directions.
#[test]
fn extrusion_location_preserves_oblique_nonunit_direction_and_source_parameters() {
    acceptance::extrusion_location_preserves_oblique_nonunit_direction_and_source_parameters();
}

/// Preserve the two preimages of a retraced endpoint and distinguish a miss from
/// unsupported generator geometry.
#[test]
fn extrusion_location_keeps_ambiguity_and_rejects_nontransverse_or_nonplanar_charts() {
    acceptance::extrusion_location_keeps_ambiguity_and_rejects_nontransverse_or_nonplanar_charts();
}
