//! Conical-revolution STEP admission and native modeling regressions.

#[allow(dead_code)]
#[path = "support/cone_exchange.rs"]
mod acceptance;

/// Check native-to-source chart maps on planar, cylindrical and toroidal faces in independently varied length and angle units.
#[test]
fn existing_faceted_plane_cylinder_and_torus_sources_retain_exact_maps() {
    acceptance::inputs::existing_surface_maps();
}

/// Follow oblique and axial frustum cuts through both reunion orders, STEP exchange, archive replay and empty-set identities.
#[test]
fn full_size_cone_exchange_preserves_repeated_modeling_and_empty_recovery() {
    acceptance::complete_workflows();
}
/// Require exact export and reimport when a nonterminating apex coordinate forces a finite generator anchor.
#[test]
fn nonterminating_apex_uses_finite_anchor_and_exact_source_parameter_map() {
    acceptance::shifted_apex_and_units();
}
/// Check the two independently authored line revolutions for topology, measures and placement through STEP and archive replay.
#[test]
fn independent_manual_revolutions_import_and_reexport_without_fitting() {
    acceptance::manual_line_inputs();
}
/// Exercise all axis and generator reversals with reordered topology and both metre/millimetre and radian/milliradian units.
#[test]
fn source_branches_axis_reversals_and_declared_units_keep_exact_maps() {
    acceptance::inputs::reversed_generators_axes_units_and_source_maps();
}
/// Validate the three authored pcurve associations, master choices and directed intervals against their explicit cone generator.
#[test]
fn supplied_cone_pcurves_use_generator_parameters_and_keep_source_maps() {
    acceptance::inputs::supplied_pcurve_parameters();
}
/// Distinguish unsupported generators, invalid data, geometric failures and resource refusals and verify a subsequent ordinary exchange.
#[test]
fn invalid_unsupported_and_resource_failures_remain_typed_and_retryable() {
    acceptance::inputs::failures_and_limits();
}
/// Replay rigid and reflected scaled frusta and continue modeling with an exact split whose STEP encoding is refused.
#[test]
fn similarities_reflections_and_unencodable_splits_preserve_the_native_model() {
    acceptance::transformed_frames_and_explicit_encoding_limits();
}
