//! Integration entry points for clamped spline trims, swept walls and repeated modeling.

/// Shared independent prism recipes and their exact acceptance checks.
#[path = "support/spline_exchange.rs"]
mod acceptance;

/// Run slab composition on retained quadratic profiles with holes and multiple components.
#[test]
fn retained_spline_profiles_complete_step_replay_and_repeated_cuts() {
    acceptance::retained_spline_profiles_complete_step_replay_and_repeated_cuts();
}

/// Run the independent prism variants with exact directed parameters and physical units.
#[test]
fn independent_splines_retain_charts_weights_trims_units_and_modeling() {
    acceptance::independent_splines_retain_charts_weights_trims_units_and_modeling();
}

/// Run malformed spline and cumulative knot allowance cases with a subsequent valid import.
#[test]
fn invalid_spline_records_and_exhausted_limits_never_publish_a_body() {
    acceptance::invalid_spline_records_and_exhausted_limits_never_publish_a_body();
}

/// Exercise swept-wall incidence, nonunique preimages and alternate pcurve validation.
#[test]
fn spline_whole_images_ambiguous_trims_and_supplied_pcurves_are_checked() {
    acceptance::spline_whole_images_ambiguous_trims_and_supplied_pcurves_are_checked();
}

/// Exercise exact output units, byte and topology limits and finite-decimal refusal.
#[test]
fn spline_write_limits_units_and_exact_numeric_failures_are_explicit() {
    acceptance::spline_write_limits_units_and_exact_numeric_failures_are_explicit();
}
