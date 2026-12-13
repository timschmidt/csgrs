//! STEP refusal for extrusions with algebraically selected boundary points.

/// STEP export and native replay assertions for the selected solid.
#[path = "support/selected_profiles.rs"]
mod acceptance;
/// Native construction and archive helpers reused by this exchange fixture.
#[path = "../../hyperbrep/tests/support/selected_profile_source.rs"]
mod source;

/// Require an attributed refusal on the native extrusion and its validated replay.
#[test]
fn selected_profile_step_vertices_remain_explicitly_unencodable() {
    acceptance::selected_profile_step_vertices_remain_explicitly_unencodable(
        source::profile,
        source::replay,
    );
}
