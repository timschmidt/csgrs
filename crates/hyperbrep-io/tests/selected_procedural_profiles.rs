//! STEP refusal for extrusion of a clipped normal-parallel profile.

#[allow(dead_code)]
/// Native construction and archive helpers reused by this exchange fixture.
#[path = "../../hyperbrep/tests/support/selected_procedural_profiles.rs"]
mod profile;

/// STEP export diagnostics and native replay assertions.
#[path = "support/selected_procedural_profiles.rs"]
mod acceptance;

/// Locate the unsupported planar-image edge and check interior membership after native replay.
#[test]
fn selected_procedural_profiles_fail_step_with_attribution_and_native_recovery() {
    acceptance::selected_procedural_profiles_fail_step_with_attribution_and_native_recovery(
        &profile::clipped_parallel_cap(),
    );
}
