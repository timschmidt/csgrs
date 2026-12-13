//! STEP export and native replay of a solid revolved from a clipped parallel curve.

/// Exercise the writer through the public model and exchange APIs.
#[path = "support/procedural_revolution.rs"]
mod cases;
/// Reuse the native clipped profile so the STEP test sees the same selected trims.
#[allow(dead_code)]
#[path = "../../hyperbrep/tests/support/selected_procedural_profiles.rs"]
mod source;

/// Require a face-attributed export refusal and query the reloaded solid on both sides of its axis.
#[test]
fn procedural_revolution_step_rejection_preserves_native_solid() {
    cases::procedural_revolution_step_rejection_preserves_native_solid(
        &source::clipped_parallel_cap(),
    );
}
