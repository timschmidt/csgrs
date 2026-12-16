//! Similarity transforms of analytic solids, procedural profiles and their boundary charts.

// Rustdoc follows the fixture builder through nested geometry for auto traits.
#![cfg_attr(doc, recursion_limit = "256")]

/// Shared transformed solids, image comparisons, classifications and native archive replay.
#[allow(dead_code)]
#[path = "support/similarity.rs"]
mod similarity;

/// Compare transformed primitive metrics and classifications through archive replay and inversion.
#[test]
fn analytic_primitives_scale_replay_and_invert_exactly() {
    similarity::primitives();
}

/// Check scaled measures of clipped solids and solids containing voids.
#[test]
fn clipped_and_void_certificates_follow_the_same_metric() {
    similarity::clipped_and_voids();
}

/// Carry selected parameters through scaling, edge edits and native reload.
#[test]
fn selected_axial_sources_survive_repeated_scaling_editing_and_replay() {
    similarity::selected_and_repeated();
}

/// Check typed refusals for inadmissible maps and replay the source after refusal.
#[test]
fn unsupported_and_invalid_maps_remain_distinct_and_retryable() {
    similarity::rejection_and_recovery();
}

/// Split and scale periodic seams and check nearby distinct surfaces after transformation.
#[test]
fn periodic_seams_and_tiny_distinct_offsets_remain_exact() {
    similarity::periodic_and_near();
}

/// Check source families and mapped world images of swept and revolved profiles.
#[test]
fn extrusion_and_revolution_profiles_preserve_native_families_and_images() {
    similarity::profile_families();
}
