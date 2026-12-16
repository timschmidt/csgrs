//! Full-turn solid checks for native and selected procedural profiles.

/// Source profiles, independent expectations and archive checks.
#[path = "support/procedural_revolution.rs"]
mod cases;

/// Locate the crest of the unit parallel and verify that the axis stays outside.
#[test]
fn full_parallel_cap_revolves_and_replays() {
    cases::full_parallel_cap_revolves_and_replays();
}

/// Check both radial limits of the clipped cap and retain non-scalar vertices.
#[test]
fn selected_parallel_cap_revolves_and_replays() {
    cases::selected_parallel_cap_revolves_and_replays();
}

/// Classify both sides of narrow radial gaps after reversing and reflecting the profile.
#[test]
fn procedural_revolution_reflection_reversal_and_exact_gaps() {
    cases::procedural_revolution_reflection_reversal_and_exact_gaps();
}

/// Split a latitude and then a selected meridian, preserving both adjacent uses.
#[test]
fn procedural_revolution_subdivision_keeps_shared_incidence() {
    cases::procedural_revolution_subdivision_keeps_shared_incidence();
}

/// Check one rectangular and one selected inward shell before and after reload.
#[test]
fn procedural_revolution_retains_native_and_selected_cavities() {
    cases::procedural_revolution_retains_native_and_selected_cavities();
}

/// Reject axis contact, exterior or crossing cavities and nested voids.
#[test]
fn procedural_revolution_rejects_invalid_profiles_and_cavities() {
    cases::procedural_revolution_rejects_invalid_profiles_and_cavities();
}

/// Retry strict replay after exhaustion and after four independent archive edits.
#[test]
fn procedural_revolution_certainty_budget_and_archive_recovery() {
    cases::procedural_revolution_certainty_budget_and_archive_recovery();
}

/// Recover both holed components and exercise the empty solid as a later operand.
#[test]
fn procedural_revolution_consumes_regions_holes_components_and_empty() {
    cases::procedural_revolution_consumes_regions_holes_components_and_empty();
}

/// Verify native edge families and the 24π volume of a cylindrical annulus.
#[test]
fn unified_revolution_preserves_native_images_and_exact_volume() {
    cases::unified_revolution_preserves_native_images_and_exact_volume();
}
