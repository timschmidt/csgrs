//! Selected meridian and rotation tests for open sheets and closed edges.

/// Source profiles, independent expectations and archive checks.
#[path = "support/selected_revolution.rs"]
mod cases;

/// Send the selected orbit to an independent native archive reader.
#[cfg(not(target_arch = "wasm32"))]
#[path = "support/model_replay.rs"]
mod model_replay;

/// Recover shifted and reversed chart visits on an oblique orbit, including after an affine shear.
#[test]
fn rotation_inverse_checks_the_orbit_and_the_signed_chart() {
    cases::rotation_inverse_checks_the_orbit_and_the_signed_chart();
}

/// Check quarter-turn endpoint images with a selected upper meridian parameter.
#[test]
fn selected_meridian_patch_retains_latitudes_and_replays() {
    cases::selected_meridian_patch_retains_latitudes_and_replays();
}

/// Contrast exact coordinate comparisons with the derivative limits of a selected orbit.
#[test]
fn selected_rotation_retains_points_and_angular_charts() {
    cases::selected_rotation_retains_points_and_angular_charts();
}

/// Replay both traversal directions and split the reflected meridian and latitude.
#[test]
fn selected_revolution_supports_reversal_reflection_and_subdivision() {
    cases::selected_revolution_supports_reversal_reflection_and_subdivision();
}

/// Reject an interior crossing, a zero axis, invalid sweeps and a collapsed orbit.
#[test]
fn selected_revolution_rejects_axis_contacts_and_invalid_domains() {
    cases::selected_revolution_rejects_axis_contacts_and_invalid_domains();
}

/// Reject invalid orbit or parameter maps, then replay the unchanged sheet.
#[test]
fn selected_revolution_archives_reject_wrong_images_and_recover() {
    cases::selected_revolution_archives_reject_wrong_images_and_recover();
}

/// Test record and work limits, certified retries and refusal of anisotropic scaling.
#[test]
fn selected_revolution_preserves_certainty_and_budget_recovery() {
    cases::selected_revolution_preserves_certainty_and_budget_recovery();
}

/// Split a complete retained orbit at π and verify reflected endpoint incidence.
#[test]
fn retained_rotation_closed_edges_split_and_replay() {
    #[cfg(not(target_arch = "wasm32"))]
    model_replay::in_both(
        "retained_rotation_closed_edges_split_and_replay",
        "HYPERBREP_ROTATION_SEAM_REPLAY",
        cases::selected_orbit_archive,
        cases::verify_selected_orbit,
    );
    #[cfg(target_arch = "wasm32")]
    cases::verify_selected_orbit(&cases::selected_orbit_archive());
}

/// Check an oblique quarter turn, an exact tangency and a positive 10⁻¹² radius.
#[test]
fn selected_revolution_oblique_axes_tangencies_and_exact_gaps() {
    cases::selected_revolution_oblique_axes_tangencies_and_exact_gaps();
}
