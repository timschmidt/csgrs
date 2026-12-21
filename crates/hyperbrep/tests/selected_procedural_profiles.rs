//! Native integration tests for clipped procedural profile extrusion and archive replay.

/// Fixtures shared with the procedural-profile acceptance runners.
#[path = "support/selected_procedural_profiles.rs"]
mod acceptance;

/// Replay the sheared translation in an independent process on native targets.
#[cfg(not(target_arch = "wasm32"))]
#[path = "support/model_replay.rs"]
mod model_replay;

/// Compare the lifted and projected endpoint domains, split at one half, and evaluate the extrusion.
#[test]
fn selected_profile_domains_retain_endpoints_and_projection() {
    acceptance::selected_profile_domains_retain_endpoints_and_projection();
}

/// Check the negated selected domain, double reversal, projection and archived affine vertex images.
#[test]
fn selected_profile_domains_reverse_transform_and_replay() {
    acceptance::selected_profile_domains_reverse_transform_and_replay();
}

/// Extrude one clipped cap and check interior, exterior and boundary points before and after reload.
#[test]
fn full_clipped_parallel_cap_constructs_and_replays() {
    acceptance::full_clipped_parallel_cap_constructs_and_replays();
}

/// Transport both endpoints of every clipped boundary in both directions, including four point-ordered chord traversals.
#[test]
fn selected_chord_charts_keep_original_boundary() {
    acceptance::selected_chord_charts_keep_original_boundary();
}

/// Split and reverse a translation from a selected origin, then reload and transform its retained definition.
#[test]
fn selected_origin_lines_retain_source_and_replay() {
    #[cfg(not(target_arch = "wasm32"))]
    model_replay::in_both(
        "selected_origin_lines_retain_source_and_replay",
        "HYPERBREP_TRANSLATION_REPLAY",
        acceptance::selected_origin_lines_retain_source_and_replay,
        acceptance::verify_translation_inverse,
    );
    #[cfg(target_arch = "wasm32")]
    acceptance::verify_translation_inverse(
        &acceptance::selected_origin_lines_retain_source_and_replay(),
    );
}

/// Split an axial edge at one half and a profile edge at a plane contact. Check both uses and replay each result.
#[test]
fn selected_profile_solids_split_both_edge_directions() {
    acceptance::selected_profile_solids_split_both_edge_directions();
}

/// Apply an orientation-reversing affine map and classify the transformed cap witnesses before and after reload.
#[test]
fn selected_profile_solids_reflect_and_replay() {
    acceptance::selected_profile_solids_reflect_and_replay();
}

/// Cut and rejoin the same slab twice, replay the pieces, and check mutual differences and empty operands.
#[test]
fn selected_profile_solids_continue_slab_booleans() {
    acceptance::selected_profile_solids_continue_slab_booleans();
}

/// Reject corrupted correspondence, geometry and selection records, check resource limits and readmit the valid archive.
#[test]
fn selected_profile_archives_reject_forged_proofs_and_recover() {
    acceptance::selected_profile_archives_reject_forged_proofs_and_recover();
}

/// Extrude a perforated cap and a distant component in both loop orientations and classify points around the hole.
#[test]
fn selected_profiles_keep_holes_components_and_reversal() {
    acceptance::selected_profiles_keep_holes_components_and_reversal();
}

/// Exhaust a zero-work validation budget and replay the valid cap with certified receipts under both policies.
#[test]
fn selected_profiles_preserve_certainty_and_budget_recovery() {
    acceptance::selected_profiles_preserve_certainty_and_budget_recovery();
}
