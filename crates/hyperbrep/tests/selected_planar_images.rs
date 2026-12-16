//! Spatial use of selected planar points, analytic parallels and qualified approximations.

/// Shared fixtures and assertions for the planar-image integration target.
#[path = "support/selected_planar_images.rs"]
mod acceptance;

/// Retain the certified parallel approximation receipt through trim, reversal and native decoding.
#[test]
fn parallel_fidelity_survives_spatial_restriction_and_native_replay() {
    acceptance::parallel_fidelity_survives_spatial_restriction_and_native_replay();
}

/// Verify selected coordinates and source identity in a nonorthogonal spatial frame.
#[test]
fn selected_planar_points_keep_frame_and_source_correlation() {
    acceptance::selected_planar_points_keep_frame_and_source_correlation();
}

/// Replay attached and detached point sources before and after a reflecting affine map.
#[test]
fn selected_planar_points_replay_sources_and_affine_transforms() {
    acceptance::selected_planar_points_replay_sources_and_affine_transforms();
}

/// Split a parallel edge twice at selected roots, checking cap topology across both replays.
#[test]
fn selected_parallel_edge_splits_replay_the_whole_cap() {
    acceptance::selected_parallel_edge_splits_replay_the_whole_cap();
}

/// Recombine two end slabs and a middle slab twice, checking material and empty-set identities.
#[test]
fn selected_parallel_splits_continue_through_boolean_sets() {
    acceptance::selected_parallel_splits_continue_through_boolean_sets();
}

/// Resolve opposite sides of the cap at a separation of 10⁻¹² before and after transformation.
#[test]
fn selected_parallel_splits_transform_and_preserve_near_separation() {
    acceptance::selected_parallel_splits_transform_and_preserve_near_separation();
}

/// Reject six altered archives and replay the original after each failed attempt.
#[test]
fn selected_planar_archives_reject_forged_sources_and_recover() {
    acceptance::selected_planar_archives_reject_forged_sources_and_recover();
}

/// Exercise denied work, both outer predicate policies and a fresh strict retry.
#[test]
fn selected_planar_policies_and_work_exhaustion_recover() {
    acceptance::selected_planar_policies_and_work_exhaustion_recover();
}

/// Distinguish an interior rational pole from the finite ends of the archived curve.
#[test]
fn selected_planar_poles_remain_typed_failures() {
    acceptance::selected_planar_poles_remain_typed_failures();
}
