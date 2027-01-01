//! Integration tests for solid extrusion and replay of retained planar curves.

/// Exact source geometry and acceptance checks used by each registered case.
#[path = "support/parallel_profile_extrusion.rs"]
mod acceptance;

/// Extrude the original offset-bounded cap under strict predicates and validate its adjacent wire contacts and archive.
#[test]
fn original_nonlinear_parallel_cap_extrudes_and_replays() {
    acceptance::original_nonlinear_parallel_cap_extrudes_and_replays();
}

/// Check the oriented source chart, midpoint derivative, inverse and bounds of a planar lift in an oblique frame.
#[test]
fn planar_images_preserve_exact_frame_and_chart() {
    acceptance::planar_images_preserve_exact_frame_and_chart();
}

/// Split a lifted edge and check solid membership and directed edge uses before and after archive validation.
#[test]
fn parallel_cap_classification_and_edge_split() {
    acceptance::parallel_cap_classification_and_edge_split();
}

/// Transport the cap through reflection, shear and translation and repeat the same membership and incidence checks after reload.
#[test]
fn parallel_cap_affine_transform_and_cold_replay() {
    acceptance::parallel_cap_affine_transform_and_cold_replay();
}

/// Cut and reassemble two slabs twice, checking both set differences against the original and reusing empty operands.
#[test]
fn parallel_cap_repeated_slab_booleans() {
    acceptance::parallel_cap_repeated_slab_booleans();
}

/// Recover the coefficient of the nonunit extrusion direction and
/// the reversed profile parameter. Reject an off-profile point.
#[test]
fn parallel_extrusion_point_queries() {
    acceptance::parallel_extrusion_point_queries();
}

/// Exercise the three path extrusion constructors and the planar face constructor in both traversals.
#[test]
fn authored_parallel_paths_share_admission() {
    acceptance::authored_parallel_paths_share_admission();
}

/// Reject a changed interior with both endpoints preserved, a singular frame, forged source charts and a stale selector.
#[test]
fn planar_image_archives_reject_forged_interior_and_frames() {
    acceptance::planar_image_archives_reject_forged_interior_and_frames();
}

/// Check nested archive charges, selected endpoint replay, unsupported queries and recovery under a fresh operation scope.
#[test]
fn planar_image_limits_and_typed_frontiers_recover() {
    acceptance::planar_image_limits_and_typed_frontiers_recover();
}

/// Preserve a hole and a separate material component after extrusion, and reject self-crossing closure segments.
#[test]
fn parallel_caps_keep_holes_and_components() {
    acceptance::parallel_caps_keep_holes_and_components();
}

/// Compare six native planar families with their lifted points and check derivative, bounds, subdivision and archive limits.
#[test]
fn planar_lifts_share_native_source_evaluation() {
    acceptance::planar_lifts_share_native_source_evaluation();
}
