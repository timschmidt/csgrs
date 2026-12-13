//! Modeling and archive regression cases for sheets with selected algebraic boundary data.

/// Shared fixtures for surface construction, editing and native validation.
#[path = "support/selected_surface_patches.rs"]
mod acceptance;

/// Rebuild a four-edged extrusion sheet whose profile endpoint has only a root selector.
#[test]
fn selected_extrusion_patch_builds_and_replays() {
    acceptance::selected_extrusion_patch_builds_and_replays();
}

/// Rebuild the clipped parallel cap as one planar face and compare its native archive.
#[test]
fn selected_planar_face_builds_and_replays() {
    acceptance::selected_planar_face_builds_and_replays();
}

/// Split the reflected extrusion at a selected cubic root and on an axial edge in both profile orientations.
#[test]
fn selected_patches_reverse_transform_and_split() {
    acceptance::selected_patches_reverse_transform_and_split();
}

/// Check exact area, winding and support-plane incidence of a holed parabolic face in skew frames.
#[test]
fn selected_planar_faces_keep_holes_frames_and_orientation() {
    acceptance::selected_planar_faces_keep_holes_frames_and_orientation();
}

/// Cut the cap boundary at a selected plane contact and reclassify material beside the boundary and in its hole.
#[test]
fn selected_planar_patches_keep_holes_and_contact_edits() {
    acceptance::selected_planar_patches_keep_holes_and_contact_edits();
}

/// Reject zero or doubled correspondence scale and a changed translation, then reload the original sheet.
#[test]
fn selected_patch_archives_reject_wrong_images_and_recover() {
    acceptance::selected_patch_archives_reject_wrong_images_and_recover();
}

/// Check degenerate extrusion errors, zero-work replay refusal and certified retry under both policies.
#[test]
fn selected_patches_keep_failure_certainty_and_budget_contracts() {
    acceptance::selected_patches_keep_failure_certainty_and_budget_contracts();
}
