//! Native integration tests for extrusion and reuse of algebraically trimmed profiles.

/// Boolean, topology, membership and archive expectations for the selected profiles.
#[path = "support/selected_profiles.rs"]
mod acceptance;

/// Require certified extrusion of each selected Boolean region after reversal or affine
/// placement.
#[test]
fn selected_boolean_profiles_extrude_and_replay() {
    acceptance::selected_boolean_profiles_extrude_and_replay();
}

/// Compare path and region extrusion with selected trims, including a planar sheet replay.
#[test]
fn selected_profile_paths_share_native_image_admission() {
    acceptance::selected_profile_paths_share_native_image_admission();
}

/// Continue subdivided profiles through two slab cuts and reassembly, checking both set
/// differences.
#[test]
fn selected_profile_edits_and_slab_booleans_preserve_exact_material() {
    acceptance::selected_profile_edits_and_slab_booleans_preserve_exact_material();
}

/// Preserve a rectangular hole and a disconnected copy through extrusion and replay.
#[test]
fn selected_profiles_keep_holes_and_disconnected_components() {
    acceptance::selected_profiles_keep_holes_and_disconnected_components();
}

/// Check resource retry, a reflected shear and rejection of a damaged rational control.
#[test]
fn selected_profiles_transport_exactly_and_reject_damaged_archives() {
    acceptance::selected_profiles_transport_exactly_and_reject_damaged_archives();
}

/// Distinguish a narrow gap, exact side contact and a narrow overlap on only the middle slab.
#[test]
fn partial_height_profile_contacts_keep_boundary_and_overlap_distinct() {
    acceptance::partial_height_profile_contacts_keep_boundary_and_overlap_distinct();
}
