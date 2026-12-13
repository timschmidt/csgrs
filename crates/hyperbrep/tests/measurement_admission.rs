//! Integration tests for prism admission when exact metrics are unavailable.

#[path = "support/measurement_admission.rs"]
mod acceptance;

/// Exercise complete plane incidence and endpoint multiplicity for degree three and five.
#[test]
fn planar_spline_incidence_does_not_require_low_degree_root_solving() {
    acceptance::planar_spline_incidence_does_not_require_low_degree_root_solving();
}

/// Check the same spline prism through construction, edge subdivision and native reload.
#[test]
fn rational_prism_validity_does_not_require_a_closed_form_measurement() {
    acceptance::rational_prism_validity_does_not_require_a_closed_form_measurement();
}

/// Check material and holes after an orientation-reversing affine map.
#[test]
fn holes_components_and_affine_images_keep_optional_measurements() {
    acceptance::holes_components_and_affine_images_keep_optional_measurements();
}

/// Verify Boolean identities and reconstruction of a cut prism with unavailable volume.
#[test]
fn measurement_absence_survives_empty_identities_and_repeated_slab_cuts() {
    acceptance::measurement_absence_survives_empty_identities_and_repeated_slab_cuts();
}

/// Require validation to detect inward orientation and damaged incidence during import.
#[test]
fn inward_and_damaged_archives_remain_invalid_without_volume() {
    acceptance::inward_and_damaged_archives_remain_invalid_without_volume();
}
