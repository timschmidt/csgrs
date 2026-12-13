//! Integration entry points for exact spatial affine images and replay.

#[path = "support/affine_curve_images.rs"]
/// Shared constructions and exact affine-image checks.
mod support;

#[test]
/// Exercise native and retained carriers through splitting, reversal and native replay.
fn affine_images_cover_native_and_retained_families() {
    support::affine_images_cover_native_and_retained_families();
}

#[test]
/// Check full-period edge admission, derivative transport and invalid archive diagnostics.
fn affine_images_preserve_periods_derivatives_and_admission() {
    support::affine_images_preserve_periods_derivatives_and_admission();
}
