//! Archive and transform a B-rep edge made from a selected planar fiber.

#[path = "support/selected_fiber_images.rs"]
mod support;

/// Exercise three affine forms through validated reload and spatial translation.
#[test]
fn mixed_fiber_charts_survive_brep_archives_and_transforms() {
    support::mixed_fiber_charts_survive_brep_archives_and_transforms();
}
