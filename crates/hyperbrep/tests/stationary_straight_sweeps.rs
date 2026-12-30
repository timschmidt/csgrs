//! Straight-sweep acceptance for paths with isolated stationary parameters.

/// Exact path, region and tessellation witnesses for stationary sweeps.
#[path = "support/stationary_straight_sweeps.rs"]
mod acceptance;
#[cfg(not(target_arch = "wasm32"))]
#[path = "support/model_replay.rs"]
mod model_replay;

/// Check closed triangle incidence, Euler characteristic, volume and authored chordal sampling on prism faces.
#[test]
#[cfg(feature = "tessellation")]
fn stationary_straight_images_have_exact_planar_triangulations() {
    acceptance::stationary_straight_images_have_exact_planar_triangulations();
}
#[cfg(not(target_arch = "wasm32"))]
use acceptance::{q, shifted_cubic, square};
#[cfg(not(target_arch = "wasm32"))]
use hyperbrep::*;

/// Compare linear through quintic progress laws with an independent cuboid and check edge parameter transport.
#[test]
fn stationary_straight_images_construct_the_same_exact_prism() {
    acceptance::stationary_straight_images_construct_the_same_exact_prism();
}

/// Cut the swept prism twice, reload the intermediate solids and recover the original sets by union.
#[test]
fn stationary_straight_images_continue_through_cuts_replay_and_reunion() {
    acceptance::stationary_straight_images_continue_through_cuts_replay_and_reunion();
}

/// Reject backtracking, zero net progress and a lateral path with
/// zero initial height speed. The same lateral excursion with strictly
/// positive height speed sweeps a translated square at every level.
#[test]
fn stationary_straight_images_reject_backtracking_and_lateral_stops() {
    acceptance::stationary_straight_images_reject_backtracking_and_lateral_stops();
}

/// Classify an exact lattice of points against oblique sweeps under degree elevation, weighting and reversed traversal.
#[test]
fn stationary_straight_images_preserve_elevation_weights_oblique_frames_and_reversal() {
    acceptance::stationary_straight_images_preserve_elevation_weights_oblique_frames_and_reversal();
}

/// Check a holed section, a width of 2⁻⁸⁰ and a native replay with algebraic height.
#[test]
fn stationary_straight_images_keep_holes_and_tiny_material() {
    acceptance::stationary_straight_images_keep_holes_and_tiny_material();
}

/// Reject a replacement pcurve that keeps both endpoints but changes its interior image or traversal.
#[test]
fn stationary_plane_correspondence_rejects_changed_whole_image_and_backtracking() {
    acceptance::stationary_plane_correspondence_rejects_changed_whole_image_and_backtracking();
}

/// Check reflected prism geometry after reload and compare constructions made through the fixed-frame entry point.
#[test]
fn stationary_straight_images_continue_through_reflection_and_fixed_frame_entry() {
    acceptance::stationary_straight_images_continue_through_reflection_and_fixed_frame_entry();
}

/// Require the native receiver to validate the archive, compare to a unit cube and perform a further slab cut.
#[test]
#[cfg(not(target_arch = "wasm32"))]
fn stationary_straight_archive_replays_in_a_fresh_process() {
    model_replay::in_both(
        "stationary_straight_archive_replays_in_a_fresh_process",
        "CSGRS_R21_ARCHIVE_CHILD",
        || {
            let swept =
                builder::sweep_curve(&square(), Vector3::x(), Vector3::y(), shifted_cubic())
                    .unwrap();
            swept.model().to_json().unwrap()
        },
        |json| {
            let model = RawModel::from_json(json, &ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            assert_eq!(model.to_json().unwrap(), json);
            let replayed = BodySet::from_solid(model.solids().next().unwrap());
            let canonical =
                builder::cuboid(Point3::origin(), Point3::new(1.into(), 1.into(), 1.into()))
                    .unwrap();
            assert!(
                boolean::symmetric_difference(&replayed, &canonical)
                    .unwrap()
                    .is_empty()
            );
            let slab = builder::cuboid(
                Point3::new((-1).into(), (-1).into(), q(1, 4)),
                Point3::new(2.into(), 2.into(), q(3, 4)),
            )
            .unwrap();
            let cut = boolean::difference(&replayed, &slab)
                .expect("fresh replay accepts another cap cut");
            assert_eq!(cut.len(), 2);
        },
    );
}
