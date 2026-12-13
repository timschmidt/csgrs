//! Exercise ellipsoidal Mercator with represented scalar fixtures.

/// Positive scalar representatives shared with the fuzz and replay inputs.
#[path = "../../hyperreal/tests/support/representations.rs"]
mod scalar_cases;

/// Verify the shared projection equations and downstream frame conversions.
#[path = "../dev/ellipsoidal_mercator.rs"]
mod workflow;

/// Exercise each ordered pair of the 22 scale/latitude recipes at zero height on an oblate ellipsoid.
#[test]
fn all_484_scale_latitude_representation_pairs_complete_the_projection_workflow() {
    for first in 0..22 {
        for second in 0..22 {
            let report = workflow::exercise([first, second, 128, 2, 0, 0]);
            assert!(report.is_ok(), "recipe pair {first}/{second}: {report:?}");
        }
    }
}
