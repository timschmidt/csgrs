//! Archive admission and exact replay of a chord with a selected polynomial-fiber endpoint.

/// Fixture and graph mutations for the archive boundary.
#[path = "support/polynomial_points.rs"]
mod support;

/// Check the selected root and both degree axes, then replay after each rejected archive.
#[test]
fn polynomial_point_archive_admission_and_replay() {
    support::polynomial_point_archive_admission_and_replay();
}
