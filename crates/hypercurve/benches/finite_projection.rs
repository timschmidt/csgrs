//! Counts projected points and boundary spans under strict predicates and reports elapsed time.
/// Supplies the predicate scope shared with the integration fixtures.
#[path = "../tests/support/mod.rs"]
mod support;
use std::hint::black_box;
use std::time::Instant;

use hypercurve::{
    CubicBezier2, Curve2, CurvePath2, CurveRegion2, FiniteProjectionOptions, LineSeg2, Point2,
    PredicatePolicy, RationalBezier2, Real,
};

/// Builds the integer coordinates used by both workloads.
fn point(x: i32, y: i32) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// A weighted quartic stroke whose alternating controls require subdivision for display.
fn rational_path() -> CurvePath2 {
    CurvePath2::try_new(vec![
        Curve2::try_from(
            RationalBezier2::try_new(
                vec![
                    point(0, 0),
                    point(1, 3),
                    point(2, -3),
                    point(3, 3),
                    point(4, 0),
                ],
                vec![
                    Real::one(),
                    Real::from(2),
                    Real::from(3),
                    Real::from(2),
                    Real::one(),
                ],
            )
            .unwrap(),
        )
        .unwrap(),
    ])
    .unwrap()
}

/// An even-odd region bounded by three lines and an outward-bowing cubic.
fn cubic_region() -> CurveRegion2 {
    let path = CurvePath2::try_new(vec![
        Curve2::try_from(LineSeg2::try_new(point(0, 0), point(4, 0)).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(point(4, 0), point(4, 4)).unwrap()).unwrap(),
        Curve2::try_from(CubicBezier2::new(
            point(4, 4),
            point(3, 6),
            point(1, 6),
            point(0, 4),
        ))
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(point(0, 4), point(0, 0)).unwrap()).unwrap(),
    ])
    .unwrap();
    CurveRegion2::try_from_boundary_paths(&[path], hypercurve::FillRule::EvenOdd).unwrap()
}

/// Reports elapsed time per iteration and a wrapping count of returned elements.
/// Zero iterations skip the workload and produce no timing sample.
fn measure(name: &str, iterations: u32, mut workload: impl FnMut() -> usize) {
    if iterations == 0 {
        println!("{name}: skipped (0 iterations)");
        return;
    }
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..iterations {
        checksum = checksum.wrapping_add(black_box(workload()));
    }
    let elapsed = started.elapsed();
    println!(
        "{name}: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / iterations
    );
}

/// Runs the four projections with saturating iteration multipliers and a 0.001 display tolerance.
fn main() {
    let iterations: u32 = std::env::var("HYPERCURVE_PROJECTION_BENCH_ITERATIONS")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(200);
    let options = FiniteProjectionOptions::try_new(1.0e-3).unwrap();
    let rational = rational_path();
    let region = cubic_region();
    let policy = PredicatePolicy::STRICT;

    measure("curve_path_rational_projection", iterations, || {
        crate::support::under(&policy, || rational.project_to_finite_polyline(&options))
            .unwrap()
            .into_value()
            .points()
            .len()
    });
    measure(
        "curve_region_exact_profile_projection",
        iterations.saturating_mul(5),
        || {
            let profiles = crate::support::under(&policy, || {
                region.project_to_finite_profiles_exact(&options)
            })
            .unwrap()
            .into_value();
            profiles
                .iter()
                .map(|profile| profile.material().points().len())
                .sum()
        },
    );
    measure(
        "curve_region_boundary_paths",
        iterations.saturating_mul(5_000),
        || {
            let paths = crate::support::under(&policy, || region.boundary_paths())
                .unwrap()
                .into_value();
            paths.iter().map(|path| path.curves().len()).sum()
        },
    );
    measure(
        "curve_region_curve_path_projection",
        iterations.saturating_mul(5_000),
        || {
            let paths = crate::support::under(&policy, || region.project_to_finite_curve_paths())
                .unwrap()
                .into_value();
            paths.iter().map(|path| path.curves().len()).sum()
        },
    );
}
