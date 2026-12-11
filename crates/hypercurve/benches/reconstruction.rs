//! Time straight finite imports and tolerance-based open and closed reconstruction.
//! Samples are prepared before timing. Pass `--test` for one iteration per row.

use std::hint::black_box;
use std::time::Instant;

use hypercurve::{
    Contour2, CurveResult, CurveString2, Point2, PolylineReconstructionOptions, Real,
};

/// Convert a finite binary64 fixture coordinate to its exact binary value.
fn r(value: f64) -> Real {
    Real::try_from(value).unwrap()
}

/// Build a native sample from two binary64 coordinates.
fn p(x: f64, y: f64) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Generate an open run on the x-axis with unit spacing.
fn line_samples(count: usize) -> Vec<Point2> {
    (0..count).map(|index| p(index as f64, 0.0)).collect()
}

/// Sample the lower unit semicircle centered at (1, 0), including both ends for count ≥ 2.
fn semicircle_samples(count: usize) -> Vec<Point2> {
    (0..count)
        .map(|index| {
            let t = std::f64::consts::PI * index as f64 / (count - 1) as f64;
            p(
                1.0 + (std::f64::consts::PI + t).cos(),
                (std::f64::consts::PI + t).sin(),
            )
        })
        .collect()
}

/// Sample four counterclockwise unit-radius corners, omitting their terminal angles before the next straight connection.
fn rounded_rectangle_samples(samples_per_corner: usize) -> Vec<Point2> {
    let mut points = Vec::with_capacity(samples_per_corner * 4);
    let corners = [(4.0, 1.0), (4.0, 3.0), (1.0, 3.0), (1.0, 1.0)];
    let starts = [
        -std::f64::consts::FRAC_PI_2,
        0.0,
        std::f64::consts::FRAC_PI_2,
        std::f64::consts::PI,
    ];

    for (corner, start) in corners.into_iter().zip(starts) {
        for sample in 0..samples_per_corner {
            let t = start + std::f64::consts::FRAC_PI_2 * sample as f64 / samples_per_corner as f64;
            points.push(p(corner.0 + t.cos(), corner.1 + t.sin()));
        }
    }
    points
}

/// Build raw binary64 coordinates for direct line-string import.
fn finite_line_samples(count: usize) -> Vec<[f64; 2]> {
    (0..count).map(|index| [index as f64, 0.0]).collect()
}

/// Sample a full unit circle as distinct vertices of a straight-edged ring.
fn finite_ring_samples(count: usize) -> Vec<[f64; 2]> {
    (0..count)
        .map(|index| {
            let angle = std::f64::consts::TAU * index as f64 / count as f64;
            [angle.cos(), angle.sin()]
        })
        .collect()
}

/// Fit each open input repeatedly and accumulate the number of returned native segments.
fn bench_open_reconstruction(name: &str, points: &[Point2], iterations: u32) -> CurveResult<()> {
    let options = PolylineReconstructionOptions {
        min_arc_points: 3,
        distance_tolerance: 1e-8,
        ..PolylineReconstructionOptions::default()
    };
    let started = Instant::now();
    let mut total_segments = 0_usize;

    for _ in 0..iterations {
        let curve = CurveString2::reconstruct_from_polyline(points, options)?;
        total_segments += black_box(curve.len());
    }

    let elapsed = started.elapsed();
    println!(
        "{name}: {iterations} iterations in {elapsed:?} ({:?}/iter), total segments={total_segments}",
        elapsed / iterations
    );
    Ok(())
}

/// Close and fit each rounded-rectangle sample walk, propagating any construction error.
fn bench_closed_reconstruction(name: &str, points: &[Point2], iterations: u32) -> CurveResult<()> {
    let options = PolylineReconstructionOptions {
        min_arc_points: 3,
        distance_tolerance: 1e-8,
        ..PolylineReconstructionOptions::default()
    };
    let started = Instant::now();
    let mut total_segments = 0_usize;

    for _ in 0..iterations {
        let contour = Contour2::reconstruct_from_closed_polyline(points, options)?;
        total_segments += black_box(contour.len());
    }

    let elapsed = started.elapsed();
    println!(
        "{name}: {iterations} iterations in {elapsed:?} ({:?}/iter), total segments={total_segments}",
        elapsed / iterations
    );
    Ok(())
}

/// Run two direct import and three reconstruction workloads, timing full construction at each iteration.
fn main() -> CurveResult<()> {
    let iterations = if std::env::args_os().any(|arg| arg == "--test") {
        1
    } else {
        10_000
    };
    let import_points = finite_line_samples(256);
    let started = Instant::now();
    let mut total_import_segments = 0_usize;
    for _ in 0..iterations {
        let curve = CurveString2::from_finite_line_string(&import_points)?;
        total_import_segments += black_box(curve.len());
    }
    let elapsed = started.elapsed();
    println!(
        "finite_line_string_256: {iterations} iterations in {elapsed:?} ({:?}/iter), total segments={total_import_segments}",
        elapsed / iterations
    );
    let ring_points = finite_ring_samples(384);
    let started = Instant::now();
    let mut total_ring_segments = 0_usize;
    for _ in 0..iterations {
        let contour = Contour2::from_finite_ring(&ring_points)?;
        total_ring_segments += black_box(contour.len());
    }
    let elapsed = started.elapsed();
    println!(
        "finite_ring_384: {iterations} iterations in {elapsed:?} ({:?}/iter), total segments={total_ring_segments}",
        elapsed / iterations
    );
    bench_open_reconstruction("reconstruct_collinear_256", &line_samples(256), iterations)?;
    bench_open_reconstruction(
        "reconstruct_semicircle_129",
        &semicircle_samples(129),
        iterations,
    )?;
    bench_closed_reconstruction(
        "reconstruct_rounded_rectangle_128",
        &rounded_rectangle_samples(32),
        iterations,
    )?;
    Ok(())
}
