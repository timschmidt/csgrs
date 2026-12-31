//! Competitive runtime-shaped benchmarks.
//!
//! These rows intentionally separate Hypertri's exact pre-lifted API from its
//! `f64` boundary adapter. Earcutr and Delaunator consume ordinary floating
//! inputs and are comparison engines, not correctness oracles for general
//! `Real` coordinates.

use criterion::{BenchmarkId, Criterion, Throughput};
use delaunator::Point;
use hypertri::{Point2, PredicatePolicy, Real, TriangulationContext};
use std::hint::black_box;
use std::time::Duration;

/// Refresh the benchmark catalog after both comparison groups finish.
#[path = "support/benchmark_report.rs"]
mod benchmark_report;

/// Check the receipt in every measured Hypertri call.
#[path = "../tests/support/certified.rs"]
mod certified;
use certified::certified;

/// Permit terminal decisions so the receipt assertion detects a new fallback.
const APPROX: TriangulationContext = TriangulationContext::new(PredicatePolicy::APPROXIMATE_512);

/// Lift each finite binary64 coordinate to its exact dyadic value before timing.
fn lift(points: &[[f64; 2]]) -> Vec<Point2> {
    points
        .iter()
        .map(|point| {
            Point2::new(
                Real::try_from(point[0]).expect("finite x"),
                Real::try_from(point[1]).expect("finite y"),
            )
        })
        .collect()
}

/// Generate equally spaced angles at radius 1000 and store the host trigonometric results as binary64 sites.
fn regular_polygon(count: usize) -> Vec<[f64; 2]> {
    (0..count)
        .map(|index| {
            let angle = std::f64::consts::TAU * index as f64 / count as f64;
            [1000.0 * angle.cos(), 1000.0 * angle.sin()]
        })
        .collect()
}

/// Perturb integer grid positions deterministically for the 64- and 400-site insertion fixtures.
fn scattered_points(count: usize) -> Vec<[f64; 2]> {
    let width = (count as f64).sqrt().ceil() as usize;
    (0..count)
        .map(|index| {
            [
                ((index % width) * 100 + (index * 17) % 31) as f64,
                ((index / width) * 100 + (index * 29) % 37) as f64,
            ]
        })
        .collect()
}

/// Time pre-lifted and adapter-based Hypertri calls and flat-coordinate Earcutr calls on the same polygons.
fn bench_earcut_competitors(c: &mut Criterion) {
    let mut group = c.benchmark_group("competitive/earcut");
    group
        .sample_size(20)
        .warm_up_time(Duration::from_millis(250))
        .measurement_time(Duration::from_secs(1));

    for count in [32, 128] {
        let points = regular_polygon(count);
        let exact = lift(&points);
        let flat = points.iter().flat_map(|point| *point).collect::<Vec<_>>();
        group.throughput(Throughput::Elements(count as u64));
        group.bench_with_input(
            BenchmarkId::new("hypertri_exact_prelifted", count),
            &count,
            |b, _| b.iter(|| certified(hypertri::earcut(&APPROX, black_box(&exact), &[]).unwrap())),
        );
        group.bench_with_input(
            BenchmarkId::new("hypertri_f64_boundary", count),
            &count,
            |b, _| {
                b.iter(|| {
                    certified(hypertri::f64::earcut(&APPROX, black_box(&points), &[]).unwrap())
                })
            },
        );
        group.bench_with_input(BenchmarkId::new("earcutr_f64", count), &count, |b, _| {
            b.iter(|| earcutr::earcut(black_box(&flat), &[], 2).unwrap())
        });
    }
    group.finish();
}

/// Time ordinary and spatial insertion, the binary64 adapter and Delaunator on each prepared point set.
fn bench_delaunay_competitors(c: &mut Criterion) {
    let mut group = c.benchmark_group("competitive/delaunay");
    group
        .sample_size(10)
        .warm_up_time(Duration::from_millis(250))
        .measurement_time(Duration::from_secs(1));

    for count in [64, 400] {
        let points = scattered_points(count);
        let exact = lift(&points);
        let delaunator_points = points
            .iter()
            .map(|point| Point {
                x: point[0],
                y: point[1],
            })
            .collect::<Vec<_>>();
        group.throughput(Throughput::Elements(count as u64));
        group.bench_with_input(
            BenchmarkId::new("hypertri_exact_prelifted", count),
            &count,
            |b, _| {
                b.iter(|| certified(hypertri::cdt::delaunay(&APPROX, black_box(&exact)).unwrap()))
            },
        );
        group.bench_with_input(
            BenchmarkId::new("hypertri_exact_spatial", count),
            &count,
            |b, _| {
                b.iter(|| {
                    certified(hypertri::cdt::delaunay_spatial(&APPROX, black_box(&exact)).unwrap())
                })
            },
        );
        group.bench_with_input(
            BenchmarkId::new("hypertri_f64_boundary", count),
            &count,
            |b, _| {
                b.iter(|| certified(hypertri::f64::delaunay(&APPROX, black_box(&points)).unwrap()))
            },
        );
        group.bench_with_input(BenchmarkId::new("delaunator_f64", count), &count, |b, _| {
            b.iter(|| delaunator::triangulate(black_box(&delaunator_points)))
        });
    }
    group.finish();
}

/// Apply Criterion's CLI settings and run the workloads before refreshing the report.
pub fn benches() {
    let mut criterion = Criterion::default().configure_from_args();
    bench_earcut_competitors(&mut criterion);
    bench_delaunay_competitors(&mut criterion);
    benchmark_report::finish_benchmark_report(&mut criterion);
}

/// Execute the benchmark group and emit Criterion's final summary.
fn main() {
    benches();
    Criterion::default().configure_from_args().final_summary();
}
