//! Time binary64 input conversion and triangulation of two fixed polygons.

use criterion::Criterion;
use hypertri::{PredicatePolicy, TriangulationContext};

/// Refresh the catalog after ordinary benchmark runs.
#[path = "support/benchmark_report.rs"]
mod benchmark_report;

/// Allow the 512-bit terminal when triangulating the lifted coordinates.
const APPROX: TriangulationContext = TriangulationContext::new(PredicatePolicy::APPROXIMATE_512);

/// Construct the concave seven-site exterior and the exterior with two holes once.
/// Each timed call lifts every binary64 coordinate to its exact value, clips the
/// polygon and returns the complete outcome. A triangulation error fails the run.
fn bench_exact_lifted_earcut(c: &mut Criterion) {
    let concave = vec![
        [0.0, 0.0],
        [4.0, 0.0],
        [4.0, 1.0],
        [2.2, 1.0],
        [2.0, 2.0],
        [1.8, 1.0],
        [0.0, 1.0],
    ];

    c.bench_function("f64_exact_lifted_concave_earcut", |b| {
        b.iter(|| hypertri::f64::earcut(&APPROX, &concave, &[]).unwrap())
    });

    let holed = vec![
        [0.0, 0.0],
        [20.0, 0.0],
        [20.0, 20.0],
        [0.0, 20.0],
        [4.0, 4.0],
        [8.0, 4.0],
        [8.0, 8.0],
        [4.0, 8.0],
        [12.0, 12.0],
        [16.0, 12.0],
        [16.0, 16.0],
        [12.0, 16.0],
    ];

    c.bench_function("f64_exact_lifted_holed_earcut", |b| {
        b.iter(|| hypertri::f64::earcut(&APPROX, &holed, &[4, 8]).unwrap())
    });
}

/// Run the workloads with Criterion’s CLI settings, then update the benchmark catalog.
pub fn benches() {
    let mut criterion = Criterion::default().configure_from_args();
    bench_exact_lifted_earcut(&mut criterion);
    benchmark_report::finish_benchmark_report(&mut criterion);
}

/// Run the benchmark group and emit the final Criterion summary.
fn main() {
    benches();
    Criterion::default().configure_from_args().final_summary();
}
