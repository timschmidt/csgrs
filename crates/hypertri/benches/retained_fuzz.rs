//! Time seed-generated triangulations and translated polygon fixtures under
//! the approximate-512 predicate policy. The callback consumes each returned
//! result, including failures. Its timing measures the attempted operation.

use criterion::Criterion;
use hypertri::{
    Constraint, Point2, PointD, PolygonInput, PredicatePolicy, Rational, Real,
    TriangulationContext, TriangulationOptions,
};
use std::hint::black_box;
use std::time::Duration;

/// Refresh the crate catalog after a timing invocation.
#[path = "support/benchmark_report.rs"]
mod benchmark_report;
/// Crate identity, command and environment controls for seed promotion.
#[path = "support/retained_fuzz_config.rs"]
mod retained_fuzz_config;
use perf_atlas::retained_fuzz;
use retained_fuzz_config::CONFIG;

/// Predicate policy used for every triangulation in this benchmark.
const CONTEXT: TriangulationContext = TriangulationContext::new(PredicatePolicy::APPROXIMATE_512);

/// Generate one reproducible 64-bit word from the seed and fixture lane.
fn mix(seed: u64, lane: u64) -> u64 {
    let mut value = seed.wrapping_add(lane.wrapping_mul(0x9e37_79b9_7f4a_7c15));
    value = (value ^ (value >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    value = (value ^ (value >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    value ^ (value >> 31)
}

/// Embed a signed numerator divided by a positive denominator as an exact rational.
fn q(numerator: i64, denominator: u64) -> Real {
    Real::from(Rational::fraction(numerator, denominator).expect("positive denominator"))
}

/// Construct an exact planar point from integer coordinates.
fn p(x: i64, y: i64) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// Use the seed to select a notched polygon, constrained planar segments, planar interior point or five-point 3D complex.
fn topology_case(seed: u64) {
    let x = i64::try_from(mix(seed, 0) % 101).unwrap() - 50;
    let y = i64::try_from(mix(seed, 1) % 101).unwrap() - 50;
    let width = i64::try_from(mix(seed, 2) % 29).unwrap() + 3;
    let height = i64::try_from(mix(seed, 3) % 29).unwrap() + 3;
    match seed % 4 {
        0 => {
            let notch_x =
                i64::try_from(mix(seed, 4) % u64::try_from(width - 1).unwrap()).unwrap() + 1;
            let notch_y =
                i64::try_from(mix(seed, 5) % u64::try_from(height - 1).unwrap()).unwrap() + 1;
            let vertices = vec![
                p(x, y),
                p(x + width, y),
                p(x + width, y + height),
                p(x + notch_x, y + height),
                p(x + notch_x, y + notch_y),
                p(x, y + notch_y),
            ];
            let _ = black_box(hypertri::earcut(&CONTEXT, &vertices, &[]));
        }
        1 => {
            let denominator = mix(seed, 4) % 31 + 1;
            let points = vec![
                p(x, y),
                Point2::new(Real::from(x + width), q(y + height, denominator)),
                Point2::new(Real::from(x), q(y + height, denominator)),
                p(x + width, y),
            ];
            let constraints = [Constraint::new(0, 1), Constraint::new(2, 3)];
            let _ = black_box(hypertri::cdt::constrained_delaunay(
                &CONTEXT,
                &points,
                &constraints,
            ));
        }
        2 => {
            let points = vec![
                p(x, y),
                p(x + width, y),
                p(x + width, y + height),
                p(x, y + height),
                p(x + width / 2, y + height / 2),
            ];
            let _ = black_box(hypertri::cdt::delaunay(&CONTEXT, &points));
        }
        _ => {
            let points = vec![
                PointD::new(vec![Real::from(x), Real::from(y), Real::zero()]),
                PointD::new(vec![Real::from(x + width), Real::from(y), Real::zero()]),
                PointD::new(vec![Real::from(x), Real::from(y + height), Real::zero()]),
                PointD::new(vec![Real::from(x), Real::from(y), Real::from(width)]),
                PointD::new(vec![
                    q(x * 4 + width, 4),
                    q(y * 4 + height, 4),
                    q(width + height, 8),
                ]),
            ];
            let _ = black_box(hypertri::nd::delaunay_complex(&CONTEXT, &points));
        }
    }
}

/// Apply ear cutting to rational translations, spatial Delaunay to π-based translations,
/// or runtime polygon selection to radical translations. The seed couples the family and operation.
fn representation_case(seed: u64) {
    let width = i64::try_from(mix(seed, 0) % 19).unwrap() + 3;
    let height = i64::try_from(mix(seed, 1) % 19).unwrap() + 3;
    let tx = match seed % 3 {
        0 => q(
            i64::try_from(mix(seed, 2) % 101).unwrap() - 50,
            mix(seed, 3) % 31 + 1,
        ),
        1 => Real::pi() * q(i64::try_from(mix(seed, 2) % 11).unwrap() + 1, 7),
        _ => Real::from(i64::try_from(mix(seed, 2) % 31).unwrap() + 1)
            .sqrt()
            .expect("positive fuzz radicand"),
    };
    let ty = &tx + q(i64::try_from(mix(seed, 4) % 17).unwrap() + 1, 11);
    let points = vec![
        Point2::new(tx.clone(), ty.clone()),
        Point2::new(&tx + Real::from(width), ty.clone()),
        Point2::new(&tx + Real::from(width), &ty + Real::from(height)),
        Point2::new(tx.clone(), &ty + Real::from(height)),
    ];
    match seed % 3 {
        0 => {
            let _ = black_box(hypertri::earcut(&CONTEXT, &points, &[]));
        }
        1 => {
            let _ = black_box(hypertri::cdt::delaunay_spatial(&CONTEXT, &points));
        }
        _ => {
            let input = PolygonInput::new(points, Vec::new());
            let _ = black_box(hypertri::triangulate_polygon(
                &CONTEXT,
                &input,
                TriangulationOptions::default(),
            ));
        }
    }
}

/// Dispatch one registered replay label. An unknown label fails the benchmark.
fn run_case(target: &str, seed: u64) {
    match target {
        "topology_invariants" => topology_case(seed),
        "hyperreal_representations" => representation_case(seed),
        unknown => panic!("unmapped fuzz target {unknown}"),
    }
}

/// Rank seeds before Criterion applies its row filters. In timing mode the skip
/// variable suppresses writes and score probes, while collection and promotion
/// rechecks still run. The combined `replay_promoted_100` row visits the actual
/// selected set, which can contain fewer than 100 cases or even be empty.
fn bench_retained_fuzz(c: &mut Criterion) {
    if retained_fuzz::metadata_only_invocation() {
        return;
    }
    let targets = retained_fuzz::fuzz_targets_from_manifest(include_str!("../fuzz/Cargo.toml"))
        .expect("valid fuzz binary declarations in the embedded Cargo manifest");
    let current = retained_fuzz::collect_cases(CONFIG, &targets, run_case);
    let promoted = retained_fuzz::refresh(
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")),
        CONFIG,
        &targets,
        &current,
        run_case,
    );

    let mut group = c.benchmark_group("promoted_fuzz_worst_performers");
    group.sample_size(10);
    group.warm_up_time(Duration::from_millis(25));
    group.measurement_time(Duration::from_millis(100));
    for case in &promoted {
        let name = case.criterion_name();
        let target = case.target.clone();
        let seed = case.seed;
        group.bench_function(name, move |b| {
            b.iter(|| run_case(black_box(&target), black_box(seed)))
        });
    }
    group.finish();

    let mut score = c.benchmark_group("promoted_slow_offender_score");
    score.sample_size(10);
    score.warm_up_time(Duration::from_millis(25));
    score.measurement_time(Duration::from_millis(100));
    score.bench_function("replay_promoted_100", move |b| {
        b.iter(|| {
            for case in &promoted {
                run_case(black_box(&case.target), black_box(case.seed));
            }
        })
    });
    score.finish();
}

/// Apply Criterion's command-line settings, run the workloads, then update the crate report.
pub fn benches() {
    let mut criterion = Criterion::default().configure_from_args();
    bench_retained_fuzz(&mut criterion);
    benchmark_report::finish_benchmark_report(&mut criterion);
}

/// Run the retained-case group and print the final Criterion summary.
fn main() {
    benches();
    Criterion::default().configure_from_args().final_summary();
}
