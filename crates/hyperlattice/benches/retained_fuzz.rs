//! Criterion workloads selected by wall-clock probes of deterministic lattice fixtures.
//!
//! Target names come from the fuzz manifest, but this benchmark constructs its own
//! bounded rational/symbolic inputs from numeric seeds. It does not invoke libFuzzer
//! or decode saved corpus bytes. A failed power, inverse or enclosure panics
//! before the probe can supply a time. Successful return checks availability
//! only. Construction, completion checks and destruction all occur inside
//! the timed callbacks.
//!
//! Collection and promotion happen before Criterion row registration; row filters
//! do not suppress that work. The report-skip variable suppresses persistence and
//! score probes, not collection or promotion re-probes. Timings are not correctness,
//! source-fidelity, deterministic-performance or comparable-workload certificates.
//!
//! The entry point configures the workload and report callbacks from the command
//! line, then prints the final Criterion summary.

use criterion::Criterion;
use hyperlattice::{Complex, Matrix3, Rational, Real, Vector3};
use std::hint::black_box;
use std::time::Duration;

/// Stored Criterion-result reporting; its final callback may rewrite benchmarks.md when reporting is enabled.
#[path = "support/benchmark_report.rs"]
mod benchmark_report;
/// Seed selection, timing, history rotation and best-effort report persistence for this callback.
use perf_atlas::retained_fuzz;

/// Crate title, benchmark name and environment-variable names for retained-case collection/reporting.
///
/// The skip variable is presence-based; the case-count variable chooses a total
/// across all targets. Reports use this benchmark crate's manifest root.
const CONFIG: retained_fuzz::Config = retained_fuzz::Config {
    crate_title: "Hyperlattice",
    command: "cargo bench --bench retained_fuzz",
    skip_env: "HYPERLATTICE_SKIP_BENCHMARK_REPORTS",
    case_count_env: "HYPERLATTICE_RETAINED_FUZZ_CASES",
};

/// Mix a seed and lane through wrapping u64 addition, shifts, XORs and multiplications.
///
/// Produces deterministic fixture bits; it is not a cryptographic hash, a uniform
/// sampling proof or a decoder for a retained fuzz input.
fn mix(seed: u64, lane: u64) -> u64 {
    let mut value = seed.wrapping_add(lane.wrapping_mul(0x9e37_79b9_7f4a_7c15));
    value = (value ^ (value >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    value = (value ^ (value >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    value ^ (value >> 31)
}

/// Construct a nonzero exact rational from mixed bits, with signed numerator magnitude 1..=2001 and denominator 1..=257.
///
/// Sign uses the low bit and the denominator uses a rotated copy of the same bits;
/// these choices are correlated. Reduction may shrink either integer. No floating
/// conversion, symbolic seed, or zero value is produced by this helper.
fn real(seed: u64, lane: u64) -> Real {
    let bits = mix(seed, lane);
    let magnitude = i64::try_from(bits % 2_001).expect("bounded magnitude fits i64") + 1;
    let numerator = if bits & 1 == 0 { magnitude } else { -magnitude };
    let denominator = (bits.rotate_left(17) % 257) + 1;
    Real::from(Rational::fraction(numerator, denominator).expect("positive denominator"))
}

/// Dispatch one deterministic seed to the locally defined workload for a registered target name.
///
/// Scalar work forms `(a*b+a-b)^n` with `n` from 1 through 5. Complex work multiplies
/// two pairs, evaluates the product's squared norm, and powers the left pair. Vector
/// work evaluates dot, cross and squared norm. Matrix work constructs an invertible
/// upper-triangular rational 3×3 matrix, then computes determinant and checked inverse.
/// The representation branch uses pi times a rational for even seeds, or
/// `sqrt(q*q+1)` for odd seeds; the latter can reduce to a rational.
///
/// Black-boxes outputs and requires the positive powers, checked inverse and
/// precision −64 enclosure to succeed on these defined, uninterrupted inputs.
/// Panics on failure or an unmapped target. No independent value oracle, total
/// work limit or cancellation policy is supplied.
fn run_case(target: &str, seed: u64) {
    match target {
        "scalar_ops" => {
            let a = real(seed, 0);
            let b = real(seed, 1);
            let value = (&a * &b + &a - &b).powi_i64(i64::try_from(seed % 5 + 1).unwrap());
            black_box(value).expect("positive power of a rational");
        }
        "complex_ops" => {
            let left = Complex::new(real(seed, 0), real(seed, 1));
            let right = Complex::new(real(seed, 2), real(seed, 3));
            let product = &left * &right;
            black_box(product.norm_squared());
            black_box(left.powi(i64::try_from(seed % 5 + 1).unwrap()))
                .expect("positive power of a rational complex number");
        }
        "vector_ops" => {
            let left = Vector3::new([real(seed, 0), real(seed, 1), real(seed, 2)]);
            let right = Vector3::new([real(seed, 3), real(seed, 4), real(seed, 5)]);
            black_box(left.dot(&right));
            black_box(left.cross(&right));
            black_box(left.norm_squared());
        }
        "matrix_ops" => {
            let matrix = Matrix3::new([
                [real(seed, 0), real(seed, 1), Real::zero()],
                [Real::zero(), real(seed, 2), real(seed, 3)],
                [Real::zero(), Real::zero(), real(seed, 4)],
            ]);
            black_box(matrix.determinant());
            black_box(matrix.inverse_checked()).expect("triangular matrix has nonzero diagonal");
        }
        "hyperreal_representations" => {
            let rational = real(seed, 0);
            let symbolic = if seed & 1 == 0 {
                Real::pi() * rational
            } else {
                (rational.clone() * rational + Real::one())
                    .sqrt()
                    .expect("positive fuzz radicand")
            };
            black_box(symbolic.detailed_facts());
            black_box(symbolic.certified_rational_interval(-64))
                .expect("defined scalar has an uninterrupted enclosure");
        }
        unknown => panic!("unmapped fuzz target {unknown}"),
    }
}

/// Collect/refresh cases, then register per-case timing rows and one promoted-set replay loop.
///
/// Returns before collection for metadata-only argv. Otherwise samples the configured
/// total (20,000 by default) round-robin across manifest names and refreshes historical
/// promotions before applying Criterion's row selection. With the five current targets,
/// the default requests 4,000 seeds each, with five immediate probes per seed.
///
/// Both groups request ten samples, 25 ms warm-up and 100 ms measurement; these are
/// Criterion settings, not wall-clock bounds. The replay_promoted_100 label is fixed
/// even if fewer cases are available. Replays check completion only for selected
/// cases. Historical timings can predate these checks.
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
