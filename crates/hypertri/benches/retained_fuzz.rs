//! Time seed-generated triangulations under the approximate-512 policy.
//! The measured callback includes input generation and checks each receipt,
//! expected topology or deliberate rejection before returning.

use criterion::Criterion;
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

/// Workloads shared with deterministic tests for the retained seed set.
#[path = "support/retained_cases.rs"]
mod retained_cases;
use retained_cases::run_case;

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
