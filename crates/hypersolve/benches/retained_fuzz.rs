//! Replay the Hypersolve fuzz targets on deterministic seed packets.
//!
//! The smoke path runs seed zero for each registered target. Timed runs include
//! packet generation, decoding, solver operations and the target's assertions.

use criterion::Criterion;
use perf_atlas::retained_fuzz;
use std::hint::black_box;
use std::time::Duration;

#[path = "support/benchmark_report.rs"]
mod benchmark_report;
#[path = "../fuzz/fuzz_targets/support/mod.rs"]
mod cases;

/// Identifies the Hypersolve reports and the environment controls for case count and report writes.
const CONFIG: retained_fuzz::Config = retained_fuzz::Config {
    crate_title: "Hypersolve",
    command: "cargo bench --bench retained_fuzz --features interval-lattice",
    skip_env: "HYPERSOLVE_SKIP_BENCHMARK_REPORTS",
    case_count_env: "HYPERSOLVE_RETAINED_FUZZ_CASES",
};

/// Replay one accepted fuzz label with the low byte of each successive seed lane.
/// An unregistered name is an invalid benchmark configuration.
fn run_case(target: &str, seed: u64) {
    let run = cases::lookup(target).expect("unregistered Hypersolve fuzz workload");
    run(&cases::seed_packet(seed));
}

/// Skip discovery for help and listing. Smoke runs exercise the adapters once. Benchmark runs also collect and time the promoted seeds.
fn bench_retained_fuzz(c: &mut Criterion) {
    if std::env::args().any(|arg| matches!(arg.as_str(), "--list" | "--help")) {
        return;
    }
    let targets = retained_fuzz::fuzz_targets_from_manifest(include_str!("../fuzz/Cargo.toml"))
        .expect("valid fuzz binary declarations in the embedded Cargo manifest");
    let mut registered = cases::NAMES.to_vec();
    registered.sort_unstable();
    assert_eq!(
        targets, registered,
        "fuzz manifest and retained workloads differ"
    );
    // Cargo's benchmark tests exercise every registered adapter without timing or writing reports.
    if !std::env::args().any(|arg| arg == "--bench") || std::env::args().any(|arg| arg == "--test")
    {
        for target in &targets {
            run_case(target, 0);
        }
        return;
    }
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
