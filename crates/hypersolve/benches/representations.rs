//! Exercise the same solver boundary with 22 finite `Real` construction recipes.
//!
//! Each timed iteration analyzes and replays three scalar constraints, solves
//! a two-row diagonal system, and replays a known candidate through its sparse
//! rows. Setup checks each input label and structural kind. The timed
//! code requires satisfied constraints and accepted replays. Dense pivot
//! and replay decisions may consume the approximate terminal.

use criterion::Criterion;
use hyperlimit::PredicatePolicy;
use hypersolve::{
    certify_candidate, context_from_problem, replay_sparse_linear_residuals,
    solve_dense_linear_system_bareiss,
};
use std::hint::black_box;
use std::time::Duration;

/// Refresh the shared Hypersolve benchmark catalog when running in benchmark mode.
#[path = "support/benchmark_report.rs"]
mod benchmark_report;

/// Permit terminal approximation in dense pivot decisions and their residual replay.
const APPROX: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;
/// Binary refinement floor passed to the dense solve and separate sparse replay.
const MIN_PRECISION: i32 = -256;

#[path = "support/solver_boundary.rs"]
mod solver_boundary;

/// Register one combined workload per coefficient. The known linear solution
/// is (2, 3) for diag(value, 1). Inputs are prepared before iteration, while
/// problem analysis, residual evaluation, certification and both linear paths
/// are timed together. Construction or evaluation errors fail the benchmark.
fn bench_real_representations(c: &mut Criterion) {
    let mut group = c.benchmark_group("real_representations/full_solver_boundary");
    group
        .sample_size(10)
        .warm_up_time(Duration::from_millis(150))
        .measurement_time(Duration::from_millis(500));

    for (name, value) in solver_boundary::coefficients() {
        let problem = solver_boundary::representation_problem(&value);
        let context = context_from_problem(&problem);
        let system = solver_boundary::DiagonalSystem::new(&value);

        group.bench_function(name, |b| {
            b.iter(|| {
                let analysis = problem.analyze();
                black_box(
                    analysis
                        .evaluate_residuals(black_box(&context))
                        .expect("representation residuals"),
                );
                let report = black_box(certify_candidate(&analysis, black_box(&context)));
                assert!(report.all_satisfied(), "{name}");
                assert_eq!(report.rows.len(), 3);
                let dense = black_box(
                    solve_dense_linear_system_bareiss(
                        black_box(&system.matrix),
                        black_box(&system.rhs),
                        MIN_PRECISION,
                        APPROX,
                    )
                    .expect("dense solve with approximate terminal permitted"),
                );
                assert!(dense.residual_replay.accepted, "{name}");
                let sparse = black_box(
                    replay_sparse_linear_residuals(
                        2,
                        2,
                        black_box(&system.terms),
                        black_box(&system.rhs),
                        black_box(&system.candidate),
                        MIN_PRECISION,
                    )
                    .expect("identity-preserving exact sparse replay"),
                );
                assert!(sparse.accepted, "{name}");
            })
        });
    }
    group.finish();
}

/// Apply Criterion’s command-line selection and invoke the catalog callback after the group.
pub fn benches() {
    let mut criterion = Criterion::default().configure_from_args();
    bench_real_representations(&mut criterion);
    benchmark_report::finish_benchmark_report(&mut criterion);
}

/// Run the selected representation workloads and emit Criterion’s final summary.
fn main() {
    benches();
    Criterion::default().configure_from_args().final_summary();
}
