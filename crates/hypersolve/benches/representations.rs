//! Exercise the same solver boundary with 22 finite `Real` construction recipes.
//!
//! Each timed iteration analyzes and replays three scalar constraints, solves
//! a two-row diagonal system, and replays a known candidate through its sparse
//! rows. Setup checks each input label and structural kind. The timed
//! code consumes the reports without checking their certainty.

use criterion::Criterion;
use hyperlimit::PredicatePolicy;
use hyperreal::Real;
use hypersolve::{
    Constraint, Expr, Problem, SparseResidualTerm, SymbolId, certify_candidate,
    context_from_problem, replay_sparse_linear_residuals, solve_dense_linear_system_bareiss,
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

#[path = "../tests/support/real_cases.rs"]
mod real_cases;

/// Bind x to the coefficient and constrain x − value, its square and its sine
/// to zero. Each timed analysis uses this same problem and initial assignment.
fn representation_problem(value: &Real) -> Problem {
    let mut problem = Problem::default();
    let variable = problem.add_variable("x", value.clone());
    let symbol = SymbolId(variable.0);
    let delta = || Expr::symbol(symbol, "x") - Expr::real(value.clone());
    problem.add_constraint(Constraint::equality("affine", delta()));
    problem.add_constraint(Constraint::equality("quadratic", delta() * delta()));
    problem.add_constraint(Constraint::equality("non-polynomial", delta().sin()));
    problem
}

/// Register one combined workload per coefficient. The known linear solution
/// is (2, 3) for diag(value, 1). Inputs are prepared before iteration, while
/// problem analysis, residual evaluation, certification and both linear paths
/// are timed together. Construction or evaluation errors fail the benchmark.
fn bench_real_representations(c: &mut Criterion) {
    let values = real_cases::representation_cases();
    assert_eq!(values.len(), 22, "update the Real representation benchmark");

    let mut group = c.benchmark_group("real_representations/full_solver_boundary");
    group
        .sample_size(10)
        .warm_up_time(Duration::from_millis(150))
        .measurement_time(Duration::from_millis(500));

    for case in values {
        assert!(case.matches_certificate(), "representation recipe drifted");
        assert_eq!(case.value.detailed_facts().symbolic.kind, case.public_kind);
        let name = case.certificate;
        let value = case.value;
        let problem = representation_problem(&value);
        let context = context_from_problem(&problem);
        let matrix = vec![
            vec![value.clone(), Real::zero()],
            vec![Real::zero(), Real::one()],
        ];
        let rhs = vec![&value * Real::from(2), Real::from(3)];
        let sparse_terms = [
            SparseResidualTerm {
                row: 0,
                column: 0,
                coefficient: value.clone(),
            },
            SparseResidualTerm {
                row: 1,
                column: 1,
                coefficient: Real::one(),
            },
        ];
        let candidate = [Real::from(2), Real::from(3)];

        group.bench_function(name, |b| {
            b.iter(|| {
                let analysis = problem.analyze();
                black_box(
                    analysis
                        .evaluate_residuals(black_box(&context))
                        .expect("representation residuals"),
                );
                black_box(certify_candidate(&analysis, black_box(&context)));
                black_box(
                    solve_dense_linear_system_bareiss(
                        black_box(&matrix),
                        black_box(&rhs),
                        MIN_PRECISION,
                        APPROX,
                    )
                    .expect("bounded exact dense solve"),
                );
                black_box(
                    replay_sparse_linear_residuals(
                        2,
                        2,
                        black_box(&sparse_terms),
                        black_box(&rhs),
                        black_box(&candidate),
                        MIN_PRECISION,
                    )
                    .expect("identity-preserving exact sparse replay"),
                );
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
