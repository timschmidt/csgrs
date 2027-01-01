//! Competitive solver benchmarks with explicit exactness boundaries.
//!
//! `roots` and `nalgebra` operate on primitive floats, so their rows are
//! proposal-only controls. The Hypersolve quadratic row times exact
//! candidate construction from a prepared analysis. Only the untimed
//! fixture check replays those candidates. The Bareiss row includes
//! residual replay in every timed solve.

use criterion::Criterion;
use hyperlimit::{Certainty, PredicatePolicy};
use hyperreal::{Real, RealSign};
use hypersolve::{
    Constraint, Expr, Problem, certify_candidate, context_from_problem,
    solve_dense_linear_system_bareiss, solve_direct_univariate_quadratic_equalities,
};
use nalgebra::{Matrix4, Vector4};
use std::hint::black_box;

/// Refresh the stored benchmark catalog after eligible benchmark runs.
#[path = "support/benchmark_report.rs"]
mod benchmark_report;
use std::time::Duration;

/// Permit the 512-bit approximate predicate stage in the Bareiss comparison.
const APPROX: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

/// Bind x initially to one and constrain its square to two.
fn sqrt_two_problem() -> Problem {
    let mut problem = Problem::default();
    let variable = problem.add_variable("x", Real::one());
    let symbol = problem.variables[variable.0 as usize].symbol;
    let x = Expr::symbol(symbol, "x");
    problem.add_constraint(Constraint::equality(
        "x squared minus two",
        x.clone() * x - Expr::int(2),
    ));
    problem
}

/// Certify both signs of √2 against the original equation before timing
/// candidate construction. The float control checks only the root count.
fn bench_quadratic_roots(c: &mut Criterion) {
    let problem = sqrt_two_problem();
    let analysis = problem.analyze();
    let exact = solve_direct_univariate_quadratic_equalities(&analysis)
        .expect("supported exact quadratic row");
    assert_eq!(exact.len(), 1);
    assert_eq!(exact[0].roots.len(), 2);
    assert_eq!(exact[0].constraint_index, 0);
    assert_eq!(exact[0].symbol, problem.variables[0].symbol);
    let mut candidate = context_from_problem(&problem);
    let mut negative = false;
    let mut positive = false;
    for root in &exact[0].roots {
        candidate.bind(exact[0].symbol, root.clone());
        let replay = certify_candidate(&analysis, &candidate);
        assert!(replay.all_satisfied(), "uncertified root residual");
        assert_eq!(replay.certified_satisfied_rows, 1);
        match root
            .certified_sign_until(Real::DEFAULT_COMPARISON_FLOOR)
            .sign()
        {
            Some(RealSign::Negative) => negative = true,
            Some(RealSign::Positive) => positive = true,
            other => panic!("expected a certified nonzero root sign, got {other:?}"),
        }
    }
    assert!(negative && positive, "expected both root signs");
    assert!(matches!(
        roots::find_roots_quadratic(1.0_f64, 0.0, -2.0),
        roots::Roots::Two(_)
    ));

    let mut group = c.benchmark_group("competitive/quadratic_roots");
    group
        .sample_size(30)
        .warm_up_time(Duration::from_millis(250))
        .measurement_time(Duration::from_secs(1));
    group.bench_function("hypersolve_exact_candidates", |b| {
        b.iter(|| {
            solve_direct_univariate_quadratic_equalities(black_box(&analysis))
                .expect("supported exact quadratic row")
        })
    });
    group.bench_function("roots_f64_proposal", |b| {
        b.iter(|| roots::find_roots_quadratic(black_box(1.0_f64), 0.0, -2.0))
    });
    group.finish();
}

/// Check the exact replay and the float solution against (1, 2, 3, 4) before timing
/// Bareiss with residual replay and floating LU on the same tridiagonal system.
fn bench_dense_linear(c: &mut Criterion) {
    let exact_matrix = vec![
        vec![Real::from(4), Real::from(1), Real::zero(), Real::zero()],
        vec![Real::from(1), Real::from(4), Real::from(1), Real::zero()],
        vec![Real::zero(), Real::from(1), Real::from(4), Real::from(1)],
        vec![Real::zero(), Real::zero(), Real::from(1), Real::from(3)],
    ];
    let exact_rhs = vec![
        Real::from(6),
        Real::from(12),
        Real::from(18),
        Real::from(15),
    ];
    let exact = solve_dense_linear_system_bareiss(&exact_matrix, &exact_rhs, -256, APPROX)
        .expect("nonsingular exact fixture");
    assert!(exact.residual_replay.accepted);
    assert_eq!(exact.residual_replay.certainty, Certainty::Exact);
    assert_eq!(exact.certainty, Certainty::Exact);
    assert_eq!(
        exact.solution,
        vec![Real::from(1), Real::from(2), Real::from(3), Real::from(4)]
    );

    let float_matrix = Matrix4::new(
        4.0, 1.0, 0.0, 0.0, //
        1.0, 4.0, 1.0, 0.0, //
        0.0, 1.0, 4.0, 1.0, //
        0.0, 0.0, 1.0, 3.0,
    );
    let float_rhs = Vector4::new(6.0, 12.0, 18.0, 15.0);
    let float_solution = float_matrix
        .lu()
        .solve(&float_rhs)
        .expect("nonsingular float fixture");
    assert!((float_solution - Vector4::new(1.0, 2.0, 3.0, 4.0)).norm() < 1.0e-12);

    let mut group = c.benchmark_group("competitive/dense_linear_4x4");
    group
        .sample_size(30)
        .warm_up_time(Duration::from_millis(250))
        .measurement_time(Duration::from_secs(1));
    group.bench_function("hypersolve_exact_with_replay", |b| {
        b.iter(|| {
            solve_dense_linear_system_bareiss(
                black_box(&exact_matrix),
                black_box(&exact_rhs),
                -256,
                APPROX,
            )
            .expect("nonsingular exact fixture")
        })
    });
    group.bench_function("nalgebra_f64_lu_proposal", |b| {
        b.iter(|| {
            black_box(float_matrix)
                .lu()
                .solve(black_box(&float_rhs))
                .expect("nonsingular float fixture")
        })
    });
    group.finish();
}

/// Run both comparisons in registration order, then invoke the shared report callback.
pub fn benches() {
    let mut criterion = Criterion::default().configure_from_args();
    bench_quadratic_roots(&mut criterion);
    bench_dense_linear(&mut criterion);
    benchmark_report::finish_benchmark_report(&mut criterion);
}

/// Run the configured comparisons and emit Criterion’s final summary.
fn main() {
    benches();
    Criterion::default().configure_from_args().final_summary();
}
