//! Whole-line isolation across deep root separation and optional bisection.

#[path = "support/represented_roots.rs"]
mod represented_roots;

use hyperreal::Real;
use hypersolve::work_budget::{WorkBudget, WorkKind, with_budget};
use hypersolve::{
    AlgebraicRootRepresentationStatus, Constraint, Expr, PredicatePolicy, Problem,
    RootIsolationConfig, RootIsolationStatus, isolate_univariate_polynomial_roots_with_config,
    represent_univariate_algebraic_roots_from_reports,
};
use represented_roots::{assert_selects, int, q};

/// Use the same thread limit as the Bernstein depth regression. WASI
/// runs the exact same workload on its initial stack.
fn on_small_stack(check: fn()) {
    #[cfg(not(target_family = "wasm"))]
    std::thread::Builder::new()
        .stack_size(256 * 1024)
        .spawn(check)
        .unwrap()
        .join()
        .unwrap();
    #[cfg(target_family = "wasm")]
    check();
}

/// The initial bracket is [−2,2]. Its first split discovers zero.
/// Each side needs 1,025 more splits before reaching ±2⁻¹⁰²⁴.
/// Withhold the whole census if the last split is denied.
#[test]
fn separate_cluster_across_a_midpoint_root() {
    on_small_stack(|| {
        let step = int(2).powi_i64(-1024).unwrap();
        let mut problem = Problem::default();
        let x = Expr::anonymous_symbol(problem.add_variable("x", int(0)).into());
        problem.add_constraint(Constraint::equality(
            "cluster",
            x.clone() * (x.powi(2) - Expr::real(&step * &step)),
        ));
        let analysis = problem.analyze();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let isolate = || {
                isolate_univariate_polynomial_roots_with_config(
                    &analysis,
                    RootIsolationConfig {
                        policy,
                        ..Default::default()
                    },
                )
            };
            let budget = |refinements| WorkBudget {
                refinements,
                promotions: 0,
            };
            let denied = with_budget(budget(2050), || {
                let rows = isolate();
                assert_eq!(rows[0].status, RootIsolationStatus::BudgetExhausted);
                assert!(rows[0].intervals.is_empty());
            });
            assert_eq!(denied.usage.refinements, 2050);
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
            let retry = with_budget(budget(2051), isolate);
            assert_eq!(retry.usage.refinements, 2051);
            let rows = retry.result.unwrap();
            assert_eq!(rows[0].status, RootIsolationStatus::Isolated);
            assert_eq!(rows[0].intervals.len(), 3);
            let replay =
                represent_univariate_algebraic_roots_from_reports(&analysis, &rows, policy);
            assert_eq!(
                replay[0].status,
                AlgebraicRootRepresentationStatus::Represented
            );
            assert_eq!(replay[0].roots.len(), 3);
            for (root, expected) in replay[0].roots.iter().zip([-&step, int(0), step.clone()]) {
                assert_eq!(root.exact_point_witness(), Some(&expected));
                assert_selects(root, &expected);
            }
        }
    });
}

/// The non-dyadic root 1/3 cannot be a midpoint of these dyadic bounds.
/// The singleton bracket must contract by exactly 2¹⁰²⁴ with no witness.
#[test]
fn refine_one_root_without_retaining_empty_siblings() {
    on_small_stack(|| {
        let mut problem = Problem::default();
        let x = Expr::anonymous_symbol(problem.add_variable("x", int(0)).into());
        problem.add_constraint(Constraint::equality(
            "third",
            Expr::int(3) * x - Expr::int(1),
        ));
        let analysis = problem.analyze();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let result = with_budget(
                WorkBudget {
                    refinements: 1024,
                    promotions: 0,
                },
                || {
                    isolate_univariate_polynomial_roots_with_config(
                        &analysis,
                        RootIsolationConfig {
                            policy,
                            max_refinement_steps: 1024,
                            max_interval_width: Some(Real::zero()),
                        },
                    )
                },
            );
            assert_eq!(result.usage.refinements, 1024);
            let rows = result.result.unwrap();
            assert_eq!(rows[0].status, RootIsolationStatus::Isolated);
            assert_eq!(rows[0].intervals.len(), 1);
            let interval = &rows[0].intervals[0];
            assert!(interval.exact_root.is_none());
            assert_eq!(
                &interval.upper - &interval.lower,
                int(2).powi_i64(-1022).unwrap()
            );
            let replay =
                represent_univariate_algebraic_roots_from_reports(&analysis, &rows, policy);
            assert_eq!(
                replay[0].status,
                AlgebraicRootRepresentationStatus::Represented
            );
            assert_selects(&replay[0].roots[0], &q(1, 3));
        }
    });
}
