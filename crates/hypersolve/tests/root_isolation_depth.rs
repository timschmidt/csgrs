//! Whole-line isolation across deep root separation and optional bisection.

#[path = "support/represented_roots.rs"]
mod represented_roots;

#[path = "../../hyperreal/tests/support/real_order.rs"]
mod fixture_order;
use fixture_order::real_order;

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

/// Build a right spine without using recursive construction. Each
/// subtraction reverses the sign, so the even depth preserves the leaf.
fn nested(value: Expr) -> Expr {
    (0..2048).fold(value, |value, _| Expr::zero() - value)
}

/// Dismantle the fixture one node at a time. These tests measure the
/// borrowed query independently of the owned tree's recursive drop.
fn dismantle(mut value: Expr) {
    while let Expr::Sub(_, child) = value {
        value = *child;
    }
}

/// The deep numerator selects 1/3, even when the constant term
/// follows the deep operand in evaluation order.
#[test]
fn extract_deep_numerator() {
    on_small_stack(|| {
        let mut problem = Problem::default();
        let x = Expr::anonymous_symbol(problem.add_variable("x", int(0)).into());
        let expression = nested(Expr::int(3) * x) - Expr::int(1);
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let report =
                hypersolve::isolate_univariate_polynomial_expr(0, &expression, &problem, policy);
            assert_eq!(report.status, RootIsolationStatus::Isolated);
            assert_eq!(report.intervals.len(), 1);
            let bracket = &report.intervals[0];
            assert!(
                real_order(&bracket.lower, &q(1, 3)).is_lt()
                    && real_order(&q(1, 3), &bracket.upper).is_lt()
            );
        }
        let Expr::Sub(left, _) = expression else {
            unreachable!()
        };
        dismantle(*left);
    });
}

/// A denominator can contain non-polynomial constant operations.
/// Confirm its value through the Bernstein controls of x/2 on `[0,2]`.
#[test]
fn extract_deep_denominator() {
    on_small_stack(|| {
        let mut problem = Problem::default();
        let x = Expr::anonymous_symbol(problem.add_variable("x", int(0)).into());
        let expression = x / nested(Expr::int(4).sqrt());
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let report = hypersolve::count_bernstein_univariate_polynomial_interval_expr(
                0,
                &expression,
                &problem,
                int(0),
                int(2),
                policy,
            );
            assert_eq!(report.bernstein_coefficients, vec![int(0), int(1)]);
        }
        let Expr::Div(_, right) = expression else {
            unreachable!()
        };
        dismantle(*right);
    });
}

/// Replay a deep binding and preserve the first missing symbol.
#[test]
fn replay_deep_expression() {
    on_small_stack(|| {
        use hypersolve::{ExprEvalError, SymbolId};
        let id = SymbolId(4);
        let expression = nested(Expr::symbol(id, "first"));
        assert_eq!(
            expression.eval_real(&[(id, int(7))].into()).unwrap(),
            int(7)
        );
        assert!(matches!(expression.eval_real(&Default::default()),
            Err(ExprEvalError::UnboundSymbol(s)) if s.id == id && s.name.as_deref() == Some("first")
        ));
        dismantle(expression);
    });
}

/// Failure order differs between point replay and coefficient extraction.
/// Replay visits the left operand first. Extraction requires a constant
/// denominator before it can examine any numerator.
#[test]
fn left_error_precedes_right_error_at_a_point() {
    use hypersolve::{ExprEvalError, RootIsolationStatus, SymbolId};
    let id = SymbolId(7);
    let missing = Expr::symbol(id, "left");
    let invalid = Expr::int(-1).sqrt();
    let left = missing.clone() / invalid.clone();
    let right = invalid / missing;
    assert!(matches!(left.eval_real(&Default::default()),
        Err(ExprEvalError::UnboundSymbol(s)) if s.id == id && s.name.as_deref() == Some("left")
    ));
    assert!(matches!(
        right.eval_real(&Default::default()),
        Err(ExprEvalError::Hyperreal(_))
    ));
    let mut p = Problem::default();
    let x = Expr::anonymous_symbol(p.add_variable("x", int(0)).into());
    let expression = x.clone().powi(i64::MAX) / (x.clone() - x);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let row = hypersolve::isolate_univariate_polynomial_expr(0, &expression, &p, policy);
        assert_eq!(row.status, RootIsolationStatus::UnsupportedCoefficient);
        assert!(row.intervals.is_empty());
    }
}

/// Repeat the same deep query through structural analysis, retained
/// coefficient forms, dense projection, isolation and root replay.
/// Clear the fixture iteratively after the last borrow.
#[test]
fn analyzed_deep_rows_feed_the_next_operation() {
    use hypersolve::{ProblemAnalysis, context_from_problem, evaluate_residuals};
    on_small_stack(|| {
        let mut problem = Problem::default();
        let id = problem.add_variable("x", int(1)).into();
        for degree in [1, 2, 3] {
            let residual = nested(Expr::anonymous_symbol(id).powi(degree) - Expr::int(1));
            problem.add_constraint(Constraint::equality("deep", residual));
        }
        let context = context_from_problem(&problem);
        for analysis in [
            ProblemAnalysis::try_from(&problem).unwrap(),
            problem.analyze(),
        ] {
            assert_eq!(analysis.facts().structural_jacobian_nonzeros, 3);
            assert!(analysis.affine_residuals()[0].is_some());
            assert!(analysis.univariate_quadratic_residuals()[1].is_some());
            assert!(analysis.quadratic_residuals()[1].is_some());
            assert_eq!(analysis.evaluate_residuals(&context).unwrap().len(), 3);
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                let rows = isolate_univariate_polynomial_roots_with_config(
                    &analysis,
                    RootIsolationConfig {
                        policy,
                        ..Default::default()
                    },
                );
                let replay =
                    represent_univariate_algebraic_roots_from_reports(&analysis, &rows, policy);
                assert_eq!(replay.len(), 3);
                for (row, roots) in replay.iter().zip([vec![1], vec![-1, 1], vec![1]]) {
                    assert_eq!(row.status, AlgebraicRootRepresentationStatus::Represented);
                    assert_eq!(row.roots.len(), roots.len());
                    for (root, value) in row.roots.iter().zip(roots) {
                        assert_selects(root, &int(value));
                    }
                }
            }
        }
        for row in evaluate_residuals(&problem, &context).unwrap() {
            assert_eq!(row.value, int(0));
        }
        for row in problem.constraints {
            assert_eq!(row.residual.dependencies(), [id].into());
            dismantle(row.residual);
        }
    });
}

/// Keep the scalar work of the borrowed walkers stable across short
/// expressions and stack spills. Guarded powers also pay for domain proofs.
#[cfg(feature = "dispatch-trace")]
#[test]
fn borrowed_traversal_dispatch() {
    use hyperreal::dispatch_trace;
    use hypersolve::{ProblemAnalysis, isolate_univariate_polynomial_expr};
    let mut problem = Problem::default();
    let x = Expr::anonymous_symbol(problem.add_variable("x", int(0)).into());
    let nest = |e| (0..64).fold(e, |e, _| Expr::zero() - e);
    for (e, facts, products, sums) in [
        (
            (x.clone() * Expr::int(3) - Expr::int(2)) / Expr::int(2),
            5,
            3,
            2,
        ),
        ((x.clone().powi(2) - Expr::int(3)) / Expr::int(2), 4, 10, 7),
        (nest(x.clone().powi(2) - Expr::int(1)), 65, 10, 199),
    ] {
        let mut model = problem.clone();
        model.add_constraint(Constraint::equality("row", e));
        dispatch_trace::reset();
        dispatch_trace::with_recording(|| ProblemAnalysis::try_from(&model).unwrap());
        let trace = dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count("real", "detailed_facts", "exact-rational"),
            facts
        );
        assert_eq!(trace.path_count("real", "mul", "exact-rational"), products);
        assert_eq!(trace.path_count("real", "add", "same-symbolic-basis"), sums);
    }
    let deep = nest(x.clone());
    let bindings = [(hypersolve::SymbolId(0), int(3))].into();
    dispatch_trace::reset();
    let value = dispatch_trace::with_recording(|| deep.eval_real(&bindings).unwrap());
    let trace = dispatch_trace::take_trace();
    assert_eq!(value, int(3));
    assert_eq!(trace.path_count("real", "sub", "same-symbolic-basis"), 64);
    for (e, comparisons) in [
        (deep, 10),
        (x.clone() / nest(Expr::int(2)), 10),
        (x.clone() * x.clone().powi(0), 8),
        (x.clone() * (x.clone().powi(2) + Expr::int(1)).powi(0), 18),
    ] {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            dispatch_trace::reset();
            dispatch_trace::with_recording(|| {
                isolate_univariate_polynomial_expr(0, &e, &problem, policy)
            });
            let trace = dispatch_trace::take_trace();
            assert_eq!(
                trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                comparisons
            );
        }
    }
}

/// Preflight must visit the deepest divisor before its enclosing
/// square root. Read the paths before dismantling the owned spine.
#[test]
fn deep_domain_preflight() {
    use hypersolve::{DomainCheckKind, EvaluationContext, certify_candidate_domains};
    on_small_stack(|| {
        let mut problem = Problem::default();
        problem.add_constraint(Constraint::equality(
            "deep guards",
            nested((Expr::int(1) / Expr::int(4)).sqrt()),
        ));
        let prefix = format!("${}.arg", ".right".repeat(2048));
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let report =
                certify_candidate_domains(&problem, &EvaluationContext::default(), policy).unwrap();
            assert!(report.all_checks_certified_valid());
            let [divisor, sqrt] = report.checks.as_slice() else {
                panic!("expected a denominator and a radical");
            };
            assert_eq!(divisor.expression_path, format!("{prefix}.right"));
            assert_eq!(divisor.kind, DomainCheckKind::DivisionDenominatorNonZero);
            assert!(
                matches!(&divisor.status, hypersolve::DomainCheckStatus::Evaluated { operand, .. } if *operand == int(4))
            );
            assert_eq!(sqrt.expression_path, prefix);
            assert_eq!(sqrt.kind, DomainCheckKind::SqrtOperandNonNegative);
            assert!(
                matches!(&sqrt.status, hypersolve::DomainCheckStatus::Evaluated { operand, .. } if *operand == q(1, 4))
            );
        }
        dismantle(problem.constraints.pop().unwrap().residual);
    });
}
