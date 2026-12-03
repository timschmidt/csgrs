//! Candidate provenance and limits for active univariate quadratics sharing solver symbols.

use hyperreal::Real;
use hypersolve::{
    ActiveSetQuadraticCandidateStatus, ActiveSetQuadraticRegenerationConfig,
    ActiveSetQuadraticRegenerationStatus as Status, Constraint, EvaluationContext, Expr, Problem,
    SymbolId, regenerate_active_set_quadratic_candidates,
};

/// Replay x²=1 alongside the same equation and verify every reported assignment against the final binding.
#[test]
fn repeated_source_rows_cannot_overwrite_a_selected_root() {
    let mut problem = Problem::default();
    let x: SymbolId = problem.add_variable("x", Real::zero()).into();
    let equation = Expr::anonymous_symbol(x).powi(2) - Expr::int(1);
    for name in ["first", "second"] {
        problem.add_constraint(Constraint::equality(name, equation.clone()));
    }
    let original = EvaluationContext::default();
    for limit in [4, 2] {
        let report = regenerate_active_set_quadratic_candidates(
            &problem.analyze(),
            &original,
            &[true; 2],
            ActiveSetQuadraticRegenerationConfig {
                max_candidates: limit,
                ..Default::default()
            },
        );
        assert_eq!(report.status, Status::Certified);
        assert_eq!(report.direct_solutions.len(), 2);
        for candidate in &report.candidates {
            assert_eq!(
                candidate.status,
                ActiveSetQuadraticCandidateStatus::Certified
            );
            for assignment in &candidate.assignments {
                assert_eq!(
                    candidate.candidate.bindings().get(&x),
                    Some(&assignment.value)
                );
            }
            assert_eq!(candidate.assignments.len(), 1);
            assert_eq!(candidate.assignments[0].constraint_index, 0);
            assert_eq!(candidate.audit.consistent_rows, 2);
        }
        assert_eq!(report.candidates.len(), 2);
        let roots: Vec<_> = report
            .candidates
            .iter()
            .map(|candidate| candidate.assignments[0].value.clone())
            .collect();
        assert_eq!(roots, [Real::one(), -Real::one()]);
    }
    assert!(original.bindings().is_empty());
}

/// An empty factor makes the joint real solution set empty even with a zero candidate budget.
#[test]
fn rootless_row_precedes_product_budget_and_keeps_its_source_index() {
    let mut problem = Problem::default();
    let x = Expr::anonymous_symbol(problem.add_variable("x", Real::zero()).into());
    let y = Expr::anonymous_symbol(problem.add_variable("y", Real::zero()).into());
    problem.add_constraint(Constraint::equality("two roots", x.powi(2) - Expr::int(1)));
    problem.add_constraint(Constraint::equality(
        "no real root",
        y.powi(2) + Expr::int(1),
    ));
    for limit in [0, 2] {
        let report = regenerate_active_set_quadratic_candidates(
            &problem.analyze(),
            &EvaluationContext::default(),
            &[true; 2],
            ActiveSetQuadraticRegenerationConfig {
                max_candidates: limit,
                ..Default::default()
            },
        );
        assert_eq!(
            report.status,
            Status::NoRealRoots {
                constraint_index: 1
            }
        );
        assert!(report.candidates.is_empty());
        assert_eq!(report.direct_solutions.len(), 2);
        assert!(report.direct_solutions[1].roots.is_empty());
    }
}

/// A double root restricts an earlier two-root generator. Recheck every other row at that root.
#[test]
fn tightest_generator_keeps_source_index_and_replays_other_rows() {
    for repeated_first in [false, true] {
        for double_root in [1, 3] {
            let mut problem = Problem::default();
            let x: SymbolId = problem.add_variable("x", Real::zero()).into();
            let x_expr = Expr::anonymous_symbol(x);
            let two = x_expr.clone().powi(2) - Expr::int(1);
            let one = (x_expr - Expr::int(double_root)).powi(2);
            let rows = if repeated_first {
                [one, two]
            } else {
                [two, one]
            };
            for row in rows {
                problem.add_constraint(Constraint::equality("same label", row));
            }
            let report = regenerate_active_set_quadratic_candidates(
                &problem.analyze(),
                &EvaluationContext::default(),
                &[true; 2],
                ActiveSetQuadraticRegenerationConfig {
                    max_candidates: 1,
                    ..Default::default()
                },
            );
            assert_eq!(report.direct_solutions.len(), 2);
            assert_eq!(report.candidates.len(), 1);
            let candidate = &report.candidates[0];
            assert_eq!(candidate.assignments.len(), 1);
            let assignment = &candidate.assignments[0];
            assert_eq!(assignment.constraint_index, usize::from(!repeated_first));
            assert_eq!(assignment.root_index, 0);
            assert_eq!(assignment.value, Real::from(double_root));
            assert_eq!(
                candidate.candidate.bindings().get(&x),
                Some(&assignment.value)
            );
            assert_eq!(
                candidate.audit.violation_rows,
                usize::from(double_root != 1)
            );
            assert_eq!(
                report.status,
                if double_root == 1 {
                    Status::Certified
                } else {
                    Status::RejectedCandidate
                }
            );
        }
    }
}

/// Distinguish an inapplicable generator, an unrepresentable report vector, and product overflow.
#[test]
fn product_capacity_and_count_limit_have_distinct_outcomes() {
    let mut problem = Problem::default();
    let config = ActiveSetQuadraticRegenerationConfig {
        max_candidates: usize::MAX,
        ..Default::default()
    };
    let base = EvaluationContext::default();
    assert_eq!(
        regenerate_active_set_quadratic_candidates(&problem.analyze(), &base, &[], config.clone())
            .status,
        Status::NoCandidates
    );
    for i in 0..usize::BITS {
        let x = Expr::anonymous_symbol(problem.add_variable(i.to_string(), Real::zero()).into());
        problem.add_constraint(Constraint::equality("two roots", x.powi(2) - Expr::int(1)));
        if i >= usize::BITS - 2 {
            let report = regenerate_active_set_quadratic_candidates(
                &problem.analyze(),
                &base,
                &vec![true; problem.constraints.len()],
                config.clone(),
            );
            assert_eq!(
                report.status,
                if i == usize::BITS - 1 {
                    Status::CandidateLimitExceeded
                } else {
                    Status::CandidateStorageUnavailable
                }
            );
            assert!(report.candidates.is_empty());
            assert_eq!(report.direct_solutions.len(), problem.constraints.len());
        }
    }
}

/// Independent symbols keep first-occurrence order and unrelated base bindings on every branch.
#[test]
fn independent_roots_vary_last_symbol_fastest() {
    let mut problem = Problem::default();
    let x: SymbolId = problem.add_variable("x", Real::zero()).into();
    let y: SymbolId = problem.add_variable("y", Real::zero()).into();
    let z: SymbolId = problem.add_variable("z", Real::from(7)).into();
    for (symbol, square) in [(y, 4), (x, 1), (y, 4)] {
        let expr = Expr::anonymous_symbol(symbol).powi(2) - Expr::int(square);
        problem.add_constraint(Constraint::equality("root", expr));
    }
    problem.add_constraint(Constraint::equality(
        "base",
        Expr::anonymous_symbol(z) - Expr::int(7),
    ));
    let base = hypersolve::context_from_problem(&problem);
    let report = regenerate_active_set_quadratic_candidates(
        &problem.analyze(),
        &base,
        &[true; 4],
        ActiveSetQuadraticRegenerationConfig {
            max_candidates: 4,
            ..Default::default()
        },
    );
    assert_eq!(report.status, Status::Certified);
    assert_eq!(report.candidates.len(), 4);
    for (ordinal, (candidate, (yv, xv))) in report
        .candidates
        .iter()
        .zip([(2, 1), (2, -1), (-2, 1), (-2, -1)])
        .enumerate()
    {
        assert_eq!(candidate.audit.consistent_rows, 4);
        assert_eq!(candidate.assignments.len(), 2);
        for (index, (symbol, value, root_index)) in [(y, yv, ordinal / 2), (x, xv, ordinal % 2)]
            .into_iter()
            .enumerate()
        {
            let assignment = &candidate.assignments[index];
            assert_eq!(
                (
                    assignment.symbol,
                    assignment.constraint_index,
                    assignment.root_index
                ),
                (symbol, index, root_index)
            );
            assert_eq!(assignment.value, Real::from(value));
            assert_eq!(
                candidate.candidate.bindings().get(&symbol),
                Some(&assignment.value)
            );
        }
        assert_eq!(candidate.candidate.bindings().get(&z), Some(&Real::from(7)));
    }
    assert_eq!(base.bindings().get(&y), Some(&Real::zero()));
}
