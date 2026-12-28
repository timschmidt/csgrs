//! Exercise normalized residual values, their signs and failures from expression evaluation.

use hyperphysics::{DiagnosticStatus, HypersolveResidualReplayReport, Real};
use hypersolve::{Constraint, Expr, Problem, SymbolId};
use proptest::prelude::*;

/// Convert fixture integers to exact candidate values.
fn r(value: i64) -> Real {
    value.into()
}

/// The value 3 exactly satisfies x² − 9 = 0.
#[test]
fn hypersolve_residual_replay_certifies_zero_candidate() {
    let mut problem = Problem::default();
    problem.add_variable("x", r(3));
    let x = Expr::symbol(SymbolId(0), "x");
    problem.add_constraint(Constraint::equality(
        "x squared minus nine",
        (x.clone() * x) - Expr::int(9),
    ));

    let report = HypersolveResidualReplayReport::replay(&problem).unwrap();

    assert_eq!(report.variable_count, 1);
    assert_eq!(report.residuals.len(), 1);
    assert_eq!(report.residuals[0].value, Real::zero());
    assert_eq!(report.status, DiagnosticStatus::Exact);
    assert!(report.all_residuals_zero());
}

/// An exact nonzero row retains its sign and a successful dense projection.
#[test]
fn hypersolve_residual_replay_keeps_nonzero_residual_visible() {
    let mut problem = Problem::default();
    problem.add_variable("x", r(2));
    let x = Expr::symbol(SymbolId(0), "x");
    problem.add_constraint(Constraint::equality("x minus three", x - Expr::int(3)));

    let report = HypersolveResidualReplayReport::replay(&problem).unwrap();

    assert_eq!(report.residuals[0].value, r(-1));
    assert_eq!(report.status, DiagnosticStatus::Exact);
    assert!(!report.all_residuals_zero());
    assert!(report.residuals[0].dense_solver_estimate.is_ok());
}

proptest! {
    /// Compare the exact row at the generated binding with the integer difference.
    #[test]
    fn generated_linear_candidate_residual_is_exact(value in -1000_i64..1000_i64, target in -1000_i64..1000_i64) {
        let mut problem = Problem::default();
        problem.add_variable("x", r(value));
        let x = Expr::symbol(SymbolId(0), "x");
        problem.add_constraint(Constraint::equality("x minus target", x - Expr::real(r(target))));

        let report = HypersolveResidualReplayReport::replay(&problem).unwrap();

        prop_assert_eq!(report.residuals[0].value.clone(), r(value - target));
        prop_assert_eq!(report.all_residuals_zero(), value == target);
    }
}

/// Preserve the solver's missing binding and scalar division failures at the public replay boundary.
#[test]
fn residual_replay_exposes_native_failures() {
    use hypersolve::{EvalError, ExprEvalError, SymbolRef};
    use std::error::Error;
    for (expr, expected) in [
        (
            Expr::symbol(SymbolId(7), "missing"),
            ExprEvalError::UnboundSymbol(SymbolRef::new(SymbolId(7), Some("missing".into()))),
        ),
        (
            Expr::int(1) / Expr::int(0),
            ExprEvalError::Hyperreal(hyperreal::Problem::DivideByZero),
        ),
    ] {
        let mut problem = Problem::default();
        problem.add_constraint(Constraint::equality("valid prefix", Expr::int(0)));
        problem.add_constraint(Constraint::equality("invalid", expr));
        let error = HypersolveResidualReplayReport::replay(&problem).unwrap_err();
        let native = error.source().unwrap().downcast_ref::<EvalError>().unwrap();
        assert_eq!(native, &EvalError::Expr(expected.clone()));
        let expression = native
            .source()
            .unwrap()
            .downcast_ref::<ExprEvalError>()
            .unwrap();
        assert_eq!(expression, &expected);
        if let ExprEvalError::Hyperreal(problem) = expected {
            assert_eq!(
                expression
                    .source()
                    .unwrap()
                    .downcast_ref::<hyperreal::Problem>(),
                Some(&problem)
            );
        } else {
            assert!(expression.source().is_none());
        }
    }
}

/// Public row edits must invalidate the zero conclusion in either direction.
#[test]
fn all_zero_checks_current_residual_values() {
    let mut problem = Problem::default();
    problem.add_constraint(Constraint::equality("first", Expr::int(0)));
    problem.add_constraint(Constraint::equality("second", Expr::int(0)));
    let mut report = HypersolveResidualReplayReport::replay(&problem).unwrap();
    report.residuals[1].value = r(1);
    assert!(!report.all_residuals_zero());
    report.residuals[1].value = r(0);
    report.residuals[1].sign = Some(hyperreal::RealSign::Positive);
    assert!(report.all_residuals_zero());
}

/// A strict boundary has zero hinge distance, while certification of the raw row proves a violation.
#[test]
fn zero_normalized_rows_include_strict_boundaries_and_skip_inactive_rows() {
    let mut problem = Problem::default();
    let mut inactive = Constraint::equality("inactive", Expr::symbol(SymbolId(3), "unbound"));
    inactive.active = false;
    problem.add_constraint(inactive);
    let empty = HypersolveResidualReplayReport::replay(&problem).unwrap();
    assert_eq!(empty.status, DiagnosticStatus::Exact);
    assert!(empty.residuals.is_empty() && empty.all_residuals_zero());
    let mut strict = Constraint::equality("strict", Expr::int(0));
    strict.kind = hypersolve::ConstraintKind::GreaterThan;
    problem.add_constraint(strict);
    let report = HypersolveResidualReplayReport::replay(&problem).unwrap();
    assert_eq!(report.residuals.len(), 1);
    assert_eq!(report.residuals[0].name, "strict");
    assert_eq!(report.residuals[0].value, Real::zero());
    assert!(report.all_residuals_zero());
    let certification = hypersolve::certify_candidate(
        &problem.analyze(),
        &hypersolve::context_from_problem(&problem),
    );
    assert!(certification.has_certified_violation());
}

/// A stopped weight leaves the exact sign and unweighted estimate intact across replay.
#[test]
fn cancelled_weight_preserves_the_exact_row_and_retries() {
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };
    let flag = Arc::new(AtomicBool::new(false));
    let mut constraint = Constraint::equality("one", Expr::int(1));
    constraint.weight = Real::from(1).sin();
    constraint.weight.abort(flag.clone());
    let mut problem = Problem::default();
    problem.add_constraint(constraint);
    flag.store(true, Ordering::Relaxed);
    let report = HypersolveResidualReplayReport::replay(&problem).unwrap();
    assert_eq!(report.status, DiagnosticStatus::Exact);
    let row = &report.residuals[0];
    assert_eq!(row.value, Real::one());
    assert_eq!(row.dense_solver_estimate, Ok(1.0));
    assert_eq!(
        row.weighted_dense_solver_estimate,
        Err(hypersolve::DenseEstimateError::Cancelled)
    );
    flag.store(false, Ordering::Relaxed);
    let retry = HypersolveResidualReplayReport::replay(&problem).unwrap();
    let estimate = retry.residuals[0].weighted_dense_solver_estimate.unwrap();
    assert!(estimate > 0.84 && estimate < 0.85);
}
