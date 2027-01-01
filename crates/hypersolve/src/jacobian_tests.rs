//! Check dense proposals against known slopes, exact bindings and projection failures.

use super::{FiniteDifferenceConfig, finite_difference_jacobian};
use crate::eval::EvalError;
use crate::{Constraint, EvaluationContext, Expr, Problem, SymbolId, context_from_problem};
use hyperreal::Real;

/// Check signed displacements of a quadratic against its exact forward difference.
#[test]
fn finite_differences_follow_rebound_context_coordinates() {
    let mut problem = Problem::default();
    problem.add_variable("x", Real::one());
    problem.add_constraint(Constraint::equality(
        "square",
        Expr::symbol(SymbolId(0), "x").powi(2),
    ));
    let mut context = context_from_problem(&problem);
    for center in [1, 3, -3, 0, -1] {
        context.bind(SymbolId(0), Real::from(center));
        for step in [1, -1] {
            let run = || {
                finite_difference_jacobian(
                    &problem,
                    &context,
                    FiniteDifferenceConfig {
                        step: Real::from(step),
                    },
                )
                .unwrap()
            };
            #[cfg(feature = "dispatch-trace")]
            let matrix = {
                hyperreal::dispatch_trace::reset();
                let matrix = hyperreal::dispatch_trace::with_recording(run);
                let trace = hyperreal::dispatch_trace::take_trace();
                // This numerical proposal must not introduce proof decisions.
                assert_eq!(trace.layer_count("hyperlimit"), 0);
                assert_eq!(trace.operation_count("real", "add"), 1);
                assert_eq!(trace.operation_count("real", "mul"), 2);
                assert_eq!(trace.operation_count("real", "powi"), 2);
                assert_eq!(trace.operation_count("real", "structural_facts"), 2);
                eprintln!("JACOBIAN_TRACE {center} {step} {trace:?}");
                matrix
            };
            #[cfg(not(feature = "dispatch-trace"))]
            let matrix = run();
            // ((c+h)^2-c^2)/h = 2*c+h. Every value is exactly binary representable.
            let expected = f64::from(2 * center + step);
            assert_eq!(matrix.len(), 1);
            assert_eq!(matrix[0].len(), 1);
            eprintln!("center={center} step={step}: observed={:?}", matrix[0][0]);
            assert_eq!(matrix[0][0].to_bits(), expected.to_bits());
        }
    }
    assert_eq!(problem.variables[0].value, Real::one());
}

/// A rebound coordinate drives the weighted row while fixed and unused columns stay zero.
#[test]
fn context_perturbation_preserves_fixed_unused_and_inactive_roles() {
    let mut problem = Problem::default();
    problem.add_variable("x", Real::one());
    problem.add_variable("fixed", Real::from(2));
    problem.variables[1].fixed = true;
    problem.add_variable("unused", Real::from(4));
    let x = Expr::symbol(SymbolId(0), "x");
    let mut row = Constraint::equality(
        "weighted square",
        x.clone().powi(2) + Expr::symbol(SymbolId(1), "fixed"),
    );
    row.weight = Real::from(2);
    problem.add_constraint(row);
    let mut inactive = Constraint::equality("inactive", x);
    inactive.active = false;
    problem.add_constraint(inactive);
    let mut context = EvaluationContext::default();
    context.bind(SymbolId(0), Real::from(3));
    context.bind(SymbolId(1), Real::from(10));
    let before = context.clone();
    let matrix = finite_difference_jacobian(
        &problem,
        &context,
        FiniteDifferenceConfig { step: Real::one() },
    )
    .unwrap();
    // 2 * ((4^2+10)-(3^2+10)) = 14; fixed and unused columns remain zero.
    assert_eq!(matrix.len(), 1);
    assert_eq!(matrix[0].len(), 3);
    assert_eq!(matrix[0][0].to_bits(), 14.0_f64.to_bits());
    assert_eq!(matrix[0][1].to_bits(), 0.0_f64.to_bits());
    assert_eq!(matrix[0][2].to_bits(), 0.0_f64.to_bits());
    assert_eq!(context.bindings(), before.bindings());
    assert_eq!(context.generation(), before.generation());
    assert!(!context.bindings().contains_key(&SymbolId(2)));
}

/// An absent symbol in an active expression fails during baseline replay.
#[test]
fn missing_used_binding_still_fails_before_perturbation() {
    let mut problem = Problem::default();
    problem.add_variable("x", Real::one());
    problem.add_constraint(Constraint::equality(
        "used but unbound",
        Expr::symbol(SymbolId(0), "x"),
    ));
    let result = finite_difference_jacobian(
        &problem,
        &EvaluationContext::default(),
        FiniteDifferenceConfig { step: Real::one() },
    );
    assert!(matches!(
        result,
        Err(crate::eval::EvalError::Expr(
            crate::symbolic::ExprEvalError::UnboundSymbol(_)
        ))
    ));
}

/// The proposal boundary must retain every active row or report its unavailable projection.
#[test]
fn an_unprojectable_row_cannot_disappear_from_the_proposal() {
    let huge = Real::from(2).powi_i64(1024).unwrap();
    let mut problem = Problem::default();
    problem.add_variable("x", Real::zero());
    problem.add_constraint(Constraint::equality("fits", Expr::int(0)));
    problem.add_constraint(Constraint::equality("too large", Expr::real(huge.clone())));
    let context = context_from_problem(&problem);
    assert!(matches!(
        finite_difference_jacobian(
            &problem,
            &context,
            FiniteDifferenceConfig { step: Real::one() }
        ),
        Err(EvalError::DenseSolverEstimateUnavailable(_))
    ));
    let report = crate::solve_damped_least_squares(crate::SolverState {
        problem,
        config: Default::default(),
    });
    assert_eq!(report.reason, crate::ConvergenceReason::EvaluationFailed);
    assert_eq!(report.residuals.len(), 2);
    assert_eq!(report.residuals[1].value, huge);
    assert_eq!(report.residuals[0].weighted_dense_solver_estimate, Ok(0.0));
    assert_eq!(
        report.residuals[1].weighted_dense_solver_estimate,
        Err(crate::DenseEstimateError::Unavailable)
    );
    assert!(report.linear_reports.is_empty());
}

/// A perturbed residual can overflow the adapter even when its baseline is representable.
#[test]
fn perturbed_row_projection_failure_does_not_shift_the_next_row() {
    let mut problem = Problem::default();
    problem.add_variable("x", Real::zero());
    let x = Expr::symbol(SymbolId(0), "x");
    let huge = Real::from(2).powi_i64(1024).unwrap();
    problem.add_constraint(Constraint::equality(
        "overflows at one",
        Expr::real(huge) * x.clone(),
    ));
    problem.add_constraint(Constraint::equality("still finite", x));
    let jacobian = finite_difference_jacobian(
        &problem,
        &context_from_problem(&problem),
        FiniteDifferenceConfig { step: Real::one() },
    );
    assert!(
        matches!(jacobian, Err(EvalError::DenseSolverEstimateUnavailable(_))),
        "unexpected result {jacobian:?}"
    );
}

/// A step needs a finite nonzero projection, and the projected difference quotient must be finite.
#[test]
fn zero_underflow_and_overflow_are_finite_difference_failures() {
    let mut problem = Problem::default();
    problem.add_variable("x", Real::zero());
    let x = Expr::symbol(SymbolId(0), "x");
    problem.add_constraint(Constraint::equality("x", x.clone()));
    let ctx = context_from_problem(&problem);
    for step in [Real::zero(), Real::from(2).powi_i64(-1100).unwrap()] {
        assert!(matches!(
            finite_difference_jacobian(&problem, &ctx, FiniteDifferenceConfig { step }),
            Err(EvalError::DenseSolverEstimateUnavailable(_))
        ));
    }
    // Each endpoint fits binary64, but the slope does not.
    let h = Real::from(2).powi_i64(1023).unwrap();
    problem.constraints[0].residual =
        Expr::real(h.clone()) * (Expr::int(2) * x.clone() - Expr::int(1));
    assert!(matches!(
        finite_difference_jacobian(&problem, &ctx, FiniteDifferenceConfig { step: Real::one() }),
        Err(EvalError::DenseSolverEstimateUnavailable(_))
    ));
    // Scaling the same endpoint difference by two gives the representable slope 2^1023.
    problem.constraints[0].residual = Expr::real(h) * (x - Expr::int(1));
    let slopes = finite_difference_jacobian(
        &problem,
        &ctx,
        FiniteDifferenceConfig {
            step: Real::from(2),
        },
    )
    .unwrap();
    assert_eq!(slopes, vec![vec![2.0_f64.powi(1023)]]);
}

/// A cancelled weighted derivative must reach the caller without a second
/// residual replay or a forward perturbation.
#[test]
fn cancelled_symbolic_projection_prevents_fallback() {
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };
    let stop = Arc::new(AtomicBool::new(false));
    let mut problem = Problem::default();
    problem.add_variable("x", Real::one());
    let mut row = Constraint::equality("x", Expr::symbol(SymbolId(0), "x"));
    row.weight = Real::from(1).sin();
    row.weight.abort(stop.clone());
    problem.add_constraint(row);
    let analysis = problem.analyze();
    let context = context_from_problem(&problem);
    stop.store(true, Ordering::Relaxed);
    let run = || super::proposal_jacobian(&analysis, &context);
    #[cfg(feature = "dispatch-trace")]
    {
        use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
        reset();
        assert_eq!(with_recording(run), Err(EvalError::Cancelled));
        let trace = take_trace();
        assert_eq!(trace.operation_count("real", "add"), 0);
        assert_eq!(trace.operation_count("real", "mul"), 1);
        assert_eq!(trace.operation_count("real", "structural_facts"), 0);
    }
    #[cfg(not(feature = "dispatch-trace"))]
    assert_eq!(run(), Err(EvalError::Cancelled));
    stop.store(false, Ordering::Relaxed);
    let slope = run().unwrap()[0][0];
    assert!(slope > 0.84 && slope < 0.85);
}

/// Structural zeros still belong to an active weighted row. Check the
/// same stop on a constant row, a satisfied hinge and a fixed column.
#[test]
fn stopped_weight_survives_zero_row_shortcuts() {
    use crate::ConstraintKind;
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };
    let x = Expr::symbol(SymbolId(0), "x");
    for (expression, kind, fixed) in [
        (Expr::int(1), ConstraintKind::Equality, false),
        (x.clone(), ConstraintKind::GreaterOrEqual, false),
        (x, ConstraintKind::Equality, true),
    ] {
        let stop = Arc::new(AtomicBool::new(false));
        let mut problem = Problem::default();
        problem.add_variable("x", Real::one());
        problem.variables[0].fixed = fixed;
        let mut row = Constraint::equality("weighted", expression);
        row.kind = kind;
        row.weight = Real::from(2);
        row.weight.abort(stop.clone());
        problem.add_constraint(row);
        let context = context_from_problem(&problem);
        let analysis = problem.analyze();
        let proposals = || {
            [
                super::symbolic_jacobian(&problem, &context),
                super::symbolic_jacobian_with_analysis(&analysis, &context),
                super::proposal_jacobian(&analysis, &context),
                finite_difference_jacobian(&problem, &context, FiniteDifferenceConfig::default()),
            ]
        };
        stop.store(true, Ordering::Relaxed);
        #[cfg(feature = "dispatch-trace")]
        {
            // No column needs a derivative. A fallback to a weighted
            // residual would multiply even when its value is zero.
            hyperreal::dispatch_trace::reset();
            let result = hyperreal::dispatch_trace::with_recording(|| {
                super::proposal_jacobian(&analysis, &context)
            });
            let trace = hyperreal::dispatch_trace::take_trace();
            assert_eq!(result, Err(EvalError::Cancelled));
            assert_eq!(trace.operation_count("real", "mul"), 0);
            assert_eq!(trace.layer_count("hyperlimit"), 0);
        }
        for result in proposals() {
            assert_eq!(result, Err(EvalError::Cancelled), "{kind:?} fixed={fixed}");
        }
        stop.store(false, Ordering::Relaxed);
        let slope = if fixed { 2.0 } else { 0.0 };
        for (result, expected) in proposals().into_iter().zip([slope, slope, 0.0, 0.0]) {
            assert_eq!(result.unwrap(), [vec![expected]]);
        }
        problem.constraints[0].active = false;
        stop.store(true, Ordering::Relaxed);
        assert!(
            super::symbolic_jacobian_with_analysis(&problem.analyze(), &context)
                .unwrap()
                .is_empty()
        );
    }
}
