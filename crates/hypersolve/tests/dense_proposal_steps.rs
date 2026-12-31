//! Dense solver regressions for free directions, bounded updates and numerical stopping tests.

#[path = "../../hyperreal/tests/support/real_order.rs"]
mod fixture_order;
use fixture_order::real_order;

use hyperreal::Real;
use hypersolve::{
    Constraint, ConvergenceReason, Expr, Problem, ProposalEngineKind, SolverConfig, SolverState,
    SymbolId, solve_damped_least_squares,
};

/// A coupled affine objective distinguishes inverse BFGS from inverse DFP.
/// At the origin the gradient is (-1, 0). The first unit step gives y = (1, 1).
/// The inverse BFGS matrix `[[2, -1], [-1, 1]]` applied to the negative
/// gradient gives the step (1, -1), reaching the unique zero (2, -1).
#[test]
fn bfgs_takes_the_coupled_second_step() {
    let mut problem = Problem::default();
    problem.add_variable("x", Real::zero());
    problem.add_variable("y", Real::zero());
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    problem.add_constraint(Constraint::equality("x+y-1", x + y.clone() - Expr::int(1)));
    problem.add_constraint(Constraint::equality("y+1", y + Expr::int(1)));
    let report = solve_damped_least_squares(SolverState {
        problem,
        config: SolverConfig {
            proposal_engine: ProposalEngineKind::Bfgs,
            damping: Real::from(4),
            max_iterations: 3,
            residual_tolerance: Real::zero(),
            step_tolerance: Real::zero(),
            ..Default::default()
        },
    });
    assert_eq!(report.reason, ConvergenceReason::Converged);
    assert_eq!(report.iterations, 2);
    assert_eq!(report.linear_reports.len(), 2);
    assert_eq!(report.residuals.len(), 2);
    assert!(report.residuals.iter().all(|row| row.value == Real::zero()));
}

/// The Euclidean length of a one-coordinate residual or step is its magnitude
/// even when its square exceeds binary64 range or rounds to zero.
#[test]
fn stopping_tests_handle_squares_outside_binary64_range() {
    for (exponent, expected_iterations) in [(-600, 1), (600, 0)] {
        let magnitude = Real::from(2).powi_i64(exponent).unwrap();
        let mut problem = Problem::default();
        problem.add_variable("x", Real::zero());
        problem.add_constraint(Constraint::equality(
            "displacement",
            Expr::symbol(SymbolId(0), "x") - Expr::real(magnitude.clone()),
        ));
        let tolerance = if expected_iterations == 0 {
            magnitude.clone()
        } else {
            Real::zero()
        };
        let report = solve_damped_least_squares(SolverState {
            problem,
            config: SolverConfig {
                damping: Real::zero(),
                step_tolerance: Real::zero(),
                residual_tolerance: tolerance,
                ..Default::default()
            },
        });
        assert_eq!(report.reason, ConvergenceReason::Converged);
        assert_eq!(report.iterations, expected_iterations);
        assert_eq!(report.linear_reports.len(), expected_iterations);
        assert_eq!(
            report.residuals[0].value,
            if expected_iterations == 0 {
                -magnitude
            } else {
                Real::zero()
            }
        );
    }
}

/// A missing binary64 configuration value fails explicitly for each numerical control.
#[test]
fn unprojectable_configuration_is_reported() {
    let huge = Real::from(2).powi_i64(1024).unwrap();
    for config in [
        SolverConfig {
            damping: huge.clone(),
            ..Default::default()
        },
        SolverConfig {
            step_tolerance: huge.clone(),
            ..Default::default()
        },
        SolverConfig {
            residual_tolerance: huge,
            ..Default::default()
        },
    ] {
        let report = solve_damped_least_squares(SolverState {
            problem: Problem::default(),
            config,
        });
        assert_eq!(report.reason, ConvergenceReason::EvaluationFailed);
        assert_eq!(report.iterations, 0);
        assert!(report.linear_reports.is_empty());
    }
}

/// A bounded dense step cannot ignore an unrepresentable required lower bound or
/// replace an unrepresentable starting coordinate by zero.
#[test]
fn projected_update_fails_without_losing_the_last_evaluated_rows() {
    let huge = Real::from(2).powi_i64(1024).unwrap();
    for bounded in [true, false] {
        let mut problem = Problem::default();
        let start = if bounded { Real::zero() } else { huge.clone() };
        problem.add_variable("x", start.clone());
        if bounded {
            problem.variables[0].lower = Some(huge.clone());
        }
        let x = Expr::symbol(SymbolId(0), "x");
        problem.add_constraint(Constraint::equality(
            "x-start-1",
            x - Expr::real(start) - Expr::int(1),
        ));
        let report = solve_damped_least_squares(SolverState {
            problem,
            config: SolverConfig {
                damping: Real::zero(),
                ..Default::default()
            },
        });
        assert_eq!(report.reason, ConvergenceReason::EvaluationFailed);
        assert_eq!(report.residuals[0].value, Real::from(-1));
        assert_eq!(report.linear_reports.len(), 1);
    }
}

/// A terminal approximation of equality at a bound cannot authorize an exact
/// affine seed or prove that exactly one of two quadratic roots is admissible.
#[test]
fn exact_preprocessing_requires_decided_bound_membership() {
    let t = Real::e();
    let zero = (Real::from(2) * &t).sin() - Real::from(2) * t.clone().sin() * t.cos();
    for (quadratic, lower_bound) in [(false, false), (true, false), (true, true)] {
        let mut problem = Problem::default();
        problem.add_variable("x", Real::one());
        if lower_bound {
            problem.variables[0].lower = Some(zero.clone());
        } else {
            problem.variables[0].upper = Some(zero.clone());
        }
        let x = Expr::symbol(SymbolId(0), "x");
        let row = if quadratic {
            x.clone() * (x - Expr::int(1))
        } else {
            x
        };
        problem.add_constraint(Constraint::equality("seed", row));
        let report = solve_damped_least_squares(SolverState {
            problem,
            config: SolverConfig {
                max_iterations: 0,
                proposal_engine: ProposalEngineKind::ModifiedNewtonLeastSquares,
                ..Default::default()
            },
        });
        assert_eq!(report.preprocessing.affine_seed_assignments, 0);
        assert_eq!(report.preprocessing.quadratic_seed_assignments, 0);
        assert_eq!(
            report.preprocessing.rejected_quadratic_seed_assignments,
            usize::from(quadratic)
        );
        assert_eq!(
            report.preprocessing.rejected_affine_seed_assignments,
            usize::from(!quadratic)
        );
    }
}

/// A huge bound that cannot constrain the proposed step and an untouched
/// unprojectable coordinate must still allow the active component to move.
#[test]
fn nonbinding_bounds_and_unchanged_variables_preserve_the_step() {
    let huge = Real::from(2).powi_i64(1024).unwrap();
    for fixed in [false, true] {
        let mut problem = Problem::default();
        problem.add_variable("x", Real::zero());
        problem.variables[0].lower = Some(-huge.clone());
        problem.variables[0].upper = Some(huge.clone());
        problem.add_variable("unchanged", huge.clone());
        problem.variables[1].fixed = fixed;
        problem.variables[1].lower = Some(huge.clone());
        let x = Expr::symbol(SymbolId(0), "x");
        let unused = Expr::symbol(SymbolId(1), "unchanged");
        problem.add_constraint(Constraint::equality("x-1", x - Expr::int(1)));
        problem.add_constraint(Constraint::equality(
            "unchanged-start",
            unused - Expr::real(huge.clone()),
        ));
        let report = solve_damped_least_squares(SolverState {
            problem,
            config: SolverConfig {
                proposal_engine: ProposalEngineKind::Bfgs,
                damping: Real::from(4),
                ..Default::default()
            },
        });
        assert_eq!(report.reason, ConvergenceReason::Converged);
        assert_eq!(report.iterations, 1);
        assert!(report.residuals.iter().all(|row| row.value == Real::zero()));
    }
}

/// Finite coordinates and finite steps may overflow while being added.
/// Report the arithmetic failure with the last replayed exact residual.
#[test]
fn nonfinite_coordinate_sum_stops_the_proposal() {
    let large = Real::from(2).powi_i64(1023).unwrap();
    let mut problem = Problem::default();
    problem.add_variable("x", large.clone());
    let x = Expr::symbol(SymbolId(0), "x");
    problem.add_constraint(Constraint::equality(
        "x-2*start",
        x - Expr::real(large.clone()) - Expr::real(large.clone()),
    ));
    let report = solve_damped_least_squares(SolverState {
        problem,
        config: SolverConfig {
            damping: Real::zero(),
            ..Default::default()
        },
    });
    assert_eq!(report.reason, ConvergenceReason::NonFiniteLinearArithmetic);
    assert_eq!(report.residuals[0].value, -large);
    assert_eq!(report.linear_reports.len(), 1);
}

/// The drag residual is w*(x-target). Distinct exact integers above 2^53 can
/// have the same binary64 projection even though their displacement is one.
#[test]
fn drag_evaluates_the_difference_before_projecting() {
    let start = Real::from(2).powi_i64(60).unwrap();
    let mut problem = Problem::default();
    let variable = problem.add_variable("x", start.clone());
    let report = solve_damped_least_squares(SolverState {
        problem,
        config: SolverConfig {
            proposal_engine: ProposalEngineKind::ModifiedNewtonLeastSquares,
            max_iterations: 1,
            damping: Real::zero(),
            dragged_parameters: vec![hypersolve::DraggedParameterWeight {
                variable,
                target: start + Real::one(),
                weight: Real::one(),
            }],
            ..Default::default()
        },
    });
    assert_eq!(report.preprocessing.dragged_parameter_weights, 1);
    assert_eq!(report.reason, ConvergenceReason::MaxIterations);
    assert_eq!(report.linear_reports.len(), 1);
    assert!(report.residuals.is_empty());
}

/// A valid drag whose weighted residual exceeds binary64 cannot disappear
/// from the convergence test even when all hard constraint rows vanish.
#[test]
fn overflowing_drag_row_stops_before_the_linear_step() {
    let mut problem = Problem::default();
    let variable = problem.add_variable("x", Real::zero());
    problem.add_constraint(Constraint::equality("zero", Expr::int(0)));
    let report = solve_damped_least_squares(SolverState {
        problem,
        config: SolverConfig {
            proposal_engine: ProposalEngineKind::ModifiedNewtonLeastSquares,
            dragged_parameters: vec![hypersolve::DraggedParameterWeight {
                variable,
                target: Real::from(2).powi_i64(1023).unwrap(),
                weight: Real::from(2),
            }],
            ..Default::default()
        },
    });
    assert_eq!(report.reason, ConvergenceReason::EvaluationFailed);
    assert_eq!(report.residuals.len(), 1);
    assert!(report.linear_reports.is_empty());
}

/// An outward-rounded copy of a bound could admit x = 1 and erase the residual.
/// A nonempty interval clips at its exact endpoint. Reversed bounds fail the update.
#[test]
fn dense_updates_respect_bounds_beyond_binary64_resolution() {
    let gap = Real::from(2).powi_i64(-60).unwrap();
    let above = Real::one() + &gap;
    let below = Real::one() - &gap;
    for (start, lower, upper, residual) in [
        (2, Some(above.clone()), None, Some(gap.clone())),
        (0, None, Some(below.clone()), Some(-&gap)),
        (2, Some(above.clone()), Some(above.clone()), Some(gap)),
        (2, Some(above), Some(below), None),
    ] {
        let mut problem = Problem::default();
        problem.add_variable("x", Real::from(start));
        problem.variables[0].lower = lower;
        problem.variables[0].upper = upper;
        problem.add_constraint(Constraint::equality(
            "x minus one",
            Expr::symbol(SymbolId(0), "x") - Expr::int(1),
        ));
        let report = solve_damped_least_squares(SolverState {
            problem,
            config: SolverConfig {
                max_iterations: 2,
                damping: Real::zero(),
                residual_tolerance: Real::zero(),
                step_tolerance: Real::zero(),
                ..Default::default()
            },
        });
        if let Some(expected) = residual {
            assert_eq!(report.residuals[0].value, expected);
        } else {
            assert_eq!(report.reason, ConvergenceReason::EvaluationFailed);
            assert_eq!(report.residuals[0].value, Real::from(start - 1));
        }
    }
}

/// A finite direction may overflow when added in binary64 and still have a
/// representable clipped endpoint. Replay the remaining half-step on either side.
#[test]
fn overflowing_trial_can_reach_a_finite_exact_bound() {
    let large = Real::from(2).powi_i64(1023).unwrap();
    for start in [large.clone(), -large] {
        let half = (&start / Real::from(2)).unwrap();
        let bound = &start + &half;
        let target = &start + &start;
        let mut problem = Problem::default();
        problem.add_variable("x", start.clone());
        if real_order(&start, &Real::zero()).is_gt() {
            problem.variables[0].upper = Some(bound);
        } else {
            problem.variables[0].lower = Some(bound);
        }
        problem.add_constraint(Constraint::equality(
            "x minus target",
            Expr::symbol(SymbolId(0), "x") - Expr::real(target),
        ));
        let report = solve_damped_least_squares(SolverState {
            problem,
            config: SolverConfig {
                max_iterations: 2,
                damping: Real::zero(),
                ..Default::default()
            },
        });
        assert_eq!(report.reason, ConvergenceReason::MaxIterations);
        assert_eq!(report.residuals[0].value, -half);
    }
}

/// The terminal approximation of this trigonometric zero cannot establish
/// which side of the lower bound owns the trial. Preserve the last evaluated row.
#[test]
fn undecided_dense_bound_stops_before_publishing_the_trial() {
    let t = Real::e();
    let lower = (Real::from(2) * &t).sin() - Real::from(2) * t.clone().sin() * t.cos();
    let mut problem = Problem::default();
    problem.add_variable("x", Real::one());
    problem.variables[0].lower = Some(lower);
    problem.add_constraint(Constraint::equality("x", Expr::symbol(SymbolId(0), "x")));
    let report = solve_damped_least_squares(SolverState {
        problem,
        config: SolverConfig {
            damping: Real::zero(),
            ..Default::default()
        },
    });
    assert_eq!(report.reason, ConvergenceReason::EvaluationFailed);
    assert_eq!(report.residuals[0].value, Real::one());
    assert_eq!(report.iterations, 0);
    assert_eq!(report.linear_reports.len(), 1);
}

/// Both trust-region routes need two small dyadic displacements to reach
/// the exact zero. A spurious zero first step would stop at the origin.
#[test]
fn small_dogleg_steps_reach_the_next_residual_evaluation() {
    let radius = Real::from(2).powi_i64(-31).unwrap();
    for engine in [ProposalEngineKind::Dogleg, ProposalEngineKind::PowellHybrid] {
        let mut problem = Problem::default();
        problem.add_variable("x", Real::zero());
        problem.add_constraint(Constraint::equality(
            "small displacement",
            Expr::symbol(SymbolId(0), "x") - Expr::real(&radius + &radius),
        ));
        let report = solve_damped_least_squares(SolverState {
            problem,
            config: SolverConfig {
                proposal_engine: engine,
                damping: radius.clone(),
                max_iterations: 3,
                residual_tolerance: Real::zero(),
                step_tolerance: Real::zero(),
                ..Default::default()
            },
        });
        assert_eq!(report.reason, ConvergenceReason::Converged);
        assert_eq!(report.iterations, 2);
        assert_eq!(report.linear_reports.len(), 2);
        assert!(report.linear_reports.iter().all(|row| row.is_lossy()));
        assert_eq!(report.residuals[0].value, Real::zero());
    }
}

/// The public symbolic matrix includes derivatives with respect to locked
/// coordinates. Only the free-coordinate direction belongs in a solve.
/// With a fixed offset of 3 the remaining equation is x - 1 = 0.
#[test]
fn fixed_columns_do_not_consume_pivots_or_the_trust_radius() {
    use hypersolve::jacobian::{symbolic_jacobian, symbolic_jacobian_with_analysis};
    let mut problem = Problem::default();
    problem.add_variable("offset", Real::from(3));
    problem.variables[0].fixed = true;
    problem.add_variable("x", Real::zero());
    let offset = Expr::symbol(SymbolId(0), "offset");
    let x = Expr::symbol(SymbolId(1), "x");
    problem.add_constraint(Constraint::equality("sum", offset + x - Expr::int(4)));
    let context = hypersolve::context_from_problem(&problem);
    assert_eq!(
        symbolic_jacobian(&problem, &context).unwrap(),
        [vec![1.0, 1.0]]
    );
    assert_eq!(
        symbolic_jacobian_with_analysis(&problem.analyze(), &context).unwrap(),
        [vec![1.0, 1.0]]
    );
    for (engine, limit) in [
        (ProposalEngineKind::DampedLeastSquares, 0),
        (ProposalEngineKind::LevenbergMarquardt, 0),
        (ProposalEngineKind::Sqp, 0),
        (ProposalEngineKind::PowellHybrid, 1),
        (ProposalEngineKind::Dogleg, 1),
        (ProposalEngineKind::Bfgs, 1),
    ] {
        let report = solve_damped_least_squares(SolverState {
            problem: problem.clone(),
            config: SolverConfig {
                proposal_engine: engine,
                damping: Real::from(limit),
                max_iterations: 2,
                residual_tolerance: Real::zero(),
                step_tolerance: Real::zero(),
                ..Default::default()
            },
        });
        assert_eq!(report.reason, ConvergenceReason::Converged, "{engine:?}");
        assert_eq!(report.iterations, 1);
        assert_eq!(report.residuals[0].value, Real::zero());
        assert_eq!(report.linear_reports.len(), 1);
        assert_eq!(report.linear_reports[0].rank_hint, Some(1));
        assert!(report.linear_reports[0].is_lossy());
    }
}

/// A locked middle coordinate must not enter the BFGS secant pair.
/// The free gradient is (-1, 0) then (0, 1), yielding (1, 0) then (1, -1).
#[test]
fn fixed_columns_keep_secant_displacements_in_free_variable_order() {
    let mut problem = Problem::default();
    problem.add_variable("x", Real::zero());
    problem.add_variable("k", Real::one());
    problem.variables[1].fixed = true;
    problem.add_variable("y", Real::zero());
    let x = Expr::symbol(SymbolId(0), "x");
    let k = Expr::symbol(SymbolId(1), "k");
    let y = Expr::symbol(SymbolId(2), "y");
    problem.add_constraint(Constraint::equality("x+y-k", x + y.clone() - k.clone()));
    problem.add_constraint(Constraint::equality("y+k", y + k));
    let report = solve_damped_least_squares(SolverState {
        problem,
        config: SolverConfig {
            proposal_engine: ProposalEngineKind::Bfgs,
            damping: Real::from(4),
            max_iterations: 3,
            residual_tolerance: Real::zero(),
            step_tolerance: Real::zero(),
            ..Default::default()
        },
    });
    assert_eq!(report.reason, ConvergenceReason::Converged);
    assert_eq!(report.iterations, 2);
    assert!(
        report
            .linear_reports
            .iter()
            .all(|step| step.rank_hint == Some(2))
    );
    assert!(report.residuals.iter().all(|r| r.value == Real::zero()));
}

/// A fixed derivative of 2^1024 cannot enter binary64. Falling back to
/// finite differences for x would lose the default increment beside 2^40.
#[test]
fn fixed_columns_do_not_force_a_lossy_difference_fallback() {
    let mut problem = Problem::default();
    problem.add_variable("x", Real::zero());
    problem.add_variable("k", Real::zero());
    problem.variables[1].fixed = true;
    let x = Expr::symbol(SymbolId(0), "x");
    let k = Expr::symbol(SymbolId(1), "k");
    let huge = Real::from(2).powi_i64(1024).unwrap();
    let target = Real::from(2).powi_i64(40).unwrap();
    problem.add_constraint(Constraint::equality(
        "x + huge*k",
        x + Expr::real(huge) * k - Expr::real(target),
    ));
    let context = hypersolve::context_from_problem(&problem);
    assert!(matches!(
        hypersolve::jacobian::symbolic_jacobian_with_analysis(&problem.analyze(), &context),
        Err(hypersolve::EvalError::DenseSolverEstimateUnavailable(_))
    ));
    let report = solve_damped_least_squares(SolverState {
        problem,
        config: SolverConfig {
            damping: Real::zero(),
            max_iterations: 2,
            ..Default::default()
        },
    });
    assert_eq!(report.reason, ConvergenceReason::Converged);
    assert_eq!(report.iterations, 1);
    assert_eq!(report.residuals[0].value, Real::zero());
}

/// A free drag row after a locked coordinate still moves its own variable.
#[test]
fn fixed_columns_preserve_the_drag_target_index() {
    let mut problem = Problem::default();
    problem.add_variable("fixed", Real::from(4));
    problem.variables[0].fixed = true;
    let x = problem.add_variable("x", Real::zero());
    let report = solve_damped_least_squares(SolverState {
        problem,
        config: SolverConfig {
            proposal_engine: ProposalEngineKind::ModifiedNewtonLeastSquares,
            max_iterations: 2,
            damping: Real::zero(),
            dragged_parameters: vec![hypersolve::DraggedParameterWeight {
                variable: x,
                target: Real::from(7),
                weight: Real::one(),
            }],
            ..Default::default()
        },
    });
    assert_eq!(report.reason, ConvergenceReason::Converged);
    assert_eq!(report.iterations, 1);
    assert_eq!(report.preprocessing.dragged_parameter_weights, 1);
    assert_eq!(report.linear_reports[0].rank_hint, Some(1));
}

/// A violated fixed-only row has a nonzero residual and no available step.
#[test]
fn fixed_columns_cannot_move_a_fully_locked_problem() {
    let mut problem = Problem::default();
    problem.add_variable("k", Real::from(3));
    problem.variables[0].fixed = true;
    problem.add_constraint(Constraint::equality(
        "locked",
        Expr::symbol(SymbolId(0), "k"),
    ));
    let report = solve_damped_least_squares(SolverState {
        problem,
        config: SolverConfig {
            damping: Real::zero(),
            max_iterations: 2,
            ..Default::default()
        },
    });
    assert_eq!(report.reason, ConvergenceReason::StepTooSmall);
    assert_eq!(report.iterations, 0);
    assert_eq!(report.residuals[0].value, Real::from(3));
    assert_eq!(report.linear_reports[0].rank_hint, Some(0));
}

/// At x = 0 the free derivative of sqrt(x) is singular. The one-sided
/// difference has slope about 1000, so the next residual is sqrt(0.001) - 1.
#[test]
fn fixed_columns_preserve_the_free_difference_fallback() {
    let mut problem = Problem::default();
    problem.add_variable("k", Real::one());
    problem.variables[0].fixed = true;
    problem.add_variable("x", Real::zero());
    let k = Expr::symbol(SymbolId(0), "k");
    let x = Expr::symbol(SymbolId(1), "x");
    problem.add_constraint(Constraint::equality("root", k + x.sqrt() - Expr::int(2)));
    let context = hypersolve::context_from_problem(&problem);
    assert!(hypersolve::jacobian::symbolic_jacobian(&problem, &context).is_err());
    let report = solve_damped_least_squares(SolverState {
        problem,
        config: SolverConfig {
            damping: Real::zero(),
            max_iterations: 2,
            ..Default::default()
        },
    });
    assert_eq!(report.reason, ConvergenceReason::MaxIterations);
    assert_eq!(report.linear_reports.len(), 2);
    assert!(
        report
            .linear_reports
            .iter()
            .all(|step| step.rank_hint == Some(1))
    );
    let residual = report.residuals[0].weighted_dense_solver_estimate.unwrap();
    assert!((-0.969..-0.967).contains(&residual));
}

/// A stopped sine used to project to zero and terminate the solver at iteration zero.
#[test]
fn interrupted_binding_cannot_satisfy_a_dense_constraint() {
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };
    let flag = Arc::new(AtomicBool::new(false));
    let mut value = Real::from(1).sin();
    value.abort(flag.clone());
    let mut problem = Problem::default();
    problem.add_variable("x", value);
    problem.add_constraint(Constraint::equality("x", Expr::symbol(SymbolId(0), "x")));
    let solve = || {
        solve_damped_least_squares(SolverState {
            problem: problem.clone(),
            config: SolverConfig {
                max_iterations: 1,
                ..Default::default()
            },
        })
    };
    flag.store(true, Ordering::Relaxed);
    let report = solve();
    assert_eq!(report.reason, ConvergenceReason::Cancelled);
    assert_eq!(report.iterations, 0);
    let ctx = hypersolve::context_from_problem(&problem);
    let direct = hypersolve::evaluate_residuals(&problem, &ctx).unwrap();
    let analyzed = problem.analyze().evaluate_residuals(&ctx).unwrap();
    for rows in [&direct, &analyzed, &report.residuals] {
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].name, "x");
        assert_eq!(
            rows[0].dense_solver_estimate,
            Err(hypersolve::DenseEstimateError::Cancelled)
        );
        assert_eq!(
            rows[0].weighted_dense_solver_estimate,
            Err(hypersolve::DenseEstimateError::Cancelled)
        );
    }
    assert!(report.linear_reports.is_empty());
    flag.store(false, Ordering::Relaxed);
    let retry = solve();
    assert_eq!(retry.reason, ConvergenceReason::MaxIterations);
    assert_eq!(retry.linear_reports.len(), 1);
}

/// An interrupted step or derivative must never produce a plausible zero column.
#[test]
fn interrupted_jacobian_inputs_stop_both_proposals() {
    use hypersolve::jacobian::{
        FiniteDifferenceConfig, finite_difference_jacobian, symbolic_jacobian,
        symbolic_jacobian_with_analysis,
    };
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };
    let flag = Arc::new(AtomicBool::new(false));
    let mut step = Real::from(2).ln().unwrap();
    step.abort(flag.clone());
    let mut weight = Real::from(1).sin();
    weight.abort(flag.clone());
    let mut problem = Problem::default();
    problem.add_variable("x", Real::one());
    problem.add_constraint(Constraint::equality("x", Expr::symbol(SymbolId(0), "x")));
    let ctx = hypersolve::context_from_problem(&problem);
    let difference = |p: &Problem| {
        finite_difference_jacobian(p, &ctx, FiniteDifferenceConfig { step: step.clone() })
    };
    flag.store(true, Ordering::Relaxed);
    assert_eq!(difference(&problem), Err(hypersolve::EvalError::Cancelled));
    problem.constraints[0].weight = weight;
    assert_eq!(
        symbolic_jacobian(&problem, &ctx),
        Err(hypersolve::EvalError::Cancelled)
    );
    assert_eq!(
        symbolic_jacobian_with_analysis(&problem.analyze(), &ctx),
        Err(hypersolve::EvalError::Cancelled)
    );
    flag.store(false, Ordering::Relaxed);
    for matrix in [
        difference(&problem),
        symbolic_jacobian(&problem, &ctx),
        symbolic_jacobian_with_analysis(&problem.analyze(), &ctx),
    ] {
        let slope = matrix.unwrap()[0][0];
        assert!(slope > 0.84 && slope < 0.85);
    }
}

/// Every control participates in the numerical proposal, even with a cached projection.
#[test]
fn interrupted_controls_stop_before_iteration() {
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };
    let flag = Arc::new(AtomicBool::new(false));
    let mut value = Real::from(2).ln().unwrap();
    value.abort(flag.clone());
    assert!(value.to_f64_lossy().unwrap() > 0.69);
    flag.store(true, Ordering::Relaxed);
    for config in [
        SolverConfig {
            damping: value.clone(),
            ..Default::default()
        },
        SolverConfig {
            step_tolerance: value.clone(),
            ..Default::default()
        },
        SolverConfig {
            residual_tolerance: value.clone(),
            ..Default::default()
        },
    ] {
        let report = solve_damped_least_squares(SolverState {
            problem: Problem::default(),
            config,
        });
        assert_eq!(report.reason, ConvergenceReason::Cancelled);
    }
}

/// A cancelled drag request can neither vanish as an invalid weight nor return a zero displacement.
#[test]
fn interrupted_drag_stops_before_preprocessing_completes() {
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };
    let flag = Arc::new(AtomicBool::new(false));
    let mut value = Real::from(1).sin();
    value.abort(flag.clone());
    let mut problem = Problem::default();
    let variable = problem.add_variable("x", Real::zero());
    flag.store(true, Ordering::Relaxed);
    for (target, weight) in [(value.clone(), Real::one()), (Real::one(), value)] {
        let report = solve_damped_least_squares(SolverState {
            problem: problem.clone(),
            config: SolverConfig {
                proposal_engine: ProposalEngineKind::ModifiedNewtonLeastSquares,
                dragged_parameters: vec![hypersolve::DraggedParameterWeight {
                    variable,
                    target,
                    weight,
                }],
                ..Default::default()
            },
        });
        assert_eq!(report.reason, ConvergenceReason::Cancelled);
        assert_eq!(report.preprocessing.invalid_dragged_parameter_weights, 0);
        assert!(!report.preprocessing.completed);
    }
}

/// Scaling the exact value can recover a representable estimate after unweighted overflow.
#[test]
fn unweighted_overflow_still_allows_a_finite_weighted_residual() {
    let mut problem = Problem::default();
    let huge = Real::from(2).powi_i64(1024).unwrap();
    let mut row = Constraint::equality("scaled", Expr::real(huge.clone()));
    row.weight = (Real::one() / huge.clone()).unwrap();
    problem.add_constraint(row);
    let ctx = hypersolve::context_from_problem(&problem);
    for rows in [
        hypersolve::evaluate_residuals(&problem, &ctx).unwrap(),
        problem.analyze().evaluate_residuals(&ctx).unwrap(),
    ] {
        assert_eq!(rows[0].value, huge);
        assert_eq!(
            rows[0].dense_solver_estimate,
            Err(hypersolve::DenseEstimateError::Unavailable)
        );
        assert_eq!(rows[0].weighted_dense_solver_estimate, Ok(1.0));
    }
}

/// Coefficient collection and arithmetic may discard a binding's signal.
/// The original expression still demands that leaf, even in a cancelled term.
#[test]
fn source_signals_survive_affine_quadratic_and_nonlinear_replay() {
    use hypersolve::jacobian::{
        FiniteDifferenceConfig, finite_difference_jacobian, symbolic_jacobian,
        symbolic_jacobian_with_analysis,
    };
    use hypersolve::{DenseEstimateError, EvalError, context_from_problem, evaluate_residuals};
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };
    let stop = Arc::new(AtomicBool::new(false));
    let mut binding = Real::from(3);
    binding.abort(stop.clone());
    let mut problem = Problem::default();
    problem.add_variable("x", binding);
    problem.add_variable("y", Real::from(2));
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let ctx = context_from_problem(&problem);
    for (label, expr, expected) in [
        ("identity", x.clone(), 3),
        ("affine", x.clone() + y.clone(), 5),
        ("product", x.clone() * y.clone(), 6),
        ("quadratic", x.clone().powi(2), 9),
        ("cancelled term", x.clone() - x.clone(), 0),
        ("nonlinear", (x.clone() + Expr::int(1)).sqrt(), 2),
    ] {
        stop.store(false, Ordering::Relaxed);
        problem.constraints.clear();
        problem.add_constraint(Constraint::equality(label, expr));
        let analysis = problem.analyze();
        stop.store(true, Ordering::Relaxed);
        let raw = analysis.evaluate_constraint_residual(0, &ctx).unwrap();
        assert_eq!(raw, Real::from(expected));
        let direct = evaluate_residuals(&problem, &ctx).unwrap();
        let analyzed = analysis.evaluate_residuals(&ctx).unwrap();
        for row in [&direct[0], &analyzed[0]] {
            assert_eq!(row.value, Real::from(expected));
            assert_eq!(
                row.dense_solver_estimate,
                Err(DenseEstimateError::Cancelled),
                "{label}"
            );
            assert_eq!(
                row.weighted_dense_solver_estimate,
                Err(DenseEstimateError::Cancelled),
                "{label}"
            );
        }
        for matrix in [
            finite_difference_jacobian(&problem, &ctx, FiniteDifferenceConfig::default()),
            symbolic_jacobian(&problem, &ctx),
            symbolic_jacobian_with_analysis(&analysis, &ctx),
        ] {
            assert_eq!(matrix, Err(EvalError::Cancelled), "{label}");
        }
        let report = solve_damped_least_squares(SolverState {
            problem: problem.clone(),
            config: SolverConfig {
                residual_tolerance: Real::from(10),
                ..Default::default()
            },
        });
        assert_eq!(report.reason, ConvergenceReason::Cancelled, "{label}");
        assert_eq!(report.residuals.len(), 1);
        assert!(report.linear_reports.is_empty());
        stop.store(false, Ordering::Relaxed);
        for rows in [
            evaluate_residuals(&problem, &ctx).unwrap(),
            analysis.evaluate_residuals(&ctx).unwrap(),
        ] {
            assert_eq!(rows[0].dense_solver_estimate, Ok(f64::from(expected)));
            assert_eq!(
                rows[0].weighted_dense_solver_estimate,
                Ok(f64::from(expected))
            );
        }
        assert_eq!(
            analyzed[0].dense_solver_estimate,
            Err(DenseEstimateError::Cancelled)
        );
    }
}

/// Projection cancellation belongs to each source occurrence. An unused
/// model column, inactive constraint or superseded binding cannot veto a row.
#[test]
fn source_signals_follow_constants_and_current_bindings_only() {
    use hypersolve::{DenseEstimateError, context_from_problem, evaluate_residuals};
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };
    let stop = Arc::new(AtomicBool::new(false));
    let mut coefficient = Real::from(4);
    coefficient.abort(stop.clone());
    let mut problem = Problem::default();
    problem.add_variable("x", coefficient.clone());
    problem.add_variable("y", Real::from(2));
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut inactive = Constraint::equality("inactive", Expr::real(coefficient.clone()));
    inactive.active = false;
    problem.add_constraint(inactive);
    problem.add_constraint(Constraint::equality("y", y.clone()));
    problem.add_constraint(Constraint::equality("square", x.powi(2)));
    problem.add_constraint(Constraint::equality(
        "constant",
        y * Expr::real(coefficient),
    ));
    let analysis = problem.analyze();
    let mut ctx = context_from_problem(&problem);
    stop.store(true, Ordering::Relaxed);
    for square in [Err(DenseEstimateError::Cancelled), Ok(9.0)] {
        for rows in [
            evaluate_residuals(&problem, &ctx).unwrap(),
            analysis.evaluate_residuals(&ctx).unwrap(),
        ] {
            assert_eq!(rows.len(), 3);
            assert_eq!(rows[0].dense_solver_estimate, Ok(2.0));
            assert_eq!(rows[1].dense_solver_estimate, square);
            assert_eq!(
                rows[2].dense_solver_estimate,
                Err(DenseEstimateError::Cancelled)
            );
            assert_eq!(rows[2].value, Real::from(8));
        }
        ctx.bind(SymbolId(0), Real::from(3));
    }
    stop.store(false, Ordering::Relaxed);
    assert_eq!(
        analysis.evaluate_residuals(&ctx).unwrap()[2].dense_solver_estimate,
        Ok(8.0)
    );
}

/// A symbolic derivative can be a constant even when the source replay
/// used a stopped binding. Both matrix entry points must respect that stop.
#[test]
fn source_signals_prevent_simplified_derivative_publication() {
    use hypersolve::jacobian::{symbolic_jacobian, symbolic_jacobian_with_analysis};
    use hypersolve::{EvalError, context_from_problem};
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };
    let stop = Arc::new(AtomicBool::new(false));
    let mut v = Real::from(1).sin();
    v.abort(stop.clone());
    let mut problem = Problem::default();
    problem.add_variable("x", v);
    problem.add_constraint(Constraint::equality(
        "shift",
        Expr::symbol(SymbolId(0), "x") + Expr::int(1),
    ));
    let ctx = context_from_problem(&problem);
    let analysis = problem.analyze();
    stop.store(true, Ordering::Relaxed);
    assert_eq!(symbolic_jacobian(&problem, &ctx), Err(EvalError::Cancelled));
    assert_eq!(
        symbolic_jacobian_with_analysis(&analysis, &ctx),
        Err(EvalError::Cancelled)
    );
    stop.store(false, Ordering::Relaxed);
    assert_eq!(symbolic_jacobian(&problem, &ctx).unwrap(), [vec![1.0]]);
    assert_eq!(
        symbolic_jacobian_with_analysis(&analysis, &ctx).unwrap(),
        [vec![1.0]]
    );
}

/// Projection checks and dependency queries share the original leaves.
/// Repeated labels, guarded powers and factors multiplied by zero still
/// contribute their binding IDs before any explicit simplification.
#[test]
fn source_signals_keep_every_expression_dependency() {
    use std::collections::BTreeSet;
    let x = Expr::symbol(SymbolId(8), "x");
    let z = Expr::anonymous_symbol(SymbolId(2));
    for operand in [
        -x.clone(),
        x.clone().powi(0),
        x.clone().sqrt(),
        x.clone().sin(),
        x.clone().cos(),
        x.clone().ln(),
        x.clone().log10(),
        x.clone().asin(),
        x.clone().acos(),
        x.clone().acosh(),
        x.clone().atanh(),
    ] {
        let tree =
            Expr::zero() * operand + Expr::symbol(SymbolId(2), "second") - Expr::int(1) / z.clone();
        assert_eq!(
            tree.dependencies(),
            BTreeSet::from([SymbolId(2), SymbolId(8)])
        );
    }
}

/// Projection polling follows successful exact replay. A stopped leaf
/// cannot mask a missing binding elsewhere in the same expression.
#[test]
fn source_signals_preserve_missing_operand_errors() {
    use hypersolve::{EvalError, ExprEvalError, context_from_problem, evaluate_residuals};
    use std::sync::{Arc, atomic::AtomicBool};
    let mut p = Problem::default();
    let mut stopped = Real::from(3);
    stopped.abort(Arc::new(AtomicBool::new(true)));
    p.add_variable("x", stopped);
    let ctx = context_from_problem(&p);
    p.add_variable("y", Real::one());
    p.add_constraint(Constraint::equality(
        "sum",
        Expr::anonymous_symbol(SymbolId(0)) + Expr::symbol(SymbolId(1), "source y"),
    ));
    for result in [
        evaluate_residuals(&p, &ctx),
        p.analyze().evaluate_residuals(&ctx),
    ] {
        let Err(EvalError::Expr(ExprEvalError::UnboundSymbol(reference))) = result else {
            panic!("expected missing y")
        };
        assert_eq!(reference.id, SymbolId(1));
        assert_eq!(reference.name.as_deref(), Some("source y"));
    }
}

/// Two fixed coordinates constrain a third through a transitive equality.
/// A seed must account for both anchors before moving z away from 19.
fn anchored_chain(left: Real, right: Real) -> Problem {
    let mut problem = Problem::default();
    problem.add_variable("x", left);
    problem.add_variable("y", right);
    problem.add_variable("z", Real::from(19));
    problem.variables[0].fixed = true;
    problem.variables[1].fixed = true;
    let x = Expr::anonymous_symbol(SymbolId(0));
    let y = Expr::anonymous_symbol(SymbolId(1));
    let z = Expr::anonymous_symbol(SymbolId(2));
    problem.add_constraint(Constraint::equality("xy", x - y.clone()));
    problem.add_constraint(Constraint::equality("yz", y - z));
    problem
}

/// Commuting two summands and multiplying conjugates preserve the value
/// even when the scalar expressions have different structures.
#[test]
fn substitution_seeds_from_provably_equal_anchors() {
    let a = Real::from(2).sqrt().unwrap();
    let b = Real::from(3).sqrt().unwrap();
    let s = Real::one().sin();
    let c = Real::one().cos();
    for (left, right) in [
        (&a + &b, &b + &a),
        (&s + &c, &c + &s),
        ((&a + &b) * (&a - &b), Real::from(-1)),
    ] {
        assert_ne!(left, right);
        assert_eq!(
            left.certified_cmp_until(&right, Real::DEFAULT_COMPARISON_FLOOR)
                .ordering(),
            Some(std::cmp::Ordering::Equal)
        );
        let report = solve_damped_least_squares(SolverState {
            problem: anchored_chain(left, right),
            config: SolverConfig {
                proposal_engine: ProposalEngineKind::ModifiedNewtonLeastSquares,
                max_iterations: 1,
                residual_tolerance: Real::zero(),
                ..Default::default()
            },
        });
        assert_eq!(report.preprocessing.equality_substitutions, 2);
        assert_eq!(report.preprocessing.substitution_seed_classes, 1);
        assert_eq!(report.preprocessing.substitution_seed_assignments, 1);
        assert_eq!(report.preprocessing.rejected_substitution_seed_classes, 0);
        assert_eq!(report.reason, ConvergenceReason::Converged);
        assert!(report.linear_reports.is_empty());
        assert_eq!(report.residuals.len(), 2);
        for row in report.residuals {
            assert_eq!(
                row.value
                    .certified_cmp_until(&Real::zero(), Real::DEFAULT_COMPARISON_FLOOR)
                    .ordering(),
                Some(std::cmp::Ordering::Equal)
            );
        }
    }
}

/// A difference below binary64 resolution and a bound on the final member
/// each prevent the entire seed, even with no iteration budget.
#[test]
fn substitution_rejects_distinct_anchors_and_infeasible_members() {
    let tiny = Real::from(2).powi_i64(-80).unwrap();
    let unequal = anchored_chain(Real::one(), Real::one() + tiny);
    let mut bounded = anchored_chain(Real::one(), Real::one());
    bounded.variables[2].upper = Some(Real::zero());
    for problem in [unequal, bounded] {
        let report = solve_damped_least_squares(SolverState {
            problem,
            config: SolverConfig {
                proposal_engine: ProposalEngineKind::ModifiedNewtonLeastSquares,
                max_iterations: 0,
                ..Default::default()
            },
        });
        assert_eq!(report.preprocessing.substitution_seed_classes, 0);
        assert_eq!(report.preprocessing.substitution_seed_assignments, 0);
        assert_eq!(report.preprocessing.rejected_substitution_seed_classes, 1);
        assert!(report.linear_reports.is_empty());
    }
}
