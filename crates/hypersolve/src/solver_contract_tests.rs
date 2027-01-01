//! Carry a numerical proposal into exact domain, root-basin and candidate checks.

use crate::jacobian::{FiniteDifferenceConfig, finite_difference_jacobian};
use crate::{
    Constraint, DenseLinearBackend, DomainCheckStatus, Expr, LinearAdapterPrecision, LinearBackend,
    LinearSolveError, Problem, SymbolId, UnivariateQuadraticAlphaStatus, certify_candidate,
    certify_candidate_domains, certify_univariate_quadratic_alpha, context_from_problem,
    evaluate_residuals,
};
use hyperlimit::PredicatePolicy;
use hyperreal::Real;

/// Compare a damped step, an exact root and a displaced candidate while warming the same scalar proof caches.
#[test]
fn numerical_proposal_domain_and_alpha_reports_preserve_their_distinct_claims() {
    let mut problem = Problem::default();
    problem.add_variable("x", Real::one());
    let x = Expr::symbol(SymbolId(0), "x");
    problem.add_constraint(Constraint::equality(
        "quadratic",
        x.clone().powi(2) - Expr::int(4),
    ));
    problem.add_constraint(Constraint::equality(
        "logarithmic",
        x.clone().ln() - Expr::int(2).ln(),
    ));
    let mut context = context_from_problem(&problem);
    context.bind(SymbolId(0), Real::from(3));
    let bindings = context.bindings().clone();
    let generation = context.generation();
    let jacobian = finite_difference_jacobian(
        &problem,
        &context,
        FiniteDifferenceConfig { step: Real::one() },
    )
    .unwrap();
    assert_eq!(jacobian.len(), 2);
    assert_eq!(jacobian[0], vec![7.0]); // (3+1)^2 - 3^2.
    assert!(jacobian[1][0] > 0.0);
    let residuals = evaluate_residuals(&problem, &context)
        .unwrap()
        .into_iter()
        .map(|row| row.weighted_dense_solver_estimate.unwrap())
        .collect::<Vec<_>>();
    assert_eq!(residuals[0], 5.0);
    let backend = DenseLinearBackend;
    assert_eq!(
        backend
            .solve_damped_normal(&[vec![f64::NAN]], &[1.0], 0.0)
            .unwrap_err(),
        LinearSolveError::NonFiniteInput
    );
    let (step, linear) = backend
        .solve_damped_normal(&jacobian, &residuals, 0.0)
        .unwrap();
    assert_eq!(linear.precision(), LinearAdapterPrecision::LossyF64);
    assert!(linear.is_lossy());
    assert_eq!(step.len(), 1);
    assert!(step[0].is_finite() && step[0] > -1.0 && step[0] < -0.5);
    assert_eq!(context.bindings(), &bindings);
    assert_eq!(context.generation(), generation);

    // Exact import preserves the proposed binary value. It does not turn the
    // numerical finite difference or the proposed solution into an exact proof.
    let proposed = Real::from(3) + Real::try_from(step[0]).unwrap();
    context.bind(SymbolId(0), proposed);
    let domain = certify_candidate_domains(&problem, &context, PredicatePolicy::STRICT).unwrap();
    assert_eq!(domain.checks.len(), 2);
    assert_eq!(
        domain
            .checks
            .iter()
            .map(|check| (check.constraint_index, check.expression_path.as_str()))
            .collect::<Vec<_>>(),
        vec![(1, "$.left.arg"), (1, "$.right.arg")]
    );
    assert!(domain.all_checks_certified_valid());
    let alpha =
        certify_univariate_quadratic_alpha(&problem.analyze(), &context, PredicatePolicy::STRICT)
            .unwrap();
    assert_eq!(alpha.rows().len(), 1);
    assert_eq!(
        alpha.rows()[0].status,
        UnivariateQuadraticAlphaStatus::Threshold {
            scaled_order: Ok(std::cmp::Ordering::Less),
            residual_request: None,
            derivative_request: None
        }
    );
    let replay = certify_candidate(&problem.analyze(), &context);
    assert!(!replay.all_satisfied());
    assert!(replay.has_certified_violation());

    context.bind(SymbolId(0), Real::from(2));
    assert!(certify_candidate(&problem.analyze(), &context).all_satisfied());
    let exact =
        certify_univariate_quadratic_alpha(&problem.analyze(), &context, PredicatePolicy::STRICT)
            .unwrap();
    assert_eq!(
        exact.rows()[0].status,
        UnivariateQuadraticAlphaStatus::ExactSimpleRoot
    );

    // Consume the same exact center in a near-root problem and an unresolved
    // domain. A basin certificate and an approximate domain answer together
    // still do not establish an exact root of the new model.
    let zero = crate::test_support::terminal_zero();
    let mut qualified = Problem::default();
    qualified.add_variable("x", Real::one());
    qualified.add_constraint(Constraint::equality(
        "near quadratic",
        x.powi(2) - Expr::int(4) + Expr::real(zero.clone() + Real::from(2).powi_i64(-600).unwrap()),
    ));
    qualified.add_constraint(Constraint::equality(
        "qualified domain",
        Expr::real(zero).sqrt(),
    ));
    let bindings = context.bindings().clone();
    let generation = context.generation();
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let alpha =
            certify_univariate_quadratic_alpha(&qualified.analyze(), &context, policy).unwrap();
        assert_eq!(alpha.rows().len(), 1);
        assert_eq!(
            alpha.rows()[0].status,
            UnivariateQuadraticAlphaStatus::Threshold {
                scaled_order: Ok(std::cmp::Ordering::Less),
                residual_request: Some(hyperlimit::PredicateRefinement {
                    needed: hyperlimit::RefinementNeed::RealRefinement,
                    stage: hyperlimit::Escalation::Undecided
                }),
                derivative_request: None
            }
        );
        let domain = certify_candidate_domains(&qualified, &context, policy).unwrap();
        assert_eq!(domain.checks.len(), 1);
        assert!(!domain.all_checks_certified_valid());
        assert!(!domain.has_certified_invalid_domain());
        assert_eq!(
            domain.approximate_checks(),
            usize::from(policy == PredicatePolicy::APPROXIMATE_512)
        );
        let DomainCheckStatus::Evaluated { outcome, .. } = &domain.checks[0].status else {
            panic!("expected the exact symbolic operand")
        };
        assert_eq!(
            *outcome,
            if policy == PredicatePolicy::STRICT {
                hyperlimit::PredicateOutcome::unknown(
                    hyperlimit::RefinementNeed::RealRefinement,
                    hyperlimit::Escalation::Undecided,
                )
            } else {
                hyperlimit::PredicateOutcome::decided(
                    true,
                    hyperlimit::Certainty::Approximate,
                    hyperlimit::Escalation::Refined,
                )
            }
        );
        // Alpha and domain reports qualify different claims. Consuming their
        // shared exact context must retain residual-ball certainty, including
        // after changing policy back to STRICT with warmed proof caches.
        let residual = crate::certify_candidate_with_residual_balls(
            &qualified.analyze(),
            &context,
            &[crate::CandidateResidualBall {
                active_row: 0,
                radius: Real::zero(),
            }],
            policy,
        )
        .unwrap();
        assert_eq!(residual.rows.len(), 2);
        let row = residual.rows[0].clone();
        assert_eq!(row.constraint_index, 0);
        assert!(row.status.is_unknown());
        assert!(!row.status.is_certified_satisfied());
        assert!(!row.status.is_certified_violation());
        assert!(!residual.all_satisfied());
        assert!(!residual.has_certified_violation());
        if policy == PredicatePolicy::APPROXIMATE_512 {
            assert!(matches!(
                row.status,
                crate::CertifiedCandidateStatus::BallSign {
                    certainty: hyperlimit::Certainty::Approximate,
                    sign: hyperreal::RealSign::Zero,
                    satisfied: true,
                }
            ));
        } else {
            assert!(matches!(
                row.status,
                crate::CertifiedCandidateStatus::BallUnknown(hyperlimit::PredicateRefinement {
                    needed: hyperlimit::RefinementNeed::RealRefinement,
                    stage: hyperlimit::Escalation::Filter
                })
            ));
        }
        let diagnostic = crate::diagnose_failed_constraints_from_certification(
            &qualified.analyze(),
            residual,
            -512,
        );
        let diagnosed = diagnostic
            .rows
            .iter()
            .find(|entry| entry.constraint_index == 0)
            .unwrap();
        assert_eq!(
            diagnosed.status,
            crate::FailedConstraintStatus::BoundedUnknown
        );
        assert_eq!(diagnosed.certification.as_ref(), Some(&row));
        assert_eq!(context.bindings(), &bindings);
        assert_eq!(context.generation(), generation);
    }
    assert!(!certify_candidate(&qualified.analyze(), &context).all_satisfied());
}

/// At either rounded third, numerical convergence retains the nonzero dyadic
/// residual at the last evaluated coordinate and the receipt for the lossy step.
#[test]
fn converged_binary64_thirds_replay_signed_exact_residuals() {
    use crate::{ConvergenceReason, ProposalEngineKind, SolverConfig, SolverState, run_proposal};
    use hyperreal::Rational;

    for rhs in [-1_i64, 1] {
        let mut problem = Problem::default();
        let variable = problem.add_variable("x", Real::zero());
        let x = Expr::symbol(SymbolId(variable.0), "x");
        problem.add_constraint(Constraint::equality(
            "third",
            Expr::int(3) * x - Expr::int(rhs),
        ));
        let report = run_proposal(SolverState {
            problem,
            config: SolverConfig {
                max_iterations: 2,
                damping: Real::zero(),
                proposal_engine: ProposalEngineKind::DampedLeastSquares,
                ..SolverConfig::default()
            },
        });
        assert_eq!(report.reason, ConvergenceReason::Converged);
        assert_eq!(report.iterations, 1);
        assert_eq!(
            report.proposal_engine.precision(),
            LinearAdapterPrecision::LossyF64
        );
        assert_eq!(report.linear_reports.len(), 1);
        assert!(report.linear_reports[0].is_lossy());
        assert_eq!(report.residuals.len(), 1);
        // Nearest binary64 to 1/3 is (2^54 − 1)/(3 * 2^54).
        let expected = Real::new(Rational::fraction(-rhs, 1_u64 << 54).unwrap());
        assert_eq!(report.residuals[0].value, expected);
    }
}

/// For x − 4 at zero, unit damping halves the error. A unit dogleg
/// radius or BFGS limit allows a displacement of one. The seeded
/// route starts at four without computing a direction.
#[test]
fn selected_method_does_not_imply_a_completed_step_or_a_certificate() {
    use crate::{
        CertifiedCandidateStatus, ConvergenceReason, LinearAdapterKind,
        ProposalEngineKind::{Bfgs, DampedLeastSquares, Dogleg, SeededDampedLeastSquares},
        SolverConfig, SolverState, report_lossy_adapter_only_candidate, run_proposal,
    };
    for (engine, expected) in [
        (DampedLeastSquares, -2),
        (Dogleg, -3),
        (Bfgs, -3),
        (SeededDampedLeastSquares, 0),
    ] {
        for limit in [0, 2] {
            let mut problem = Problem::default();
            problem.add_variable("x", Real::zero());
            problem.add_constraint(Constraint::equality(
                "x-4",
                Expr::symbol(SymbolId(0), "x") - Expr::int(4),
            ));
            let state = SolverState {
                problem: problem.clone(),
                config: SolverConfig {
                    proposal_engine: engine,
                    max_iterations: limit,
                    damping: Real::one(),
                    ..SolverConfig::default()
                },
            };
            let seeded = engine == SeededDampedLeastSquares;
            #[cfg(feature = "dispatch-trace")]
            let report = {
                use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
                reset();
                let report = with_recording(|| run_proposal(state));
                let trace = take_trace();
                let counts = match (seeded, limit == 0) {
                    (false, true) => [0, 0, 0],
                    (false, false) => [6, 4, 12],
                    (true, true) => [4, 8, 20],
                    (true, false) => [6, 10, 26],
                };
                assert_eq!(
                    ["mul", "add", "structural_facts"].map(|op| trace.operation_count("real", op)),
                    counts
                );
                assert_eq!(trace.layer_count("hyperlimit"), 0);
                report
            };
            #[cfg(not(feature = "dispatch-trace"))]
            let report = run_proposal(state);
            assert_eq!(report.proposal_engine, engine);
            assert_eq!(engine.precision(), LinearAdapterPrecision::LossyF64);
            assert_eq!(report.preprocessing.requested, seeded);
            assert_eq!(
                report.preprocessing.affine_seed_assignments,
                usize::from(seeded)
            );
            assert_eq!(report.iterations, if seeded { 0 } else { limit });
            assert_eq!(report.linear_reports.len(), if seeded { 0 } else { limit });
            for step in &report.linear_reports {
                assert_eq!(step.precision(), engine.precision());
                assert_eq!(
                    step.adapter,
                    if engine == Bfgs {
                        LinearAdapterKind::DenseF64BfgsDirection
                    } else {
                        LinearAdapterKind::DenseF64NormalEquations
                    }
                );
            }
            if limit == 0 {
                assert_eq!(report.reason, ConvergenceReason::MaxIterations);
                assert!(report.residuals.is_empty());
                continue;
            }
            assert_eq!(
                report.reason,
                if seeded {
                    ConvergenceReason::Converged
                } else {
                    ConvergenceReason::MaxIterations
                }
            );
            assert_eq!(report.residuals[0].value, Real::from(expected));
            let analysis = problem.analyze();
            let pending = report_lossy_adapter_only_candidate(&analysis, report.proposal_engine);
            assert!(pending.has_only_uncertainty());
            assert_eq!(
                pending.rows[0].status,
                CertifiedCandidateStatus::LossyAdapterOnly { engine }
            );
            assert!(pending.rows[0].signed_residual.is_none());
            let mut context = context_from_problem(&problem);
            context.bind(SymbolId(0), Real::from(4 + expected));
            let replay = certify_candidate(&analysis, &context);
            assert_eq!(replay.all_satisfied(), seeded);
            assert_eq!(replay.has_certified_violation(), !seeded);
        }
    }
}
