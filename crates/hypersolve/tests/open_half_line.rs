//! Check the open boundary in exact point, residual-ball and active-set decisions.

use hyperlimit::PredicatePolicy;
use hyperreal::Real;
use hypersolve::{
    ActiveMaskLengthError, ActiveSetRowStatus, CandidateResidualBall, Constraint, ConstraintKind,
    Expr, Problem, SymbolId, audit_active_mask, certify_candidate,
    certify_candidate_with_residual_balls, context_from_problem,
};

/// Rebind on either side of zero and at zero under both active masks and ball policies.
#[test]
fn strict_and_closed_rows_replay_current_bindings_and_active_masks() {
    for (kind, strict) in [
        (ConstraintKind::GreaterOrEqual, false),
        (ConstraintKind::GreaterThan, true),
    ] {
        let mut problem = Problem::default();
        let x = problem.add_variable("x", Real::one());
        let mut constraint =
            Constraint::equality("half-line", Expr::anonymous_symbol(SymbolId(x.0)));
        constraint.kind = kind;
        problem.add_constraint(constraint);
        let analysis = problem.analyze();
        for value in [-3, 0, 3] {
            let mut context = context_from_problem(&problem);
            context.bind(SymbolId(x.0), Real::from(value));
            let inside = value > 0 || (!strict && value == 0);
            let report = certify_candidate(&analysis, &context);
            assert_eq!(report.all_satisfied(), inside);
            assert_eq!(report.has_certified_violation(), !inside);
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                let ball = certify_candidate_with_residual_balls(
                    &analysis,
                    &context,
                    &[CandidateResidualBall {
                        active_row: 0,
                        radius: Real::zero(),
                    }],
                    policy,
                )
                .unwrap();
                assert_eq!(ball.all_satisfied(), inside);
                assert_eq!(ball.has_certified_violation(), !inside);
            }
            for active in [false, true] {
                let audit =
                    audit_active_mask(&analysis, &context, &[active], Default::default()).unwrap();
                assert_eq!(
                    matches!(
                        audit.rows[0].status,
                        ActiveSetRowStatus::CertifiedViolation { .. }
                    ),
                    !inside
                );
            }
        }
    }
}

/// A subterminal positive offset from a trigonometric identity and its negative have opposite exact signs.
#[test]
fn point_ball_cannot_turn_an_unresolved_strict_sign_into_a_violation() {
    let positive = (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin()
        + Real::from(2).powi_i64(-2048).unwrap();
    for (value, inside) in [(positive.clone(), true), (-positive, false)] {
        let mut problem = Problem::default();
        let mut row = Constraint::equality("positive", Expr::real(value));
        row.kind = ConstraintKind::GreaterThan;
        problem.add_constraint(row);
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let ball = certify_candidate_with_residual_balls(
                &problem.analyze(),
                &context_from_problem(&problem),
                &[CandidateResidualBall {
                    active_row: 0,
                    radius: Real::zero(),
                }],
                policy,
            )
            .unwrap();
            assert!(
                ball.has_only_uncertainty()
                    || (ball.all_satisfied() == inside && ball.has_certified_violation() != inside)
            );
        }
    }
}

/// Check short and long masks before replay, then retry with the exact source dimensions.
#[test]
fn invalid_mask_length_is_a_problem_error() {
    let mut problem = Problem::default();
    for expected in 0..=1 {
        let analysis = problem.analyze();
        let context = context_from_problem(&problem);
        for supplied in 0..=2 {
            let result = audit_active_mask(
                &analysis,
                &context,
                &vec![true; supplied],
                Default::default(),
            );
            if expected == supplied {
                let audit = result.unwrap();
                assert_eq!(audit.rows.len(), expected);
                assert_eq!(audit.consistent_rows, expected);
            } else {
                assert_eq!(
                    result.unwrap_err(),
                    ActiveMaskLengthError { supplied, expected }
                );
            }
        }
        problem.add_constraint(Constraint::equality("zero", Expr::zero()));
    }
}
