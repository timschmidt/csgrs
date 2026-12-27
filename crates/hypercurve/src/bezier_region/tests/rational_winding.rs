//! Resource refusal and exact retry for incidence and oriented crossings
//! from a selected algebraic point on whole rational spans and trims.

use super::chord_winding::origin;
use super::*;
use crate::test_support::{after_denial, decided_ok};

/// The northward ray from (1+t, 0), 2t²=1, meets (1+u, 4u−1)
/// at u=t above its origin. One midpoint split separates the part
/// behind or left of the ray from the forward crossing.
#[test]
fn rational_side_ray_subdivision_retry() {
    use crate::storage::{interrupt_growth, interrupt_workspace_for};
    let selected = origin(0);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = decided_ok(selected.predicate_evaluator(&policy));
        for reversed in [false, true] {
            let fragment = AlgebraicRayRationalFragment2 {
                curve: RationalBezier2::try_new(vec![p(1, -1), p(2, 3)], vec![Real::one(); 2])
                    .unwrap(),
                retained_range: None,
                reversed,
            };
            let run = || {
                algebraic_point_rational_curve_ray_winding(
                    &fragment,
                    &query,
                    &Real::zero(),
                    &Real::one(),
                    &policy,
                )
            };
            let expected = if reversed { 1 } else { -1 };
            assert_eq!(decided_ok(run()), expected);
            let refused = Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable,
            ));
            // Refuse each of the working, left and right rows. Cancelling
            // on the last allocation must also withhold both children.
            for skip in 0..3 {
                assert_eq!(
                    interrupt_workspace_for::<crate::HomogeneousControl2, _>(2, skip, None, run),
                    refused
                );
                assert_eq!(decided_ok(run()), expected);
            }
            let token = crate::CancellationToken::new();
            let attempt = crate::evaluate_with_cancellable_budget(
                policy.predicate_policy(),
                crate::WorkBudget::UNLIMITED,
                &token,
                || {
                    assert_eq!(
                        interrupt_workspace_for::<crate::HomogeneousControl2, _>(
                            2,
                            2,
                            Some(token.clone()),
                            run
                        ),
                        Ok(Classification::Uncertain(
                            UncertaintyReason::BudgetExhausted
                        ))
                    );
                },
            );
            assert_eq!(
                attempt.result.unwrap_err().kind(),
                crate::WorkKind::Cancellation
            );
            assert_eq!(
                interrupt_growth::<Vec<crate::HomogeneousControl2>, _>(0, None, run),
                refused
            );
            assert_eq!(decided_ok(run()), expected);
        }
    }
}

/// The vertical line x=1 lies strictly west of the query. A refused
/// sign row must block the hull proof before y or the common-root test.
#[test]
fn rational_incidence_sign_retry() {
    let selected = origin(0);
    let curve = RationalBezier2::try_new(vec![p(1, 1), p(1, 2)], vec![Real::one(); 2]).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = decided_ok(selected.predicate_evaluator(&policy));
        let incidence = || algebraic_point_on_rational_curve(&curve, &query, &policy);
        assert_eq!(
            crate::storage::refuse_workspace_for::<Real, _>(2, incidence),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        );
        assert!(!decided_ok(incidence()));
        after_denial(|| {
            assert_eq!(
                incidence(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            )
        });
    }
}

/// For the x direction the cleared incidence equation is u−t.
/// Check both linear forms, the outer table and each row independently.
#[test]
fn rational_ray_equation_retry() {
    let selected = origin(0);
    let curve = RationalBezier2::try_new(vec![p(1, -1), p(2, 3)], vec![Real::one(); 2]).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = decided_ok(selected.predicate_evaluator(&policy));
        let equation = || {
            algebraic_point_rational_curve_linear_equation(
                &curve,
                &query,
                &Real::one(),
                &Real::zero(),
            )
        };
        let expected = BivariatePolynomial::new(vec![vec![r!(0), r!(1)], vec![r!(-1), r!(0)]]);
        assert_eq!(equation(), Ok(expected.clone()));
        for skip in 0..5 {
            assert_eq!(
                crate::storage::with_refused_workspace(2, skip, equation),
                Err(CurveError::StorageUnavailable)
            );
            assert_eq!(equation(), Ok(expected.clone()));
        }
    }
}

/// A trim needs a projection over the selected field of 2t²−1.
/// Solving y=0 would give u=1/4, where x cannot match the query.
/// A refused defining polynomial for x must stop before that shortcut.
#[test]
fn retained_incidence_stops_on_a_refused_axis() {
    let selected = origin(0);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = decided_ok(selected.predicate_evaluator(&policy));
        let fragment = AlgebraicRayRationalFragment2 {
            curve: RationalBezier2::try_new(vec![p(1, -1), p(2, 3)], vec![Real::one(); 2]).unwrap(),
            retained_range: Some(CurveParameterRange2::unit()),
            reversed: false,
        };
        let run = || algebraic_point_on_rational_fragment(&fragment, &query, &policy);
        assert!(!decided_ok(run()));
        assert_eq!(
            crate::storage::refuse_workspace_for::<Vec<Real>, _>(3, run),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        );
        assert!(!decided_ok(run()));
    }
}

/// The first two rows are independent of the curve parameter.
/// The last contributes 1−4u+9u², then −4+18u on the next pass.
#[test]
fn ray_multiplicity_rows_retry() {
    use crate::storage::refuse_workspace_for;
    let source =
        BivariatePolynomial::new(vec![vec![], vec![r!(1)], vec![r!(0), r!(1), r!(-2), r!(3)]]);
    let run = || algebraic_ray_bivariate_second_derivative(&source);
    let refused = Classification::Uncertain(UncertaintyReason::StorageUnavailable);
    assert_eq!(refuse_workspace_for::<Vec<Real>, _>(3, run), refused);
    for skip in 0..2 {
        assert_eq!(
            crate::storage::with_refused_workspace(1, skip, run),
            refused
        );
    }
    assert_eq!(refuse_workspace_for::<Real, _>(3, run), refused);
    let first = crate::test_support::decided(run());
    assert_eq!(
        first.coefficients,
        [vec![r!(0)], vec![r!(0)], vec![r!(1), r!(-4), r!(9)]]
    );
    let second = crate::test_support::decided(algebraic_ray_bivariate_second_derivative(&first));
    assert_eq!(
        second.coefficients,
        [vec![r!(0)], vec![r!(0)], vec![r!(-4), r!(18)]]
    );
    after_denial(|| {
        assert_eq!(
            run(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        )
    });
}

/// Count the scalar construction and subtraction paths of a midpoint
/// crossing and a retained incidence test. The split already knows its
/// complement. The grid clears the query weight at every coefficient.
#[cfg(feature = "dispatch-trace")]
#[test]
fn rational_ray_scalar_dispatch() {
    use hyperreal::dispatch_trace as trace;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for retained in [false, true] {
            let selected = origin(0);
            let query = decided_ok(selected.predicate_evaluator(&policy));
            let fragment = AlgebraicRayRationalFragment2 {
                curve: RationalBezier2::try_new(vec![p(1, -1), p(2, 3)], vec![Real::one(); 2])
                    .unwrap(),
                retained_range: retained.then(CurveParameterRange2::unit),
                reversed: false,
            };
            let dx = Real::zero();
            let dy = Real::one();
            trace::reset();
            let answer = trace::with_recording(|| {
                crate::evaluate_under(policy.predicate_policy(), || {
                    if retained {
                        i32::from(decided_ok(algebraic_point_on_rational_fragment(
                            &fragment, &query, &policy,
                        )))
                    } else {
                        decided_ok(algebraic_point_rational_curve_ray_winding(
                            &fragment, &query, &dx, &dy, &policy,
                        ))
                    }
                })
                .certified()
                .unwrap()
            });
            let counts = trace::take_trace();
            if retained {
                assert_eq!(answer, 0);
                assert_eq!(counts.path_count("real", "constructor", "zero"), 61);
            } else {
                assert_eq!(answer, -1);
                assert_eq!(counts.path_count("real", "constructor", "one"), 4);
                assert_eq!(counts.path_count("real", "constructor", "rational"), 141);
                assert_eq!(counts.path_count("real", "sub", "same-symbolic-basis"), 20);
            }
        }
    }
}
