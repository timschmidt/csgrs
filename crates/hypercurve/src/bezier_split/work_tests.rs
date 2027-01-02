//! Failure, recovery and exact endpoint witnesses for Bézier restriction.

use super::*;
use crate::test_support::{
    after_denial, decided_ok, sqrt_half_parameter, terminally_unresolved_zero, weighted_cubic,
};
use crate::{CurveFamily2, CurveOperation2, ExactCurveError};
use UncertaintyReason::{BudgetExhausted, Ordering as UndecidedOrder};
use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};

/// A rising line with no need for a root solver in a fresh scope.
fn line() -> QuadraticBezier2 {
    QuadraticBezier2::new(pt!(0, 0), pt!(1, 1), pt!(2, 2))
}

/// Public restriction must keep the operation, the family and the specific blocker.
fn blocked<T: std::fmt::Debug>(
    result: crate::ExactCurveResult<T>,
    family: CurveFamily2,
    reason: UncertaintyReason,
) {
    assert_eq!(
        result.unwrap_err(),
        ExactCurveError::blocked(CurveOperation2::Subdivision, family, reason)
    );
}

/// Strict membership cannot distinguish this symbolic zero from either side of zero.
#[test]
fn undecided_membership() {
    let zero = terminally_unresolved_zero();
    blocked(
        line().subcurve_between_exact(&zero, &r!(1)),
        CurveFamily2::QuadraticBezier,
        UndecidedOrder,
    );
}

/// Both cuts lie inside the unit interval but their order is undecided.
#[test]
fn undecided_order() {
    let half = r!(1 / 2);
    let other = &half + terminally_unresolved_zero();
    for value in [&half, &other] {
        assert_eq!(
            in_closed_unit_interval(value, &CurveContext::STRICT),
            Some(true)
        );
    }
    let cubic = CubicBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 0), pt!(3, 0));
    blocked(
        cubic.subcurve_between_exact(&half, &other),
        CurveFamily2::CubicBezier,
        UndecidedOrder,
    );
}

/// The identity interval cannot return the unchanged curve in a denied scope.
#[test]
fn polynomial_identity() {
    let curve = line();
    after_denial(|| {
        blocked(
            curve.subcurve_between_exact(&r!(0), &r!(1)),
            CurveFamily2::QuadraticBezier,
            BudgetExhausted,
        )
    });
    assert_eq!(curve.subcurve_between_exact(&r!(0), &r!(1)).unwrap(), curve);
}

/// A zero middle weight at two thirds requires the homogeneous child.
/// The fallback can run only in a scope that still permits work.
#[test]
fn homogeneous_child() {
    let curve = RationalQuadraticBezier2::try_new(
        pt!(0, 0),
        pt!(1, 1),
        pt!(2, 0),
        r!(1),
        r!(-1 / 2),
        r!(1),
    )
    .unwrap();
    after_denial(|| {
        blocked(
            curve.split_at_exact(r!(2 / 3)),
            CurveFamily2::RationalQuadraticBezier,
            BudgetExhausted,
        )
    });
    let (first, second) = decided_ok(curve.split_at_exact_native(r!(2 / 3), &CurveContext::STRICT));
    assert!(matches!(first, BezierSubcurve2::Rational(_)));
    assert_eq!(first.end(), &Point2::new(r!(2), r!(-2 / 3)));
    assert_eq!(first.end(), second.start());
}

/// The de Casteljau triangle must not publish children after a refusal.
#[test]
fn general_children() {
    let curve = weighted_cubic();
    let split = || curve.split_at_exact(&r!(1 / 2));
    after_denial(|| blocked(split(), CurveFamily2::RationalBezier, BudgetExhausted));
    let (a, b) = split().unwrap();
    assert_eq!(a.end(), &Point2::new(r!(49 / 20), r!(9 / 4)));
    assert_eq!(a.end(), b.start());
}

/// Full-domain rational restriction also observes a prior refusal.
#[test]
fn general_identity() {
    let curve = weighted_cubic();
    let query = || curve.subcurve_between_exact(&r!(0), &r!(1));
    after_denial(|| blocked(query(), CurveFamily2::RationalBezier, BudgetExhausted));
    assert!(query().unwrap().shares_retained_data(&curve));
}

/// Even the polynomial control polygon shortcut belongs to the active proof.
#[test]
fn injective_polygon() {
    let curve = BezierSubcurve2::Quadratic(line());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || curve.certified_injective_axis(&policy);
        after_denial(|| assert_eq!(query(), Ok(Classification::Uncertain(BudgetExhausted))));
        assert!(decided_ok(query()));
    }
}

/// A cached sign on `[0,1]` must not bypass a denied range query.
#[test]
fn unit_weight() {
    let curve = weighted_cubic();
    let query = || curve.denominator_sign(&CurveParameterRange2::unit());
    assert_eq!(query(), Classification::Decided(RealSign::Positive));
    after_denial(|| assert_eq!(query(), Classification::Uncertain(BudgetExhausted)));
    assert_eq!(query(), Classification::Decided(RealSign::Positive));
}

/// Refusal during duplicate comparison must leave even the private cut list unchanged.
#[test]
fn duplicate_comparison() {
    for refine in [true, false] {
        let mut values = vec![BezierParameter2::Exact(r!(0))];
        let cut = BezierParameter2::Exact(r!(1 / 2));
        after_denial(|| {
            let outcome = push_boundary(&mut values, cut.clone(), &CurveContext::STRICT, refine);
            assert_eq!(values.len(), 1);
            assert_eq!(outcome, Ok(Classification::Uncertain(BudgetExhausted)));
        });
        let result =
            decided_ok(line().split_at_parameters(&[cut.clone(), cut], &CurveContext::STRICT));
        assert_eq!(result.fragments().len(), 2);
    }
}

/// Declining work while building the first child must suppress the second call.
/// A refusal on the last child must withhold both fragments.
#[test]
fn materialization_refusal() {
    for denied in [1, 2] {
        let mut calls = 0;
        let source = BezierSubcurve2::Quadratic(line());
        let attempt = with_budget(WorkBudget::ZERO, || {
            let result = split_curve_at_parameters(
                &BezierParameterRange2::from_exact(r!(0), r!(1)),
                &[BezierParameter2::Exact(r!(1 / 2))],
                &CurveContext::STRICT,
                true,
                false,
                |a, b| {
                    calls += 1;
                    let interval = source.subcurve_between_exact(a, b, &CurveContext::STRICT)?;
                    if calls == denied {
                        consume(WorkKind::RootRefinement, 1).unwrap_err();
                    }
                    Ok(interval)
                },
                |_| panic!("rational boundary requested an algebraic image"),
                source.clone(),
            );
            assert_eq!(calls, denied);
            assert!(matches!(
                result,
                Ok(Classification::Uncertain(BudgetExhausted))
            ));
        });
        assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::RootRefinement);
    }
}

/// A lazy algebraic endpoint cannot authorize an otherwise uncharged split
/// when its construction has just exhausted the work allowance.
#[test]
fn endpoint_refusal() {
    let source = BezierSubcurve2::Quadratic(line());
    let cut = BezierParameter2::Algebraic(sqrt_half_parameter());
    let range = BezierParameterRange2::from_exact(r!(0), r!(1));
    let policy = &CurveContext::STRICT;
    let attempt = with_budget(WorkBudget::ZERO, || {
        let result = split_curve_at_parameters(
            &range,
            std::slice::from_ref(&cut),
            policy,
            true,
            false,
            |_, _| panic!("irrational endpoint materialized"),
            |root| {
                let image = crate::test_support::decided(
                    BezierAlgebraicEndpointImage2::from_source_curve_first_order(
                        &source, root, policy,
                    ),
                );
                consume(WorkKind::RootRefinement, 1).unwrap_err();
                Ok(Classification::Decided(image))
            },
            source.clone(),
        );
        assert!(matches!(
            result,
            Ok(Classification::Uncertain(BudgetExhausted))
        ));
    });
    assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::RootRefinement);
    let retry = decided_ok(source.split_at_parameters_refined(&range, &[cut], policy));
    assert_eq!(retry.fragments().len(), 2);
    assert!(
        retry
            .fragments()
            .iter()
            .all(|part| matches!(part, BezierSplitFragment2::RetainedBezier { .. }))
    );
}

/// A known scalar interval can be read with zero new work only in a live scope.
#[test]
fn known_interval() {
    let cut = BezierParameter2::Exact(r!(1 / 2));
    after_denial(|| {
        assert_eq!(
            cut.known_interval(),
            Err(ExactCurveError::blocked_unattributed(
                CurveOperation2::Evaluation,
                BudgetExhausted
            ))
        )
    });
    let interval = with_budget(WorkBudget::ZERO, || cut.known_interval())
        .result
        .unwrap()
        .unwrap();
    assert_eq!(interval.start(), &r!(1 / 2));
    assert_eq!(interval.end(), interval.start());
}

/// Structural equality must obey the same denial as refinement.
#[test]
fn interval_order() {
    let cut = BezierParameter2::Algebraic(sqrt_half_parameter());
    after_denial(|| {
        assert_eq!(
            cut.cmp_by_interval(&cut),
            Err(ExactCurveError::blocked_unattributed(
                CurveOperation2::Classification,
                BudgetExhausted
            ))
        )
    });
    assert_eq!(cut.cmp_by_interval(&cut), Ok(Ordering::Equal));
}

/// The positive horizontal derivative still needs a live proof scope.
#[test]
fn derivative_axis() {
    let curve = weighted_cubic();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || curve.derivative_is_certified_nonzero_at(&r!(1 / 2), &policy);
        after_denial(|| assert_eq!(query(), Ok(Classification::Uncertain(BudgetExhausted))));
        assert!(decided_ok(query()));
    }
}

/// A second axis can supply a geometric proof. No axis can replace refused
/// storage, including a refusal after the first axis was undecided.
#[test]
fn axis_precedence() {
    use UncertaintyReason::{RealSign, StorageUnavailable};
    for reason in [StorageUnavailable, BudgetExhausted] {
        let result = prove_on_either_axis(|axis| match axis {
            Axis2::X => Ok(Classification::Uncertain(reason)),
            Axis2::Y => panic!("second axis visited after refusal"),
        });
        assert_eq!(result, Ok(Classification::Uncertain(reason)));
        assert_eq!(
            prove_on_either_axis(|axis| Ok(Classification::Uncertain(match axis {
                Axis2::X => RealSign,
                Axis2::Y => reason,
            }))),
            Ok(Classification::Uncertain(reason))
        );
    }
    assert!(decided_ok(prove_on_either_axis(|axis| Ok(match axis {
        Axis2::X => Classification::Uncertain(RealSign),
        Axis2::Y => Classification::Decided(true),
    }))));
}

/// Distinguish a non-injective horizontal coordinate from a vertical line.
/// A known constant curve is not injective on a positive interval.
#[test]
fn vertical_axis() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for y in [0, 1] {
            let span =
                RationalBezier2::try_new(vec![pt!(0, 0), pt!(0, y)], vec![r!(1), r!(1)]).unwrap();
            assert_eq!(
                decided_ok(rational_curve_has_injective_axis(&span, &policy)),
                y == 1
            );
        }
    }
}

/// Zero offset needs no normal. Its active interval must still exclude
/// the pole at two of the source denominator 2 − t, in either traversal.
#[test]
fn zero_parallel() {
    let source = RationalBezier2::try_new(vec![pt!(0, 0), pt!(1, 1)], vec![r!(2), r!(1)]).unwrap();
    let parallel = source.parallel_left(r!(0)).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let make = |a, b| {
            BezierParallelFragment2::try_new(
                parallel.clone(),
                BezierParameterRange2::from_exact(a, b),
                &policy,
            )
        };
        assert!(matches!(
            make(r!(1), r!(3)),
            Ok(Classification::Uncertain(UncertaintyReason::Boundary))
        ));
        let segment = decided_ok(make(r!(4), r!(3)));
        assert!(segment.is_reversed());
        assert_eq!(segment.range().start(), &r!(3));
        assert_eq!(segment.range().end(), &r!(4));
        after_denial(|| {
            assert!(matches!(
                make(r!(4), r!(3)),
                Ok(Classification::Uncertain(BudgetExhausted))
            ))
        });
        assert_eq!(decided_ok(make(r!(4), r!(3))), segment);
    }
}

/// The symbolic zero is unresolved relative to the lower boundary.
/// The other cut is beyond one in either traversal of the query.
#[test]
fn visit_regression_domain_exclusion() {
    let unit = CurveParameterRange2::unit();
    let domain = CurveParameterDomain2::new(&unit, None);
    let zero = CurveParameter2::from(terminally_unresolved_zero());
    for (a, b) in [(zero.clone(), r!(2).into()), (r!(2).into(), zero)] {
        let query = CurveParameterRange2::try_new(a, b).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let result = crate::evaluate_under(policy.predicate_policy(), || {
                domain.contains_finite_range(&query, &policy)
            });
            assert_eq!(result.certified(), Some(Ok(Classification::Decided(false))));
        }
    }
}

/// Identical ranges settle containment by endpoint ownership alone.
/// A denied scope must still withhold that answer until retry.
#[test]
fn visit_regression_domain_identity() {
    let unit = CurveParameterRange2::unit();
    for inclusion in [[true, true], [false, true], [true, false], [false, false]] {
        let domain = CurveParameterDomain2::new(&unit, None).with_finite_inclusion(inclusion);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let query = || domain.contains_finite_range(&unit, &policy);
            after_denial(|| assert_eq!(query(), Ok(Classification::Uncertain(BudgetExhausted))));
            assert_eq!(query(), Ok(Classification::Decided(inclusion == [true; 2])));
        }
    }
}

/// Check invalid input separately from an undecided order for all
/// degree and weight representations. A proved exterior endpoint
/// dominates symbolic uncertainty at the opposite end.
fn invalid_restriction(start: &Real, end: &Real, cause: CurveError) {
    let quadratic = line();
    let cubic = CubicBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 1), pt!(3, 1));
    let conic =
        RationalQuadraticBezier2::try_new(pt!(0, 0), pt!(1, 0), pt!(1, 1), r!(1), r!(2), r!(1))
            .unwrap();
    let rational = weighted_cubic();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (family, restriction) in [
            (
                CurveFamily2::QuadraticBezier,
                crate::evaluate_under(policy.predicate_policy(), || {
                    quadratic.subcurve_between_exact(start, end).map(|_| ())
                }),
            ),
            (
                CurveFamily2::CubicBezier,
                crate::evaluate_under(policy.predicate_policy(), || {
                    cubic.subcurve_between_exact(start, end).map(|_| ())
                }),
            ),
            (
                CurveFamily2::RationalQuadraticBezier,
                crate::evaluate_under(policy.predicate_policy(), || {
                    conic.subcurve_between_exact(start, end).map(|_| ())
                }),
            ),
            (
                CurveFamily2::RationalBezier,
                crate::evaluate_under(policy.predicate_policy(), || {
                    rational.subcurve_between_exact(start, end).map(|_| ())
                }),
            ),
        ] {
            assert_eq!(
                restriction.certified(),
                Some(Err(ExactCurveError::Invalid {
                    operation: CurveOperation2::Subdivision,
                    family: Some(family),
                    cause: cause.clone()
                }))
            );
        }
    }
}

/// An exact cut beyond one cannot be admitted in a unit chart.
#[test]
fn visit_regression_exterior() {
    invalid_restriction(&r!(0), &r!(2), CurveError::InvalidBezierParameter);
    invalid_restriction(&r!(-1), &r!(1), CurveError::InvalidBezierParameter);
}

/// The two cuts are admissible separately but their order is invalid.
#[test]
fn visit_regression_descending() {
    invalid_restriction(&r!(3 / 4), &r!(1 / 4), CurveError::InvalidBezierRange);
}

/// No approximate comparison is needed to reject the outside cut.
#[test]
fn visit_regression_mixed_exterior() {
    let zero = terminally_unresolved_zero();
    invalid_restriction(&zero, &r!(2), CurveError::InvalidBezierParameter);
    invalid_restriction(&r!(-1), &(r!(1) + zero), CurveError::InvalidBezierParameter);
}

/// Interrupt the first growth beyond the outer cuts. Retrying the
/// original curve must yield two pieces meeting at the exact image.
#[test]
fn visit_regression_cut_growth() {
    let source = line();
    let cuts = [BezierParameter2::Exact(r!(1 / 2))];
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let partition = || source.split_at_parameters(&cuts, &policy);
        let refused = crate::storage::interrupt_growth::<BezierParameter2, _>(0, None, partition);
        assert!(matches!(
            refused,
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        let token = crate::CancellationToken::new();
        let denied =
            hypersolve::work_budget::with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                let result = crate::storage::interrupt_growth::<BezierParameter2, _>(
                    0,
                    Some(token.clone()),
                    partition,
                );
                assert!(matches!(
                    result,
                    Ok(Classification::Uncertain(BudgetExhausted))
                ));
            });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::Cancellation);
        let split = decided_ok(partition());
        let [
            BezierSplitFragment2::Materialized { curve: a, .. },
            BezierSplitFragment2::Materialized { curve: b, .. },
        ] = split.fragments()
        else {
            panic!("expected two materialized pieces")
        };
        assert_eq!(a.start(), source.start());
        assert_eq!(a.end(), &pt!(1, 1));
        assert_eq!(a.end(), b.start());
        assert_eq!(b.end(), source.end());
    }
}

/// A genuine uncertainty at the initial cut stays a blocker under
/// strict predicates. An allowed equality consumes a terminal without
/// qualifying subsequent strict reads. Repeated rational cuts retain
/// their common image under further subdivision.
#[test]
fn visit_required_unit_comparison() {
    let source = weighted_cubic();
    let zero = terminally_unresolved_zero();
    for policy in [
        CurveContext::STRICT,
        CurveContext::APPROXIMATE_512,
        CurveContext::STRICT,
    ] {
        let restriction = crate::evaluate_under(policy.predicate_policy(), || {
            source.subcurve_between_exact(&zero, &r!(1))
        });
        if policy == CurveContext::STRICT {
            blocked(
                restriction.certified().unwrap(),
                CurveFamily2::RationalBezier,
                UndecidedOrder,
            );
        } else {
            assert!(!restriction.is_certified());
            assert_eq!(restriction.into_unverified().unwrap(), source);
        }
        let constant = source
            .subcurve_between_exact(&r!(1 / 2), &r!(1 / 2))
            .unwrap();
        assert_eq!(constant.degree(), source.degree());
        let (left, right) = constant.split_at_exact(&r!(1 / 3)).unwrap();
        for child in [left, right] {
            assert_eq!(child.start(), &pt!(r!(49 / 20), r!(9 / 4)));
            assert_eq!(child.end(), child.start());
        }
    }
}

/// A descent from the midpoint to symbolic zero invalidates the interval
/// even if membership of the lower cut cannot be certified. Check the
/// upper unit seam independently and keep exterior errors more specific.
#[test]
fn bounds_regression_descending_cuts() {
    let zero = terminally_unresolved_zero();
    let mid = r!(1 / 2);
    invalid_restriction(&mid, &zero, CurveError::InvalidBezierRange);
    invalid_restriction(&(r!(1) + &zero), &mid, CurveError::InvalidBezierRange);
    invalid_restriction(&mid, &r!(-1), CurveError::InvalidBezierParameter);
}

/// The ordered clipper receives the lower and upper endpoints separately.
/// The angle-addition identity is zero, so the positive dyadic cut is
/// above it. Excluding that upper endpoint needs no proof of the identity.
#[test]
fn bounds_regression_open_upper() {
    let lower = CurveParameter2::from(terminally_unresolved_zero());
    let upper = CurveParameter2::from(r!(2).powi_i64(-8192).unwrap());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let clip = |included| {
            policy.strict_predicate_pass(|| {
                parameter_is_in_ordered_range(&upper, &lower, &upper, [true, included], &policy)
            })
        };
        assert!(matches!(
            clip(true),
            Ok(Classification::Uncertain(UndecidedOrder))
        ));
        assert_eq!(clip(false), Ok(Classification::Decided(false)));
        after_denial(|| assert_eq!(clip(false), Ok(Classification::Uncertain(BudgetExhausted))));
    }
}
