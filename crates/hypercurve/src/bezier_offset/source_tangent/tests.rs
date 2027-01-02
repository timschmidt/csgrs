//! Source tangent product and oriented field regressions.

use super::*;
use crate::QuadraticBezier2;
use crate::storage::{interrupt_owner, interrupt_workspace_for};
use crate::test_support::{after_denial, check_rational_dispatch, decided_ok, shared_reads};
use RealSign::{Negative, Positive, Zero};
use hypersolve::work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget};

/// P(t) = (2t, ht²) has tangent (2, 2ht) throughout the unit interval.
fn parabola(h: i32) -> BezierParallel2 {
    QuadraticBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, h))
        .parallel_left(Real::zero())
        .unwrap()
}

/// At 1/2 and 1/4 the tangents are (2,2) and (2,4).
/// Their determinant is 4 and dot product is 12. Swapping operands
/// negates only the determinant. A signed distance change leaves both
/// source products unchanged.
#[test]
fn source_products() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let a = parabola(2);
        let b = parabola(8);
        let p = BezierParameter2::Exact(r!(1 / 2));
        let q = BezierParameter2::Exact(r!(1 / 4));
        let pair = || a.source_tangent_pair_cross_and_dot_signs(&p, &b, &q, &policy);
        let weighted = |n: i32| {
            a.source_tangent_pair_cross_dot_linear_combination_sign(
                &p,
                &b,
                &q,
                &Real::from(n),
                &r!(-1),
                &policy,
            )
        };
        let same = || a.source_tangent_pair_cross_and_dot_signs(&p, &a, &p, &policy);
        for products in [44, 24] {
            assert_eq!(
                decided_ok(check_rational_dispatch((0, products), pair)),
                (Positive, Positive)
            );
            assert_eq!(
                decided_ok(check_rational_dispatch((0, 20), || weighted(3))),
                Zero
            );
            assert_eq!(
                decided_ok(check_rational_dispatch((0, 8), same)),
                (Zero, Positive)
            );
            after_denial(|| {
                assert_eq!(
                    pair().unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
                assert_eq!(
                    weighted(3).unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
                assert_eq!(
                    same().unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            });
        }
        assert_eq!(decided_ok(weighted(2)), Negative);
        assert_eq!(decided_ok(weighted(4)), Positive);
        let shifted = b.with_distance(r!(-2)).unwrap();
        assert_eq!(
            decided_ok(shifted.source_tangent_pair_cross_and_dot_signs(&q, &a, &p, &policy)),
            (Negative, Positive)
        );
        assert_eq!(
            decided_ok(b.source_tangent_pair_cross_dot_linear_combination_sign(
                &q,
                &shifted,
                &q,
                &r!(4),
                &r!(-1),
                &policy
            )),
            Negative
        );
    }
}

/// With the vector first, cross is −4 and dot is 12. Deny each scaled
/// row and combination, including the sum whose evaluated sign is zero.
/// Cancellation while allocating that sum must stop the query as well.
#[test]
fn vector_rows() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let a = parabola(2);
        a.differential().unwrap();
        let t = CurveParameter2::from(r!(1 / 2));
        let vector = || a.vector_tangent_cross_and_dot_signs(&t, &r!(2), &r!(4), &policy);
        let scalar = || {
            a.vector_source_tangent_cross_dot_linear_combination_sign(
                &t,
                &r!(2),
                &r!(4),
                &r!(3),
                &r!(1),
                &policy,
            )
        };
        for skip in 0..6 {
            assert!(matches!(
                interrupt_workspace_for::<Real, _>(2, skip, None, vector),
                Err(CurveError::StorageUnavailable)
            ));
        }
        for skip in 0..3 {
            assert!(matches!(
                interrupt_workspace_for::<Real, _>(2, skip, None, scalar),
                Err(CurveError::StorageUnavailable)
            ));
        }
        let token = CancellationToken::new();
        let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            assert_eq!(
                interrupt_workspace_for::<Real, _>(2, 2, Some(token.clone()), scalar).unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert_eq!(
            decided_ok(check_rational_dispatch((0, 12), vector)),
            (Negative, Positive)
        );
        assert_eq!(decided_ok(check_rational_dispatch((0, 8), scalar)), Zero);
    }
}

/// On either branch of x = (2t−1)² the primitive horizontal direction
/// has a definite sign. Failure must not fill the requested cache slot.
/// Concurrent retries share the winning negative field across distances.
#[test]
fn oriented_field_retry() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let a = QuadraticBezier2::new(pt!(1, 0), pt!(-1, 0), pt!(1, 0))
            .parallel_left(Real::one())
            .unwrap();
        let at = |t| a.source_oriented_regularized_tangent_field_at_interior(&t, &policy);
        let positive = || at(r!(3 / 4));
        let negative = || at(r!(1 / 4));
        let cache = &a.data.source.primitive_tangent;
        for forward in [true, false] {
            let query = || if forward { positive() } else { negative() };
            assert!(matches!(
                interrupt_owner::<BezierAnalyticParallelTangentField2, _>(0, None, query),
                Err(CurveError::StorageUnavailable)
            ));
            let token = CancellationToken::new();
            let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                assert!(matches!(
                    interrupt_owner::<BezierAnalyticParallelTangentField2, _>(
                        0,
                        Some(token.clone()),
                        query
                    ),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ));
            });
            assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
            if forward {
                assert!(cache.get().is_none());
                let field = decided_ok(positive()).unwrap();
                assert_eq!(Real::eval_poly(&field.x, &r!(1 / 2)), r!(8));
                assert_eq!(Real::eval_poly(&field.y, &r!(1 / 2)), Real::zero());
            }
        }
        let primitive = cache.get().unwrap().as_ref().unwrap();
        assert!(primitive.reversed_field.get().is_none());
        assert!(matches!(
            interrupt_workspace_for::<Real, _>(1, 0, None, negative),
            Err(CurveError::StorageUnavailable)
        ));
        assert!(primitive.reversed_field.get().is_none());
        let fields = shared_reads(4, |i| {
            let shifted = a.with_distance(Real::from(i as i32)).unwrap();
            decided_ok(
                shifted.source_oriented_regularized_tangent_field_at_interior(&r!(1 / 4), &policy),
            )
            .unwrap()
        });
        for field in fields {
            assert!(Arc::ptr_eq(&field, primitive.reversed_field.get().unwrap()));
            assert_eq!(Real::eval_poly(&field.x, &r!(1 / 2)), r!(-8));
            assert_eq!(Real::eval_poly(&field.y, &r!(1 / 2)), Real::zero());
        }
        after_denial(|| {
            assert!(matches!(
                negative(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ))
        });
        assert!(Arc::ptr_eq(
            &decided_ok(negative()).unwrap(),
            primitive.reversed_field.get().unwrap()
        ));
    }
}

/// A constant GCD leaves the original tangent usable. Neither cached
/// absence of a common factor nor zero distance bypasses denied work.
#[test]
fn cached_absence() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let a = parabola(2);
        let query = || a.source_oriented_regularized_tangent_field_at_interior(&r!(1 / 2), &policy);
        let range = CurveParameterRange2::unit();
        let zero = || {
            a.source_tangent_field_for_offset_incidence(
                CurveParameterDomain2::new(&range, None),
                &policy,
            )
        };
        assert!(decided_ok(query()).is_none());
        after_denial(|| {
            for result in [query(), zero()] {
                assert!(matches!(
                    result,
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ));
            }
        });
        assert!(decided_ok(query()).is_none());
        assert!(decided_ok(zero()).is_none());
    }
}

/// For H=(1+2s,3) and K=(4,5+6t+7t²), three times the determinant
/// minus the dot product cancels both positive powers of t at s=0.
/// The mixed terms and the zero coefficients retain their chart positions.
#[test]
fn unequal_degrees() {
    use crate::test_support::bivariate;
    let x = [r!(1), r!(2)];
    let y = [r!(3)];
    let u = [r!(4)];
    let v = [r!(5), r!(6), r!(7)];
    let (cross, dot) = tangent_products([&x, &y], [&u, &v]).unwrap();
    assert_eq!(cross, bivariate(&[&[-7, 6, 7], &[10, 12, 14]]));
    assert_eq!(dot, bivariate(&[&[19, 18, 21], &[8, 0, 0]]));
    let weighted = weighted_tangent_product([&x, &y], [&u, &v], &r!(3), &r!(-1)).unwrap();
    assert_eq!(weighted, bivariate(&[&[-40, 0, 0], &[22, 36, 42]]));
}

/// The rank-one fallback must prove proportionality coefficient by
/// coefficient before returning the increasing left-branch direction.
/// An isolated tangent match on a parabola cannot prove constant rank.
#[test]
fn rank_one_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let a = QuadraticBezier2::new(pt!(1, 2), pt!(-1, -2), pt!(1, 2))
            .parallel_left(Real::one())
            .unwrap();
        let differential = a.differential().unwrap();
        let at = || a.source_constant_tangent_field_at_interior(differential, &r!(1 / 4), &policy);
        for (n, count) in [(2, 3), (1, 2)] {
            for skip in 0..count {
                assert!(matches!(
                    interrupt_workspace_for::<Real, _>(n, skip, None, at),
                    Err(CurveError::StorageUnavailable)
                ));
            }
        }
        assert!(matches!(
            interrupt_owner::<BezierAnalyticParallelTangentField2, _>(0, None, at),
            Err(CurveError::StorageUnavailable)
        ));
        let field = decided_ok(at()).unwrap();
        assert_eq!(field.x, [r!(-1)]);
        assert_eq!(field.y, [r!(-2)]);
        let b = parabola(2);
        assert!(
            decided_ok(b.source_constant_tangent_field_at_interior(
                b.differential().unwrap(),
                &r!(1 / 4),
                &policy
            ))
            .is_none()
        );
    }
}

/// At t=0 on the parabola the positive unit tangent goes from (0,0)
/// to (1,0). Refuse each squared-speed row before retaining that line.
#[test]
fn support_speed_rows() {
    use crate::test_support::assert_same_point;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let a = parabola(2);
        let range = CurveParameterRange2::unit();
        let query = || {
            a.regular_source_point_and_tangent_support(
                &a,
                &Real::zero().into(),
                &range,
                Positive,
                &policy,
            )
        };
        let _ = decided_ok(query());
        for skip in 0..3 {
            assert!(matches!(
                interrupt_workspace_for::<Real, _>(3, skip, None, query),
                Err(CurveError::StorageUnavailable)
            ));
        }
        let (point, support) = decided_ok(query());
        assert_same_point(&point, &pt!(0, 0).into(), &policy);
        assert_same_point(support.start(), &point, &policy);
        assert_same_point(support.end(), &pt!(1, 0).into(), &policy);
    }
}

/// Continue (1,2)(2t−1)² beyond t=1. The removed factor is positive
/// throughout that ray. Incidence needs both products and their sum
/// even when the finite cell already owns the field.
#[test]
fn ray_orientation() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let a = QuadraticBezier2::new(pt!(1, 2), pt!(-1, -2), pt!(1, 2))
            .parallel_left(Real::one())
            .unwrap();
        let range = CurveParameterRange2::try_new(r!(3 / 4).into(), Real::one().into()).unwrap();
        let incident = decided_ok(a.incident_domain_from_parameter(
            range.end(),
            BezierParameterRayDirection2::Increasing,
            &policy,
        ));
        let domain = CurveParameterDomain2::new(&range, Some(incident.parameter_ray()));
        let field =
            decided_ok(a.source_oriented_regularized_tangent_field(&range, &policy)).unwrap();
        let query = || a.source_tangent_field_for_offset_incidence(domain, &policy);
        for skip in 0..3 {
            assert!(matches!(
                interrupt_workspace_for::<Real, _>(2, skip, None, query),
                Err(CurveError::StorageUnavailable)
            ));
        }
        assert!(Arc::ptr_eq(&field, &decided_ok(query()).unwrap()));
    }
}
