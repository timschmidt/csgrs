//! Allocation and exactness of polynomial evaluation and its consumers.

use super::*;
use crate::BezierSubcurve2;
use crate::test_support::decided;

/// The quadratic arch is (2t,4t(1−t)). Its only interior extremum
/// is at t=1/2. The cubic arch is (3t,6t(1−t)) with the same cut.
fn arches() -> [BezierSubcurve2; 2] {
    [
        BezierSubcurve2::Quadratic(QuadraticBezier2::new(pt!(0, 0), pt!(1, 2), pt!(2, 0))),
        BezierSubcurve2::Cubic(CubicBezier2::new(
            pt!(0, 0),
            pt!(1, 2),
            pt!(2, 2),
            pt!(3, 0),
        )),
    ]
}

/// Require the evaluated extremum and both corners. A refusal must
/// leave the original control polygon available for a complete retry.
#[test]
fn extrema_storage() {
    for (curve, top) in arches()
        .into_iter()
        .zip([pt!(2, 1), Point2::new(r!(3), r!(3 / 2))])
    {
        let query = || match &curve {
            BezierSubcurve2::Quadratic(q) => q.certified_bounds(),
            BezierSubcurve2::Cubic(c) => c.certified_bounds(),
            _ => unreachable!(),
        };
        for skip in 0..3 {
            assert_eq!(
                Point2::refuse_storage(skip, query),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(
                decided(query()),
                Aabb2::new_unchecked(pt!(0, 0), top.clone())
            );
        }
    }
}

/// An interior witness cannot be reported as either present or
/// absent when its coordinates could not be stored.
#[test]
fn arch_contact_storage() {
    let half = r!(1 / 2);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (curve, summit) in arches()
            .into_iter()
            .zip([pt!(1, 1), Point2::new(r!(3 / 2), r!(3 / 2))])
        {
            let query = || match &curve {
                BezierSubcurve2::Quadratic(q) => {
                    q.contains_point_at_parameter_with_policy(&summit, half.clone(), &policy)
                }
                BezierSubcurve2::Cubic(c) => {
                    c.contains_point_at_parameter_with_policy(&summit, half.clone(), &policy)
                }
                _ => unreachable!(),
            };
            assert_eq!(
                Point2::refuse_storage(0, query),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert!(decided(query()));
            let root = || match &curve {
                BezierSubcurve2::Quadratic(q) => {
                    q.parameters_for_point_with_policy(&summit, &policy)
                }
                BezierSubcurve2::Cubic(c) => {
                    c.dyadic_parameters_for_point_with_policy(&summit, &policy)
                }
                _ => unreachable!(),
            };
            assert_eq!(
                Point2::refuse_storage(0, root),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(decided(root()), vec![half.clone()]);
        }
    }
}

/// Subcurve evaluation at the summit must preserve storage refusal
/// independently of whether an approximate terminal is permitted.
#[test]
fn subcurve_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (curve, summit) in arches()
            .into_iter()
            .zip([pt!(1, 1), Point2::new(r!(3 / 2), r!(3 / 2))])
        {
            let query = || curve.point_at_with_policy(&r!(1 / 2), &policy);
            assert_eq!(
                Point2::refuse_storage(0, query),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(decided(query()), summit);
        }
    }
}

/// Reject a denied operation before publication. Keep both charts and
/// their shared endpoint exact on retry.
fn check_children<const N: usize>(
    owners: usize,
    split: impl Fn() -> CurveResult<([Point2; N], [Point2; N])>,
    expected: ([Point2; N], [Point2; N]),
) {
    crate::test_support::after_denial(|| {
        assert!(matches!(
            split(),
            Err(crate::CurveError::UncertainFiniteCurveProjection {
                reason: UncertaintyReason::BudgetExhausted
            })
        ))
    });
    for skip in 0..owners {
        assert_eq!(
            Point2::refuse_storage(skip, &split),
            Err(crate::CurveError::StorageUnavailable)
        );
        let children = split().unwrap();
        assert_eq!(children, expected);
        assert!(children.0[N - 1].shares_storage(&children.1[0]));
    }
}

/// At t=1/2 the two controls adjoining (1,1) both have y=1.
/// The two local midpoints correspond to t=1/4 and t=3/4.
#[test]
fn quadratic_cut_storage() {
    let [BezierSubcurve2::Quadratic(q), _] = arches() else {
        unreachable!()
    };
    let split = || {
        let (a, b) = q.split_at_exact(r!(1 / 2))?;
        Ok((
            a.control_points().map(Clone::clone),
            b.control_points().map(Clone::clone),
        ))
    };
    check_children(
        3,
        split,
        (
            [pt!(0, 0), pt!(r!(1 / 2), 1), pt!(1, 1)],
            [pt!(1, 1), pt!(r!(3 / 2), 1), pt!(2, 0)],
        ),
    );
    let (a, b) = q.split_at_exact(r!(1 / 2)).unwrap();
    assert_eq!(a.point_at(r!(1 / 2)).unwrap(), pt!(r!(1 / 2), r!(3 / 4)));
    assert_eq!(b.point_at(r!(1 / 2)).unwrap(), pt!(r!(3 / 2), r!(3 / 4)));
}

/// The summit is (3/2,3/2). Neither child may escape if a control
/// of the other one is refused. Both quarter points have y=9/8.
#[test]
fn cubic_cut_storage() {
    let [_, BezierSubcurve2::Cubic(c)] = arches() else {
        unreachable!()
    };
    let split = || {
        let (a, b) = c.split_at_exact(r!(1 / 2))?;
        Ok((
            a.control_points().map(Clone::clone),
            b.control_points().map(Clone::clone),
        ))
    };
    let summit = pt!(r!(3 / 2), r!(3 / 2));
    check_children(
        5,
        split,
        (
            [
                pt!(0, 0),
                pt!(r!(1 / 2), 1),
                pt!(1, r!(3 / 2)),
                summit.clone(),
            ],
            [summit, pt!(2, r!(3 / 2)), pt!(r!(5 / 2), 1), pt!(3, 0)],
        ),
    );
    let (a, b) = c.split_at_exact(r!(1 / 2)).unwrap();
    assert_eq!(a.point_at(r!(1 / 2)).unwrap(), pt!(r!(3 / 4), r!(9 / 8)));
    assert_eq!(b.point_at(r!(1 / 2)).unwrap(), pt!(r!(9 / 4), r!(9 / 8)));
}

/// The normal of (2t,0) points straight up. A refused source at
/// distance zero or displaced point at distance one must reach the
/// public evaluation error with its operation and family intact.
#[test]
fn parallel_evaluation_storage() {
    for distance in [0, 1] {
        let q = QuadraticBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 0))
            .parallel_left(distance.into())
            .unwrap();
        let query = || q.point_at(&r!(1 / 2));
        assert_eq!(
            Point2::refuse_storage(0, query),
            Err(crate::ExactCurveError::blocked(
                crate::CurveOperation2::Evaluation,
                crate::CurveFamily2::AnalyticParallel,
                UncertaintyReason::StorageUnavailable
            ))
        );
        assert_eq!(query().unwrap(), pt!(1, distance));
    }
}

/// Denial applies to rational Horner and Bernstein evaluation as
/// well as the extrapolated radical chart. Both are exact without a
/// terminal. Check the caller's certainty separately from the value.
#[test]
fn polynomial_evaluation_retry() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for curve in arches() {
            for t in [r!(1 / 2), r!(2).sqrt().unwrap()] {
                let query = || match &curve {
                    BezierSubcurve2::Quadratic(q) => q.point_at(t.clone()),
                    BezierSubcurve2::Cubic(c) => c.point_at(t.clone()),
                    _ => unreachable!(),
                };
                crate::test_support::after_denial(|| {
                    assert!(matches!(
                        query(),
                        Err(crate::CurveError::UncertainFiniteCurveProjection {
                            reason: UncertaintyReason::BudgetExhausted
                        })
                    ))
                });
                assert_eq!(
                    Point2::refuse_storage(0, query),
                    Err(crate::CurveError::StorageUnavailable)
                );
                let products = if t.exact_rational_ref().is_some() {
                    8
                } else {
                    0
                };
                let point = crate::test_support::check_rational_dispatch((0, products), || {
                    crate::evaluate_under(policy.predicate_policy(), query)
                        .certified()
                        .unwrap()
                        .unwrap()
                });
                let scale = match curve {
                    BezierSubcurve2::Quadratic(_) => r!(2),
                    _ => r!(3),
                };
                let x = scale * &t;
                let expected = Point2::new(x.clone(), r!(2) * x * (r!(1) - &t));
                crate::test_support::assert_same_point(&point.into(), &expected.into(), &policy);
            }
        }
    }
}

/// Refusing the solved middle control must block both interpolation
/// entries. The unique control for the half-parameter summit is (1,2).
#[test]
fn interpolation_storage() {
    let midpoint = || QuadraticBezier2::interpolate_midpoint(pt!(0, 0), pt!(1, 1), pt!(2, 0));
    let general = || {
        QuadraticBezier2::interpolate_point_at_parameter(pt!(0, 0), r!(1 / 2), pt!(1, 1), pt!(2, 0))
    };
    crate::test_support::after_denial(|| {
        assert!(matches!(
            midpoint(),
            Err(crate::CurveError::UncertainFiniteCurveProjection {
                reason: UncertaintyReason::BudgetExhausted
            })
        ))
    });
    assert_eq!(
        Point2::refuse_storage(0, midpoint),
        Err(crate::CurveError::StorageUnavailable)
    );
    assert_eq!(
        Point2::refuse_storage(0, general),
        Err(crate::ExactCurveError::blocked(
            crate::CurveOperation2::Interpolation,
            crate::CurveFamily2::QuadraticBezier,
            UncertaintyReason::StorageUnavailable
        ))
    );
    let q = general().unwrap();
    assert_eq!(q.control(), &pt!(1, 2));
    assert_eq!(midpoint().unwrap(), q);
}

/// The two endpoint derivatives (3,6) and (3,−6) determine the
/// interior controls independently. Retry after refusing either one.
#[test]
fn hermite_storage() {
    let start = EndpointTangent2::new(r!(3), r!(6));
    let end = EndpointTangent2::new(r!(3), r!(-6));
    let query =
        || CubicBezier2::interpolate_hermite(pt!(0, 0), start.clone(), pt!(3, 0), end.clone());
    crate::test_support::after_denial(|| {
        assert!(matches!(
            query(),
            Err(crate::CurveError::UncertainFiniteCurveProjection {
                reason: UncertaintyReason::BudgetExhausted
            })
        ))
    });
    for skip in 0..2 {
        assert_eq!(
            Point2::refuse_storage(skip, query),
            Err(crate::CurveError::StorageUnavailable)
        );
        let cubic = query().unwrap();
        assert_eq!(cubic.control1(), &pt!(1, 2));
        assert_eq!(cubic.control2(), &pt!(2, 2));
        assert_eq!(cubic.endpoint_tangent(BezierEndpoint::Start), start);
        assert_eq!(cubic.endpoint_tangent(BezierEndpoint::End), end);
    }
}
