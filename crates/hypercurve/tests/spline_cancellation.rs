//! Parameter cancellation through the public spline and Curve2 evaluators.

/// Construct exact ratios and point coordinates for independent chart values.
#[macro_use]
#[path = "../src/test_macros.rs"]
mod test_macros;

use hypercurve::{
    Curve2, CurveError, CurveGeometry2, CurveOperation2, CurveParameterSide2, ExactCurveError,
    Point2, PredicatePolicy, Real, evaluate_under,
};
use hyperreal::Problem;
use std::sync::{
    Arc,
    atomic::{AtomicBool, Ordering},
};

/// Check point and jet diagnostics independently in the source and generic charts.
fn check(curve: &Curve2, t: &Real, wrapped: bool, expected: Option<ExactCurveError>) {
    let side = CurveParameterSide2::Right;
    let direct = match (curve.geometry().unwrap(), wrapped) {
        (CurveGeometry2::PolynomialBSpline(s), false) => {
            [s.point_at(t).err(), s.derivatives_at_side(t, 2, side).err()]
        }
        (CurveGeometry2::Nurbs(s), false) => {
            [s.point_at(t).err(), s.derivatives_at_side(t, 2, side).err()]
        }
        (CurveGeometry2::PolynomialBSpline(s), true) => [
            s.point_at_wrapped(t).err(),
            s.derivatives_at_wrapped_side(t, 2, side).err(),
        ],
        (CurveGeometry2::Nurbs(s), true) => [
            s.point_at_wrapped(t).err(),
            s.derivatives_at_wrapped_side(t, 2, side).err(),
        ],
        _ => unreachable!("spline fixtures only"),
    };
    let generic = if wrapped {
        [
            curve.point_at_wrapped_side(t, side).err(),
            curve.derivative_at_wrapped(t).err(),
        ]
    } else {
        let parameter = t.clone().into();
        [
            curve.point_at_side(&parameter, side).err(),
            curve.derivative_at(&parameter).err(),
        ]
    };
    for observed in direct.into_iter().chain(generic) {
        assert_eq!(observed, expected);
    }
}

/// sin(1) lies between 5/6 and 1, inside every first span below.
/// Repeat with warm caches, keeping the same parameter and spline on retry.
fn exercise(curve: Curve2, wrapped: bool) {
    let failure = |cause| ExactCurveError::Invalid {
        operation: CurveOperation2::Evaluation,
        family: Some(curve.family()),
        cause,
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut t = Real::one().sin();
        let stop = Arc::new(AtomicBool::new(true));
        t.abort(stop.clone());
        evaluate_under(policy, || {
            for _ in 0..2 {
                stop.store(true, Ordering::Relaxed);
                let error = if wrapped && !curve.is_periodic() {
                    CurveError::CurveIsNotPeriodic
                } else {
                    CurveError::Scalar(Problem::Cancelled)
                };
                check(&curve, &t, wrapped, Some(failure(error)));
                stop.store(false, Ordering::Relaxed);
                if !wrapped || curve.is_periodic() {
                    check(&curve, &t, wrapped, None);
                }
            }
        })
        .certified()
        .unwrap();
    }
}

/// A clamped linear chart and a cyclic quadratic with a four-unit period.
fn splines(periodic: bool) -> [Curve2; 2] {
    let p = Point2::from_values;
    if periodic {
        let points = vec![p(0, 0), p(2, 0), p(2, 2), p(0, 2)];
        let knots: Vec<_> = (0..=4).map(Real::from).collect();
        [
            Curve2::try_periodic_polynomial_bspline(2, points.clone(), knots.clone()).unwrap(),
            Curve2::try_periodic_nurbs(
                2,
                points,
                vec![1.into(), 2.into(), 3.into(), 4.into()],
                knots,
            )
            .unwrap(),
        ]
    } else {
        let points = vec![p(0, 0), p(2, 0)];
        let knots = vec![0.into(), 0.into(), 1.into(), 1.into()];
        [
            Curve2::try_polynomial_bspline(1, points.clone(), knots.clone()).unwrap(),
            Curve2::try_nurbs(1, points, vec![1.into(), 2.into()], knots).unwrap(),
        ]
    }
}

/// Preserve a stop before comparing the polynomial seam endpoints.
#[test]
fn polynomial_seam_cancellation() {
    exercise(splines(true)[0].clone(), false);
}

/// Preserve a stop before comparing the weighted seam endpoints.
#[test]
fn nurbs_seam_cancellation() {
    exercise(splines(true)[1].clone(), false);
}

/// On an open spline, stop before span selection. Wrapping is still inapplicable.
#[test]
fn open_span_cancellation() {
    for curve in splines(false) {
        exercise(curve.clone(), true);
        exercise(curve, false);
    }
}

/// Keep the original signal even if division by four produces another graph.
#[test]
fn wrapped_parameter_cancellation() {
    for curve in splines(true) {
        exercise(curve, true);
    }
}

/// Exact rational parameters need no refinement. At t = 1/2 the first
/// cyclic basis has values (1,6,1)/8 and derivatives (-1,0,1)/2.
/// Weighting by (1,2,3) gives denominator 2 and derivative 1.
#[test]
fn rational_parameter_with_signal_keeps_exact_jets() {
    let mut t = r!(1 / 2);
    t.abort(Arc::new(AtomicBool::new(true)));
    let parameter = t.clone().into();
    let expected = [
        (pt!(1, 0), (r!(2), r!(0))),
        (pt!(r!(4 / 3), 0), (r!(16 / 9), r!(0))),
        (pt!(r!(7 / 4), r!(1 / 4)), (r!(1), r!(1))),
        (pt!(r!(15 / 8), r!(3 / 8)), (r!(9 / 16), r!(21 / 16))),
    ];
    for (curve, (point, (dx, dy))) in splines(false)
        .into_iter()
        .chain(splines(true))
        .zip(expected)
    {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            evaluate_under(policy, || {
                assert_eq!(
                    curve.point_at(&parameter).unwrap().coordinates(),
                    Some(&point)
                );
                let derivative = curve.derivative_at(&parameter).unwrap();
                assert_eq!(derivative.represented_coordinates(), Some((&dx, &dy)));
                if curve.is_periodic() {
                    assert_eq!(curve.point_at_wrapped(&t).unwrap(), point);
                    assert_eq!(curve.derivative_at_wrapped(&t).unwrap(), derivative);
                }
            })
            .certified()
            .unwrap();
        }
    }
}

/// A second restriction keeps the original chart after reversal. The
/// derivative is taken with respect to that chart, including at either end.
fn reversed_trim(source: &Curve2, end: Real) -> Curve2 {
    use hypercurve::CurveParameterRange2;
    let trim = |curve: &Curve2, start: Real, end: Real| {
        curve
            .restrict_source(CurveParameterRange2::try_new(start.into(), end.into()).unwrap())
            .unwrap()
    };
    let outer = trim(source, r!(1 / 4), Real::one()).reversed().unwrap();
    let inner = trim(&outer, r!(1 / 2), end);
    let (root, _, reversed) = inner.source_restriction().unwrap();
    assert!(reversed);
    assert_eq!(root, source);
    inner
}

/// Compare point and derivative diagnostics for the same chart position.
/// Zero-order requests still have to establish domain membership.
fn range_errors(curve: &Curve2, t: &Real) -> [Option<ExactCurveError>; 4] {
    let t = t.clone().into();
    [
        curve.point_at(&t).err(),
        curve.derivative_at(&t).err(),
        curve.derivatives_at(&t, 0).err(),
        curve
            .derivatives_at_side(&t, 2, CurveParameterSide2::Left)
            .err(),
    ]
}

/// Preserve the original stop through both range comparisons and any
/// stored endpoint hit. Clear it and retry the same query twice.
fn check_restricted_signal(source: &Curve2, at_end: bool) {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut t = Real::one().sin();
        let curve = reversed_trim(source, if at_end { t.clone() } else { r!(7 / 8) });
        let stop = Arc::new(AtomicBool::new(false));
        t.abort(stop.clone());
        let expected = ExactCurveError::Invalid {
            operation: CurveOperation2::Evaluation,
            family: Some(source.family()),
            cause: CurveError::Scalar(Problem::Cancelled),
        };
        evaluate_under(policy, || {
            for _ in 0..2 {
                stop.store(true, Ordering::Relaxed);
                assert_eq!(
                    range_errors(&curve, &t),
                    std::array::from_fn(|_| Some(expected.clone()))
                );
                stop.store(false, Ordering::Relaxed);
                assert_eq!(range_errors(&curve, &t), [const { None }; 4]);
            }
        })
        .certified()
        .unwrap();
    }
}

/// A restricted parameter is compared before the native spline can inspect it.
#[test]
fn restricted_interior_cancellation() {
    for curve in splines(false).into_iter().chain(splines(true)) {
        check_restricted_signal(&curve, false);
    }
}

/// An identical upper endpoint can bypass native point evaluation entirely.
#[test]
fn restricted_endpoint_cancellation() {
    let line =
        Curve2::try_from(hypercurve::LineSeg2::try_new(pt!(0, 0), pt!(2, 0)).unwrap()).unwrap();
    check_restricted_signal(&line, true);
    for curve in splines(false) {
        check_restricted_signal(&curve, true);
    }
}

/// Asking for a derivative outside a retained chart is an evaluation
/// failure even when the domain was created by a subdivision.
#[test]
fn restricted_evaluation_reports_its_own_operation() {
    for source in splines(false).into_iter().chain(splines(true)) {
        let curve = reversed_trim(&source, r!(7 / 8));
        let expected = ExactCurveError::Invalid {
            operation: CurveOperation2::Evaluation,
            family: Some(source.family()),
            cause: CurveError::InvalidCurveParameter,
        };
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            evaluate_under(policy, || {
                for t in [r!(1 / 4), Real::one()] {
                    assert_eq!(
                        range_errors(&curve, &t),
                        std::array::from_fn(|_| Some(expected.clone()))
                    );
                }
            })
            .certified()
            .unwrap();
        }
    }
}

/// At the corners of a degree-one spline the outside jets are horizontal.
/// In the trimmed chart s = t - 1 the vertical segment has y = 2s or,
/// with weights 2 and 3, y = 6s/(2+s). Reversing traversal does not
/// reverse the source chart. A rational query needs no refinement.
#[test]
fn restricted_rational_knots_use_inward_jets() {
    use hypercurve::CurveParameterRange2;
    let points = vec![pt!(0, 0), pt!(1, 0), pt!(1, 2), pt!(4, 2)];
    let knots: Vec<_> = [0, 0, 1, 2, 3, 3].map(Real::from).into();
    let polynomial = Curve2::try_polynomial_bspline(1, points.clone(), knots.clone()).unwrap();
    let weighted =
        Curve2::try_nurbs(1, points, [1, 2, 3, 4].map(Real::from).into(), knots).unwrap();
    for (source, jets) in [
        (polynomial, [(r!(2), r!(0)), (r!(2), r!(0))]),
        (weighted, [(r!(3), r!(-3)), (r!(4 / 3), r!(-8 / 9))]),
    ] {
        let range =
            CurveParameterRange2::try_new(Real::one().into(), Real::from(2).into()).unwrap();
        let trim = source.restrict_source(range).unwrap();
        for curve in [&trim, &trim.reversed().unwrap()] {
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                evaluate_under(policy, || {
                    for (i, (dy, ddy)) in jets.iter().enumerate() {
                        let (mut t, point, outside) = if i == 0 {
                            (Real::one(), pt!(1, 0), CurveParameterSide2::Left)
                        } else {
                            (Real::from(2), pt!(1, 2), CurveParameterSide2::Right)
                        };
                        t.abort(Arc::new(AtomicBool::new(true)));
                        let t = t.into();
                        assert_eq!(
                            curve.point_at_side(&t, outside).unwrap().coordinates(),
                            Some(&point)
                        );
                        let derivatives = curve.derivatives_at_side(&t, 2, outside).unwrap();
                        assert_eq!(derivatives.len(), 2);
                        assert_eq!(
                            derivatives[0].represented_coordinates(),
                            Some((&Real::zero(), dy))
                        );
                        assert_eq!(
                            derivatives[1].represented_coordinates(),
                            Some((&Real::zero(), ddy))
                        );
                    }
                })
                .certified()
                .unwrap();
            }
        }
    }
}
