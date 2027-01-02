//! Exercise circular carrier selection and the chart attached to a fillet cut.

use super::*;
use crate::UncertaintyReason;
use crate::storage::interrupt_owner;
use crate::test_support::{after_denial, assert_same_point, homogeneous_parabola};
use crate::{BezierSplitFragment2, CancellationToken, PredicatePolicy, WorkBudget, WorkKind};

/// Affine controls and weights of the first quadrant of the unit circle.
fn quarter_circle_net() -> (Vec<Point2>, Vec<Real>) {
    (
        vec![pt!(1, 0), pt!(1, 1), pt!(0, 1)],
        vec![r!(1), r!(1 / 2).sqrt().unwrap(), r!(1)],
    )
}

/// The quadratic with middle weight √(1/2) runs counterclockwise
/// from (1,0) to (0,1). Compare the same arc in a direct chart, a
/// clamped spline chart on [2,5], its zero parallel on [0,1] and a
/// reversed selected chart. Keep the original family on refusal.
#[test]
fn corner_chart_owner_retry() {
    let (controls, weights) = quarter_circle_net();
    let rational = RationalBezier2::try_new(controls.clone(), weights.clone()).unwrap();
    let direct = Curve2::try_from(rational.clone()).unwrap();
    let spline = Curve2::try_nurbs(
        2,
        controls,
        weights,
        vec![r!(2), r!(2), r!(2), r!(5), r!(5), r!(5)],
    )
    .unwrap();
    let parallel = Curve2::try_analytic_parallel(
        rational.parallel_left(r!(0)).unwrap(),
        crate::BezierParameterRange2::try_new(
            BezierParameter2::Exact(r!(0)),
            BezierParameter2::Exact(r!(1)),
        )
        .unwrap(),
    )
    .unwrap();
    let selected = crate::bezier_split::BezierSelectedFiberFragment2::new(
        crate::bezier_split::BezierSelectedFiberSource2::Rational(rational),
        CurveParameterRange2::unit(),
        pt!(1, 0).into(),
        pt!(0, 1).into(),
    )
    .reversed();
    let reverse =
        Curve2::from_retained_fragment(BezierSplitFragment2::SelectedFiber(selected)).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for operation in [CurveOperation2::Chamfer, CurveOperation2::Fillet] {
            for (source, start, end, reversed) in [
                (&direct, r!(0), r!(1), false),
                (&spline, r!(2), r!(5), false),
                (&parallel, r!(0), r!(1), false),
                (&reverse, r!(1), r!(0), true),
            ] {
                let query = || {
                    exact_corner_carrier(
                        source,
                        true,
                        operation,
                        &crate::policy::principal_context(),
                    )
                };
                let blocked =
                    |reason| Some(ExactCurveError::blocked(operation, source.family(), reason));
                let refused = crate::evaluate_under(policy, || {
                    interrupt_owner::<RetainedRationalCornerArc2, _>(0, None, query)
                })
                .certified()
                .unwrap();
                assert_eq!(
                    refused.err(),
                    blocked(UncertaintyReason::StorageUnavailable)
                );
                let token = CancellationToken::new();
                let cancelled = crate::evaluate_with_cancellable_budget(
                    policy,
                    WorkBudget::UNLIMITED,
                    &token,
                    || {
                        let result = interrupt_owner::<RetainedRationalCornerArc2, _>(
                            0,
                            Some(token.clone()),
                            query,
                        );
                        assert_eq!(result.err(), blocked(UncertaintyReason::BudgetExhausted));
                    },
                );
                assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
                crate::evaluate_under(policy, || {
                    let Some(ExactCornerCarrier2::RetainedRationalArc(arc)) = query().unwrap()
                    else {
                        panic!("expected a circular chart")
                    };
                    assert_eq!(arc.support().center(), &pt!(0, 0));
                    assert_eq!(arc.support().radius_squared_ref(), &r!(1));
                    assert_eq!(arc.support().is_clockwise(), reversed);
                    let context = crate::policy::principal_context();
                    for (previous, t, point) in [
                        (false, start, arc.fragment.start_point()),
                        (true, end, arc.fragment.end_point()),
                    ] {
                        let mapped = arc
                            .curve_parameter(
                                arc.corner_parameter(previous),
                                operation,
                                source.family(),
                                &context,
                            )
                            .unwrap();
                        assert_eq!(mapped, t.into());
                        let expected = if previous != reversed {
                            pt!(0, 1)
                        } else {
                            pt!(1, 0)
                        };
                        assert_same_point(point, &expected.into(), &context);
                    }
                })
                .certified()
                .unwrap();
            }
        }
    }
}

/// A noncircular parabola can use the general solver. A work refusal
/// on that same probe must stop the edit even with warm evidence.
#[test]
fn corner_chart_decline_observes_work() {
    let source = Curve2::try_from(homogeneous_parabola()).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for op in [CurveOperation2::Chamfer, CurveOperation2::Fillet] {
            let query = || exact_corner_carrier(&source, false, op, &policy);
            assert!(matches!(
                query().unwrap(),
                Some(ExactCornerCarrier2::Bezier(_))
            ));
            after_denial(|| {
                assert_eq!(
                    query().err(),
                    Some(ExactCurveError::blocked(
                        op,
                        source.family(),
                        UncertaintyReason::BudgetExhausted
                    ))
                )
            });
            assert!(matches!(
                query().unwrap(),
                Some(ExactCornerCarrier2::Bezier(_))
            ));
        }
    }
}

/// Replacing an existing chart is transactional. The old owner survives
/// refusal and the retry carries the complete evaluator over [0,1].
#[test]
fn fillet_chart_replacement_keeps_prior_owner() {
    let (controls, weights) = quarter_circle_net();
    let source = RationalBezier2::try_new(controls, weights).unwrap();
    let diagonal = r!(1 / 2).sqrt().unwrap();
    let mut cut = CornerTrimCut2 {
        parameter: r!(1 / 2).into(),
        point: Point2::new(diagonal.clone(), diagonal).into(),
        placement: CornerPlacement2::Trim,
        replacement: None,
    };
    for family in [CurveFamily2::CircularArc, CurveFamily2::RationalBezier] {
        cut.replace_fillet_chart(source.clone(), family).unwrap();
        let prior = cut.replacement.clone().unwrap();
        let result = interrupt_owner::<BezierSplitFragment2, _>(0, None, || {
            cut.replace_fillet_chart(source.clone(), family)
        });
        assert_eq!(
            result,
            Err(ExactCurveError::blocked(
                CurveOperation2::Fillet,
                family,
                UncertaintyReason::StorageUnavailable
            ))
        );
        assert!(Shared::ptr_eq(&prior, cut.replacement.as_ref().unwrap()));
        cut.replace_fillet_chart(source.clone(), family).unwrap();
        assert!(!Shared::ptr_eq(&prior, cut.replacement.as_ref().unwrap()));
        assert_eq!(
            cut.replacement_curve(),
            Some(&BezierSubcurve2::Rational(source.clone()))
        );
        let replacement = cut.replacement.as_deref().unwrap();
        assert_eq!(
            replacement.curve_region_parameter_range(),
            CurveParameterRange2::unit()
        );
        let replay = Curve2::from_retained_fragment(replacement.clone()).unwrap();
        assert_same_point(
            &replay.point_at(&cut.parameter).unwrap(),
            &cut.point,
            &CurveContext::STRICT,
        );
    }
}
