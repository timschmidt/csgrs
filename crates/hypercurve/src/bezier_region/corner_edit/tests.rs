//! A finite exterior restriction must survive interruption and reconstruction.

use super::*;
use crate::storage::interrupt_owner;
use crate::test_support::assert_same_point;
use crate::{CancellationToken, Curve2, PredicatePolicy, QuadraticBezier2, WorkBudget, WorkKind};

/// For P(t) = (2t, 2t²), keep [−1/2,3/2] in the original parameter.
/// A refused or cancelled owner must leave both cuts unmodified. The
/// retry shares a single interval and preserves traversal and incidence.
#[test]
fn refused_extension_owner() {
    let source = BezierSplitFragment2::Materialized {
        start: BezierParameter2::Exact(r!(0)),
        end: BezierParameter2::Exact(r!(1)),
        curve: BezierSubcurve2::Quadratic(QuadraticBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 2))),
    };
    let cut = |x: Real, y: Real, t: Real| CornerTrimCut2 {
        parameter: t.into(),
        point: Point2::new(x, y).into(),
        placement: CornerPlacement2::Extension,
        replacement: None,
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for operation in [CurveOperation2::Chamfer, CurveOperation2::Fillet] {
            let mut previous = cut(r!(3), r!(9 / 2), r!(3 / 2));
            let mut next = cut(r!(-1), r!(1 / 2), r!(-1 / 2));
            let run = |a: &mut CornerTrimCut2, b: &mut CornerTrimCut2| {
                retain_corner_extension_interval(
                    &source,
                    a,
                    b,
                    operation,
                    &crate::policy::principal_context(),
                )
            };
            let blocked = |reason| {
                Err(ExactCurveError::blocked(
                    operation,
                    CurveFamily2::QuadraticBezier,
                    reason,
                ))
            };
            let result = crate::evaluate_under(policy, || {
                interrupt_owner::<BezierSplitFragment2, _>(0, None, || {
                    run(&mut previous, &mut next)
                })
            })
            .certified()
            .unwrap();
            assert_eq!(result, blocked(UncertaintyReason::StorageUnavailable));
            assert!(previous.replacement.is_none() && next.replacement.is_none());
            let token = CancellationToken::new();
            let cancelled = crate::evaluate_with_cancellable_budget(
                policy,
                WorkBudget::UNLIMITED,
                &token,
                || {
                    let result =
                        interrupt_owner::<BezierSplitFragment2, _>(0, Some(token.clone()), || {
                            run(&mut previous, &mut next)
                        });
                    assert_eq!(result, blocked(UncertaintyReason::BudgetExhausted));
                },
            );
            assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
            assert!(previous.replacement.is_none() && next.replacement.is_none());
            crate::evaluate_under(policy, || {
                run(&mut previous, &mut next).unwrap();
                assert!(Shared::ptr_eq(
                    previous.replacement.as_ref().unwrap(),
                    next.replacement.as_ref().unwrap()
                ));
                let context = crate::policy::principal_context();
                let kept = retained_corner_fragment_between_cuts(
                    &source, &previous, &next, operation, &context,
                )
                .unwrap();
                let curve = Curve2::from_retained_fragment(kept).unwrap();
                for (t, x, y) in [
                    (r!(-1 / 2), r!(-1), r!(1 / 2)),
                    (r!(1 / 2), r!(1), r!(1 / 2)),
                    (r!(3 / 2), r!(3), r!(9 / 2)),
                ] {
                    let point = curve.point_at(&t.into()).unwrap();
                    assert_same_point(&point, &Point2::new(x, y).into(), &context);
                }
            })
            .certified()
            .unwrap();
        }
    }
}
