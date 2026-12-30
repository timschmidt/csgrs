//! Segment order, bounded storage and atomic failure of cumulative tables.

use super::*;
use crate::storage::{interrupt_growth, refuse_workspace_for};
use crate::test_support::after_denial;
use crate::{Point2, PredicatePolicy, UncertaintyReason, evaluate_under};

/// The line from (1,0) to (1,2) contributes (1,1,0).
/// Its reverse cancels all three components, including under a
/// different polynomial degree and parameter speed.
#[test]
fn oriented_tables() {
    let a = pt!(1, 0);
    let b = pt!(1, 2);
    let q = QuadraticBezier2::new(a.clone(), a.clone(), b.clone());
    let c = CubicBezier2::new(b.clone(), b.clone(), b.clone(), a);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        evaluate_under(policy, || {
            let forward = BezierAreaMomentPrefixSums2::from_quadratics([&q]).unwrap();
            let reverse = BezierAreaMomentPrefixSums2::from_cubics([&c]).unwrap();
            let pos = forward.total();
            assert_eq!(
                [pos.signed_area(), pos.x_moment(), pos.y_moment()],
                [&r!(1), &r!(1), &r!(0)]
            );
            let neg = reverse.total();
            let moments =
                BezierAreaMomentPrefixSums2::from_contributions([pos.clone(), neg.clone()])
                    .unwrap();
            assert_eq!(moments.segment_count(), 2);
            assert_eq!(
                moments.prefixes(),
                &[
                    BezierAreaMoments2::zero(),
                    pos.clone(),
                    BezierAreaMoments2::zero()
                ]
            );
            assert_eq!(moments.range_contribution(1..2).unwrap(), *neg);
            assert_eq!(
                moments.range_contribution(2..2).unwrap(),
                BezierAreaMoments2::zero()
            );
            let area = BezierAreaPrefixSums2::from_contributions([
                BezierAreaPrefixSums2::from_quadratics([&q])
                    .unwrap()
                    .total()
                    .clone(),
                BezierAreaPrefixSums2::from_cubics([&c])
                    .unwrap()
                    .total()
                    .clone(),
            ])
            .unwrap();
            assert_eq!(area.prefixes(), &[r!(0), r!(1), r!(0)]);
            assert_eq!(area.range_contribution(1..2), Ok(r!(-1)));
            assert_eq!(area.range_contribution(2..2), Ok(r!(0)));
            for (start, end) in [(2, 1), (0, 3), (usize::MAX, usize::MAX)] {
                assert_eq!(
                    area.range_contribution(start..end),
                    Err(CurveError::InvalidBezierRange)
                );
                assert_eq!(
                    moments.range_contribution(start..end),
                    Err(CurveError::InvalidBezierRange)
                );
            }
        })
        .certified()
        .unwrap();
    }
}

/// A known length reserves the zero and all contributions before
/// consuming an item. An unrepresentable zero slot also stops here.
#[test]
fn initial_area_table() {
    let build = || BezierAreaPrefixSums2::from_contributions([r!(1)]);
    assert_eq!(
        refuse_workspace_for::<Real, _>(2, build),
        Err(CurveError::StorageUnavailable)
    );
    assert_eq!(build().unwrap().total(), &r!(1));
    assert_eq!(
        BezierAreaPrefixSums2::from_contributions(
            std::iter::repeat_n(r!(1), usize::MAX).inspect(|_| panic!("read unindexable input"))
        ),
        Err(CurveError::StorageUnavailable)
    );
    let q = QuadraticBezier2::new(pt!(1, 0), pt!(1, 1), pt!(1, 2));
    assert_eq!(
        refuse_workspace_for::<BezierAreaMoments2, _>(2, || {
            BezierAreaMomentPrefixSums2::from_quadratics(
                [&q].into_iter()
                    .inspect(|_| panic!("read before reservation")),
            )
        }),
        Err(CurveError::StorageUnavailable)
    );
    assert_eq!(
        BezierAreaMomentPrefixSums2::from_quadratics([&q])
            .unwrap()
            .total()
            .x_moment(),
        &r!(1)
    );
}

/// Filtering hides the input length. Refused growth must drop the
/// partial sum without consuming the rest of the input.
#[test]
fn growing_moments() {
    let m = BezierAreaMoments2::line_contribution(&pt!(1, 0), &pt!(1, 2)).unwrap();
    let mut values = std::iter::repeat_n(m.clone(), 16).filter(|_| true);
    assert_eq!(
        interrupt_growth::<BezierAreaMoments2, _>(1, None, || {
            BezierAreaMomentPrefixSums2::from_contributions(&mut values)
        }),
        Err(CurveError::StorageUnavailable)
    );
    let remaining = values.count();
    assert!(remaining > 0 && remaining < 15);
    let complete = BezierAreaMomentPrefixSums2::from_contributions(
        std::iter::repeat_n(m, 16).filter(|_| true),
    )
    .unwrap();
    assert_eq!(complete.total().x_moment(), &r!(16));
    let retry =
        || BezierAreaPrefixSums2::from_contributions([r!(2), r!(-3)].into_iter().filter(|_| true));
    assert_eq!(
        interrupt_growth::<Real, _>(0, None, retry),
        Err(CurveError::StorageUnavailable)
    );
    assert_eq!(retry().unwrap().prefixes(), &[r!(0), r!(2), r!(-1)]);
}

/// Neither empty input nor a cached cumulative value overrides a
/// work refusal. Retry recovers the original range and the zero table.
#[test]
fn denied_tables_and_ranges() {
    let empty = || BezierAreaMomentPrefixSums2::from_cubics([]);
    let moments = empty().unwrap();
    let area = BezierAreaPrefixSums2::from_contributions([r!(1)]).unwrap();
    after_denial(|| {
        let denied = CurveError::UncertainFiniteCurveProjection {
            reason: UncertaintyReason::BudgetExhausted,
        };
        assert_eq!(empty(), Err(denied.clone()));
        assert_eq!(
            BezierAreaPrefixSums2::from_contributions([]),
            Err(denied.clone())
        );
        assert_eq!(area.range_contribution(0..1), Err(denied.clone()));
        assert_eq!(moments.range_contribution(0..0), Err(denied));
    });
    assert_eq!(empty().unwrap().prefixes(), &[BezierAreaMoments2::zero()]);
    assert_eq!(area.range_contribution(0..1), Ok(r!(1)));
    assert_eq!(
        moments.range_contribution(0..0),
        Ok(BezierAreaMoments2::zero())
    );
}

/// Cancellation during growth must stop accumulation before the next
/// contribution is requested. A fresh invocation can use the same data.
#[test]
fn cancellation_stops_consumption() {
    let token = crate::CancellationToken::new();
    let values = [r!(2), r!(3)];
    let mut input = values.iter().filter(|_| true).cloned();
    let observed = hypersolve::work_budget::with_cancellable_budget(
        crate::WorkBudget::UNLIMITED,
        &token,
        || {
            let attempt = interrupt_growth::<Real, _>(0, Some(token.clone()), || {
                BezierAreaPrefixSums2::from_contributions(&mut input)
            });
            assert_eq!(
                attempt,
                Err(CurveError::UncertainFiniteCurveProjection {
                    reason: UncertaintyReason::BudgetExhausted
                })
            );
        },
    );
    assert_eq!(
        observed.result.unwrap_err().kind(),
        crate::WorkKind::Cancellation
    );
    assert_eq!(input.next(), Some(r!(3)));
    assert_eq!(
        BezierAreaPrefixSums2::from_contributions(values)
            .unwrap()
            .total(),
        &r!(5)
    );
}
