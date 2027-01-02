//! Work, storage and retry at the boundary between an authored chart and its spans.

use super::*;
use crate::CurveOperation2::{Intersection, Reversal, Subdivision};
use crate::UncertaintyReason::{BudgetExhausted, StorageUnavailable};
use crate::storage::{interrupt_growth, interrupt_owner, refuse_box_for, refuse_workspace_for};
use crate::test_support::{
    after_denial, assert_same_point, assert_storage_blocker, sqrt_half_parameter, strict_parameter,
};
use hypersolve::work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget};

/// Restrict the line (4t, 0) to its middle half. Its chart must survive reversal.
fn middle(source: &Curve2, policy: &CurveContext) -> ExactCurveResult<Curve2> {
    source.restrict_authored_source(r!(1 / 4).into(), r!(3 / 4).into(), policy)
}

/// The native source has integral images at both cuts.
fn line() -> Curve2 {
    Curve2::try_from(LineSeg2::try_new(pt!(0, 0), pt!(4, 0)).unwrap()).unwrap()
}

/// Neither the restriction nor its reversal may bypass the range allocation.
#[test]
fn range_box() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = line();
        let restrict = || middle(&source, &policy);
        assert_storage_blocker(
            refuse_box_for::<CurveSourceRange2, _>(restrict),
            Subdivision,
        );
        let part = crate::test_support::check_rational_dispatch((0, 8), restrict).unwrap();
        let reverse = || part.reversed_raw(&policy);
        assert_storage_blocker(refuse_box_for::<CurveSourceRange2, _>(reverse), Reversal);
        let reversed = reverse().unwrap();
        let (root, range, backwards) = reversed.source_restriction().unwrap();
        assert!(backwards && Shared::ptr_eq(&source.data, &root.data));
        assert_eq!(range, part.parameter_domain());
        assert_eq!(reversed.start(), CurvePoint2::from(pt!(3, 0)));
        assert_eq!(reversed.end(), CurvePoint2::from(pt!(1, 0)));
    }
}

/// Refusal or cancellation at the final allocation must discard the boxed range.
#[test]
fn range_owner() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = line();
        let restrict = || middle(&source, &policy);
        assert_storage_blocker(
            interrupt_owner::<CurveData2, _>(0, None, restrict),
            Subdivision,
        );
        let token = CancellationToken::new();
        let run = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            assert_eq!(
                interrupt_owner::<CurveData2, _>(0, Some(token.clone()), restrict),
                Err(ExactCurveError::blocked(
                    Subdivision,
                    source.family(),
                    BudgetExhausted
                ))
            );
        });
        assert_eq!(run.result.unwrap_err().kind(), WorkKind::Cancellation);
        let part = restrict().unwrap();
        assert_eq!(part.start(), CurvePoint2::from(pt!(1, 0)));
        assert_eq!(part.end(), CurvePoint2::from(pt!(3, 0)));
    }
}

/// The first failed evaluator table must stay empty. Evaluating the second
/// endpoint would populate it after the one-shot allocation fault. On retry
/// (8t²,16t²) sends the two positive roots to (1,2) and (4,8).
#[test]
fn stop_at_first_endpoint() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source =
            Curve2::try_from(QuadraticBezier2::new(pt!(0, 0), pt!(0, 0), pt!(8, 16))).unwrap();
        let lower = strict_parameter(vec![r!(-1), r!(0), r!(8)], r!(1 / 4), r!(1 / 2));
        let upper = sqrt_half_parameter();
        let restrict = || {
            source.restrict_authored_source(
                BezierParameter2::Algebraic(lower.clone()).into(),
                BezierParameter2::Algebraic(upper.clone()).into(),
                &policy,
            )
        };
        assert_storage_blocker(
            refuse_workspace_for::<RationalBezier2, _>(1, restrict),
            Subdivision,
        );
        assert!(source.data.rational_evaluators.certified().is_none());
        let part = restrict().unwrap();
        assert_same_point(&part.start(), &pt!(1, 2).into(), &policy);
        assert_same_point(&part.end(), &pt!(4, 8).into(), &policy);
    }
}

/// Span growth is charged only for surviving spans. A refused table cannot
/// become a cached empty range or lose the requesting operation.
#[test]
fn restricted_span_growth() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let part = middle(&line(), &policy).unwrap();
        let project = || part.source_spans(&policy, Intersection);
        assert_storage_blocker(
            interrupt_growth::<CurveSourceSpan2, _>(0, None, project),
            Intersection,
        );
        assert!(part.source_range().unwrap().spans.certified().is_none());
        let spans = project().unwrap();
        assert_eq!(spans.len(), 1);
        let curve = spans[0].curve(Intersection).unwrap();
        assert_same_point(&curve.start(), &pt!(1, 0).into(), &policy);
        assert_same_point(&curve.end(), &pt!(3, 0).into(), &policy);
        after_denial(|| {
            assert_eq!(
                project().unwrap_err(),
                ExactCurveError::blocked(Intersection, part.family(), BudgetExhausted)
            )
        });
        assert!(std::ptr::eq(&spans[0], &project().unwrap()[0]));
    }
}

/// Empty cuts require a live scope even when the sole result shares the input.
#[test]
fn no_cuts() {
    let source = line();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let split = || source.split_at_parameters([], &policy);
        after_denial(|| {
            assert_eq!(
                split(),
                Err(ExactCurveError::blocked(
                    Subdivision,
                    source.family(),
                    BudgetExhausted
                ))
            )
        });
        let pieces = split().unwrap();
        assert_eq!(pieces.len(), 1);
        assert_eq!(&pieces[0].0, source.parameter_domain());
        assert!(Shared::ptr_eq(&pieces[0].1.data, &source.data));
    }
}

/// Cancellation by the projector must reach the caller even on the final span.
#[test]
fn interrupted_span_mapping() {
    let source = line();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let token = CancellationToken::new();
        let run = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            assert_eq!(
                source.map_uncached_source_spans(&policy, Intersection, |_| token.cancel()),
                Ok(Classification::Uncertain(BudgetExhausted))
            );
        });
        assert_eq!(run.result.unwrap_err().kind(), WorkKind::Cancellation);
        let spans = source.source_spans(&policy, Intersection).unwrap();
        assert_eq!(spans.len(), 1);
        assert_eq!(spans[0].point_image(&policy), Ok(None));
    }
}

/// The unit chart of (4t,0) is nonconstant. A stopped operation cannot
/// return the input even if each bound equals its original endpoint.
#[test]
fn unchanged_interval() {
    let source = line();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let restrict = || source.restrict_authored_source(r!(0).into(), r!(1).into(), &policy);
        after_denial(|| {
            assert_eq!(
                restrict(),
                Err(ExactCurveError::blocked(
                    Subdivision,
                    source.family(),
                    BudgetExhausted
                ))
            )
        });
        assert!(Shared::ptr_eq(&restrict().unwrap().data, &source.data));
    }
}

/// A retained parallel at zero distance follows its source. This cubic
/// starts and ends at (0,0) but reaches (3/4,3/4) at the midpoint. The
/// circular recognizer tries to reduce its four homogeneous controls.
/// A refused row must preclude even a successful zero-distance fallback.
#[test]
fn parallel_image_refusal() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let curve = RationalBezier2::try_new(
            vec![pt!(0, 0), pt!(2, 0), pt!(0, 2), pt!(0, 0)],
            vec![r!(1); 4],
        )
        .unwrap();
        let parallel = curve.parallel_left(r!(0)).unwrap();
        let source = Curve2::try_analytic_parallel(
            parallel,
            BezierParameterRange2::from_exact(r!(0), r!(1)),
        )
        .unwrap();
        let spans = source.source_spans(&policy, Subdivision).unwrap();
        let query = || spans[0].point_image(&policy);
        assert_eq!(
            refuse_workspace_for::<crate::HomogeneousControl2, _>(4, query),
            Err(ExactCurveError::blocked(
                Subdivision,
                source.family(),
                StorageUnavailable
            ))
        );
        assert_eq!(query(), Ok(None));
        let midpoint = source
            .point_at_with_policy(&r!(1 / 2).into(), &policy)
            .unwrap();
        let expected = Point2::new(r!(3 / 4), r!(3 / 4)).into();
        assert_same_point(
            &crate::test_support::certified(midpoint),
            &expected,
            &policy,
        );
    }
}

/// Even a materialized span must observe the caller's exhausted work scope
/// before rebuilding its curve.
#[test]
fn stopped_span_curve() {
    let source = line();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let spans = source.source_spans(&policy, Subdivision).unwrap();
        let span = &spans[0];
        let family = Curve2::retained_family(&span.fragment);
        after_denial(|| {
            assert_eq!(
                span.curve(Intersection),
                Err(ExactCurveError::blocked(
                    Intersection,
                    family,
                    BudgetExhausted
                ))
            )
        });
        let curve = span.curve(Intersection).unwrap();
        assert_same_point(&curve.start(), &source.start(), &policy);
        assert_same_point(&curve.end(), &source.end(), &policy);
    }
}

/// A nonconstant materialized span still needs a live proof request.
#[test]
fn stopped_span_image() {
    let source = line();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let spans = source.source_spans(&policy, Subdivision).unwrap();
        let span = &spans[0];
        let family = CurveSupport2::from_fragment(&span.fragment).family();
        after_denial(|| {
            assert_eq!(
                span.point_image(&policy),
                Err(ExactCurveError::blocked(
                    Subdivision,
                    family,
                    BudgetExhausted
                ))
            )
        });
        assert_eq!(span.point_image(&policy), Ok(None));
    }
}

/// Cancel the retained chord's one-slot output allocation. A mapper can
/// populate downstream caches, so publishing a blocker after calling it
/// would still allow work to escape the cancelled scope.
#[test]
fn stop_before_projection() {
    let source = Curve2::try_line(pt!(0, 0).into(), pt!(4, 0).into()).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let calls = std::cell::Cell::new(0);
        let query = || {
            source.map_uncached_source_spans(&policy, Intersection, |span| {
                calls.set(calls.get() + 1);
                Curve2::retained_family(&span.fragment)
            })
        };
        let token = CancellationToken::new();
        let run = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            let stopped = crate::storage::interrupt_workspace_for::<CurveFamily2, _>(
                1,
                0,
                Some(token.clone()),
                query,
            );
            assert_eq!(stopped, Ok(Classification::Uncertain(BudgetExhausted)));
            assert_eq!(calls.get(), 0);
        });
        assert_eq!(run.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert_eq!(
            crate::test_support::decided_ok(query()),
            [CurveFamily2::Line]
        );
        assert_eq!(calls.get(), 1);
    }
}

/// Discard a nonempty prefix of a reversed spline when the span table
/// grows again. Retrying C(t)=(2t,0) on [1/2,15/2] must visit all eight
/// source intervals in reverse, clipping only the two outer ones.
#[test]
fn reversed_span_prefix() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = Curve2::try_polynomial_bspline(
            1,
            (0..=8).map(|i| Point2::from_values(2 * i, 0)).collect(),
            [0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 8]
                .into_iter()
                .map(Real::from)
                .collect(),
        )
        .unwrap();
        let part = source
            .restrict_authored_source(r!(1 / 2).into(), r!(15 / 2).into(), &policy)
            .unwrap()
            .reversed_raw(&policy)
            .unwrap();
        let project = || part.source_spans(&policy, Intersection);
        assert_storage_blocker(
            interrupt_growth::<CurveSourceSpan2, _>(1, None, project),
            Intersection,
        );
        assert!(part.source_range().unwrap().spans.certified().is_none());
        let spans = project().unwrap();
        assert_eq!(spans.len(), 8);
        for (span, ends) in spans.iter().zip([15, 14, 12, 10, 8, 6, 4, 2, 1].windows(2)) {
            let curve = span.curve(Intersection).unwrap();
            for (actual, x) in [curve.start(), curve.end()].iter().zip(ends) {
                assert_same_point(actual, &Point2::from_values(*x, 0).into(), &policy);
            }
        }
    }
}
