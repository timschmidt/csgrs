//! Storage boundaries between the retained polynomial source and its consumers.

use super::*;
use crate::storage::{interrupt_workspace_for, refuse_workspace_for};
use crate::test_support::{certified, point as p};
use hypersolve::work_budget::{WorkBudget, WorkKind, with_cancellable_budget};

/// The chart `[0, 2]` has position `(2t, 4t − 2t²)`.
fn arch() -> PolynomialSplineCurve2 {
    PolynomialSplineCurve2::try_new(
        2,
        vec![p(0, 0), p(2, 4), p(4, 0)],
        [0, 0, 0, 2, 2, 2].map(Real::from).to_vec(),
    )
    .unwrap()
}

/// Fail a complete row, then signal cancellation during the same reservation.
/// The consuming operation and polynomial family must survive either failure.
#[track_caller]
fn interrupt<T, R: std::fmt::Debug>(
    len: usize,
    operation: CurveOperation2,
    run: impl Fn() -> ExactCurveResult<R>,
) {
    let blocked =
        |reason| ExactCurveError::blocked(operation, CurveFamily2::PolynomialBSpline, reason);
    assert_eq!(
        refuse_workspace_for::<T, _>(len, &run).unwrap_err(),
        blocked(UncertaintyReason::StorageUnavailable)
    );
    let token = crate::CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        assert_eq!(
            interrupt_workspace_for::<T, _>(len, 0, Some(token.clone()), &run).unwrap_err(),
            blocked(UncertaintyReason::BudgetExhausted)
        );
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
}

/// Refuse each reversed row. A successful retry still accepts a reflected
/// similarity of scale two, with the original knot parameter intact.
#[test]
fn reversal_and_similarity() {
    let map = Similarity2::try_from_real_affine(r!(0), r!(2), r!(2), r!(0), r!(5), r!(-2)).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = arch();
        let reverse = || source.reversed_with_policy(&policy);
        interrupt::<Point2, _>(3, CurveOperation2::Reversal, reverse);
        interrupt::<Real, _>(6, CurveOperation2::Reversal, reverse);
        let reversed = certified(reverse().unwrap());
        assert_eq!(reversed.control_points(), [p(4, 0), p(2, 4), p(0, 0)]);
        let transform = || reversed.transform_similarity_with_policy(&map, &policy);
        interrupt::<Point2, _>(3, CurveOperation2::Transformation, transform);
        interrupt::<Real, _>(6, CurveOperation2::Transformation, transform);
        // Fail the second control after a partial output net exists.
        assert_eq!(
            Point2::refuse_storage(1, transform).unwrap_err(),
            ExactCurveError::blocked(
                CurveOperation2::Transformation,
                CurveFamily2::PolynomialBSpline,
                UncertaintyReason::StorageUnavailable
            )
        );
        let result = certified(transform().unwrap());
        assert_eq!(result.control_points(), [p(5, 6), p(13, 2), p(5, -2)]);
        assert_eq!(result.knots(), source.knots());
        assert_eq!(result.point_at(&r!(1)).unwrap(), p(9, 2));
    }
}

/// Interrupt entry to homogeneous editing and the return to affine controls.
/// The refined net is the two midpoint blends between the original controls.
#[test]
fn homogeneous_round_trip() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = arch();
        let insert = || source.insert_knot_with_policy(r!(1), &policy);
        let operation = CurveOperation2::KnotInsertion;
        interrupt::<Real, _>(3, operation, insert);
        interrupt::<Point2, _>(3, operation, insert);
        interrupt::<Real, _>(6, operation, insert);
        interrupt::<Real, _>(1, operation, insert);
        interrupt::<Point2, _>(4, operation, insert);
        interrupt::<Real, _>(7, operation, insert);
        // Fail the second control after a partial output net exists.
        assert_eq!(
            Point2::refuse_storage(1, insert).unwrap_err(),
            ExactCurveError::blocked(
                operation,
                CurveFamily2::PolynomialBSpline,
                UncertaintyReason::StorageUnavailable
            )
        );
        let refined = certified(insert().unwrap());
        assert_eq!(
            refined.control_points(),
            [p(0, 0), p(1, 2), p(3, 2), p(4, 0)]
        );
        let split = || refined.split_at_with_policy(r!(1), &policy);
        interrupt::<Real, _>(4, CurveOperation2::Subdivision, split);
        let (left, right) = certified(split().unwrap());
        assert_eq!(left.end(), &p(2, 2));
        assert_eq!(right.start(), left.end());
        assert_eq!(left.parameter_domain(), (&r!(0), &r!(1)));
        assert_eq!(right.parameter_domain(), (&r!(1), &r!(2)));
    }
}

/// Warm only the extraction. Repeat each fault on the same source to
/// detect publication of an interrupted rational evaluator list.
#[test]
fn cold_derivative_evaluators() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = arch();
        assert_eq!(
            certified(source.bezier_decomposition(&policy).unwrap())
                .native_spans()
                .len(),
            1
        );
        let run = || source.derivative_at_with_policy(&r!(1), &policy);
        interrupt::<RationalBezier2, _>(1, CurveOperation2::Evaluation, run);
        interrupt::<Point2, _>(3, CurveOperation2::Evaluation, run);
        interrupt::<Real, _>(3, CurveOperation2::Evaluation, run);
        let derivative = certified(run().unwrap());
        assert_eq!((derivative.dx(), derivative.dy()), (&r!(2), &r!(0)));
    }
}

/// Refuse derivative output after both caches are warm. The second
/// derivative needs two factors of the inverse span width.
#[test]
fn derivative_rows() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = arch();
        let first = || source.derivative_at_with_policy(&r!(1), &policy);
        let all = || source.derivatives_at_with_policy(&r!(1), 3, &policy);
        let tangent = certified(first().unwrap());
        interrupt::<CurveDerivative2, _>(1, CurveOperation2::Evaluation, first);
        interrupt::<CurveDerivative2, _>(3, CurveOperation2::Evaluation, all);
        let jet = certified(all().unwrap());
        assert_eq!(jet.len(), 3);
        assert_eq!(jet[0], tangent);
        assert_eq!((jet[1].dx(), jet[1].dy()), (&r!(0), &r!(-4)));
        assert_eq!((jet[2].dx(), jet[2].dy()), (&r!(0), &r!(0)));
    }
}

/// A degree-one span is elevated without changing its affine chart.
/// Preserve the directed line witness through the derivative cache.
/// The adjacent collapsed span has a zero tangent and no line witness.
#[test]
fn elevated_line_and_constant() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let points = [p(5, 1), p(1, 7), p(1, 7)];
        let source = PolynomialSplineCurve2::try_new(
            1,
            points.to_vec(),
            [0, 0, 2, 4, 4].map(Real::from).to_vec(),
        )
        .unwrap();
        let slope = |t| {
            certified(
                source
                    .derivative_at_with_policy(&Real::from(t), &policy)
                    .unwrap(),
            )
        };
        let first = slope(1);
        let second = slope(3);
        assert_eq!((first.dx(), first.dy()), (&r!(-2), &r!(3)));
        assert_eq!((second.dx(), second.dy()), (&r!(0), &r!(0)));
        let spans = source
            .rational_spans_for_operation(&policy, CurveOperation2::Evaluation)
            .unwrap();
        assert_eq!(spans.len(), 2);
        let line = spans[0].retained_exact_line_image().unwrap();
        assert_eq!(line.start(), &points[0]);
        assert_eq!(line.end(), &points[1]);
        assert!(spans[1].retained_exact_line_image().is_none());
    }
}

/// On the reflected chart the position is (5 + 8t − 4t², 6 − 4t).
/// Keep the dispatch counts of the complete edit chain, including both
/// child endpoints and a two-sided derivative query at the inserted knot.
#[test]
fn edit_chain() {
    use crate::test_support::check_rational_dispatch;

    let map = Similarity2::try_from_real_affine(r!(0), r!(2), r!(2), r!(0), r!(5), r!(-2)).unwrap();
    for policy in [
        crate::PredicatePolicy::STRICT,
        crate::PredicatePolicy::APPROXIMATE_512,
    ] {
        let outcome = check_rational_dispatch((0, 145), || {
            crate::evaluate_under(policy, || {
                let reversed = arch().reversed().unwrap();
                let image = reversed.transform_similarity(&map).unwrap();
                let refined = image.insert_knot(r!(1)).unwrap();
                let (left, right) = refined.split_at(r!(1)).unwrap();
                let jet = refined.derivatives_at(&r!(1), 3).unwrap();
                let tangent = image.derivative_at(&r!(1)).unwrap();
                assert_eq!(left.end(), right.start());
                assert_eq!(left.end(), &p(9, 2));
                assert_eq!((tangent.dx(), tangent.dy()), (&r!(0), &r!(-4)));
                assert_eq!((jet[1].dx(), jet[1].dy()), (&r!(-8), &r!(0)));
                (left, right, tangent, jet)
            })
        });
        assert_eq!(outcome.certainty(), crate::CurveCertainty::Certified);
        let (left, right, tangent, jet) = outcome.into_unverified();
        assert_eq!(jet[0], tangent);
        assert_eq!((jet[2].dx(), jet[2].dy()), (&r!(0), &r!(0)));
        assert_eq!(left.control_points(), [p(5, 6), p(9, 4), p(9, 2)]);
        assert_eq!(right.control_points(), [p(9, 2), p(9, 0), p(5, -2)]);
    }
}
