//! Whole-curve injectivity certificates across restricted and reversed NURBS spans.

use hypercurve::{Curve2, CurveCertainty, CurveParameterRange2, Point2};
use hyperreal::Real;

/// Build a control point with exact integer coordinates.
fn point(x: i32, y: i32) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// The two positive-weight spans share their knot endpoint and increase in x
/// throughout. Restriction and reversal preserve injectivity.
#[test]
fn connected_weighted_nurbs_spans_share_a_strict_monotone_coordinate() {
    let curve = Curve2::try_nurbs(
        2,
        vec![
            point(0, 0),
            point(1, -1),
            point(2, 0),
            point(3, -1),
            point(4, 0),
        ],
        [1, 2, 1, 2, 1].map(Real::from).to_vec(),
        [2, 2, 2, 3, 3, 5, 5, 5].map(Real::from).to_vec(),
    )
    .unwrap();
    assert_eq!(curve.native_bezier_fragments().unwrap().len(), 2);
    let restriction = curve
        .restrict_source(
            CurveParameterRange2::try_new(Real::from(2).into(), Real::from(4).into()).unwrap(),
        )
        .unwrap();
    assert!(restriction.has_certified_injective_image().unwrap());
    assert!(
        restriction
            .reversed()
            .unwrap()
            .has_certified_injective_image()
            .unwrap()
    );
    for curve in [curve.clone(), curve.reversed().unwrap()] {
        for _ in 0..2 {
            assert!(curve.has_certified_injective_image().unwrap());
        }
    }
}

/// Each straight span has its own increasing or decreasing axis. Backtracking,
/// a broken join, and a right-angle turn each prevent a common strict axis proof.
#[test]
fn individually_injective_spans_do_not_certify_backtracking_or_disconnected_images() {
    for (points, knots) in [
        (
            vec![point(0, 0), point(1, 0), point(0, 0)],
            vec![0, 0, 1, 2, 2],
        ),
        (
            vec![point(0, 0), point(1, 0), point(1, 1), point(2, 1)],
            vec![0, 0, 1, 1, 2, 2],
        ),
        (
            vec![point(0, 0), point(1, 0), point(1, 1)],
            vec![0, 0, 1, 2, 2],
        ),
    ] {
        let curve = Curve2::try_nurbs(
            1,
            points.clone(),
            vec![Real::one(); points.len()],
            knots.into_iter().map(Real::from).collect(),
        )
        .unwrap();
        for span in curve.native_bezier_fragments().unwrap() {
            assert!(span.has_certified_injective_axis().unwrap());
        }
        assert!(!curve.has_certified_injective_image().unwrap());
        assert!(
            !curve
                .reversed()
                .unwrap()
                .has_certified_injective_image()
                .unwrap()
        );
    }
}

/// The exponential is strictly increasing, so the tiny positive gap between
/// these spans keeps both policies from certifying the join.
#[test]
fn provisional_near_joins_do_not_author_an_injectivity_certificate() {
    let tiny: Real = "1e-2000".parse().unwrap();
    let gap = (Real::pi() + &tiny + &tiny).exp().unwrap() - (Real::pi() + tiny).exp().unwrap();
    let curve = Curve2::try_nurbs(
        1,
        vec![
            point(0, 0),
            point(1, 0),
            Point2::new(Real::one(), gap),
            point(2, 1),
        ],
        vec![Real::one(); 4],
        [0, 0, 1, 1, 2, 2].map(Real::from).to_vec(),
    )
    .unwrap();
    assert!(!curve.has_certified_injective_image().unwrap());
    let provisional = hypercurve::provisional(|| curve.has_certified_injective_image());
    assert_eq!(provisional.certainty(), CurveCertainty::Certified);
    assert!(!provisional.into_unverified().unwrap());
}

/// A weighted span increases in x and a polynomial span retraces.
/// Both queries must attribute cancellation to the original family and
/// recover their distinct Boolean results on retry. A cancelled callback
/// must see the refusal even before the enclosing scope checks publication.
/// Repeat on the same geometry after the successful retry fills its caches.
fn check_injectivity_cancellation(fragment: bool) {
    use hypercurve::{
        CancellationToken, CurveOperation2, ExactCurveError, PredicatePolicy, QuadraticBezier2,
        RationalBezier2, UncertaintyReason, WorkBudget, WorkKind, evaluate_with_cancellable_budget,
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let curve = Curve2::try_from(
            RationalBezier2::try_new(
                vec![point(0, 0), point(1, 1), point(2, 0)],
                vec![Real::one(), Real::from(2), Real::one()],
            )
            .unwrap(),
        )
        .unwrap();
        let retraced =
            Curve2::try_from(QuadraticBezier2::new(point(0, 0), point(1, 1), point(0, 0))).unwrap();
        for (curve, expected) in [(curve, true), (retraced, false)] {
            let span = fragment.then(|| &curve.native_bezier_fragments().unwrap()[0]);
            let query = || match span {
                Some(span) => span.has_certified_injective_axis(),
                None => curve.has_certified_injective_image(),
            };
            for _ in 0..2 {
                let token = CancellationToken::new();
                let denied =
                    evaluate_with_cancellable_budget(policy, WorkBudget::UNLIMITED, &token, || {
                        token.cancel();
                        match query() {
                            Err(ExactCurveError::Blocked(blocker)) => {
                                assert_eq!(blocker.operation(), CurveOperation2::Classification);
                                assert_eq!(blocker.family(), Some(curve.family()));
                                assert_eq!(blocker.counterpart_family(), None);
                                assert_eq!(blocker.reason(), UncertaintyReason::BudgetExhausted);
                            }
                            other => panic!("lost injectivity cancellation {other:?}"),
                        }
                    });
                assert_eq!(denied.result.unwrap_err().kind(), WorkKind::Cancellation);
                let fresh = CancellationToken::new();
                let retry =
                    evaluate_with_cancellable_budget(policy, WorkBudget::UNLIMITED, &fresh, query);
                assert_eq!(
                    retry.result.unwrap().certified().unwrap().unwrap(),
                    expected
                );
            }
        }
    }
}

/// Reject cancellation at the complete curve even with its evaluators prepared.
#[test]
fn whole_curve_injectivity_preserves_cancellation() {
    check_injectivity_cancellation(false);
}

/// The native fragment must preserve the same refusal as its parent curve.
#[test]
fn native_axis_injectivity_preserves_cancellation() {
    check_injectivity_cancellation(true);
}
