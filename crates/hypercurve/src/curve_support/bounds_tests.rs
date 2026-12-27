//! Refused control hulls must stop support discovery before any geometric fallback.
use super::*;
use crate::test_support::{decided, homogeneous_parabola};
use crate::{HomogeneousControl2, Point2};

/// Use homogeneous (1−t²,2t,1+t²) to trace the first quadrant of
/// the unit circle. The affine controls remain unprojected at entry.
fn quarter_circle() -> RationalBezier2 {
    let arc = crate::CircularArc2::try_from_center(pt!(1, 0), pt!(0, 1), pt!(0, 0), false).unwrap();
    let (implicit, circle) = crate::arc_bezier::circular_conic_provenance(&arc).unwrap();
    RationalBezier2::from_homogeneous_controls(
        [(1, 0, 1), (1, 1, 1), (0, 2, 2)]
            .map(|(x, y, w)| HomogeneousControl2::new(x.into(), y.into(), w.into()))
            .into(),
    )
    .unwrap()
    .with_implicit_quadratic_conic(implicit, Some(circle))
}

/// Weights 1, −1/2, 1 give denominator 3(t−1/2)² + 1/4.
/// One bisection makes all local weights positive.
fn mixed_net() -> RationalBezier2 {
    RationalBezier2::try_new(
        vec![pt!(0, 0), pt!(1, 1), pt!(2, 0)],
        vec![r!(1), r!(-1 / 2), r!(1)],
    )
    .unwrap()
}

/// Test an interrupted first attempt followed by an exact retry on the same
/// support. A completed proof cannot override a later work refusal.
fn check_retry(
    support: CurveSupport2,
    range: &CurveParameterRange2,
    ctx: &CurveContext,
    expected: Aabb2,
) {
    use crate::{CancellationToken, WorkBudget, WorkKind};
    let query = || support.certified_outer_bounds(range, 0, ctx);
    assert_eq!(
        crate::storage::with_refused_workspace(3, 0, query),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    let token = CancellationToken::new();
    let report = crate::evaluate_with_cancellable_budget(
        ctx.predicate_policy(),
        WorkBudget::UNLIMITED,
        &token,
        || {
            assert_eq!(
                crate::storage::interrupt_workspace(3, 0, Some(token.clone()), query),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        },
    );
    assert_eq!(report.result.unwrap_err().kind(), WorkKind::Cancellation);
    for _ in 0..2 {
        assert_eq!(
            decided(
                crate::evaluate_under(ctx.predicate_policy(), query)
                    .certified()
                    .unwrap()
            ),
            expected
        );
        crate::test_support::after_denial(|| {
            assert_eq!(
                query(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            )
        });
    }
}

/// The unit hull of (2t,t²) encloses the trim. The parallel expands
/// each coordinate by two. The quarter circle fits in the positive
/// quadrant even though the full disk extends to negative coordinates.
#[test]
fn native_hull_refusal_stops_fallback() {
    let trim = CurveParameterRange2::new_validated(r!(1 / 4).into(), r!(3 / 4).into());
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        check_retry(
            CurveSupport2::Bezier(BezierSubcurve2::Rational(homogeneous_parabola())),
            &trim,
            &ctx,
            Aabb2::new_unchecked(pt!(0, 0), pt!(2, 1)),
        );
        check_retry(
            CurveSupport2::Parallel(homogeneous_parabola().parallel_left(r!(-2)).unwrap()),
            &trim,
            &ctx,
            Aabb2::new_unchecked(pt!(-2, -2), pt!(4, 3)),
        );
        check_retry(
            CurveSupport2::Bezier(BezierSubcurve2::Rational(quarter_circle())),
            &CurveParameterRange2::unit(),
            &ctx,
            Aabb2::new_unchecked(pt!(0, 0), pt!(1, 1)),
        );
    }
}

/// Both coordinates of (2t,t²) increase on `[1,2]`. Preserve storage
/// refusal during either promotion or the denominator proof.
#[test]
fn exterior_hull_refusal_preserves_reason() {
    let exterior = CurveParameterRange2::new_validated(r!(1).into(), r!(2).into());
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for curve in [
            BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
                pt!(0, 0),
                pt!(1, 0),
                pt!(2, 1),
            )),
            BezierSubcurve2::Rational(homogeneous_parabola()),
        ] {
            check_retry(
                CurveSupport2::Bezier(curve),
                &exterior,
                &ctx,
                Aabb2::new_unchecked(pt!(2, 1), pt!(4, 4)),
            );
        }
    }
}

/// Projecting the two half nets gives (0,0), (−1,−1), (1,−1)
/// and (1,−1), (3,−1), (2,0). Refuse each subdivision row and
/// each stack reservation after the denominator has been certified.
#[test]
fn mixed_hull_retries_all_rows() {
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let curve = mixed_net();
        let query = || {
            crate::evaluate_under(ctx.predicate_policy(), || curve.certified_bounds())
                .certified()
                .unwrap()
        };
        let expected = Aabb2::new_unchecked(pt!(-1, -1), pt!(3, 0));
        assert_eq!(query().unwrap(), expected);
        for (len, count) in [(1, 1), (2, 1), (3, 6)] {
            for skip in 0..count {
                assert_eq!(
                    crate::storage::with_refused_workspace(len, skip, query).unwrap_err(),
                    crate::ExactCurveError::blocked(
                        crate::CurveOperation2::Classification,
                        CurveFamily2::RationalBezier,
                        UncertaintyReason::StorageUnavailable
                    )
                );
                assert_eq!(query().unwrap(), expected);
            }
        }
    }
}

/// A mixed conic must promote both control rows before subdivision.
#[test]
fn conic_hull_requires_both_rows() {
    let conic = crate::RationalQuadraticBezier2::try_new(
        pt!(0, 0),
        pt!(1, 1),
        pt!(2, 0),
        r!(1),
        r!(-1 / 2),
        r!(1),
    )
    .unwrap();
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || {
            crate::evaluate_under(ctx.predicate_policy(), || conic.certified_bounds())
                .certified()
                .unwrap()
        };
        for skip in 0..2 {
            assert_eq!(
                crate::storage::with_refused_workspace(3, skip, query),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        assert_eq!(
            decided(query()),
            Aabb2::new_unchecked(pt!(-1, -1), pt!(3, 0))
        );
    }
}

/// Track the first and repeated sign proofs separately. The mixed
/// net caches the denominator proof but still subdivides both halves.
#[cfg(feature = "dispatch-trace")]
#[test]
fn support_bounds_dispatch() {
    use hyperreal::dispatch_trace;
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let trim = CurveParameterRange2::new_validated(r!(1 / 4).into(), r!(3 / 4).into());
        let unit = CurveParameterRange2::unit();
        let exterior = CurveParameterRange2::new_validated(r!(1).into(), r!(2).into());
        for (support, range, signs) in
            [
                (
                    CurveSupport2::Bezier(BezierSubcurve2::Rational(homogeneous_parabola())),
                    &trim,
                    [3, 3],
                ),
                (
                    CurveSupport2::Parallel(homogeneous_parabola().parallel_left(r!(-2)).unwrap()),
                    &trim,
                    [3, 3],
                ),
                (
                    CurveSupport2::Bezier(BezierSubcurve2::Rational(quarter_circle())),
                    &unit,
                    [3, 3],
                ),
                (
                    CurveSupport2::Bezier(BezierSubcurve2::Rational(homogeneous_parabola())),
                    &exterior,
                    [5, 5],
                ),
                (
                    CurveSupport2::Bezier(BezierSubcurve2::Rational(mixed_net())),
                    &unit,
                    [15, 10],
                ),
                (
                    CurveSupport2::Bezier(BezierSubcurve2::Quadratic(
                        crate::QuadraticBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 1)),
                    )),
                    &exterior,
                    [2, 2],
                ),
            ]
        {
            for expected in signs {
                dispatch_trace::reset();
                let result = dispatch_trace::with_recording(|| {
                    crate::evaluate_under(ctx.predicate_policy(), || {
                        support.certified_outer_bounds(range, 0, &ctx)
                    })
                });
                let trace = dispatch_trace::take_trace();
                decided(result.certified().unwrap());
                assert_eq!(
                    trace.path_count(
                        "hyperlimit",
                        "resolve_real_sign_direct",
                        "structural-real-facts"
                    ),
                    expected
                );
            }
        }
    }
}
