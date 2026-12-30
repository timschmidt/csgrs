//! Refused de Casteljau controls, affine comparisons and exact retries.

use super::*;
use crate::test_support::{assert_storage_blocker, check_rational_dispatch};
use crate::{PredicatePolicy, evaluate_under};

/// Reject each new point independently. A retry on the same source
/// must complete without an approximate terminal under either policy.
fn retry<T>(
    family: CurveFamily2,
    requests: usize,
    dispatch: (u64, u64),
    query: impl Fn() -> ExactCurveResult<T>,
    check: impl Fn(T),
) {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        evaluate_under(policy, || {
            for skip in 0..requests {
                let error = Point2::refuse_storage(skip, &query);
                assert_eq!(error.as_ref().err().unwrap().family(), Some(family));
                assert_storage_blocker(error, CurveOperation2::Evaluation);
            }
            check(check_rational_dispatch(dispatch, &query).unwrap());
        })
        .certified()
        .unwrap();
    }
}

/// The cubic (3t,3t²) contributes 9t²/2 per unit parameter to signed area.
/// Restricting to the first half gives 3/16.
#[test]
fn signed_prefix_storage() {
    let c = CubicBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 1), pt!(3, 3));
    retry(
        CurveFamily2::CubicBezier,
        3,
        (0, 26),
        || c.prefix_signed_area_contribution(r!(1 / 2)),
        |area| assert_eq!(area, r!(3 / 16)),
    );
}

/// For (2t,t²), integrate t², 4t³ and −t⁴ from zero to one half.
#[test]
fn moment_prefix_storage() {
    let a = QuadraticBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 1));
    retry(
        CurveFamily2::QuadraticBezier,
        2,
        (0, 78),
        || a.prefix_area_moments_contribution(r!(1 / 2)),
        |m| {
            assert_eq!(m.signed_area(), &r!(1 / 24));
            assert_eq!(m.x_moment(), &r!(1 / 16));
            assert_eq!(m.y_moment(), &r!(-1 / 160));
        },
    );
}

/// The retraced laws 4t(1−t) and 6t(1−t) turn at one half.
/// Three internal nodes supply the four leaves at depth two.
/// Even failure in the rightmost child must discard the partial sum.
#[test]
fn bisection_storage() {
    let q = QuadraticBezier2::new(pt!(0, 0), pt!(2, 0), pt!(0, 0));
    let c = CubicBezier2::new(pt!(0, 0), pt!(2, 0), pt!(2, 0), pt!(0, 0));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        evaluate_under(policy, || {
            for (points, query, length) in [
                (
                    3,
                    &(|| q.refined_length_bounds(2))
                        as &dyn Fn() -> CurveResult<BezierLengthBounds2>,
                    r!(2),
                ),
                (5, &|| c.refined_length_bounds(2), r!(3)),
            ] {
                for skip in 0..3 * points {
                    assert_eq!(
                        Point2::refuse_storage(skip, query),
                        Err(CurveError::StorageUnavailable)
                    );
                }
                let bounds = check_rational_dispatch((0, 0), query).unwrap();
                assert_eq!(bounds.lower(), &length);
                assert_eq!(bounds.upper(), &length);
            }
        })
        .certified()
        .unwrap();
    }
}

/// The first half of the cubic travels from 0 to 3/2 without turning.
/// The prefix needs three controls and its bisection needs five.
#[test]
fn length_prefix_storage() {
    let c = CubicBezier2::new(pt!(0, 0), pt!(2, 0), pt!(2, 0), pt!(0, 0));
    retry(
        CurveFamily2::CubicBezier,
        8,
        (0, 24),
        || c.refined_prefix_length_bounds(r!(1 / 2), 1),
        |bounds| {
            assert_eq!(bounds.lower(), &r!(3 / 2));
            assert_eq!(bounds.upper(), &r!(3 / 2));
        },
    );
}

/// Verify both interior controls before dividing the target by speed three.
#[test]
fn constant_speed_storage() {
    let l = CubicBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 0), pt!(3, 0));
    retry(
        CurveFamily2::CubicBezier,
        2,
        (0, 8),
        || l.inverse_length_parameter_region(r!(1), 1, 0),
        |region| {
            assert_eq!(region.parameter_span(), (&r!(1 / 3), &r!(1 / 3)));
            assert_eq!(region.prefix_bounds_at_span_end().lower(), &r!(1));
        },
    );
}

/// A failed speed comparison or midpoint restriction cannot prove
/// reachability. The first half travels one unit despite the zero chord.
#[test]
fn search_storage() {
    let q = QuadraticBezier2::new(pt!(0, 0), pt!(2, 0), pt!(0, 0));
    retry(
        CurveFamily2::QuadraticBezier,
        3,
        (0, 16),
        || q.inverse_length_parameter_region(r!(1 / 2), 1, 0),
        |region| {
            assert_eq!(region.parameter_span(), (&r!(0), &r!(1 / 2)));
            assert_eq!(region.prefix_bounds_at_span_end().lower(), &r!(1));
        },
    );
}

/// At a half cut of (3t,3t²), the last two controls before the cut
/// and the first two after it follow from the affine substitution on
/// each half interval. Both children share the same live endpoint.
#[test]
fn ordered_halves() {
    let source = [pt!(0, 0), pt!(1, 0), pt!(2, 1), pt!(3, 3)];
    let (left, right) = subdivide_controls_half(&source).unwrap();
    let cut = pt!(r!(3 / 2), r!(3 / 4));
    assert_eq!(
        left,
        [pt!(0, 0), pt!(r!(1 / 2), 0), pt!(1, r!(1 / 4)), cut.clone()]
    );
    assert_eq!(
        right,
        [cut, pt!(2, r!(5 / 4)), pt!(r!(5 / 2), 2), pt!(3, 3)]
    );
    assert!(left[3].shares_storage(&right[0]));
    assert_eq!(left, prefix_controls_at(&source, r!(1 / 2)).unwrap());
}
