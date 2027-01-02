//! Replay a qualified range whose supporting circle and endpoints are exact.

use super::*;
use crate::test_support::decided_ok;

/// Qualify only the choice of the full range. The selected rational frame
/// runs counterclockwise from (1,0) and the chord normal clockwise from (0,1).
fn qualified_range(rational: bool) -> BezierAlgebraicCuspSemicircleFragment2 {
    let strict = CurveContext::STRICT;
    let circle = if rational {
        synthetic_independent_unit_cusp_semicircle(&strict)
    } else {
        let center = CurvePoint2::from(pt!(0, 0));
        let anchor = decided_ok(BezierAlgebraicChord2::try_new(
            center.clone(),
            pt!(1, 0).into(),
            &strict,
        ));
        decided_ok(
            BezierAlgebraicCuspSemicircle2::from_retained_center_and_chord_normal(
                center,
                anchor,
                Real::one(),
                true,
                &strict,
            ),
        )
        .unwrap()
    };
    let policy = CurveContext::APPROXIMATE_512;
    qualified_observation(|| {
        policy.observe_approximate_512();
        BezierAlgebraicCuspSemicircleFragment2::full(circle, &policy).unwrap()
    })
}

/// Preparing an evaluator uses the selected range even when both endpoints
/// have constant coordinates. A denied attempt must leave it reusable.
#[test]
fn preparation() {
    for rational in [true, false] {
        let fragment = qualified_range(rational);
        qualified_replay(|| fragment.algebraic_ray_evaluator(&CurveContext::APPROXIMATE_512));
    }
}

/// A prepared circle must still reject a strict consumer on a fresh call.
#[test]
fn strict_replay() {
    for rational in [true, false] {
        let fragment = qualified_range(rational);
        let ray = qualified_observation(|| {
            decided_ok(fragment.algebraic_ray_evaluator(&CurveContext::APPROXIMATE_512))
        });
        assert!(matches!(
            ray.contains_point_for_point(&pt!(0, 1).into(), &CurveContext::STRICT),
            Err(CurveError::IncompatiblePredicatePolicy)
        ));
    }
}

/// In the upper half the upward ray from the center crosses once.
/// The inward ray from (0,1) meets the arc again at (3/5,4/5).
#[test]
fn upper_half() {
    let policy = CurveContext::APPROXIMATE_512;
    let fragment = qualified_range(true);
    for (source, delta) in [(fragment.clone(), 1), (fragment.reversed().unwrap(), -1)] {
        let ray = qualified_observation(|| decided_ok(source.algebraic_ray_evaluator(&policy)));
        let center = pt!(0, 0).into();
        let north = pt!(0, 1).into();
        assert_eq!(
            qualified_replay(|| ray.endpoint_side_signs_for_point(
                &center,
                &-Real::one(),
                &Real::zero(),
                &policy
            )),
            if delta > 0 {
                [RealSign::Negative, RealSign::Positive]
            } else {
                [RealSign::Positive, RealSign::Negative]
            }
        );
        assert!(qualified_replay(
            || ray.contains_point_for_point(&north, &policy)
        ));
        assert_eq!(
            qualified_replay(|| ray.forward_ray_winding_delta_for_point(
                &center,
                &Real::zero(),
                &Real::one(),
                false,
                &policy
            )),
            delta
        );
        assert_eq!(
            qualified_replay(
                || ray.forward_ray_winding_delta_skipping_incident_origin_for_point(
                    &north,
                    &Real::from(3),
                    &-Real::one(),
                    &policy
                )
            ),
            Some(delta)
        );
    }
}

/// The right semicircle crosses the horizontal ray downwards. Its
/// reversal keeps both endpoints and reverses the crossing sign.
#[test]
fn right_half() {
    let policy = CurveContext::APPROXIMATE_512;
    let fragment = qualified_range(false);
    for (source, delta) in [(fragment.clone(), -1), (fragment.reversed().unwrap(), 1)] {
        let ray = qualified_observation(|| decided_ok(source.algebraic_ray_evaluator(&policy)));
        assert_eq!(
            qualified_replay(|| ray.forward_ray_winding_delta_for_point(
                &pt!(0, 0).into(),
                &Real::one(),
                &Real::zero(),
                false,
                &policy
            )),
            delta
        );
    }
}

/// Refusing the constant projection row must stop the common-field
/// calculation before a chord comparison can answer the same question.
#[test]
fn blocked_projection() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let fragment = BezierAlgebraicCuspSemicircleFragment2::full(
            synthetic_independent_unit_cusp_semicircle(&policy),
            &policy,
        )
        .unwrap();
        let ray = decided_ok(fragment.algebraic_ray_evaluator(&policy));
        let center = pt!(0, 0).into();
        let signs =
            || ray.endpoint_side_signs_for_point(&center, &Real::one(), &Real::zero(), &policy);
        // The two affine grids and their weights now reserve four
        // singleton rows before the original common-field refusal.
        for skip in 0..=4 {
            assert_eq!(
                crate::storage::interrupt_workspace_for::<Real, _>(1, skip, None, signs).unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        assert_eq!(
            decided_ok(signs()),
            [RealSign::Positive, RealSign::Negative]
        );
    }
}
