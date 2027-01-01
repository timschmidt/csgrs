//! Directed line reconstruction, including a complete image that retraces
//! and allocation failures in detached material and hole contours.

use super::*;
use crate::test_support::assert_storage_blocker;

/// Both charts run from 0 to 2 through 10/9 and then 8/9. Each image
/// is a segment, but either traversal visits x = 1 three times.
fn retraced_boundary(
    source: RationalBezier2,
    reverse: bool,
    policy: &CurveContext,
) -> CurveRegionBoundaryLoop2 {
    for (t, x_expected) in [(q(1, 3), q(10, 9)), (q(2, 3), q(8, 9))] {
        let x = crate::test_support::decided(source.point_at_classified(&t, policy));
        assert_eq!(x, Point2::new(x_expected, Real::zero()));
    }
    let square = single_quadratic_loop_region(false);
    let mut fragments = square.boundary_loops()[0].fragments().to_vec();
    fragments[0] = materialized_offset_fragment(BezierSubcurve2::Rational(source));
    if reverse {
        fragments = fragments
            .into_iter()
            .rev()
            .map(|f| f.reversed().unwrap())
            .collect();
    }
    CurveRegionBoundaryLoop2::new(fragments, policy).unwrap()
}

/// Unlike the degree-elevated polynomial, this rational cubic keeps
/// its in-segment controls after canonicalization. At t=1/3 its
/// homogeneous x and weight are 50/27 and 45/27.
fn weighted_reversal() -> RationalBezier2 {
    RationalBezier2::try_new(
        vec![p(0, 0), p(2, 0), p(0, 0), p(2, 0)],
        vec![1.into(), 2.into(), 2.into(), 1.into()],
    )
    .unwrap()
}

/// Canonical degree reduction already exposes the polynomial's
/// outlying cubic controls. Keep that independent decline covered.
#[test]
fn reduced_polynomial_declines_both_contours() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reverse in [false, true] {
            let boundary = retraced_boundary(reversing_line_quartic(), reverse, &policy);
            assert!(boundary.fragments().iter().any(|fragment| matches!(
                fragment,
                BezierSplitFragment2::Materialized {
                    curve: BezierSubcurve2::Rational(r), ..
                } if r.degree() == 3
            )));
            for attempt in [
                retained_line_loop_to_contour(&boundary, &policy),
                retained_native_loop_to_contour(&boundary, FillRule::EvenOdd, &policy),
            ] {
                assert_eq!(
                    attempt.unwrap(),
                    Classification::Uncertain(UncertaintyReason::Unsupported)
                );
            }
        }
    }
}

/// A line-only contour must retain the directed bottom edge or decline.
#[test]
fn retraced_materialized_line_loop() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reverse in [false, true] {
            let boundary = retraced_boundary(weighted_reversal(), reverse, &policy);
            assert_eq!(
                retained_line_loop_to_contour(&boundary, &policy).unwrap(),
                Classification::Uncertain(UncertaintyReason::Unsupported)
            );
        }
    }
}

/// The general primitive recognizer has the same obligation, even if
/// no caller attempted the line-only fast path first.
#[test]
fn retraced_materialized_native_loop() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reverse in [false, true] {
            let boundary = retraced_boundary(weighted_reversal(), reverse, &policy);
            assert_eq!(
                retained_native_loop_to_contour(&boundary, FillRule::EvenOdd, &policy).unwrap(),
                Classification::Uncertain(UncertaintyReason::Unsupported)
            );
        }
    }
}

/// The weighted cubic is monotone through 1/6, where x = 151/153.
/// Extending the trim to 5/6 encloses both reversals. Its endpoints
/// then miss the values at 1/3 and 2/3 in either traversal.
#[test]
fn weighted_subrange_traversal() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            for (start, end, monotone) in [(Real::zero(), q(1, 6), true), (q(1, 6), q(5, 6), false)]
            {
                let fragment = BezierSplitFragment2::RetainedBezier {
                    source_curve: BezierSubcurve2::Rational(weighted_reversal()),
                    start: BezierParameter2::Exact(start),
                    end: BezierParameter2::Exact(end),
                    start_image: None,
                    end_image: None,
                    reversed,
                };
                let curve = Curve2::from_retained_fragment(fragment.clone()).unwrap();
                crate::evaluate_under(policy.predicate_policy(), || {
                    let segment = retained_line_fragment_segment(&fragment, &policy).unwrap();
                    if monotone {
                        let a = p(0, 0);
                        let b = Point2::new(q(151, 153), Real::zero());
                        let expected = if reversed { (b, a) } else { (a, b) };
                        let line = crate::test_support::decided(segment);
                        assert_eq!((line.start(), line.end()), (&expected.0, &expected.1));
                        assert_eq!(
                            curve.native_segment().unwrap().segment(),
                            &Segment2::Line(line)
                        );
                    } else {
                        assert_eq!(
                            segment,
                            Classification::Uncertain(UncertaintyReason::Unsupported)
                        );
                        assert!(matches!(
                            curve.native_segment(),
                            Err(ExactCurveError::Blocked(b))
                                if b.reason() == UncertaintyReason::Unsupported
                        ));
                    }
                })
                .certified()
                .unwrap();
            }
        }
    }
}

/// Removing the extra interior weights gives x' = 6(1−2t)². Its
/// isolated zero at 1/2 does not reverse the traversal. Exercise the
/// polynomial proof and the general rational proof independently.
#[test]
fn stationary_cubic_preserves_direction() {
    let points = [p(0, 0), p(2, 0), p(0, 0), p(2, 0)];
    let spans = [
        BezierSubcurve2::Cubic(CubicBezier2::new(p(0, 0), p(2, 0), p(0, 0), p(2, 0))),
        BezierSubcurve2::Rational(
            RationalBezier2::try_new(points.to_vec(), vec![Real::one(); 4]).unwrap(),
        ),
    ];
    for curve in spans {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let forward = materialized_offset_fragment(curve.clone());
            for (fragment, a, b) in [(forward.reversed().unwrap(), 2, 0), (forward, 0, 2)] {
                let line = crate::test_support::decided_ok(retained_line_fragment_segment(
                    &fragment, &policy,
                ));
                assert_eq!(line.start(), &p(a, 0));
                assert_eq!(line.end(), &p(b, 0));
                assert_eq!(
                    crate::test_support::decided_ok(retained_native_fragment_segment(
                        &fragment, &policy
                    )),
                    Segment2::Line(line)
                );
            }
        }
    }
}

/// Deny the exterior row, the hole table or the hole's segment row.
/// Retry recovers both directed contours in their original roles.
fn profile_retry<T>(slots: usize, skip: usize) {
    use crate::events::tests::rectangle;
    use crate::storage::interrupt_workspace_for;
    let frame = CurveRegion2::try_from_native_contours(
        vec![rectangle(0, 0, 8, 8)],
        vec![rectangle(2, 2, 6, 6)],
    )
    .unwrap();
    let profiles = frame.boundary_profiles().unwrap();
    let [profile] = profiles.as_slice() else {
        panic!("one frame")
    };
    let query = || profile.linear_contours();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let token = crate::CancellationToken::new();
        let attempt = crate::evaluate_with_cancellable_budget(
            policy.predicate_policy(),
            crate::WorkBudget::UNLIMITED,
            &token,
            || {
                assert!(matches!(
                    interrupt_workspace_for::<T, _>(slots, skip, Some(token.clone()), query),
                    Err(ExactCurveError::Blocked(b))
                        if b.operation() == CurveOperation2::NativeTopology
                        && b.reason() == UncertaintyReason::BudgetExhausted
                ))
            },
        );
        assert_eq!(
            attempt.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
        crate::evaluate_under(policy.predicate_policy(), || {
            assert_storage_blocker(
                interrupt_workspace_for::<T, _>(slots, skip, None, query),
                CurveOperation2::NativeTopology,
            );
            let (material, holes) = query().unwrap().unwrap();
            assert_eq!(material.signed_area().unwrap(), Some(64.into()));
            assert!(material.has_same_exact_boundary(&rectangle(0, 0, 8, 8)));
            assert_eq!(holes.len(), 1);
            assert!(holes[0].has_same_exact_boundary(&rectangle(2, 2, 6, 6)));
            assert_eq!(holes[0].signed_area().unwrap(), Some((-16).into()));
        })
        .certified()
        .unwrap();
    }
}

/// Neither a missing material row nor a missing hole row can return a profile.
#[test]
fn profile_segment_storage() {
    for skip in 0..2 {
        profile_retry::<Segment2>(4, skip);
    }
}

/// The destination table must have room for every hole.
#[test]
fn profile_hole_storage() {
    profile_retry::<Contour2>(1, 0);
}
