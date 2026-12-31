//! Chord interior witnesses must survive refusal and retry on either axis.

use super::*;
use crate::test_support::{assert_storage_blocker, decided_ok};

/// Use a 3-4-5 direction scaled by two. Both coordinates increase and
/// either can serve as an injective chart on the segment.
fn crossing_fixture(axis: Axis2, policy: &CurveContext) -> BezierAlgebraicChord2 {
    BezierAlgebraicChord2::from_certified_monotone_axis_endpoints(
        pt!(0, 0).into(),
        pt!(8, 6).into(),
        axis,
        true,
        policy,
    )
    .unwrap()
}

/// The retained support is reconstructed after enclosing both independent
/// endpoints. The initial x enclosures `[2,4]` and `[10,12]` select
/// x=7. A horizontal chord ending at x=8 instead selects x=6.
/// After the respective support proofs consume 62 and 18 point
/// reservations, the interior point needs its own Cartesian owner.
#[test]
fn retained_point_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let chord = diagonal(&policy);
        let query = || chord.representative_point(&policy);
        let expected = pt!(7, r!(21 / 4));
        assert_eq!(decided_ok(query()).coordinates(), Some(&expected));
        assert!(matches!(
            Point2::refuse_storage(62, query),
            Err(CurveError::StorageUnavailable)
        ));
        let retry = crate::test_support::check_rational_dispatch((0, 23), || {
            crate::evaluate_under(policy.predicate_policy(), query)
                .certified()
                .unwrap()
        });
        assert_eq!(decided_ok(retry).coordinates(), Some(&expected));

        let horizontal = BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
            selected(pt!(0, 7), pt!(4, 7), &policy),
            pt!(8, 7).into(),
            BezierAlgebraicChordAxisDirection2::PositiveX,
            &policy,
        )
        .unwrap();
        let query = || horizontal.representative_point(&policy);
        assert_eq!(decided_ok(query()).coordinates(), Some(&pt!(6, 7)));
        assert!(matches!(
            Point2::refuse_storage(18, query),
            Err(CurveError::StorageUnavailable)
        ));
        assert_eq!(decided_ok(query()).coordinates(), Some(&pt!(6, 7)));
    }
}

/// After the source enclosure, each end of the perpendicular probe
/// needs storage. Retry the crossing in both orientations and project
/// it back to the unique midpoint of the oblique segment.
#[test]
fn transverse_point_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (axis, level) in [(Axis2::X, r!(4)), (Axis2::Y, r!(3))] {
            let chord = crossing_fixture(axis, &policy);
            for source in [&chord, &chord.reversed().unwrap()] {
                let query =
                    || source.representative_point_at_transverse_coordinate(&level, &policy);
                for skip in 8..10 {
                    assert!(matches!(
                        Point2::refuse_storage(skip, query),
                        Err(CurveError::StorageUnavailable)
                    ));
                    let point = decided_ok(query());
                    assert_eq!(
                        decided_ok(crate::bezier_region::retained_native_line_point(
                            &point, &policy
                        )),
                        pt!(4, 3)
                    );
                    // The four endpoint envelopes precede the two determinant corners.
                    let bounds = || {
                        crate::evaluate_under(policy.predicate_policy(), || point.bounds())
                            .certified()
                            .unwrap()
                    };
                    for corner in 8..10 {
                        assert_storage_blocker(
                            Point2::refuse_storage(corner, bounds),
                            crate::CurveOperation2::Evaluation,
                        );
                        let bounds = bounds().unwrap();
                        assert_eq!(bounds.min(), &pt!(4, 3));
                        assert_eq!(bounds.min(), bounds.max());
                    }
                }
            }
        }
    }
}

/// The normalized direction (3/5,4/5) has two independently owned
/// endpoints. A failed construction leaves the original proof intact.
#[test]
fn frame_point_storage() {
    let unit = decided_ok(crate::direction::UnitDirection2::from_direction(&(
        r!(3),
        r!(4),
    )));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || BezierAlgebraicChord2::from_unit_direction(&unit, &policy);
        for skip in 0..2 {
            assert!(matches!(
                Point2::refuse_storage(skip, query),
                Err(CurveError::StorageUnavailable)
            ));
            let chord = decided_ok(query());
            assert_eq!(chord.start().coordinates(), Some(&pt!(0, 0)));
            assert_eq!(chord.end().coordinates(), Some(&pt!(r!(3 / 5), r!(4 / 5))));
            assert_eq!(
                chord.certified_unit_tangent().as_ref(),
                Some(unit.components())
            );
        }
    }
}

/// Order only the requested component. Failure to hold the comparison
/// point cannot be interpreted as a tie or initiate another proof.
#[test]
fn axis_target_storage() {
    let point = pt!(4, 3).into();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (axis, order) in [
            (Axis2::X, std::cmp::Ordering::Greater),
            (Axis2::Y, std::cmp::Ordering::Less),
        ] {
            let query = || {
                BezierAlgebraicChord2::point_axis_order_to_real(&point, axis, &r!(7 / 2), &policy)
            };
            assert!(matches!(
                Point2::refuse_storage(0, query),
                Err(CurveError::StorageUnavailable)
            ));
            assert_eq!(decided_ok(query()), order);
        }
    }
}

/// A left offset of length five translates (0,0) by (-3,4).
/// At distance zero the only translation is (1,2). Refusing either
/// box corner must leave the strict result cache empty for retry.
#[test]
fn displaced_box_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (distance, expected) in [(r!(0), pt!(1, 2)), (r!(5), pt!(-2, 6))] {
            for skip in 0..2 {
                let source = crossing_fixture(Axis2::X, &policy);
                let (start, _) = BezierAlgebraicChordParallelPoint2::new_pair(
                    source,
                    distance.clone(),
                    r!(1),
                    r!(2),
                    &policy,
                )
                .unwrap();
                let point = CurvePoint2::from(start);
                let query = || {
                    crate::evaluate_under(policy.predicate_policy(), || point.bounds())
                        .certified()
                        .unwrap()
                };
                assert_storage_blocker(
                    Point2::refuse_storage(skip, query),
                    crate::CurveOperation2::Evaluation,
                );
                let bounds = query().unwrap();
                assert_eq!(bounds.min(), &expected);
                assert_eq!(bounds.min(), bounds.max());
                assert_eq!(query().unwrap(), bounds);
            }
        }
    }
}
