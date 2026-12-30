//! A selected chord displacement carries both the support and its own
//! construction receipt, including on axis and shared-storage fast paths.

use super::*;
use crate::test_support::{after_denial, decided};
use crate::{PredicatePolicy, evaluate_under};
use std::cmp::Ordering::{Equal, Less};

/// Displace the rightward chord from (0,0) to (3,0) by two units
/// along its left normal. Only the displacement may be qualified.
fn horizontal_offset(
    qualified: bool,
) -> (
    BezierAlgebraicChordParallelPoint2,
    BezierAlgebraicChordParallelPoint2,
) {
    let chord = BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
        pt!(0, 0).into(),
        pt!(3, 0).into(),
        BezierAlgebraicChordAxisDirection2::PositiveX,
        &CurveContext::STRICT,
    )
    .unwrap();
    let policy = CurveContext::APPROXIMATE_512;
    evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        if qualified {
            policy.observe_approximate_512();
        }
        BezierAlgebraicChordParallelPoint2::new_pair(
            chord,
            Real::from(2),
            Real::zero(),
            Real::zero(),
            &policy,
        )
        .unwrap()
    })
    .into_unverified()
}

/// End flags distinguish the two points on a shared offset carrier.
#[test]
fn displacement_identity_replays_policy() {
    let (start, end) = horizontal_offset(true);
    for (other, expected) in [(start.clone(), true), (end, false)] {
        let point = CurvePoint2::from(other);
        assert_eq!(
            qualified_replay(|| Ok(
                start.same_point_evidence(&point, &CurveContext::APPROXIMATE_512)
            )),
            expected
        );
    }
}

/// Both cardinal coordinates of the displaced end are represented.
#[test]
fn displacement_coordinate_replays_policy() {
    let (_, end) = horizontal_offset(true);
    for (axis, value) in [(Axis2::X, 3), (Axis2::Y, 2)] {
        assert_eq!(
            qualified_replay(|| end.exact_axis_coordinate(axis, &CurveContext::APPROXIMATE_512)),
            Some(Real::from(value))
        );
    }
}

/// A normal displacement leaves the source abscissa unchanged.
#[test]
fn displacement_scalar_order_replays_policy() {
    let (_, end) = horizontal_offset(true);
    assert_eq!(
        qualified_replay(|| Ok(end.axis_coordinate_order_to_real(
            Axis2::X,
            &Real::from(3),
            &CurveContext::APPROXIMATE_512
        ))),
        Equal
    );
}

/// A zero relative shift still consumes the two displacement proofs.
#[test]
fn displacement_relative_order_replays_policy() {
    let (start, _) = horizontal_offset(false);
    let (_, end) = horizontal_offset(true);
    for (axis, expected) in [(Axis2::X, Less), (Axis2::Y, Equal)] {
        assert_eq!(
            qualified_replay(|| start
                .cardinal_axis_order_to_parallel(&end, axis, &CurveContext::APPROXIMATE_512)
                .unwrap()),
            expected
        );
    }
}

/// The cardinal adapter can eliminate the unit speed, preserving the
/// selected endpoint and its original certainty.
#[test]
fn displacement_point_replays_policy() {
    let (start, _) = horizontal_offset(true);
    chord_contact_replay::check_optional_contact(
        || start.strict_cardinal_point_evidence(&CurveContext::APPROXIMATE_512),
        CurvePoint2::from(pt!(0, 2)),
    );
}

/// Replay the same displacement in independent scalar representations.
#[test]
fn displacement_representation_replays_policy() {
    let (start, _) = horizontal_offset(true);
    let [x, y] = qualified_replay(|| start.represented_coordinates(&CurveContext::APPROXIMATE_512));
    assert_eq!(
        x,
        AlgebraicRootRepresentation::from_exact_value(&Real::zero()).unwrap()
    );
    assert_eq!(
        y,
        AlgebraicRootRepresentation::from_exact_value(&Real::from(2)).unwrap()
    );
}

/// The exact speed of three keeps both images in the base field even
/// when the displacement carries an approximate construction receipt.
#[test]
fn displacement_frame_replays_policy() {
    let (start, _) = horizontal_offset(true);
    let frame =
        qualified_replay(|| start.recursive_projective_frame(&CurveContext::APPROXIMATE_512))
            .unwrap();
    for (p, x) in frame.displaced.iter().zip([0, 3]) {
        assert!(matches!(
            p.denominator.field(),
            RecursiveQuadraticField::Base(_)
        ));
        assert_eq!(
            decided(p.exact_point_with_retained_witnesses()),
            Some(Point2::from_values(x, 2))
        );
        assert!(
            decided(p.bounds_refined(2))
                .contains_point(&Point2::from_values(x, 2))
                .unwrap()
        );
    }
}

/// The second query can see the pair cached by the first. It must
/// still observe the original dependency and refuse denied work.
#[test]
fn displacement_recursive_replays_policy() {
    let (_, end) = horizontal_offset(true);
    let p = qualified_replay(|| end.recursive_projective_point(&CurveContext::APPROXIMATE_512))
        .unwrap();
    assert!(
        decided(p.bounds_refined(2))
            .contains_point(&pt!(3, 2))
            .unwrap()
    );
}

/// A local box and a promoted box must both enclose the selected end.
#[test]
fn displacement_bounds_replay_policy() {
    let (_, end) = horizontal_offset(true);
    for local in [false, true] {
        let bounds = qualified_replay(|| {
            Ok(end.conservative_bounds_refined_impl(4, &CurveContext::APPROXIMATE_512, local))
        });
        assert!(bounds.contains_point(&pt!(3, 2)).unwrap());
    }
}

/// A previously certified box cannot override a later work refusal.
/// After leaving the exhausted scope the same box is usable again.
#[test]
fn displacement_cached_bounds_refuse_denial() {
    let (start, _) = horizontal_offset(false);
    let query = || start.conservative_bounds_refined(4, &CurveContext::STRICT);
    let bounds = decided(query());
    assert!(bounds.contains_point(&pt!(0, 2)).unwrap());
    after_denial(|| {
        assert_eq!(
            query(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        )
    });
    assert_eq!(decided(query()), bounds);
}

/// An Option-only adapter must withdraw its value on refusal.
/// A later admissible pass can use the same construction again.
pub(super) fn check_optional_value<T: std::fmt::Debug + PartialEq>(
    query: impl Fn() -> Option<T>,
    expected: T,
) {
    for _ in 0..2 {
        let outcome = evaluate_under(PredicatePolicy::APPROXIMATE_512, &query);
        assert_eq!(
            outcome.certainty(),
            crate::CurveCertainty::Approximate512Consumed
        );
        assert_eq!(outcome.into_unverified().as_ref(), Some(&expected));
        after_denial(|| assert!(query().is_none()));
        assert!(
            CurveContext::APPROXIMATE_512
                .strict_predicate_pass(&query)
                .is_none()
        );
    }
}

/// Replacing the unit tangent by its exact components cannot erase
/// the qualification from the returned coordinates.
#[test]
fn displacement_exact_point_replays_policy() {
    let (start, _) = horizontal_offset(true);
    let query = || start.strict_exact_point(&CurveContext::APPROXIMATE_512);
    for _ in 0..2 {
        let result = evaluate_under(PredicatePolicy::APPROXIMATE_512, query);
        assert_eq!(
            result.certainty(),
            crate::CurveCertainty::Approximate512Consumed
        );
        assert_eq!(result.into_unverified().unwrap(), Some(pt!(0, 2)));
        after_denial(|| {
            assert_eq!(
                query(),
                Err(CurveError::UncertainFiniteCurveProjection {
                    reason: UncertaintyReason::BudgetExhausted
                })
            )
        });
        assert_eq!(
            CurveContext::APPROXIMATE_512
                .strict_predicate_pass(query)
                .unwrap(),
            None
        );
        // The refusal occurs after the qualified source is consumed.
        // Keep its receipt local even on a single-threaded guest.
        let before = CurveContext::APPROXIMATE_512.retained_object_policy();
        let denied = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
            Point2::refuse_storage(0, query)
        });
        assert_eq!(
            denied.certainty(),
            crate::CurveCertainty::Approximate512Consumed
        );
        assert_eq!(
            denied.into_unverified(),
            Err(CurveError::StorageUnavailable)
        );
        assert_eq!(
            CurveContext::APPROXIMATE_512.retained_object_policy(),
            before
        );
    }
}

/// Both forms of the shift include the signed displacement.
#[test]
fn displacement_shift_replays_policy() {
    let (start, _) = horizontal_offset(true);
    let policy = CurveContext::APPROXIMATE_512;
    check_optional_value(
        || start.strict_cardinal_axis_shift(Axis2::Y, &policy),
        Real::from(2),
    );
    check_optional_value(|| start.exact_axis_shift(Axis2::Y, &policy), Real::from(2));
}

/// The unit normal can use the full diagonal (0,0) to (2,2).
/// Displacing its retained suffix by sqrt(2) must still start at
/// (1,1)+(-1,1), even when the other end fills the pair cache first.
#[test]
fn displacement_keeps_trimmed_origin() {
    use crate::test_support::decided_ok;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (full, midpoint) = parallel_point::diagonal_and_midpoint(&policy);
        let target =
            RationalBezier2::try_new(vec![pt!(1, 0), pt!(1, 2)], vec![Real::one(), Real::one()])
                .unwrap();
        let cut = midpoint
            .as_recursive_projective()
            .unwrap()
            .clone()
            .with_chord_rational_tangent_identity(
                full.clone(),
                target.clone(),
                RealSign::Positive,
                BezierRecursiveChordContactLocation2::Interior,
            )
            .unwrap();
        let point = BezierAnalyticParallelPoint2::new_with_region_parameter_and_tangent_distance(
            target.parallel_left(Real::zero()).unwrap(),
            &CurveParameter2::from_recursive_projective(cut),
            Real::zero(),
            &policy,
        )
        .unwrap();
        let suffix = decided_ok(BezierAlgebraicChord2::try_new(
            point.into(),
            full.end().clone(),
            &policy,
        ));
        for reversed in [false, true] {
            for other_first in [false, true] {
                let distance = Real::from(2).sqrt().unwrap();
                let (a, b) = BezierAlgebraicChordParallelPoint2::new_pair(
                    if reversed {
                        suffix.reversed().unwrap()
                    } else {
                        suffix.clone()
                    },
                    if reversed { -distance } else { distance },
                    Real::zero(),
                    Real::zero(),
                    &policy,
                )
                .unwrap();
                let (trimmed, shared) = if reversed { (b, a) } else { (a, b) };
                assert_eq!(
                    trimmed.source_direction_endpoints(&policy)[usize::from(reversed)],
                    full.start()
                );
                let mut checks = [(&trimmed, pt!(0, 2)), (&shared, pt!(1, 3))];
                if other_first {
                    checks.reverse();
                }
                for (point, expected) in checks {
                    let image = decided_ok(point.recursive_projective_point(&policy)).unwrap();
                    let bounds = decided(image.bounds_refined(16));
                    assert!(
                        bounds.contains_point(&expected).unwrap(),
                        "reversed={reversed}, other_first={other_first}, expected={expected:?}, bounds={bounds:?}"
                    );
                    assert!(!bounds.contains_point(&pt!(-1, 1)).unwrap());
                    assert_eq!(
                        decided(image.exact_point_with_retained_witnesses()).unwrap(),
                        expected
                    );
                }
            }
        }
    }
}

/// Count singleton coefficient rows through the positive speed proof for
/// this rational chord. The next row embeds its scalar speed of three.
fn speed_replay_prefix(policy: &CurveContext) -> usize {
    use crate::test_support::decided_ok;
    let (point, _) = horizontal_offset(false);
    crate::bezier_offset::matching_rows::<Real>(1, || {
        decided(point.consume_policy(policy));
        let [a, b] = point.source_direction_endpoints(policy);
        let points = decided_ok(recursive_projective_evidence_points(
            &[point.source_endpoint(), a, b],
            policy,
        ))
        .unwrap();
        let [origin, start, end]: [_; 3] = points.try_into().unwrap();
        let origin = decided_ok(positive_recursive_projective_point(origin));
        let start = decided_ok(positive_recursive_projective_point(start));
        let end = decided_ok(positive_recursive_projective_point(end));
        let (dx, dy, _) = end.difference_numerators(&start).unwrap();
        let squared = dx.square().unwrap().add(&dy.square().unwrap()).unwrap();
        assert_eq!(
            decided_ok(squared.sign_with_nonzero_certificate()),
            RealSign::Positive
        );
        let field = origin.denominator.field();
        assert!(decided(field.retained_positive_square_root(&squared)).is_none());
        assert_eq!(
            squared
                .exact_real_value_with_retained_witnesses()
                .unwrap()
                .sqrt()
                .unwrap(),
            Real::from(3)
        );
    })
}

/// Refuse the scalar embedding or the last displaced coordinate row.
/// Neither failure may publish an endpoint. Retry from the opposite end
/// using the base field for the entire pair.
#[test]
fn displacement_speed_replay_refusal() {
    use crate::bezier_offset::{matching_rows, refuse_matching_row};
    use crate::test_support::decided_ok;
    for policy in [&CurveContext::STRICT, &CurveContext::APPROXIMATE_512] {
        let prefix = speed_replay_prefix(policy);
        let (control, _) = horizontal_offset(false);
        let total = matching_rows::<Real>(1, || {
            decided_ok(control.recursive_projective_frame(policy)).unwrap();
        });
        assert!(total > prefix + 1);
        for skip in [prefix, total - 1] {
            let (start, end) = horizontal_offset(false);
            let result = refuse_matching_row::<Real, _>(1, skip, || {
                start.recursive_projective_frame(policy)
            });
            assert!(matches!(
                result,
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
            assert!(start.data.recursive_points.get().is_none());
            for (point, expected) in [(end, pt!(3, 2)), (start, pt!(0, 2))] {
                // End triggers the retry. Start must use that cached pair.
                let query = || decided_ok(point.recursive_projective_point(policy)).unwrap();
                #[cfg(feature = "dispatch-trace")]
                let image = {
                    let image = hyperreal::dispatch_trace::with_recording(query);
                    let trace = hyperreal::dispatch_trace::take_trace();
                    assert_eq!(
                        trace.path_count(
                            "hypercurve",
                            "recursive-chord-displacement-speed",
                            "exact-real-witness"
                        ),
                        u64::from(point.at_end)
                    );
                    assert_eq!(
                        trace.path_count(
                            "hypercurve",
                            "recursive-chord-displacement-speed",
                            "new-generator"
                        ),
                        0
                    );
                    image
                };
                #[cfg(not(feature = "dispatch-trace"))]
                let image = query();
                assert!(matches!(
                    image.denominator.field(),
                    RecursiveQuadraticField::Base(_)
                ));
                assert_eq!(
                    decided(image.exact_point_with_retained_witnesses()),
                    Some(expected)
                );
            }
        }
    }
}

/// Lifting a cardinal displacement first translates the endpoint and
/// then stores both box corners. Refusal at any stage must reach the
/// caller even when a coarser geometric enclosure was inconclusive.
#[test]
fn projected_cardinal_endpoint_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (start, _) = horizontal_offset(false);
        let endpoint = CurvePoint2::from(start);
        let query = || recursive_projective_endpoint_bounds_refined(&endpoint, 0, &policy);
        for skip in 0..3 {
            assert_eq!(
                Point2::refuse_storage(skip, query),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable),
                "point {skip}"
            );
            assert_eq!(decided(query()), Some(Aabb2::from_point(pt!(0, 2))));
        }
    }
}
