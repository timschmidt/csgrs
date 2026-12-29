//! Regression witnesses for strict graph replay and inherited chord evidence.

use super::*;

/// A fresh qualified construction cannot certify its own identity, cardinal
/// projection or enclosure in a later strict query. A permitted replay
/// must record the dependency even after the enclosure has been requested.
#[test]
fn chord_point_queries_consume_retained_construction() {
    use crate::classify::LineSide::{Left, Right};
    let strict = CurveContext::STRICT;
    let approximate = CurveContext::APPROXIMATE_512;
    let chord = |a: Point2, b: Point2| {
        crate::test_support::decided_ok(BezierAlgebraicChord2::try_new(a.into(), b.into(), &strict))
    };
    let horizontal = chord(Point2::from_values(0, 0), Point2::from_values(2, 0));
    let vertical = chord(Point2::from_values(1, -1), Point2::from_values(1, 1));
    let points = |policy: &CurveContext| {
        [
            CurvePoint2::from(
                BezierAlgebraicChordPairPoint2::new(
                    horizontal.clone(),
                    vertical.clone(),
                    [Left, Right],
                    [Right, Left],
                    RealSign::Positive,
                    policy,
                )
                .unwrap(),
            ),
            CurvePoint2::from(
                BezierAlgebraicChordParallelPoint2::new_pair(
                    horizontal.clone(),
                    1.into(),
                    0.into(),
                    0.into(),
                    policy,
                )
                .unwrap()
                .0,
            ),
        ]
    };
    for qualified in [false, true] {
        let built = crate::policy::resolve_certified_value(&approximate, |policy| {
            if qualified {
                policy.observe_approximate_512();
            }
            points(policy)
        });
        for (point, (x, y)) in built.value.into_iter().zip([(1, 0), (0, 1)]) {
            for query_policy in [strict, approximate, strict] {
                let equality = point.coincides_with_with_policy(&point, &query_policy);
                let order = point
                    .compare_coordinate_with_policy(&point, Axis2::X, &query_policy)
                    .unwrap();
                let bounds = point.bounds_with_policy(&query_policy);
                if qualified && query_policy == strict {
                    assert_eq!(
                        equality.value,
                        Classification::Uncertain(UncertaintyReason::Unsupported)
                    );
                    assert_eq!(
                        order.value,
                        Classification::Uncertain(UncertaintyReason::Unsupported)
                    );
                    assert_eq!(
                        bounds.value,
                        Classification::Uncertain(UncertaintyReason::Unsupported)
                    );
                    assert!(point.definition().is_err());
                } else {
                    assert_eq!(equality.value, Classification::Decided(true));
                    assert_eq!(
                        order.value,
                        Classification::Decided(std::cmp::Ordering::Equal)
                    );
                    assert!(
                        crate::test_support::decided(bounds.value)
                            .contains_point(&Point2::from_values(x, y))
                            .unwrap()
                    );
                    for certainty in [equality.certainty, order.certainty, bounds.certainty] {
                        assert_eq!(certainty, built.certainty);
                    }
                }
            }
            for _ in 0..2 {
                let selected =
                    crate::policy::resolve_certified_operation(
                        &approximate,
                        |policy| match &point.0 {
                            CurvePointData2::AlgebraicChordPair(pair) => {
                                pair.selected_field_values(policy)
                            }
                            CurvePointData2::AlgebraicChordParallel(displaced) => {
                                displaced.selected_field_values(policy)
                            }
                            _ => unreachable!(),
                        },
                    )
                    .unwrap();
                assert_eq!(selected.certainty, built.certainty);
            }
            let translated =
                crate::policy::resolve_certified_value(&approximate, |policy| match &point.0 {
                    CurvePointData2::AlgebraicChordPair(pair) => {
                        CurvePoint2::from(crate::test_support::decided_ok(pair.translated(
                            &1.into(),
                            &2.into(),
                            policy,
                        )))
                    }
                    CurvePointData2::AlgebraicChordParallel(displaced) => CurvePoint2::from(
                        displaced.translated(&1.into(), &2.into(), policy).unwrap(),
                    ),
                    _ => unreachable!(),
                });
            assert_eq!(translated.certainty, built.certainty);
            assert_eq!(translated.value.definition().is_ok(), !qualified);
            if qualified {
                approximate.strict_predicate_pass(|| {
                    assert_eq!(
                        point.coincides_with_with_policy(&point, &approximate).value,
                        Classification::Uncertain(UncertaintyReason::Unsupported)
                    );
                });
            }
        }
    }
}

/// A supplied origin overrides the endpoint bit, including in a replayed
/// shared displacement. Omitting the origin keeps the two endpoints distinct.
#[test]
fn displacement_replay_respects_explicit_origin() {
    let policy = CurveContext::STRICT;
    let source = crate::test_support::decided_ok(BezierAlgebraicChord2::try_new(
        Point2::from_values(0, 0).into(),
        Point2::from_values(3, 4).into(),
        &policy,
    ));
    let replay = |origin: Option<CurvePoint2>, at_end| {
        crate::CurvePointDefinition2::ChordDisplacement {
            source: source.clone().try_into().unwrap(),
            origin,
            at_end,
            distance: 5.into(),
            translation: [2.into(), (-1).into()],
            left_normal: true,
        }
        .into_point()
        .unwrap()
    };
    for origin in [None, Some(Point2::from_values(7, 11).into())] {
        let first = replay(origin.clone(), false);
        crate::test_support::after_denial(|| {
            assert!(matches!(first.definition(),
                Err(crate::ExactCurveError::Blocked(blocker))
                    if blocker.operation() == crate::CurveOperation2::Evaluation
                    && blocker.reason() == crate::UncertaintyReason::BudgetExhausted
            ));
        });
        crate::test_support::assert_storage_blocker(
            crate::storage::interrupt_owner::<crate::curve::CurveRestrictedCarrier2, _>(
                0,
                None,
                || first.definition(),
            ),
            crate::CurveOperation2::Evaluation,
        );
        assert!(
            first
                .definition()
                .unwrap()
                .into_point()
                .unwrap()
                .coincides_with(&first)
                .unwrap()
        );
        let second = replay(origin.clone(), true);
        let CurvePointData2::AlgebraicChordParallel(displaced) = &first.0 else {
            panic!("replay retains the displacement");
        };
        assert_eq!(
            displaced.same_point_evidence(&second, &policy),
            Classification::Decided(origin.is_some())
        );
        let expected = if origin.is_some() {
            [(5, 13), (5, 13)]
        } else {
            [(-2, 2), (1, 6)]
        };
        for (point, (x, y)) in [&first, &second].into_iter().zip(expected) {
            assert!(
                point
                    .coincides_with(&Point2::from_values(x, y).into())
                    .unwrap()
            );
        }
        #[cfg(feature = "svg")]
        assert_eq!(displaced.replay_endpoint(true).at_end, origin.is_none());
    }
}

/// Strict replay refuses qualified source evidence and reconstructs the
/// exact normalized displacement of a certified 3–4–5 chord.
#[test]
fn chord_displacement_replay_preserves_policy_barriers() {
    let build = |policy: &CurveContext| {
        let Classification::Decided(chord) = BezierAlgebraicChord2::try_new(
            Point2::from_values(0, 0).into(),
            Point2::from_values(3, 4).into(),
            policy,
        )
        .unwrap() else {
            panic!("the exact nonzero chord must construct")
        };
        chord
    };
    let strict = build(&CurveContext::STRICT);
    let outcome =
        crate::policy::resolve_certified_operation(&CurveContext::APPROXIMATE_512, |policy| {
            policy.observe_approximate_512();
            let chord = build(policy);
            let point = BezierAlgebraicChordParallelPoint2::new_pair(
                strict.clone(),
                1.into(),
                0.into(),
                0.into(),
                policy,
            )
            .unwrap()
            .0;
            Ok::<_, CurveError>((chord, point))
        })
        .unwrap();
    assert_eq!(
        outcome.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    let (qualified_source, qualified_point) = outcome.into_value();
    assert!(qualified_point.strict_definition().unwrap().is_none());
    let replay = |source| {
        crate::CurvePointDefinition2::ChordDisplacement {
            source,
            origin: None,
            at_end: false,
            distance: 1.into(),
            translation: [0.into(), 0.into()],
            left_normal: true,
        }
        .into_point()
    };
    assert!(replay(qualified_source.try_into().unwrap()).is_err());
    let point = replay(strict.try_into().unwrap()).unwrap();
    assert!(
        point
            .coincides_with(&Point2::new(r!(-4 / 5), r!(3 / 5),).into())
            .unwrap()
    );
    assert!(
        point
            .definition()
            .unwrap()
            .into_point()
            .unwrap()
            .coincides_with(&point)
            .unwrap()
    );
}

/// Two oblique supports meet at (2,2) outside both witness segments.
/// Deny the intersection record by type, since the scalar proofs can
/// request the same layout. Repeat the refusal after a successful export.
#[test]
fn exterior_support_intersection_owner_retry() {
    use crate::test_support::{assert_same_point, assert_storage_blocker};
    let exterior = crate::CurvePointDefinition2::SupportingLineIntersection {
        first: [pt!(0, 0).into(), pt!(1, 1).into()],
        second: [pt!(3, 1).into(), pt!(4, 0).into()],
    };
    let mut input = exterior;
    for _ in 0..2 {
        let attempt = input.clone();
        let denied = crate::storage::interrupt_owner::<BezierAlgebraicChordPairPointData2, _>(
            0,
            None,
            || attempt.into_point(),
        );
        assert_storage_blocker(denied, crate::CurveOperation2::Evaluation);
        let point = input.into_point().unwrap();
        assert_same_point(&point, &pt!(2, 2).into(), &CurveContext::STRICT);
        input = point.definition().unwrap();
    }
}
