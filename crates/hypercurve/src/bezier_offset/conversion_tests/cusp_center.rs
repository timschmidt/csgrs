//! Policy and work boundaries for scalar and retained circle centers.

use super::*;
use crate::test_support::decided_ok;
use crate::{CurveCertainty, PredicatePolicy, evaluate_under};
use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};

/// A scalar center can still depend on the construction of a qualified
/// chord frame. Build the circle in a separate observation from its reuse.
pub(super) fn qualified_center_circle() -> BezierAlgebraicCuspSemicircle2 {
    let policy = CurveContext::APPROXIMATE_512;
    evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        scalar_circle(&policy)
    })
    .into_unverified()
}

/// Keep the center (3,−2) scalar so comparison can bypass field reconstruction.
fn scalar_circle(policy: &CurveContext) -> BezierAlgebraicCuspSemicircle2 {
    let anchor = BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
        pt!(0, 0).into(),
        pt!(1, 0).into(),
        BezierAlgebraicChordAxisDirection2::PositiveX,
        policy,
    )
    .unwrap();
    decided_ok(
        BezierAlgebraicCuspSemicircle2::from_retained_center_and_chord_normal(
            pt!(3, -2).into(),
            anchor,
            r!(1),
            false,
            policy,
        ),
    )
    .unwrap()
}

/// Materializing two scalars cannot upgrade the construction receipt.
#[test]
fn scalar_center_inherits_frame_certainty() {
    let circle = qualified_center_circle();
    let policy = CurveContext::APPROXIMATE_512;
    assert_eq!(circle.data.frame.evidence_policy(), Some(policy));
    let observed = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        circle.exact_center(&policy)
    });
    assert_eq!(observed.certainty(), CurveCertainty::Approximate512Consumed);
    assert_eq!(decided_ok(observed.into_unverified()), Some(pt!(3, -2)));
    assert!(matches!(
        circle.exact_center(&CurveContext::STRICT),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
    assert!(matches!(
        policy.strict_predicate_pass(|| circle.exact_center(&policy)),
        Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
    ));
    for endpoint in [Real::zero(), Real::one()] {
        let query = || circle.point_evidence_at(&endpoint, &policy);
        let observed = evaluate_under(PredicatePolicy::APPROXIMATE_512, query);
        assert_eq!(observed.certainty(), CurveCertainty::Approximate512Consumed);
        decided_ok(observed.into_unverified());
        assert!(matches!(
            policy.strict_predicate_pass(query),
            Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
        ));
    }
}

/// Borrowing an already retained center carries the same qualification.
#[test]
fn retained_center_inherits_frame_certainty() {
    let circle = qualified_center_circle();
    let policy = CurveContext::APPROXIMATE_512;
    let observed = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        circle.center_point_evidence(&policy)
    });
    assert_eq!(observed.certainty(), CurveCertainty::Approximate512Consumed);
    assert_eq!(
        decided_ok(observed.into_unverified()).coordinates(),
        Some(&pt!(3, -2))
    );
}

/// A refused operation cannot publish even a previously known center.
/// Check inside the scope so the outer budget cannot hide the result.
#[test]
fn retained_center_refusal_is_retryable() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let circle = synthetic_independent_unit_cusp_semicircle(&policy);
        let read = || circle.center_point_evidence(&policy);
        let expected = decided_ok(read());
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            assert!(matches!(
                read(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ));
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(decided_ok(read()), expected);
    }
}

/// A missing scalar witness permits field replay. A resource failure must
/// prevent both an immediate answer and a retry in a different field.
#[test]
fn supporting_circle_preserves_center_refusal() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (circle, center) in [
            (
                synthetic_independent_unit_cusp_semicircle(&policy),
                pt!(0, 0),
            ),
            (scalar_circle(&policy), pt!(3, -2)),
        ] {
            let compare = || {
                circle.recursive_selected_radial_has_same_supporting_circle(
                    &center,
                    &r!(1),
                    &policy,
                )
            };
            assert!(decided_ok(compare()));
            let denied = with_budget(WorkBudget::ZERO, || {
                consume(WorkKind::RootRefinement, 1).unwrap_err();
                assert_eq!(
                    compare().unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            });
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
            assert!(decided_ok(compare()));
        }
    }
}

/// A second circle can take its center from the first one's chord map.
/// Its radial still depends on the selected contact in the previous scope.
#[test]
fn selected_center_inherits_mapped_contact() {
    let policy = CurveContext::APPROXIMATE_512;
    let point = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        super::cusp_contact::vertical_contact(2, &policy)
    })
    .into_unverified();
    let (map, contact) = point.map_contact();
    let (parameter, _) = map.contact_evidence(contact);
    let construct = || {
        BezierAlgebraicCuspSemicircle2::from_selected_circle_radial(
            &map.data.semicircle,
            parameter.clone(),
            r!(1),
            r!(2),
            false,
            &policy,
        )
    };
    let observed = evaluate_under(PredicatePolicy::APPROXIMATE_512, construct);
    assert_eq!(observed.certainty(), CurveCertainty::Approximate512Consumed);
    let circle = decided_ok(observed.into_unverified()).unwrap();
    assert_eq!(circle.data.frame.evidence_policy(), Some(policy));
    let replay = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        circle.center_point_evidence(&policy)
    });
    assert_eq!(replay.certainty(), CurveCertainty::Approximate512Consumed);
    decided_ok(replay.into_unverified());
    assert!(matches!(
        policy.strict_predicate_pass(construct),
        Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
    ));
}

/// A radius mismatch normally disproves circle equality. It cannot
/// override an earlier denial, even on the one-field rational shortcut.
#[test]
fn rational_center_refusal_precedes_radius_mismatch() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let circle = synthetic_reducible_cusp_semicircle((3, 4), ((2, 3), (4, 5)), &policy);
        let compare = || circle.has_same_supporting_circle(&pt!(0, 0), &r!(4), &policy);
        assert!(!decided_ok(compare()));
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            assert_eq!(
                compare().unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert!(!decided_ok(compare()));
    }
}

/// A polynomial query is a valid scalar parameter. Its frame must keep
/// the exact midpoint of the line (2t,0) without assuming a Bézier tag.
#[test]
fn parallel_center_accepts_joint_query_parameter() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let recipe = PointFormSource2::new(
            pt!(1, 1).into(),
            BivariatePolynomial::new(vec![vec![Real::zero()], vec![Real::one()]]),
            BivariatePolynomial::new(vec![vec![Real::from(2)]]),
        );
        let parameter = CurveParameter2::from_polynomial_query(decided_ok(
            crate::selected_query_scalar::SelectedQueryScalar2::replay(recipe, &policy),
        ));
        assert!(parameter.as_bezier_parameter().is_none());
        let source = QuadraticBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 0));
        let circle = decided_ok(
            BezierAlgebraicCuspSemicircle2::from_selected_parallel_normal(
                source.parallel_left(Real::zero()).unwrap(),
                parameter,
                Real::one(),
                false,
                &policy,
            ),
        )
        .unwrap();
        assert!(
            circle
                .selected_frame_parameter()
                .unwrap()
                .as_polynomial_query()
                .is_some()
        );
        let center = decided_ok(circle.center_point_evidence(&policy));
        assert_eq!(
            center.same_point(&pt!(1, 0).into(), &policy),
            Classification::Decided(true)
        );
        assert_eq!(decided_ok(circle.exact_center(&policy)), Some(pt!(1, 0)));
        for (at, expected) in [
            (r!(0), pt!(1, 1)),
            (r!(1 / 2), pt!(0, 0)),
            (r!(1), pt!(1, -1)),
        ] {
            let point = decided_ok(circle.point_evidence_at(&at, &policy));
            assert_eq!(
                point.same_point(&expected.into(), &policy),
                Classification::Decided(true)
            );
        }
    }
}

/// A bounding-box rejection still depends on a usable center. No solver
/// may publish an empty contact list after its enclosing scope was denied.
#[test]
fn disjoint_circle_queries_preserve_refusal() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let circle = scalar_circle(&policy);
        let chord = BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
            pt!(0, 8).into(),
            pt!(2, 8).into(),
            BezierAlgebraicChordAxisDirection2::PositiveX,
            &policy,
        )
        .unwrap();
        let parallel = QuadraticBezier2::new(pt!(0, 8), pt!(1, 8), pt!(2, 8))
            .parallel_left(Real::zero())
            .unwrap();
        let rational = parallel.source().to_rational_bezier().unwrap();
        let range = CurveParameterRange2::unit();
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            use UncertaintyReason::BudgetExhausted;
            let results = [
                circle
                    .chord_intersections_in_domain(&chord, true, &policy)
                    .unwrap()
                    .map(|_| ()),
                circle
                    .parallel_intersections(&parallel, &range, None, &policy)
                    .unwrap()
                    .map(|_| ()),
                circle
                    .rational_intersections(&rational, &range, &policy)
                    .unwrap()
                    .map(|_| ()),
            ];
            assert_eq!(
                results,
                [const { Classification::Uncertain(BudgetExhausted) }; 3]
            );
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert!(decided_ok(circle.chord_intersections_in_domain(&chord, true, &policy)).is_empty());
    }
}

/// Disjoint bounds can avoid root isolation, but the negative answer
/// still depends on the retained frame used to compute those bounds.
#[test]
fn disjoint_circle_queries_keep_qualification() {
    let policy = CurveContext::APPROXIMATE_512;
    let circle = qualified_center_circle();
    let chord = BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
        pt!(0, 8).into(),
        pt!(2, 8).into(),
        BezierAlgebraicChordAxisDirection2::PositiveX,
        &policy,
    )
    .unwrap();
    let parallel = QuadraticBezier2::new(pt!(0, 8), pt!(1, 8), pt!(2, 8))
        .parallel_left(Real::zero())
        .unwrap();
    let rational = parallel.source().to_rational_bezier().unwrap();
    let range = CurveParameterRange2::unit();
    let query = |f: &dyn Fn() -> bool| {
        let observed = evaluate_under(PredicatePolicy::APPROXIMATE_512, f);
        assert_eq!(observed.certainty(), CurveCertainty::Approximate512Consumed);
        assert!(observed.into_unverified());
    };
    query(&|| decided_ok(circle.chord_intersections_in_domain(&chord, true, &policy)).is_empty());
    // This parameter-preserving line uses the chord adapter, which
    // returns retained contacts even for an empty intersection.
    query(&|| {
        matches!(decided_ok(circle.parallel_intersections(&parallel, &range, None, &policy)),
        BezierAlgebraicCuspSemicircleParallelIntersections2::RetainedContacts(contacts)
        if contacts.is_empty())
    });
    query(&|| {
        matches!(decided_ok(circle.rational_intersections(&rational, &range, &policy)),
        BezierAlgebraicCuspSemicircleRationalIntersections2::Mapped {contacts, overlaps}
        if contacts.is_empty() && overlaps.is_empty())
    });
}

/// Identical oriented halves share the whole arc. Even this fast path must
/// replay the frame policy before it publishes the overlap or any shortcut.
#[test]
fn shared_circle_pair_qualification() {
    let circle = qualified_center_circle();
    let permit = CurveContext::APPROXIMATE_512;
    let result = qualified_replay(|| circle.pair_intersections(&circle, &permit));
    let BezierAlgebraicCuspSemicirclePairIntersections2::Overlap(overlap) = result else {
        panic!("the common half must be an overlap");
    };
    assert_eq!(overlap.data.orientation, CurveOverlapOrientation2::Same);
    assert_eq!(overlap.data.policy, permit);
    assert!(matches!(
        circle.pair_intersections(&circle, &CurveContext::STRICT),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
}

/// Each operand alone can qualify a coincident pair, including a negative
/// decision about contact between concentric circles of distinct radii.
#[test]
fn independent_circle_pair_qualification() {
    let circle = qualified_center_circle();
    let permit = CurveContext::APPROXIMATE_512;
    let strict = CurveContext::STRICT;
    let other = scalar_circle(&strict);
    let smaller = decided_ok(other.scaled_radial_distance(&r!(1 / 2), &strict)).unwrap();
    for (left, right) in [(&circle, &other), (&other, &circle)] {
        assert!(matches!(
            left.pair_intersections(right, &strict),
            Err(CurveError::IncompatiblePredicatePolicy)
        ));
        assert!(matches!(
            qualified_replay(|| left.pair_intersections(right, &permit)),
            BezierAlgebraicCuspSemicirclePairIntersections2::Overlap(_)
        ));
    }
    for (left, right) in [(&circle, &smaller), (&smaller, &circle)] {
        assert!(matches!(
            qualified_replay(|| left.pair_intersections(right, &permit)),
            BezierAlgebraicCuspSemicirclePairIntersections2::NoContacts
        ));
    }
}

/// Offsetting the left side of the counterclockwise half by one collapses
/// it. A further half unit reverses the reference radius. Both decisions
/// still require the selected frame.
#[test]
fn circle_offset_qualification() {
    let circle = qualified_center_circle();
    let permit = CurveContext::APPROXIMATE_512;
    for (distance, radius) in [
        (r!(0), Some(r!(1))),
        (r!(1), None),
        (r!(3 / 2), Some(r!(-1 / 2))),
    ] {
        let result = qualified_replay(|| circle.offset_left(&distance, &permit));
        assert_eq!(
            result.as_ref().map(|arc| arc.radial_distance()),
            radius.as_ref()
        );
        assert!(matches!(
            circle.offset_left(&distance, &CurveContext::STRICT),
            Err(CurveError::IncompatiblePredicatePolicy)
        ));
    }
}

/// A zero multiplier collapses the support and a negative one selects
/// the opposite start radius. A qualified input keeps its receipt in both cases.
#[test]
fn circle_scale_qualification() {
    let circle = qualified_center_circle();
    let permit = CurveContext::APPROXIMATE_512;
    for (scale, radius) in [(r!(0), None), (r!(-2), Some(r!(-2)))] {
        let result = qualified_replay(|| circle.scaled_radial_distance(&scale, &permit));
        assert_eq!(
            result.as_ref().map(|arc| arc.radial_distance()),
            radius.as_ref()
        );
        assert!(matches!(
            circle.scaled_radial_distance(&scale, &CurveContext::STRICT),
            Err(CurveError::IncompatiblePredicatePolicy)
        ));
    }
}

/// Equal and opposite signed radii share a frame, even when a qualified
/// construction supplied it. Matching its storage cannot upgrade the proof.
#[test]
fn circle_chart_qualification() {
    let source = qualified_center_circle();
    let permit = CurveContext::APPROXIMATE_512;
    for (other, complementary) in [(source.clone(), false), (source.complementary_half(), true)] {
        assert_eq!(
            qualified_replay(|| Ok(source.shared_frame_chart_relation(&other, &permit))),
            Some(complementary)
        );
        assert_eq!(
            source.shared_frame_chart_relation(&other, &CurveContext::STRICT),
            Classification::Uncertain(UncertaintyReason::Unsupported)
        );
    }
}
