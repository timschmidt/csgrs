//! Finite signed squared-distance comparisons before fillet placement.

use super::*;
use crate::test_support::{after_denial, decided_ok, terminally_unresolved_zero};
use crate::{PredicatePolicy, evaluate_under};

/// Compare the point with the origin-centered circle before and after
/// denial. A blocked computation cannot publish even a known sign.
fn check_radial(point: CurvePoint2, squared: i32, expected: RealSign) {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || {
            retained_point_circle_incidence_sign(&point, &pt!(0, 0), &Real::from(squared), &policy)
        };
        assert_eq!(decided_ok(query()), expected);
        after_denial(|| {
            assert_eq!(
                query().unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            )
        });
        assert_eq!(decided_ok(query()), expected);
    }
}

/// The 3–4–5 triangle has an exact contact and two separated sides.
#[test]
fn exact_contact() {
    for (r, sign) in [
        (25, RealSign::Zero),
        (24, RealSign::Positive),
        (26, RealSign::Negative),
    ] {
        check_radial(pt!(3, 4).into(), r, sign);
    }
}

/// The selected x coordinate is strictly between zero and one, and y
/// is one. Reversing both homogeneous signs cannot change the residual.
#[test]
fn negative_weight() {
    for weight in [-1, 1] {
        check_radial(side_replay::signed_point(weight, 1), 2, RealSign::Negative);
    }
}

/// Keep an exact input behind a retained identity transform so the
/// interval and recursive proofs both see its original expressions.
fn transported(point: Point2, policy: &CurveContext) -> CurvePoint2 {
    BezierSimilarityPoint2::from_retained_policy(
        point.into(),
        Similarity2::try_from_real_affine(r!(1), r!(0), r!(0), r!(1), r!(0), r!(0)).unwrap(),
        policy,
    )
    .unwrap()
    .into()
}

/// A constant image separated from a circle must stop after denial.
#[test]
fn separated_image() {
    check_radial(
        transported(pt!(1, 1), &CurveContext::STRICT),
        1,
        RealSign::Positive,
    );
}

/// A prior qualification is still needed for a strict separation.
#[test]
fn transported_receipt() {
    let policy = CurveContext::APPROXIMATE_512;
    let point = transported(pt!(1, 1), &policy);
    assert_eq!(
        qualified_replay(|| retained_point_circle_incidence_sign(
            &point,
            &pt!(0, 0),
            &r!(1),
            &policy
        )),
        RealSign::Positive
    );
}

/// The selected unit normal at the midpoint gives (1,1). Its construction
/// policy remains necessary for the zero residual against radius √2.
#[test]
fn parallel_contact() {
    let point = CurvePoint2::from(parallel_point::qualified_point());
    assert_eq!(
        qualified_replay(|| retained_point_circle_incidence_sign(
            &point,
            &pt!(0, 0),
            &r!(2),
            &CurveContext::APPROXIMATE_512
        )),
        RealSign::Zero
    );
}

/// A shared support proves zero only after the selected intersection
/// has admitted its map under the current observation.
#[test]
fn shared_circle() {
    let contact = chord_contact_replay::qualified_vertical_contact();
    let circle = contact.map_contact().0.data.semicircle.clone();
    let point = CurvePoint2::from(contact);
    assert_eq!(
        qualified_replay(
            || circle.retained_point_incidence_sign(&point, &CurveContext::APPROXIMATE_512)
        ),
        RealSign::Zero
    );
}

/// The supporting circle contains the selected point even when the
/// chart is complemented. Neither chart may mask refused work.
#[test]
fn complementary_contact() {
    let policy = CurveContext::STRICT;
    let contact = cusp_contact::vertical_contact(2, &policy);
    let circle = contact.map_contact().0.data.semicircle.clone();
    let point = CurvePoint2::from(contact);
    for half in [circle.clone(), circle.complementary_half().unwrap()] {
        let query = || half.retained_point_incidence_sign(&point, &policy);
        after_denial(|| {
            assert_eq!(
                query().unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            )
        });
        assert_eq!(decided_ok(query()), RealSign::Zero);
    }
}

/// A strict filter can use exact inequalities on qualified construction
/// data only in a compatible observation.
#[test]
fn qualified_frame() {
    let circle = cusp_center::qualified_center_circle();
    assert_eq!(
        qualified_replay(|| circle
            .strict_point_incidence_sign(&pt!(6, -2).into(), &CurveContext::APPROXIMATE_512)),
        RealSign::Positive
    );
}

/// The full circle at the origin also includes its lower midpoint.
/// Separations must retain the denied work reason for both passes.
#[test]
fn selected_center() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let circle = synthetic_independent_unit_cusp_semicircle(&policy);
        for (y, expected) in [
            (-1, RealSign::Zero),
            (0, RealSign::Negative),
            (2, RealSign::Positive),
        ] {
            let point = CurvePoint2::from(Point2::from_values(0, y));
            let query = || circle.retained_point_incidence_sign(&point, &policy);
            after_denial(|| {
                assert_eq!(
                    query().unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                )
            });
            assert_eq!(decided_ok(query()), expected);
        }
    }
}

/// The angle addition identity is mathematically zero but its sign is
/// unresolved here. An unavailable square leaves no residual enclosure.
fn missing_square() -> Point2 {
    let x = terminally_unresolved_zero();
    assert!(
        RealInterval {
            lower: x.clone(),
            upper: x.clone()
        }
        .square()
        .is_none()
    );
    Point2::new(x, Real::one())
}

/// Completing coordinate refinement alone cannot authorize an
/// approximate contact with a selected circle.
#[test]
fn incomplete_selected_box() {
    let policy = CurveContext::APPROXIMATE_512;
    let circle = synthetic_independent_unit_cusp_semicircle(&policy);
    let point = CurvePoint2::from(missing_square());
    let outcome = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        circle.retained_point_incidence_sign_by_refinement(&point, &policy, 512, true)
    });
    assert_eq!(outcome.certainty(), CurveCertainty::Certified);
    assert_eq!(
        outcome.into_unverified().unwrap(),
        Classification::Uncertain(UncertaintyReason::Ordering)
    );
}

/// A represented center and a transformed point need the same
/// squared-distance evidence as a selected center.
#[test]
fn incomplete_represented_box() {
    let policy = CurveContext::APPROXIMATE_512;
    let point = transported(missing_square(), &CurveContext::STRICT);
    let outcome = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        retained_point_circle_incidence_sign(&point, &pt!(0, 0), &Real::one(), &policy)
    });
    assert_eq!(outcome.certainty(), CurveCertainty::Certified);
    assert_eq!(
        outcome.into_unverified().unwrap(),
        Classification::Uncertain(UncertaintyReason::Ordering)
    );
}

/// The strict broad phase may reuse an admitted displacement but cannot
/// treat an unresolved distance as a tangent. The ordinary query can
/// still use the requested terminal and must report that use.
#[test]
fn strict_radius_filter() {
    let policy = CurveContext::APPROXIMATE_512;
    let (data, chord, _) = normal_replay::normal_cut(false);
    let circle = data.semicircle_carrier();
    let point = CurvePoint2::from(
        BezierAlgebraicChordParallelPoint2::normal_displaced_point(
            chord.clone(),
            chord.start().clone(),
            Real::one() + terminally_unresolved_zero(),
            &CurveContext::STRICT,
        )
        .unwrap(),
    );
    let filter = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        circle.strict_point_incidence_sign(&point, &policy)
    });
    assert_eq!(filter.certainty(), CurveCertainty::Certified);
    assert!(matches!(
        filter.into_unverified().unwrap(),
        Classification::Uncertain(_)
    ));
    let contact = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        circle.retained_point_incidence_sign(&point, &policy)
    });
    assert_eq!(contact.certainty(), CurveCertainty::Approximate512Consumed);
    assert_eq!(decided_ok(contact.into_unverified()), RealSign::Zero);
}

/// An exact radial equality on a previously qualified normal remains
/// usable with its inherited receipt in the strict separation filter.
#[test]
fn qualified_normal_filter() {
    let policy = CurveContext::APPROXIMATE_512;
    let (data, chord, _) = normal_replay::normal_cut(false);
    let circle = data.semicircle_carrier();
    let point = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        CurvePoint2::from(
            BezierAlgebraicChordParallelPoint2::normal_displaced_point(
                chord.clone(),
                chord.start().clone(),
                Real::one(),
                &policy,
            )
            .unwrap(),
        )
    })
    .into_unverified();
    assert_eq!(
        qualified_replay(|| circle.strict_point_incidence_sign(&point, &policy)),
        RealSign::Zero
    );
}

/// The stored radial scale 2 places the image strictly outside the
/// original circle. Its map is required even in the strict filter.
#[test]
fn scaled_contact_filter() {
    let policy = CurveContext::APPROXIMATE_512;
    let contact = chord_contact_replay::qualified_vertical_contact();
    let circle = contact.map_contact().0.data.semicircle.clone();
    let point = CurvePoint2::from(contact.radial_scaled(Real::from(2)).unwrap());
    assert_eq!(
        qualified_replay(|| circle.strict_point_incidence_sign(&point, &policy)),
        RealSign::Positive
    );
}

/// With no permitted terminal, the unresolved residual stays open.
/// A complete square on both axes permits the ordinary 512-step terminal.
#[test]
fn completed_selected_box() {
    let policy = CurveContext::APPROXIMATE_512;
    let circle = synthetic_independent_unit_cusp_semicircle(&policy);
    let point = CurvePoint2::from(Point2::new(
        Real::one() + terminally_unresolved_zero(),
        Real::zero(),
    ));
    for (depth, permit) in [(4, true), (512, false), (512, true)] {
        let outcome = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
            circle.retained_point_incidence_sign_by_refinement(&point, &policy, depth, permit)
        });
        if depth == 512 && permit {
            assert_eq!(outcome.certainty(), CurveCertainty::Approximate512Consumed);
            assert_eq!(decided_ok(outcome.into_unverified()), RealSign::Zero);
        } else {
            assert_eq!(outcome.certainty(), CurveCertainty::Certified);
            assert_eq!(
                outcome.into_unverified().unwrap(),
                Classification::Uncertain(UncertaintyReason::Ordering)
            );
        }
    }
}

/// A tangent through (0,1) has one contact on the upper half. The
/// clipping proof consumes the chord even if both coordinates are exact.
#[test]
fn qualified_tangent_clip() {
    let policy = CurveContext::APPROXIMATE_512;
    let circle = synthetic_independent_unit_cusp_semicircle(&policy);
    let chord = chord_pair_replay::qualified_horizontal();
    let BezierAlgebraicCuspSemicircleChordIntersections2::Contacts {
        contacts,
        parameter_map,
    } = qualified_replay(|| circle.axis_chord_intersections_in_domain(&chord, true, &policy))
    else {
        panic!("the upper half must retain its tangent")
    };
    assert_eq!(contacts.len(), 1);
    assert_eq!(parameter_map.data.policy, policy);
    let (_, point) = parameter_map.contact_evidence(&contacts[0]);
    assert_eq!(
        qualified_observation(|| point.same_point(&pt!(0, 1).into(), &policy)),
        Classification::Decided(true)
    );
}

/// The horizontal tangent point is outside x in `[1,3]`. Only the
/// unrestricted line has a contact. Refusal must precede either answer.
#[test]
fn tangent_outside_segment() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let circle = synthetic_independent_unit_cusp_semicircle(&policy);
        let chord = chord_builders::horizontal(1, 3);
        for finite in [true, false] {
            let query = || circle.axis_chord_intersections_in_domain(&chord, finite, &policy);
            after_denial(|| {
                assert!(matches!(
                    query(),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ))
            });
            match decided_ok(query()) {
                BezierAlgebraicCuspSemicircleChordIntersections2::NoContacts => assert!(finite),
                BezierAlgebraicCuspSemicircleChordIntersections2::Contacts { contacts, .. } => {
                    assert!(!finite);
                    assert_eq!(contacts.len(), 1);
                }
            }
        }
    }
}
