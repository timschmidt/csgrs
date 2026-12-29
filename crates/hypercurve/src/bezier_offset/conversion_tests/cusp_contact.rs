//! Selected circle frame replay and finite chord cuts on shared affine supports.

use super::*;
use crate::test_support::decided_ok;
use crate::{CurveCertainty, PredicatePolicy, evaluate_under};
use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
use std::cmp::Ordering::{Equal, Greater, Less};

/// Return the mapped contact (0,1) of an upper unit semicircle with
/// x = 0, retaining its branch even at the finite chord's upper end.
pub(super) fn vertical_contact(end: i32, policy: &CurveContext) -> BezierAlgebraicCuspChordPoint2 {
    let circle = synthetic_independent_unit_cusp_semicircle(policy);
    let chord = BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
        pt!(0, -2).into(),
        Point2::new(Real::zero(), Real::from(end)).into(),
        BezierAlgebraicChordAxisDirection2::PositiveY,
        policy,
    )
    .unwrap();
    let BezierAlgebraicCuspSemicircleChordIntersections2::Contacts {
        contacts,
        parameter_map,
    } = decided_ok(circle.axis_chord_intersections_in_domain(&chord, true, policy))
    else {
        panic!("the upper half must contain one contact")
    };
    assert_eq!(contacts.len(), 1);
    let (_, CurvePoint2(CurvePointData2::AlgebraicCuspChord(point))) =
        parameter_map.contact_evidence(&contacts[0])
    else {
        panic!("expected a retained contact")
    };
    point
}

/// The projective tangency (1,0) is interior to y in [-2,2]. Its order
/// against cuts on that same support must use the new finite endpoints.
#[test]
fn finite_contact_order_tracks_descendant_endpoints() {
    let contact = strict_tangent_chord_query_point();
    let chord = &contact.map_contact().0.data.chord;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (lo, hi, orders) in [
            (1, 2, [Less, Less]),
            (0, 1, [Equal, Less]),
            (-1, 1, [Greater, Less]),
            (-1, 0, [Greater, Equal]),
            (-2, -1, [Greater, Greater]),
        ] {
            let point = |y: i32| CurvePoint2::from(Point2::new(Real::one(), Real::from(y)));
            let piece = chord
                .chord_between_certified_ordered_support_points(point(lo), point(hi), &policy)
                .unwrap();
            for (segment, expected) in [
                (piece.clone(), orders),
                (
                    piece.reversed().unwrap(),
                    [orders[1].reverse(), orders[0].reverse()],
                ),
            ] {
                let cut = segment
                    .parameter_at_certified_support_point(contact.clone().into(), &policy)
                    .unwrap();
                for (endpoint, order) in [segment.start_parameter(), segment.end_parameter()]
                    .iter()
                    .zip(expected)
                {
                    assert_eq!(
                        decided_ok(cut.cmp_by_refinement(endpoint, &policy)),
                        order,
                        "{lo}..{hi}"
                    );
                    assert_eq!(
                        decided_ok(endpoint.cmp_by_refinement(&cut, &policy)),
                        order.reverse()
                    );
                }
            }
        }
    }
}

/// A clipped contact can equal an endpoint on the original segment.
/// Reversing the chart swaps which endpoint carries the contact.
#[test]
fn finite_contact_on_endpoint_keeps_equality() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let point = vertical_contact(1, &policy);
        let (map, contact) = point.map_contact();
        assert_eq!(
            contact.chord_location,
            BezierAlgebraicCuspSemicircleContactLocation2::End
        );
        for (chord, at_start) in [
            (map.data.chord.clone(), false),
            (map.data.chord.reversed().unwrap(), true),
        ] {
            let cut = chord
                .parameter_at_certified_support_point(point.clone().into(), &policy)
                .unwrap();
            let endpoint = if at_start {
                chord.start_parameter()
            } else {
                chord.end_parameter()
            };
            assert_eq!(decided_ok(cut.cmp_by_refinement(&endpoint, &policy)), Equal);
            assert_eq!(decided_ok(endpoint.cmp_by_refinement(&cut, &policy)), Equal);
        }
    }
}

/// A qualified chord map must authorize identity as well as projections.
/// A fresh observation inherits the consumed terminal on every replay.
#[test]
fn shared_contact_keeps_its_policy() {
    let policy = CurveContext::APPROXIMATE_512;
    let point = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        vertical_contact(2, &policy)
    })
    .into_unverified();
    assert_eq!(point.map_contact().0.data.policy, policy);
    for _ in 0..2 {
        let query = || point.same_point(&point, &policy);
        let observed = evaluate_under(PredicatePolicy::APPROXIMATE_512, query);
        assert_eq!(observed.certainty(), CurveCertainty::Approximate512Consumed);
        assert_eq!(observed.into_unverified(), Classification::Decided(true));
        assert_eq!(
            policy.strict_predicate_pass(query),
            Classification::Uncertain(UncertaintyReason::Unsupported)
        );
        assert_eq!(
            point.same_point(&point, &CurveContext::STRICT),
            Classification::Uncertain(UncertaintyReason::Unsupported)
        );
    }
}

/// Shared storage and previously proved coordinate bounds must respect
/// an enclosing denial. A fresh scope can reuse all original evidence.
#[test]
fn contact_refusal_and_retry() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let point = vertical_contact(2, &policy);
        let exact = CurvePoint2::from(pt!(0, 1));
        let check = || {
            assert_eq!(
                point.same_point(&point, &policy),
                Classification::Decided(true)
            );
            assert_eq!(
                point.same_point_evidence(&exact, &policy),
                Classification::Decided(true)
            );
            assert_eq!(
                point.cmp_on_axis_by_refinement(&point, Axis2::Y, &policy),
                Classification::Decided(Equal)
            );
        };
        check();
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            use UncertaintyReason::BudgetExhausted;
            assert_eq!(
                point.same_point(&point, &policy),
                Classification::Uncertain(BudgetExhausted)
            );
            assert_eq!(
                point.same_point_evidence(&exact, &policy),
                Classification::Uncertain(BudgetExhausted)
            );
            assert_eq!(
                point.cmp_on_axis_by_refinement(&point, Axis2::Y, &policy),
                Classification::Uncertain(BudgetExhausted)
            );
            assert!(matches!(
                point.conservative_bounds_refined(0, &policy),
                Classification::Uncertain(BudgetExhausted)
            ));
            assert!(matches!(
                point.represented_coordinates(&policy),
                Ok(Classification::Uncertain(BudgetExhausted))
            ));
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        check();
    }
}

/// Even the constant rational frame must respect denied work at publication.
/// Retry with the same selected root and check its unit radial and center.
#[test]
fn frame_refusal_and_retry() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let circle = synthetic_independent_unit_cusp_semicircle(&policy);
        let check = || {
            let frame = decided_ok(circle.represented_circle_frame(&policy));
            assert_eq!(
                frame.center.each_ref().map(|v| v.exact_point_witness()),
                [Some(&r!(0)), Some(&r!(0))]
            );
            assert_eq!(
                frame
                    .unit_radial
                    .each_ref()
                    .map(|v| v.exact_point_witness()),
                [Some(&r!(1)), Some(&r!(0))]
            );
            assert_eq!(frame.signed_radius, r!(1));
            assert!(decided_ok(circle.recursive_circle_frame_authority(&policy)).is_some());
        };
        check();
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            use UncertaintyReason::BudgetExhausted;
            assert!(matches!(
                circle.represented_circle_frame(&policy),
                Ok(Classification::Uncertain(BudgetExhausted))
            ));
            assert!(matches!(
                circle.recursive_circle_frame_authority(&policy),
                Ok(Classification::Uncertain(BudgetExhausted))
            ));
            assert!(matches!(
                circle.exact_point_component_frame(&policy),
                Ok(Classification::Uncertain(BudgetExhausted))
            ));
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        check();
    }
}

/// The public point wrapper must consume the map before shortcuts for
/// identity, projections and enclosures, including affine descendants.
#[test]
fn public_identity_replays_contact_qualification() {
    let policy = CurveContext::APPROXIMATE_512;
    let point = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        vertical_contact(2, &policy)
    })
    .into_unverified();
    for p in [
        CurvePoint2::from(point.clone()),
        CurvePoint2::from(point.radial_scaled(r!(2))),
    ] {
        let coincides = evaluate_under(PredicatePolicy::APPROXIMATE_512, || p.coincides_with(&p));
        assert_eq!(
            coincides.certainty(),
            CurveCertainty::Approximate512Consumed
        );
        assert!(coincides.into_unverified().unwrap());
        let order = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
            p.compare_coordinate(&p, Axis2::X)
        });
        assert_eq!(order.certainty(), CurveCertainty::Approximate512Consumed);
        assert_eq!(order.into_unverified().unwrap(), Equal);
        let bounds = evaluate_under(PredicatePolicy::APPROXIMATE_512, || p.bounds());
        assert_eq!(bounds.certainty(), CurveCertainty::Approximate512Consumed);
        bounds.into_unverified().unwrap();
        for result in [
            p.coincides_with(&p).map(|_| ()),
            p.compare_coordinate(&p, Axis2::X).map(|_| ()),
            p.bounds().map(|_| ()),
        ] {
            assert!(
                matches!(result,Err(crate::ExactCurveError::Blocked(b)) if b.reason()==UncertaintyReason::Unsupported)
            );
        }
    }
}

/// A previously qualified anchor remains a dependency when a circle is
/// built in a fresh scope, including when its center is already scalar.
#[test]
fn chord_normal_replays_qualified_anchor() {
    let policy = CurveContext::APPROXIMATE_512;
    let anchor = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
            pt!(0, 0).into(),
            pt!(1, 0).into(),
            BezierAlgebraicChordAxisDirection2::PositiveX,
            &policy,
        )
        .unwrap()
    })
    .into_unverified();
    assert_eq!(anchor.policy(), policy);
    let circle = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        decided_ok(
            BezierAlgebraicCuspSemicircle2::from_retained_center_and_chord_normal(
                pt!(0, 0).into(),
                anchor,
                r!(1),
                false,
                &policy,
            ),
        )
        .unwrap()
    });
    assert_eq!(circle.certainty(), CurveCertainty::Approximate512Consumed);
    let circle = circle.into_unverified();
    assert_eq!(circle.data.frame.evidence_policy(), Some(policy));
    let query = || circle.represented_circle_frame(&policy);
    let observed = evaluate_under(PredicatePolicy::APPROXIMATE_512, query);
    assert_eq!(observed.certainty(), CurveCertainty::Approximate512Consumed);
    let frame = decided_ok(observed.into_unverified());
    assert_eq!(
        frame
            .unit_radial
            .each_ref()
            .map(|v| v.exact_point_witness()),
        [Some(&r!(0)), Some(&r!(1))]
    );
    assert!(matches!(
        policy.strict_predicate_pass(query),
        Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
    ));
    assert!(matches!(
        circle.represented_circle_frame(&CurveContext::STRICT),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
}

/// The caller can attach an interior certificate to a selected contact.
/// Comparing it to an endpoint still depends on the contact's map.
#[test]
fn interior_cut_replays_construction_before_endpoint_shortcut() {
    let policy = CurveContext::APPROXIMATE_512;
    let point = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        vertical_contact(2, &policy)
    })
    .into_unverified();
    let chord = point.map_contact().0.data.chord.clone();
    let cut = chord
        .parameter_at_certified_interior_point(point.into())
        .unwrap();
    for (endpoint, expected) in [
        (chord.start_parameter(), Greater),
        (chord.end_parameter(), Less),
    ] {
        for (a, b, order) in [
            (&cut, &endpoint, expected),
            (&endpoint, &cut, expected.reverse()),
        ] {
            let observed = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
                a.cmp_by_refinement(b, &policy)
            });
            assert_eq!(observed.certainty(), CurveCertainty::Approximate512Consumed);
            assert_eq!(decided_ok(observed.into_unverified()), order);
            assert_eq!(
                a.cmp_by_refinement(b, &CurveContext::STRICT).unwrap(),
                Classification::Uncertain(UncertaintyReason::Unsupported)
            );
        }
    }
}

/// The center x = t⁶ − 1/27 vanishes at the positive root t² = 1/3.
/// Refusing either grid or its division fiber must stop the frame import.
/// Retry the vertical diameter at (0,1), with and without its cached field.
#[test]
fn chord_tuple_retry() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let circle = synthetic_independent_unit_cusp_semicircle_with_center_x(
            vec![-r!(1 / 27), r!(0), r!(0), r!(0), r!(0), r!(0), r!(1)],
            &policy,
        );
        let chord = BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
            pt!(0, -2).into(),
            pt!(0, 2).into(),
            BezierAlgebraicChordAxisDirection2::PositiveY,
            &policy,
        )
        .unwrap();
        let BezierAlgebraicCuspSemicircleChordIntersections2::Contacts {
            contacts,
            parameter_map: map,
        } = decided_ok(circle.axis_chord_intersections_in_domain(&chord, true, &policy))
        else {
            panic!("the upper half must contain one contact")
        };
        let [contact] = contacts.as_slice() else {
            panic!("expected a single point")
        };
        let query = || map.recursive_contact_frame(contact, &policy);
        // 1 − (t⁶ − 1/27)² occupies thirteen slots. Refuse its
        // rectangular grid, then the same-size division fiber.
        for skip in 0..2 {
            let failure = refuse_matching_row::<Real, _>(13, skip, query);
            assert!(matches!(
                failure,
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
            assert!(map.data.recursive_import_field.get().is_none());
        }
        let check = |frame: BezierRecursiveQuadraticChordContactFrame2| {
            for coordinate in [&frame.point.x, &frame.center.x, &frame.center.y] {
                assert_eq!(decided_ok(coordinate.sign(&policy)), RealSign::Zero);
            }
            assert_eq!(
                decided_ok(frame.point.denominator.sign(&policy)),
                RealSign::Positive
            );
            let residual = frame.point.y.subtract(&frame.point.denominator).unwrap();
            assert_eq!(decided_ok(residual.sign(&policy)), RealSign::Zero);
        };
        let replay = |_comparisons, _zeros| {
            #[cfg(feature = "dispatch-trace")]
            let result = {
                use hyperreal::dispatch_trace as trace;
                trace::reset();
                let result = trace::with_recording(query);
                let paths = trace::take_trace();
                assert_eq!(
                    paths.path_count("hyperlimit", "compare_reals", "exact-rational"),
                    _comparisons
                );
                assert_eq!(paths.path_count("real", "constructor", "zero"), _zeros);
                assert_eq!(paths.correlation_summary().approximation_events, 0);
                result
            };
            #[cfg(not(feature = "dispatch-trace"))]
            let result = query();
            check(decided_ok(result).unwrap());
        };
        replay(13, 64);
        assert!(map.data.recursive_import_field.get().is_some());
        // With the field retained, the first seven-term numerator
        // still needs both its grid and its division fiber.
        for skip in 0..2 {
            let failure = refuse_matching_row::<Real, _>(7, skip, query);
            assert!(matches!(
                failure,
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
        }
        replay(7, 43);
    }
}

/// At the selected t² = 1/2 and unit base radical, 1 − t¹⁰
/// equals 31/32. Refuse branch scaling and the subsequent division
/// fiber independently. Neither refusal may decline the contact.
#[test]
fn chord_tuple_radical_retry() {
    let source = algebraic_parameter(vec![-r!(1 / 2), r!(0), r!(1)]);
    let field = selected_source_field(vec![bezier_parameter_root_representation(&source).unwrap()]);
    let base = field.base_and_extension_path().0;
    let query = || {
        let one = DenseTensorPolynomial::from_axis_polynomial(1, 0, &[r!(1)]).unwrap();
        let mut terms = vec![Real::zero(); 11];
        terms[10] = Real::one();
        let power = DenseTensorPolynomial::try_new(vec![11], terms).unwrap();
        || recursive_quadratic_pair_value(&base, one, power, -1)
    };
    for skip in 0..2 {
        assert!(matches!(
            refuse_matching_row::<Real, _>(11, skip, query()),
            Err(UncertaintyReason::StorageUnavailable)
        ));
    }
    let result = query()().unwrap();
    let residual = result
        .subtract(&field.constant(r!(31 / 32)).unwrap())
        .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        assert_eq!(decided_ok(residual.sign(&policy)), RealSign::Zero);
    }
}
