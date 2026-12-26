//! Resource refusals and exact retries at retained chord shortcuts.

use super::*;
use crate::test_support::{after_denial, assert_same_point, certified, decided_ok};

/// Keep the whole unit chart when admitting a quadratic or an affine edge.
fn whole(curve: QuadraticBezier2) -> BezierSplitFragment2 {
    BezierSplitFragment2::Materialized {
        start: BezierParameter2::Exact(Real::zero()),
        end: BezierParameter2::Exact(Real::one()),
        curve: BezierSubcurve2::Quadratic(curve),
    }
}

/// Check which proof settled a successful retry without recording setup.
fn retry<T>(query: impl FnOnce() -> T, path: &str) -> T {
    #[cfg(feature = "dispatch-trace")]
    {
        use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
        reset();
        let result = with_recording(query);
        assert_eq!(
            take_trace().path_count("hypercurve", "algebraic-chord-pair", path),
            1,
            "{path}"
        );
        result
    }
    #[cfg(not(feature = "dispatch-trace"))]
    {
        let _ = path;
        query()
    }
}

/// The supporting line y = 0 cuts (2t − 1, −4t(1 − t)) only at 0 and 1.
/// The closing chord visits those two points in the opposite order.
#[test]
fn shared_image_endpoints_preserve_refusal_and_replay_both_orders() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let chord = decided_ok(crate::BezierAlgebraicChord2::try_new(
            pt!(1, 0).into(),
            pt!(-1, 0).into(),
            &policy,
        ));
        let arc = QuadraticBezier2::new(pt!(-1, 0), pt!(0, -2), pt!(1, 0));
        let cap = material_loop(
            &policy,
            vec![
                whole(arc),
                BezierSplitFragment2::AlgebraicChord(chord.clone()),
            ],
        );
        let context = CurveRegionBooleanContext::try_new(&cap, &cap, &policy).unwrap();
        for (first, second, chord_index, arc_index) in [(0, 3, 3, 0), (1, 2, 1, 2)] {
            let pair = context
                .data
                .pairs
                .iter()
                .find(|pair| {
                    pair.first_carrier_index == first && pair.second_carrier_index == second
                })
                .unwrap();
            let CurveSupport2::Bezier(curve) = &context.data.carriers[arc_index].geometry else {
                panic!("expected the retained parabola")
            };
            let target = RationalBezier2::try_from_subcurve(curve).unwrap();
            let query = || {
                policy.strict_predicate_pass(|| {
                    context.algebraic_chord_shared_image_endpoint_pair_result(
                        pair,
                        &chord,
                        chord_index,
                        &target,
                        arc_index,
                    )
                })
            };
            after_denial(|| {
                assert_eq!(
                    query().unwrap_err(),
                    context.blocked_pair(pair, UncertaintyReason::BudgetExhausted)
                )
            });
            // The first three-slot reservation promotes the parabola next
            // to this chord. Only that source participates in the conversion.
            assert_eq!(
                crate::storage::with_refused_workspace(3, 0, query).unwrap_err(),
                context.blocked(chord_index - 1, UncertaintyReason::StorageUnavailable)
            );
            // Refuse each two-slot reservation from endpoint mapping through
            // line incidence, finite contact selection and publication.
            for skip in 0..8 {
                assert_eq!(
                    crate::storage::with_refused_workspace(2, skip, query).unwrap_err(),
                    context.blocked_pair(pair, UncertaintyReason::StorageUnavailable),
                    "two slots after {skip} reservations",
                );
            }
            let result = retry(query, "shared-image-endpoints").unwrap().unwrap();
            assert!(result.blockers.is_empty() && result.overlaps.is_empty());
            assert_eq!(result.contacts.len(), 2);
            let line = &context.data.carriers[chord_index];
            let arc = &context.data.carriers[arc_index];
            for (point, on_line, on_arc) in [
                (pt!(-1, 0), &line.end, &arc.start),
                (pt!(1, 0), &line.start, &arc.end),
            ] {
                let parameters = if first == chord_index {
                    (on_line, on_arc)
                } else {
                    (on_arc, on_line)
                };
                let contact = result
                    .contacts
                    .iter()
                    .find(|c| (&c.first_parameter, &c.second_parameter) == parameters)
                    .unwrap();
                // (−2, 0) crossed with (2, 8t − 4) gives 8 − 16t.
                assert!(contact.is_certified_transverse());
                assert_eq!(
                    contact.tangent_cross_is_positive(),
                    Some((first == chord_index) == (on_arc == &arc.start)),
                );
                assert_same_point(contact.point.as_ref().unwrap(), &point.into(), &policy);
            }
        }
        assert!(context.build_intersection_evidence().unwrap().is_complete());
        assert!(
            certified(
                cap.boolean_region_with_policy(&cap, BooleanOp::Xor, &policy)
                    .unwrap()
            )
            .is_empty()
        );
    }
}

/// The horizontal edge and its rising neighbor meet only at the authored
/// vertex (2,0). A refused proof must not be published as an empty result.
#[test]
fn adjacent_straight_supports_preserve_refusal_and_retry() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let base = crate::BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
            pt!(0, 0).into(),
            pt!(2, 0).into(),
            BezierAlgebraicChordAxisDirection2::PositiveX,
            &policy,
        );
        for neighbor in [
            BezierSplitFragment2::AlgebraicChord(decided_ok(
                crate::BezierAlgebraicChord2::try_new(pt!(2, 0).into(), pt!(1, 1).into(), &policy),
            )),
            whole(QuadraticBezier2::from_line_segment(
                LineSeg2::try_new(pt!(2, 0), pt!(1, 1)).unwrap(),
            )),
        ] {
            let triangle = material_loop(
                &policy,
                vec![
                    BezierSplitFragment2::AlgebraicChord(base.clone()),
                    neighbor,
                    whole(QuadraticBezier2::from_line_segment(
                        LineSeg2::try_new(pt!(1, 1), pt!(0, 0)).unwrap(),
                    )),
                ],
            );
            let context = CurveRegionBooleanContext::try_new_unary(&triangle, &policy).unwrap();
            let pair = context
                .data
                .pairs
                .iter()
                .find(|pair| pair.first_carrier_index == 0 && pair.second_carrier_index == 1)
                .unwrap();
            assert!(context.authored_carriers_are_adjacent(pair));
            let query = || context.pair_result(pair);
            after_denial(|| {
                assert_eq!(
                    query().unwrap_err(),
                    context.blocked_pair(pair, UncertaintyReason::BudgetExhausted)
                )
            });
            let blocked = context.blocked_pair(pair, UncertaintyReason::BudgetExhausted);
            let path = match &context.data.carriers[1].geometry {
                CurveSupport2::Line(candidate) => {
                    // Test the axis comparison separately because the tangent
                    // normally settles this pair before coordinate order runs.
                    let axis = || context.axis_supports_differ(pair, 0, &base, candidate);
                    after_denial(|| assert_eq!(axis(), Err(blocked)));
                    assert!(axis().unwrap());
                    "adjacent-certified-tangent-complete"
                }
                CurveSupport2::Bezier(_) => {
                    let edge = LineSeg2::try_new(pt!(2, 0), pt!(1, 1)).unwrap();
                    let different = || context.chord_line_noncollinearity(pair, &base, &edge, 1);
                    after_denial(|| assert_eq!(different(), Err(blocked)));
                    assert_eq!(different().unwrap(), Some(true));
                    "adjacent-exact-line-complete"
                }
                _ => panic!("expected a straight neighbor"),
            };
            let result = retry(query, path).unwrap();
            assert!(
                result.contacts.is_empty()
                    && result.overlaps.is_empty()
                    && result.blockers.is_empty()
            );
            assert!(context.build_intersection_evidence().unwrap().is_complete());
        }
    }
}

/// A left unit semicircle ends at (0,−1). Its closing radius reaches
/// only the origin, but the same supporting line on a second operand
/// crosses both circle ends. Neither contact is tangent.
#[test]
fn finite_radius_does_not_certify_a_tangent_support() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let circle = decided_ok(
            BezierAlgebraicCuspSemicircle2::from_selected_parallel_normal(
                QuadraticBezier2::new(pt!(-1, 0), pt!(0, 0), pt!(1, 0))
                    .parallel_left(Real::zero())
                    .unwrap(),
                BezierParameter2::Exact(r!(1 / 2)).into(),
                Real::one(),
                false,
                &policy,
            ),
        )
        .unwrap();
        let arc = BezierAlgebraicCuspSemicircleFragment2::full(circle, &policy);
        let through = crate::BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
            pt!(0, -2).into(),
            pt!(0, 2).into(),
            BezierAlgebraicChordAxisDirection2::PositiveY,
            &policy,
        );
        let radius = through
            .chord_between_certified_ordered_support_points(
                pt!(0, -1).into(),
                pt!(0, 0).into(),
                &policy,
            )
            .unwrap();
        assert!(radius.shares_retained_support(&through));
        assert!(decided_ok(arc.certified_adjacent_chord_is_endpoint_only(
            &radius, false, &policy
        )));
        let line = |start, end| {
            whole(QuadraticBezier2::from_line_segment(
                LineSeg2::try_new(start, end).unwrap(),
            ))
        };
        let cap = material_loop(
            &policy,
            vec![
                BezierSplitFragment2::AlgebraicCuspSemicircle(arc),
                BezierSplitFragment2::AlgebraicChord(radius),
                line(pt!(0, 0), pt!(1, 0)),
                line(pt!(1, 0), pt!(0, 1)),
            ],
        );
        let unary = CurveRegionBooleanContext::try_new_unary(&cap, &policy).unwrap();
        let adjacent = unary
            .data
            .pairs
            .iter()
            .find(|pair| pair.first_carrier_index == 0 && pair.second_carrier_index == 1)
            .unwrap();
        after_denial(|| {
            assert_eq!(
                unary.pair_result(adjacent).unwrap_err(),
                unary.blocked_pair(adjacent, UncertaintyReason::BudgetExhausted)
            )
        });
        for reason in [
            UncertaintyReason::BudgetExhausted,
            UncertaintyReason::StorageUnavailable,
        ] {
            TANGENT_FAILURE.set(Some((0, reason)));
            let refused = unary.pair_result(adjacent);
            assert_eq!(TANGENT_FAILURE.get(), None);
            assert_eq!(refused.unwrap_err(), unary.blocked_pair(adjacent, reason));
        }
        let seeded = unary.pair_result(adjacent).unwrap();
        assert!(
            seeded.contacts.is_empty() && seeded.blockers.is_empty() && seeded.overlaps.is_empty()
        );
        for bottom in [0, -2] {
            let extended = through
                .chord_between_certified_ordered_support_points(
                    pt!(0, bottom).into(),
                    pt!(0, 2).into(),
                    &policy,
                )
                .unwrap();
            let triangle = material_loop(
                &policy,
                vec![
                    BezierSplitFragment2::AlgebraicChord(extended),
                    line(pt!(0, 2), pt!(-2, 0)),
                    line(pt!(-2, 0), pt!(0, bottom)),
                ],
            );
            for (first, second, circle_index, chord_index) in
                [(&cap, &triangle, 0, 4), (&triangle, &cap, 3, 0)]
            {
                let context = CurveRegionBooleanContext::try_new(first, second, &policy).unwrap();
                let pair = context
                    .data
                    .pairs
                    .iter()
                    .find(|pair| {
                        pair.first_carrier_index == circle_index.min(chord_index)
                            && pair.second_carrier_index == circle_index.max(chord_index)
                    })
                    .unwrap();
                let query = || context.pair_result(pair);
                let result = certified(crate::policy::resolve_certified_value(&policy, |_| {
                    query().unwrap()
                }));
                assert!(result.blockers.is_empty() && result.overlaps.is_empty());
                assert_eq!(result.contacts.len(), if bottom == 0 { 1 } else { 2 });
                for (point, positive) in [(pt!(0, 1), false), (pt!(0, -1), true)] {
                    if positive && bottom == 0 {
                        continue;
                    }
                    let contact = result
                        .contacts
                        .iter()
                        .find(|contact| {
                            contact.tangent_cross_is_positive()
                                == Some(positive == (circle_index < chord_index))
                        })
                        .unwrap();
                    assert!(contact.is_certified_transverse());
                    assert_same_point(contact.point().unwrap(), &point.into(), &policy);
                }
                assert!(context.build_intersection_evidence().unwrap().is_complete());
                // The triangle covers the left half disk above its base.
                // Reconsume the selected half or quarter disk as a region.
                let clipped = certified(
                    first
                        .boolean_region_with_policy(second, BooleanOp::Intersection, &policy)
                        .unwrap(),
                );
                assert_eq!(clipped.boundary_loops().len(), 1);
                use crate::RegionPointLocation::{Boundary, Inside, Outside};
                for (point, location) in [
                    (pt!(-1, 0), Boundary),
                    (pt!(0, 1), Boundary),
                    (pt!(r!(-1 / 2), r!(1 / 2)), Inside),
                    (
                        pt!(r!(-1 / 2), r!(-1 / 2)),
                        if bottom == 0 { Outside } else { Inside },
                    ),
                    (pt!(r!(1 / 4), r!(1 / 4)), Outside),
                ] {
                    assert_eq!(
                        certified(
                            clipped
                                .classify_point_with_policy(&point.into(), &policy)
                                .unwrap()
                        ),
                        Classification::Decided(location)
                    );
                }
            }
        }
    }
}
