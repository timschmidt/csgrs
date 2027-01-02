//! Resource refusals and exact retries at retained chord shortcuts.
//!
//! Adjacent edges already share an authored vertex. A cross-operand
//! endpoint can instead be an explicit contact, and a second root may
//! survive after accounting for that endpoint. Check the retained chart
//! parameters separately from the contact image and tangent signs.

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
        )
        .unwrap();
        for neighbor in [
            BezierSplitFragment2::AlgebraicChord(decided_ok(
                crate::BezierAlgebraicChord2::try_new(pt!(2, 0).into(), pt!(1, 1).into(), &policy),
            )),
            whole(
                QuadraticBezier2::from_line_segment(
                    LineSeg2::try_new(pt!(2, 0), pt!(1, 1)).unwrap(),
                )
                .unwrap(),
            ),
        ] {
            let triangle = material_loop(
                &policy,
                vec![
                    BezierSplitFragment2::AlgebraicChord(base.clone()),
                    neighbor,
                    whole(
                        QuadraticBezier2::from_line_segment(
                            LineSeg2::try_new(pt!(1, 1), pt!(0, 0)).unwrap(),
                        )
                        .unwrap(),
                    ),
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
        let arc = BezierAlgebraicCuspSemicircleFragment2::full(circle, &policy).unwrap();
        let through = crate::BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
            pt!(0, -2).into(),
            pt!(0, 2).into(),
            BezierAlgebraicChordAxisDirection2::PositiveY,
            &policy,
        )
        .unwrap();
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
            whole(
                QuadraticBezier2::from_line_segment(LineSeg2::try_new(start, end).unwrap())
                    .unwrap(),
            )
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

/// The parabola x = −1 − y² touches the left unit semicircle at (−1,0).
/// Reject refused bounds and contact slots for the pair, but attribute
/// a failed control copy to the quadratic in either operand order.
/// An undecided geometric bound still allows exact tangency replay.
#[test]
fn circle_rational_bounds_refusal_and_replay() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let disk = unit_disk_on_normal(
            &QuadraticBezier2::new(pt!(-1, 0), pt!(0, 0), pt!(1, 0)),
            &policy,
        );
        let cap = material_loop(
            &policy,
            vec![
                whole(QuadraticBezier2::new(pt!(-2, -1), pt!(0, 0), pt!(-2, 1))),
                whole(
                    QuadraticBezier2::from_line_segment(
                        LineSeg2::try_new(pt!(-2, 1), pt!(-2, -1)).unwrap(),
                    )
                    .unwrap(),
                ),
            ],
        );
        for (a, b, circle_first) in [(&disk, &cap, true), (&cap, &disk, false)] {
            let mut context = CurveRegionBooleanContext::try_new(a, b, &policy).unwrap();
            let pair = context
                .data
                .pairs
                .iter()
                .find(|p| {
                    matches!(p.context, RegionCarrierPairContext::CuspRational { .. })
                        && context.data.carriers[p.first_carrier_index].fragment_index == 0
                        && context.data.carriers[p.second_carrier_index].fragment_index == 0
                })
                .unwrap();
            let (circle_index, curve) = if circle_first {
                (pair.first_carrier_index, pair.second_carrier_index)
            } else {
                (pair.second_carrier_index, pair.first_carrier_index)
            };
            context.data.carriers[curve].bounds.take();
            let query = || context.pair_result(pair);
            let carrier = &context.data.carriers[curve];
            for reason in [
                UncertaintyReason::StorageUnavailable,
                UncertaintyReason::BudgetExhausted,
            ] {
                INJECTED_BOUND_FAILURE.set(Some((carrier.loop_index, reason)));
                let result = query();
                assert_eq!(INJECTED_BOUND_FAILURE.take(), None);
                assert_eq!(result.unwrap_err(), context.blocked_pair(pair, reason));
                assert!(carrier.bounds.get().is_none());
            }
            let circle = context.data.carriers[circle_index]
                .geometry
                .circle()
                .semicircle();
            let far = Aabb2::new_unchecked(pt!(2, 0), pt!(3, 1));
            let bounds = || circle.certifiably_disjoint_from_bounds(&far, &policy);
            after_denial(|| {
                assert_eq!(
                    bounds().unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                )
            });
            assert!(decided_ok(bounds()));
            let touching = Aabb2::new_unchecked(pt!(-2, -1), pt!(-1, 1));
            assert!(!decided_ok(
                circle.certifiably_disjoint_from_bounds(&touching, &policy)
            ));
            // A genuine geometric decline can use the incidence kernel.
            INJECTED_BOUND_FAILURE.set(Some((carrier.loop_index, UncertaintyReason::Ordering)));
            let replay = query().unwrap();
            assert_eq!(INJECTED_BOUND_FAILURE.take(), None);
            assert!(replay.overlaps.is_empty() && replay.blockers.is_empty());
            let [contact] = replay.contacts.as_slice() else {
                panic!("one left contact")
            };
            // Deny the kernel contact and its arrangement record separately.
            for skip in 0..2 {
                assert_eq!(
                    crate::storage::with_refused_workspace(1, skip, query).unwrap_err(),
                    context.blocked_pair(pair, UncertaintyReason::StorageUnavailable)
                );
            }
            // Promoting the three controls belongs to the quadratic alone.
            assert_eq!(
                crate::storage::with_refused_workspace(3, 0, query).unwrap_err(),
                context.blocked(curve, UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(contact.tangent_cross_sign, Some(RealSign::Zero));
            assert!(!contact.certified_transverse);
            assert_same_point(contact.point.as_ref().unwrap(), &pt!(-1, 0).into(), &policy);
        }
    }
}

/// A vertical chord meets the zero-offset affine span only at its far
/// endpoint. Both charts must identify one visit at parameter one.
#[test]
fn affine_component_has_one_owned_endpoint() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let chord = decided_ok(crate::BezierAlgebraicChord2::try_new(
            pt!(2, 1).into(),
            pt!(2, 0).into(),
            &policy,
        ));
        let parallel = BezierParallel2::from_source(
            crate::BezierParallelSource2::Quadratic(QuadraticBezier2::new(
                pt!(0, 0),
                pt!(1, 0),
                pt!(2, 0),
            )),
            Real::zero(),
        )
        .unwrap();
        let range = CurveParameterRange2::unit();
        let component = decided_ok(
            parallel.exact_rational_parallel_component_on_regular_range(&range, &policy),
        )
        .unwrap();
        let operands = [CurveRegion2::empty(), CurveRegion2::empty()];
        for chord_index in [0, 1] {
            let mut context = chord_parallel_context(
                &operands,
                chord.clone(),
                parallel.clone(),
                range.clone(),
                policy,
            );
            if chord_index == 1 {
                context.data.carriers.swap(0, 1);
                context.data.carriers[0].operand = CurveRegionBooleanOperand2::First;
                context.data.carriers[1].operand = CurveRegionBooleanOperand2::Second;
            }
            let pair = &context.data.pairs[0];
            let query = || {
                context.algebraic_chord_rational_pair_result(
                    pair,
                    &chord,
                    chord_index,
                    component.curve(),
                    Some(&component),
                    None,
                )
            };
            // The affine incidence reserves one contact, then the
            // arrangement reserves one visit including the owned seam.
            assert_eq!(
                crate::storage::with_refused_workspace(1, 1, query).unwrap_err(),
                context.blocked_pair(pair, UncertaintyReason::StorageUnavailable)
            );
            let result = retry(query, "source-complete").unwrap().unwrap();
            assert!(result.overlaps.is_empty() && result.blockers.is_empty());
            assert_eq!(result.contacts.len(), 1);
            let visit = &result.contacts[0];
            assert!(visit.certified_transverse);
            assert_eq!(
                visit.tangent_cross_sign,
                Some(if chord_index == 0 {
                    RealSign::Positive
                } else {
                    RealSign::Negative
                })
            );
            assert_eq!(visit.first_parameter, context.data.carriers[0].end);
            assert_eq!(visit.second_parameter, context.data.carriers[1].end);
            assert_same_point(visit.point.as_ref().unwrap(), &pt!(2, 0).into(), &policy);
        }
    }
}

/// With x = 2t and y = 2t(1−2t), removing the owned root t = 0
/// leaves another simple contact. The residual and endpoint are distinct
/// visits even though the same chord and rational carrier own them.
#[test]
fn owned_chord_endpoint_keeps_residual_root() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let chord = decided_ok(crate::BezierAlgebraicChord2::try_new(
            pt!(0, 0).into(),
            pt!(3, 0).into(),
            &policy,
        ));
        let parallel = BezierParallel2::from_source(
            crate::BezierParallelSource2::Quadratic(QuadraticBezier2::new(
                pt!(0, 0),
                pt!(1, 1),
                pt!(2, -2),
            )),
            Real::zero(),
        )
        .unwrap();
        let range = CurveParameterRange2::unit();
        let component = decided_ok(
            parallel.exact_rational_parallel_component_on_regular_range(&range, &policy),
        )
        .unwrap();
        let operands = [CurveRegion2::empty(), CurveRegion2::empty()];
        let context = chord_parallel_context(&operands, chord.clone(), parallel, range, policy);
        let pair = &context.data.pairs[0];
        let query = || {
            context.algebraic_chord_rational_pair_result(
                pair,
                &chord,
                0,
                component.curve(),
                Some(&component),
                None,
            )
        };
        // The residual visit and owned endpoint must fit together.
        assert_eq!(
            crate::storage::with_refused_workspace(2, 0, query).unwrap_err(),
            context.blocked_pair(pair, UncertaintyReason::StorageUnavailable)
        );
        let result = retry(query, "source-complete").unwrap().unwrap();
        assert!(result.overlaps.is_empty() && result.blockers.is_empty());
        let [residual, owned] = result.contacts.as_slice() else {
            panic!("expected a residual visit and its owned endpoint")
        };
        assert_same_point(residual.point.as_ref().unwrap(), &pt!(1, 0).into(), &policy);
        assert!(residual.certified_transverse);
        assert_eq!(residual.tangent_cross_sign, Some(RealSign::Negative));
        assert_eq!(
            decided_ok(
                residual
                    .second_parameter
                    .cmp_by_refinement(&r!(1 / 2).into(), &policy)
            ),
            Ordering::Equal
        );
        assert_eq!(owned.first_parameter, context.data.carriers[0].start);
        assert_eq!(owned.second_parameter, context.data.carriers[1].start);
        assert_same_point(owned.point.as_ref().unwrap(), &pt!(0, 0).into(), &policy);
    }
}

/// The loop follows (4t, 4t³(t−1)) and returns along y=0. The first
/// contact has parallel tangents despite the odd root. The second is
/// transverse and reverses its cross sign when operands are exchanged.
#[test]
fn shared_image_endpoints_distinguish_simple_and_triple_roots() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let chord = decided_ok(crate::BezierAlgebraicChord2::try_new(
            pt!(4, 0).into(),
            pt!(0, 0).into(),
            &policy,
        ));
        let target = RationalBezier2::try_new(
            vec![pt!(0, 0), pt!(1, 0), pt!(2, 0), pt!(3, -1), pt!(4, 0)],
            vec![Real::one(); 5],
        )
        .unwrap();
        let cap = material_loop(
            &policy,
            vec![
                BezierSplitFragment2::Materialized {
                    start: BezierParameter2::Exact(Real::zero()),
                    end: BezierParameter2::Exact(Real::one()),
                    curve: BezierSubcurve2::Rational(target.clone()),
                },
                BezierSplitFragment2::AlgebraicChord(chord.clone()),
            ],
        );
        let context = CurveRegionBooleanContext::try_new(&cap, &cap, &policy).unwrap();
        for (first, second, chord_index, arc_index) in [(0, 3, 3, 0), (1, 2, 1, 2)] {
            let pair = context
                .data
                .pairs
                .iter()
                .find(|p| p.first_carrier_index == first && p.second_carrier_index == second)
                .unwrap();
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
            let result = retry(query, "shared-image-endpoints").unwrap().unwrap();
            assert!(result.blockers.is_empty() && result.overlaps.is_empty());
            assert_eq!(result.contacts.len(), 2);
            let arc = &context.data.carriers[arc_index];
            let line = &context.data.carriers[chord_index];
            for (parameter, on_line, point, expected) in [
                (&arc.start, &line.end, pt!(0, 0), RealSign::Zero),
                (
                    &arc.end,
                    &line.start,
                    pt!(4, 0),
                    if first == chord_index {
                        RealSign::Negative
                    } else {
                        RealSign::Positive
                    },
                ),
            ] {
                let contact = result
                    .contacts
                    .iter()
                    .find(|c| {
                        if first == arc_index {
                            &c.first_parameter == parameter
                        } else {
                            &c.second_parameter == parameter
                        }
                    })
                    .unwrap();
                let line_parameter = if first == chord_index {
                    &contact.first_parameter
                } else {
                    &contact.second_parameter
                };
                assert_eq!(line_parameter, on_line);
                assert_same_point(contact.point().unwrap(), &point.into(), &policy);
                assert_eq!(contact.tangent_cross_sign, Some(expected));
                assert_eq!(
                    contact.is_certified_transverse(),
                    expected != RealSign::Zero
                );
            }
        }
    }
}
