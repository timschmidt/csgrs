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
