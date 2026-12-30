//! Check chord-pair queries at the proof boundary, including the
//! shortcuts used before a full point or support predicate is built.

use super::*;
use crate::classify::LineSide::{Left, On, Right};
use crate::test_support::{after_denial, decided, decided_ok};
use crate::{PredicatePolicy, evaluate_under};
use std::cmp::Ordering::{Equal, Greater, Less};

/// Intersect y=h and x=0. Both anchors are their traversal starts.
/// Reversing the horizontal changes its cross sign and leaves the
/// intersection strictly after the two anchors.
pub(super) fn crossing(h: i32, reversed: bool, qualified: bool) -> BezierAlgebraicChordPairPoint2 {
    let horizontal = BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
        Point2::from_values(-3, h).into(),
        Point2::from_values(3, h).into(),
        BezierAlgebraicChordAxisDirection2::PositiveX,
        &CurveContext::STRICT,
    )
    .unwrap();
    let vertical = BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
        pt!(0, -3).into(),
        pt!(0, 3).into(),
        BezierAlgebraicChordAxisDirection2::PositiveY,
        &CurveContext::STRICT,
    )
    .unwrap();
    let policy = CurveContext::APPROXIMATE_512;
    evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        if qualified {
            policy.observe_approximate_512();
        }
        BezierAlgebraicChordPairPoint2::new_with_anchor_orders(
            if reversed {
                horizontal.reversed().unwrap()
            } else {
                horizontal
            },
            vertical,
            false,
            Greater,
            false,
            Greater,
            if reversed {
                RealSign::Negative
            } else {
                RealSign::Positive
            },
            &policy,
        )
        .unwrap()
    })
    .into_unverified()
}

/// Build a horizontal query with a correlated start and a scalar end.
/// At the origin the signed area is -2h regardless of the orientation
/// used to construct either intersection.
fn query_at(h: i32) -> BezierAlgebraicChord2 {
    BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
        crossing(h, false, false).into(),
        Point2::from_values(2, h).into(),
        BezierAlgebraicChordAxisDirection2::PositiveX,
        &CurveContext::STRICT,
    )
    .unwrap()
}

/// A nested endpoint classified against the root of a reversed
/// support must be transported back to the requested traversal.
#[test]
fn nested_endpoint_keeps_support_orientation() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let origin = crossing(0, reversed, false);
            for (h, forward, backward) in [(1, Right, Left), (-1, Left, Right)] {
                let query = query_at(h);
                for (line, expected) in [(&query, forward), (&query.reversed().unwrap(), backward)]
                {
                    let (side, signs) = origin
                        .endpoint_incidence_oriented_side_to_chord(line, &policy)
                        .unwrap()
                        .unwrap();
                    assert_eq!(side, Some(expected), "height={h}, reversed={reversed}");
                    assert_eq!(signs[0], [if reversed { forward } else { backward }; 2]);
                }
            }
        }
    }
}

/// Exercise the regular pair dispatcher with the same geometry.
#[test]
fn nested_support_side_at_origin() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let origin = crossing(0, true, false);
        let query = query_at(1);
        assert_eq!(
            decided_ok(origin.oriented_side_to_chord(&query, &policy)),
            Right
        );
        assert_eq!(
            decided_ok(origin.oriented_side_to_chord(&query.reversed().unwrap(), &policy)),
            Left
        );
    }
}

/// Projecting onto the axis of either support uses the retained pair.
#[test]
fn pair_coordinate_replays_selection() {
    let pair = crossing(1, false, true);
    for (axis, n) in [(Axis2::X, 0), (Axis2::Y, 1)] {
        assert_eq!(
            qualified_replay(|| pair.exact_axis_coordinate(axis, &CurveContext::APPROXIMATE_512)),
            Some(Real::from(n))
        );
    }
}

/// A represented point can still depend on an earlier qualified selection.
#[test]
fn pair_represented_point_replays_selection() {
    let pair = crossing(1, false, true);
    assert_eq!(
        qualified_replay(|| pair.exact_represented_point(&CurveContext::APPROXIMATE_512)),
        Some(pt!(0, 1))
    );
}

/// The two scalar roots describe x=0 and y=1 independently.
#[test]
fn pair_scalar_roots_replay_selection() {
    let pair = crossing(1, false, true);
    let values = qualified_replay(|| pair.represented_coordinates(&CurveContext::APPROXIMATE_512));
    for (value, n) in values.into_iter().zip([0, 1]) {
        assert_eq!(
            value,
            AlgebraicRootRepresentation::from_exact_value(&Real::from(n)).unwrap()
        );
    }
}

/// The lazy projective cache cannot certify the original selection.
#[test]
fn pair_recursive_point_replays_selection() {
    let pair = crossing(1, false, true);
    let p = qualified_replay(|| pair.recursive_projective_point(&CurveContext::APPROXIMATE_512))
        .unwrap();
    assert_eq!(
        decided(p.exact_point_with_retained_witnesses()),
        Some(pt!(0, 1))
    );
}

/// A conservative enclosure uses strict signs for its interval
/// arithmetic while reporting the point's construction separately.
#[test]
fn pair_bounds_replay_selection() {
    let pair = crossing(1, false, true);
    let bounds =
        qualified_replay(
            || Ok(pair.conservative_bounds_refined(2, &CurveContext::APPROXIMATE_512)),
        );
    assert_eq!(bounds.min(), &pt!(0, 1));
    assert_eq!(bounds.max(), &pt!(0, 1));
}

/// Structural equality of pair records still consumes both operands.
#[test]
fn pair_identity_replays_selection() {
    let pair = crossing(1, false, true);
    assert!(qualified_replay(|| Ok(
        pair.same_point(&pair, &CurveContext::APPROXIMATE_512)
    )));
}

/// Reconcile the intersection with an exact point and a disjoint box.
#[test]
fn pair_vertex_replays_selection() {
    let pair = crossing(1, false, true);
    for (point, expected) in [(pt!(0, 1), true), (pt!(0, 2), false)] {
        assert_eq!(
            qualified_replay(|| Ok(
                pair.same_point_evidence(&point.clone().into(), &CurveContext::APPROXIMATE_512)
            )),
            expected
        );
    }
}

/// On the vertical support, a positive ordinate follows the origin.
/// The qualified pair can occur on either side of the comparison.
#[test]
fn pair_common_order_replays_selection() {
    let low = crossing(0, false, false);
    let high = crossing(1, false, true);
    for (a, b, expected) in [
        (&low, &high, Less),
        (&high, &low, Greater),
        (&high, &high, Equal),
    ] {
        assert_eq!(
            qualified_replay(|| a.cmp_on_common_chord(
                &low.data.second,
                b,
                &CurveContext::APPROXIMATE_512
            )),
            expected
        );
    }
}

/// Anchor separation proves a strict order even when the query
/// visits the defining support in reverse.
#[test]
fn pair_anchor_order_replays_selection() {
    let pair = crossing(1, false, true);
    let owner = &pair.data.first;
    for (chord, expected) in [(owner, Greater), (&owner.reversed().unwrap(), Less)] {
        assert_eq!(
            qualified_replay(|| pair.cmp_on_chord_to_evidence(
                chord,
                owner.start(),
                &CurveContext::APPROXIMATE_512
            )),
            expected
        );
    }
}

/// A known support needs no new orientation test.
#[test]
fn pair_side_replays_selection() {
    let pair = crossing(1, false, true);
    assert_eq!(
        qualified_replay(
            || pair.oriented_side_to_chord(&pair.data.first, &CurveContext::APPROXIMATE_512)
        ),
        On
    );
}

/// Query the three-line determinant before and after filling the
/// supporting-line cache. The origin is below y=1.
#[test]
fn pair_determinant_replays_selection() {
    let pair = crossing(0, false, true);
    let query = crossing(1, false, false);
    chord_contact_replay::check_optional_contact(
        || {
            pair.flat_recursive_oriented_side_to_chord(
                &query.data.first,
                &CurveContext::APPROXIMATE_512,
            )
        },
        Right,
    );
}

/// An exhausted scope cannot publish a strict support definition,
/// a cached projective point or a translated intersection.
#[test]
fn pair_cache_and_translation_refuse_denied_work() {
    let pair = crossing(1, false, false);
    let policy = CurveContext::STRICT;
    let query = || pair.recursive_projective_point(&policy);
    assert!(decided_ok(query()).is_some());
    after_denial(|| {
        assert!(matches!(
            query(),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        ));
        assert!(matches!(
            pair.strict_support_endpoints(),
            Err(CurveError::UncertainFiniteCurveProjection {
                reason: UncertaintyReason::BudgetExhausted
            })
        ));
        assert!(matches!(
            CurvePoint2::from(pair.clone()).definition(),
            Err(crate::ExactCurveError::Blocked(blocker))
                if blocker.operation() == crate::CurveOperation2::Evaluation
                && blocker.reason() == UncertaintyReason::BudgetExhausted
        ));
        assert!(matches!(
            pair.translated(&Real::one(), &Real::zero(), &policy),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        ));
    });
    assert_eq!(
        decided(
            decided_ok(query())
                .unwrap()
                .exact_point_with_retained_witnesses()
        ),
        Some(pt!(0, 1))
    );
}

/// A qualified support is still a dependency when the pair is
/// assembled in a fresh observation.
pub(super) fn qualified_horizontal() -> BezierAlgebraicChord2 {
    let policy = CurveContext::APPROXIMATE_512;
    evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
            pt!(-3, 1).into(),
            pt!(3, 1).into(),
            BezierAlgebraicChordAxisDirection2::PositiveX,
            &policy,
        )
        .unwrap()
    })
    .into_unverified()
}

/// An earlier qualified support keeps the intersection qualified,
/// even if no new terminal was needed to record the side signs.
#[test]
fn pair_retains_support_policy() {
    let policy = CurveContext::APPROXIMATE_512;
    let vertical = crossing(0, false, false).data.second.clone();
    let pair = BezierAlgebraicChordPairPoint2::new(
        qualified_horizontal(),
        vertical,
        [Left, Right],
        [Right, Left],
        RealSign::Positive,
        &policy,
    )
    .unwrap();
    assert_eq!(pair.data.policy, policy);
    assert_eq!(
        qualified_replay(|| pair.exact_represented_point(&policy)),
        Some(pt!(0, 1))
    );
}

/// The line being tested can be the only qualified input.
#[test]
fn pair_side_replays_query_line() {
    let pair = crossing(0, false, false);
    let query = qualified_horizontal();
    assert_eq!(
        qualified_replay(|| pair.oriented_side_to_chord(&query, &CurveContext::APPROXIMATE_512)),
        Right
    );
}

/// A cardinal probe runs from one unit below the bounds up to the
/// selected point. Its tangent crossed with the horizontal is negative.
#[test]
fn pair_probe_replays_selection() {
    let pair = crossing(1, false, true);
    let bounds = Aabb2::new_unchecked(pt!(-2, -2), pt!(2, 2));
    let policy = CurveContext::APPROXIMATE_512;
    chord_contact_replay::check_optional_contact(
        || {
            Ok(pair
                .exterior_axis_probe_avoiding(&pair.data.first, &bounds, &policy)?
                .map(|(probe, positive)| {
                    (
                        probe.start().clone(),
                        probe.end().clone(),
                        probe.policy(),
                        positive,
                    )
                }))
        },
        (
            CurvePoint2::from(pt!(0, -3)),
            CurvePoint2::from(pair.clone()),
            policy,
            false,
        ),
    );
}

/// A direct endpoint certificate consumes the construction even
/// when one of the two products is structurally zero.
#[test]
fn pair_endpoint_certificate_replays_selection() {
    let pair = crossing(0, false, true);
    let query = query_at(1);
    chord_contact_replay::check_optional_contact(
        || pair.endpoint_incidence_oriented_side_to_chord(&query, &CurveContext::APPROXIMATE_512),
        (Some(Right), [[Left, Left], [On, Right]]),
    );
}

/// The zero offset of a horizontal quadratic contains the crossing
/// at its midpoint. Refused passes must not call the visitor.
#[test]
fn pair_parallel_visit_replays_selection() {
    let pair = crossing(1, false, true);
    let line =
        QuadraticBezier2::from_line_segment(LineSeg2::try_new(pt!(-2, 1), pt!(2, 1)).unwrap())
            .unwrap()
            .parallel_left(Real::zero())
            .unwrap();
    let count = std::cell::Cell::new(0);
    let result = qualified_replay(|| {
        pair.visit_incidence_on_parallel(
            &line,
            &CurveParameterRange2::unit(),
            None,
            true,
            &CurveContext::APPROXIMATE_512,
            &mut |_| {
                count.set(count.get() + 1);
                ControlFlow::Break(())
            },
        )
    });
    assert_eq!(result, ControlFlow::Break(()));
    assert_eq!(count.get(), 2);
}

/// A certified interior cut on a strict chord still depends on the
/// selected pair. Check both directions against both endpoints.
#[test]
fn pair_interior_tag_replays_selection() {
    let pair = crossing(1, false, true);
    let line = &pair.data.first;
    let cut = line
        .parameter_at_certified_interior_point(pair.clone().into())
        .unwrap();
    let policy = CurveContext::APPROXIMATE_512;
    for (end, order) in [
        (line.start_parameter(), Greater),
        (line.end_parameter(), Less),
    ] {
        assert_eq!(
            qualified_replay(|| cut.cmp_by_refinement(&end, &policy)),
            order
        );
        assert_eq!(
            qualified_replay(|| end.cmp_by_refinement(&cut, &policy)),
            order.reverse()
        );
    }
}

/// The affine chart maps a qualified directed line's endpoints
/// to zero and one. Their simple values still use its traversal.
#[test]
fn affine_endpoints_replay_line() {
    let line = qualified_horizontal();
    for (cut, t) in [(line.start_parameter(), 0), (line.end_parameter(), 1)] {
        let actual =
            qualified_replay(|| cut.exact_line_curve_parameter(&CurveContext::APPROXIMATE_512));
        assert_eq!(
            actual,
            CurveParameter2::from(BezierParameter2::Exact(Real::from(t)))
        );
    }
}

/// A monotone rational overlap cannot return a cut on a qualified
/// chord without recording that construction, including at endpoints.
#[test]
fn rational_overlap_replays_chord() {
    let line = qualified_horizontal();
    let curve =
        RationalBezier2::try_new(vec![pt!(-3, 1), pt!(3, 1)], vec![Real::one(), Real::one()])
            .unwrap();
    let overlap = BezierAlgebraicChordRationalOverlap2::from_certified_ranges(
        line.clone(),
        curve,
        [line.start_parameter(), line.end_parameter()],
        CurveParameterRange2::unit(),
        CurveOverlapOrientation2::Same,
    );
    let policy = CurveContext::APPROXIMATE_512;
    for scalar in [Real::zero(), r!(1 / 2), Real::one()] {
        let parameter = CurveParameter2::from(BezierParameter2::Exact(scalar));
        let cut =
            qualified_replay(|| overlap.chord_parameter_at_source_parameter(&parameter, &policy))
                .unwrap();
        let inverse =
            qualified_replay(|| overlap.source_parameter_at_chord_parameter(&cut, &policy))
                .unwrap();
        assert!(decided_ok(inverse.same_value(&parameter, &policy)));
    }
}

/// Even a scalar point on a horizontal line cannot publish a
/// normalized parameter from a denied scope.
#[test]
fn affine_parameter_refuses_denied_work() {
    let line = LineSeg2::try_new(pt!(-3, 1), pt!(3, 1)).unwrap();
    let query =
        || affine_line_parameter_at_incident_point(&line, &pt!(0, 1).into(), &CurveContext::STRICT);
    after_denial(|| {
        assert!(matches!(
            query(),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        ))
    });
    assert_eq!(
        decided_ok(query()),
        CurveParameter2::from(BezierParameter2::Exact(r!(1 / 2)))
    );
}

/// A retained quadratic root of 2t²=1 is finite on the unit line.
/// A resource refusal must not be turned into a lazy source image.
#[test]
fn rational_contact_refuses_denied_work() {
    let source =
        RationalBezier2::try_new(vec![pt!(0, 1), pt!(1, 1)], vec![Real::one(), Real::one()])
            .unwrap();
    let root = algebraic_parameter(vec![Real::from(-1), Real::zero(), Real::from(2)]);
    let query = || rational_point_evidence_at_parameter(&source, &root, &CurveContext::STRICT);
    after_denial(|| {
        assert!(matches!(
            query(),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        ))
    });
    assert!(matches!(
        decided_ok(query()).0,
        CurvePointData2::Algebraic(_)
    ));
}

/// A source parameter can be kept as an analytic point or collapsed
/// to a scalar image. Neither route may bypass work admission.
#[test]
fn region_parameter_refuses_denied_work() {
    let source =
        RationalBezier2::try_new(vec![pt!(0, 1), pt!(2, 1)], vec![Real::one(), Real::one()])
            .unwrap();
    let t = CurveParameter2::from(BezierParameter2::Exact(r!(1 / 2)));
    for query in [
        contact_point_evidence_at_region_parameter,
        rational_point_evidence_at_region_parameter,
    ] {
        let run = || query(&source, &t, &CurveContext::STRICT);
        after_denial(|| {
            assert!(matches!(
                run(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ))
        });
        assert_eq!(
            decided_ok(run()).same_point(&pt!(1, 1).into(), &CurveContext::STRICT),
            Classification::Decided(true)
        );
    }
}

/// A singleton partition has no comparison to observe denial.
/// Duplicate cuts merge the endpoint certificate in either order.
#[test]
fn collinear_partition_refuses_denied_work() {
    let cut = |t: i32, endpoint| BezierAlgebraicChordRationalPartitionBoundary2 {
        source_parameter: CurveParameter2::from(BezierParameter2::Exact(Real::from(t))),
        chord_endpoint_at_end: endpoint,
    };
    let sort = |cuts| sort_and_dedup_collinear_partition_boundaries(cuts, &CurveContext::STRICT);
    after_denial(|| {
        assert!(matches!(
            sort(vec![cut(0, None)]),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        ))
    });
    for reverse in [false, true] {
        let mut cuts = vec![
            cut(1, None),
            cut(0, Some(false)),
            cut(1, Some(true)),
            cut(0, None),
        ];
        if reverse {
            cuts.reverse();
        }
        let unique = decided_ok(sort(cuts));
        assert_eq!(unique.len(), 2);
        for (index, boundary) in unique.iter().enumerate() {
            assert_eq!(
                boundary.source_parameter,
                cut(index as i32, None).source_parameter
            );
            assert_eq!(boundary.chord_endpoint_at_end, Some(index == 1));
        }
    }
    assert!(matches!(
        sort(vec![cut(0, Some(true)), cut(0, Some(false))]),
        Err(CurveError::Topology(_))
    ));
}

/// The horizontal line meets the selected diagonal at
/// x=2u²−u+3/2, with u^195=1/2. Refinement of the cold endpoint
/// is the first charge. Denial must survive the determinant and
/// the whole comparison, then leave the same pair reusable.
#[test]
fn pair_refinement_preserves_exhaustion() {
    use hypersolve::work_budget::{WorkBudget, with_budget};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for order in [false, true] {
            let (first, second, _) = selected_fiber_chord_pair(&policy);
            let pair = BezierAlgebraicChordPairPoint2::new(
                first,
                second.clone(),
                [Right, Left],
                [Left, Right],
                RealSign::Negative,
                &policy,
            )
            .unwrap();
            let vertical = BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
                pt!(1, 0).into(),
                pt!(1, 2).into(),
                BezierAlgebraicChordAxisDirection2::PositiveY,
                &policy,
            )
            .unwrap();
            let left = BezierAlgebraicChordPairPoint2::new(
                second.clone(),
                vertical,
                [Left, Right],
                [Right, Left],
                RealSign::Positive,
                &policy,
            )
            .unwrap();
            let query = || {
                if order {
                    pair.cmp_on_common_chord(&second, &left, &policy)
                        .unwrap()
                        .map(|relation| relation == Greater)
                } else {
                    pair.conservative_bounds_refined(8, &policy).map(|bounds| {
                        compare_reals(bounds.min().x(), &Real::one(), &CurveContext::STRICT)
                            == Some(Greater)
                    })
                }
            };
            let refused = with_budget(WorkBudget::ZERO, || {
                assert_eq!(
                    query(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            });
            assert!(refused.result.is_err());
            assert_eq!(query(), Classification::Decided(true));
        }
    }
}

/// The secant 2x+y=21/10 cuts the upper unit circle at
/// x=(42±sqrt(59))/50. Both contacts lie inside the finite
/// witness. Increasing x and decreasing y describe the same walk.
fn descending_secant(policy: &CurveContext) -> (BezierAlgebraicChord2, [CurvePoint2; 2]) {
    let circle = synthetic_independent_unit_cusp_semicircle(policy);
    let BezierParameter2::Algebraic(u) =
        algebraic_parameter(vec![-r!(1 / 2), Real::zero(), Real::one()])
    else {
        panic!("expected a retained root")
    };
    let start = RationalBezierAlgebraicPointImage2::from_retained_expression(
        u.clone(),
        parameter_representation(&u, policy).unwrap(),
        vec![Real::zero(), Real::from(-1)],
        vec![r!(21 / 10), Real::from(2)],
        vec![Real::one()],
        "descending secant",
    )
    .unwrap();
    let base = BezierAlgebraicChord2::from_certified_monotone_axis_endpoints(
        start.into(),
        Point2::new(Real::from(2), -r!(19 / 10)).into(),
        Axis2::X,
        true,
        policy,
    )
    .unwrap();
    let BezierAlgebraicCuspSemicircleChordIntersections2::Contacts {
        contacts,
        parameter_map,
    } = decided_ok(circle.oblique_chord_intersections_in_domain(&base, true, policy))
    else {
        panic!("expected intersections")
    };
    assert_eq!(contacts.len(), 2);
    let cut = |i: usize| parameter_map.contact_evidence(&contacts[i]).1;
    (base, [cut(0), cut(1)])
}

/// Ordering by the larger coordinate separation selects y here.
/// The finite subchord still follows the increasing-x support.
#[test]
fn oblique_cut_traversal_follows_the_attached_support() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (base, [lo, hi]) = descending_secant(&policy);
        assert_eq!(
            decided_ok(BezierAlgebraicChord2::point_axis_order(
                &lo,
                &hi,
                Axis2::X,
                &policy
            )),
            Less
        );
        assert_eq!(
            decided_ok(BezierAlgebraicChord2::point_axis_order(
                &lo,
                &hi,
                Axis2::Y,
                &policy
            )),
            Greater
        );
        for (a, b, reversed) in [(lo.clone(), hi.clone(), false), (hi, lo, true)] {
            let piece = decided_ok(
                BezierAlgebraicChord2::try_new_from_certified_distinct_endpoints(a, b, &policy),
            );
            assert!(piece.shares_retained_support(&base));
            assert_eq!(piece.retained_support_orientation_is_reversed(), reversed);
            assert_eq!(
                piece
                    .reversed()
                    .unwrap()
                    .retained_support_orientation_is_reversed(),
                !reversed
            );
            assert_eq!(piece.shared_tangent_orientation(&base), Some(reversed));
            assert_eq!(
                piece.shared_tangent_orientation(&base.reversed().unwrap()),
                Some(!reversed)
            );
        }
    }
}

/// The secant direction is a positive multiple of (1,−2), so
/// its dot with the parent is positive until one traversal flips.
#[test]
fn oblique_cut_tangent_dot_preserves_traversal() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (base, [lo, hi]) = descending_secant(&policy);
        let piece = decided_ok(
            BezierAlgebraicChord2::try_new_from_certified_distinct_endpoints(lo, hi, &policy),
        );
        for (line, expected) in [
            (&piece, RealSign::Positive),
            (&piece.reversed().unwrap(), RealSign::Negative),
        ] {
            assert_eq!(decided_ok(line.tangent_dot_sign(&base, &policy)), expected);
            assert_eq!(decided_ok(base.tangent_dot_sign(line, &policy)), expected);
        }
    }
}

/// A zero projection has no variable terms. Dropping those terms
/// must still replay the selection of the intersection (0,1).
#[test]
fn constant_projection_keeps_crossing() {
    let selected: CurvePoint2 = crossing(1, false, true).into();
    let origin = pt!(0, 0).into();
    for (first, second) in [(&selected, &origin), (&origin, &selected)] {
        assert_eq!(
            qualified_replay(|| common_point_linear_order(
                first,
                second,
                &Real::zero(),
                &Real::zero(),
                &CurveContext::APPROXIMATE_512,
            )),
            Equal
        );
    }
}

/// A constant second operand can move to the first field. Retain
/// the crossing's policy even when its coordinates disappear.
#[test]
fn constant_operand_keeps_crossing() {
    use crate::test_support::bivariate;
    let first: CurvePoint2 = crossing(2, false, false).into();
    let second: CurvePoint2 = crossing(1, true, true).into();
    let form = |source, numerator| PointFormSource2::new(source, numerator, bivariate(&[&[1]]));
    let [left, right] = qualified_replay(|| {
        common_point_form_sources(
            form(first.clone(), bivariate(&[&[0, 1]])),
            form(second.clone(), bivariate(&[&[3]])),
            &CurveContext::APPROXIMATE_512,
        )
    });
    assert_eq!(left.source, first);
    assert_eq!(right.source, first);
    assert_eq!(right.numerator, bivariate(&[&[3]]));
}

/// Compare the origin with y=1 and force an interrupted first cache
/// fill. The retry must prove Right and retain both homogeneous lines.
/// A denied translation must preserve that proof on the original pair.
#[test]
fn pair_line_cache_and_owner_retry() {
    use crate::storage::interrupt_owner;
    use crate::test_support::assert_same_point;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let pair = crossing(0, false, false);
        let query = crossing(1, false, false);
        let side = || pair.flat_recursive_oriented_side_to_chord(&query.data.first, &policy);
        assert_eq!(
            interrupt_owner::<[BezierRecursiveQuadraticProjectivePoint2; 2], _>(0, None, side),
            Err(CurveError::StorageUnavailable)
        );
        assert!(pair.data.recursive_support_lines.get().is_none());
        assert_eq!(side(), Ok(Some(Right)));
        let lines = pair.data.recursive_support_lines.get().unwrap();
        let translate = || pair.translated(&Real::one(), &(-2).into(), &policy);
        assert_eq!(
            interrupt_owner::<BezierAlgebraicChordPairPointData2, _>(0, None, translate),
            Err(CurveError::StorageUnavailable)
        );
        assert_eq!(side(), Ok(Some(Right)));
        assert!(triomphe::Arc::ptr_eq(
            lines,
            pair.data.recursive_support_lines.get().unwrap()
        ));
        let translated = decided_ok(translate());
        assert!(translated.data.recursive_support_lines.get().is_none());
        assert_same_point(&translated.into(), &pt!(1, -2).into(), &policy);
    }
}

/// Both cardinal coordinates are known. A refused Cartesian result
/// must reach the native line endpoint consumer.
#[test]
fn pair_point_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let point = CurvePoint2::from(crossing(1, false, false));
        let query = || crate::bezier_region::retained_native_line_point(&point, &policy);
        assert!(matches!(
            Point2::refuse_storage(0, query),
            Err(CurveError::StorageUnavailable)
        ));
        assert_eq!(decided_ok(query()), pt!(0, 1));
    }
}

/// Two rational envelopes take four corners. The intersection at
/// (0,1) needs both output corners even for a singleton enclosure.
#[test]
fn pair_box_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let point = CurvePoint2::from(crossing(1, true, false));
        let query = || {
            evaluate_under(policy.predicate_policy(), || point.bounds())
                .certified()
                .unwrap()
        };
        for skip in 4..6 {
            crate::test_support::assert_storage_blocker(
                Point2::refuse_storage(skip, query),
                crate::CurveOperation2::Evaluation,
            );
            let bounds = query().unwrap();
            assert_eq!(bounds.min(), &pt!(0, 1));
            assert_eq!(bounds.min(), bounds.max());
        }
    }
}

/// A failed exterior point cannot leave an apparently absent probe.
/// Reversing the boundary flips the cross sign at the same contact.
#[test]
fn pair_exterior_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let bounds = Aabb2::new_unchecked(pt!(-2, -2), pt!(2, 2));
        for reversed in [false, true] {
            let pair = crossing(1, reversed, false);
            let query = || pair.exterior_axis_probe_avoiding(&pair.data.first, &bounds, &policy);
            assert!(matches!(
                Point2::refuse_storage(0, query),
                Err(CurveError::StorageUnavailable)
            ));
            let (probe, positive) = query().unwrap().unwrap();
            assert_eq!(probe.start().coordinates(), Some(&pt!(0, -3)));
            assert_eq!(probe.end(), &CurvePoint2::from(pair.clone()));
            assert_eq!(positive, reversed);
        }
    }
}
