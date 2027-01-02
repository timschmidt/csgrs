//! A selected circle–chord map must enforce its own replay requirements,
//! including when a caller bypasses the point wrapper.

use super::*;
use crate::test_support::{after_denial, decided_ok};
use crate::{CurveCertainty, PredicatePolicy, evaluate_under};
use std::cmp::Ordering::{Equal, Greater, Less};

/// Select the upper intersection (0,1) in a separate observation. The
/// arithmetic of a later query alone cannot reproduce this dependency.
pub(super) fn qualified_vertical_contact() -> BezierAlgebraicCuspChordPoint2 {
    let policy = CurveContext::APPROXIMATE_512;
    let point = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        cusp_contact::vertical_contact(2, &policy)
    })
    .into_unverified();
    assert_eq!(point.map_contact().0.data.policy, policy);
    point
}

/// The upper half travels left at its midpoint and the chord travels
/// up. The stored tangent cross is negative and their dot vanishes.
#[test]
fn chord_tangent_replays_branch_policy() {
    let point = qualified_vertical_contact();
    let (map, contact) = point.map_contact();
    for (cross, dot, sign) in [
        (1, 0, RealSign::Negative),
        (-1, 1, RealSign::Positive),
        (0, 1, RealSign::Zero),
    ] {
        assert_eq!(
            qualified_replay(|| map.retained_tangent_cross_dot_linear_combination_sign(
                contact,
                &Real::from(cross),
                &Real::from(dot),
                &CurveContext::APPROXIMATE_512,
            )),
            sign
        );
    }
}

/// The upper cut (0,1) is halfway along the semicircle. Compare
/// its angular parameter with both endpoints and the half turn's
/// midpoint. The chord from (0,−2) to (0,2) reaches it at 3/4.
#[test]
fn chord_angle_replays_branch_policy() {
    let point = qualified_vertical_contact();
    let (map, contact) = point.map_contact();
    for (t, expected) in [
        (Real::zero(), Greater),
        (r!(1 / 2), Equal),
        (Real::one(), Less),
    ] {
        assert_eq!(
            qualified_replay(|| map.contact_order_to_real(
                contact,
                &t,
                &CurveContext::APPROXIMATE_512
            )),
            expected
        );
    }
}

/// Affine signs with zero center weights still depend on the selected
/// branch. Check 2x+3y=3 and a constant over that contact.
#[test]
fn chord_affine_replays_branch_policy() {
    let point = qualified_vertical_contact();
    let (map, contact) = point.map_contact();
    for (x, y, offset, expected) in [(0, 0, -1, Less), (2, 3, -3, Equal), (2, 3, -2, Greater)] {
        assert_eq!(
            qualified_replay(|| map.affine_order(
                contact,
                [&Real::from(x), &Real::from(y)],
                [&Real::zero(), &Real::zero()],
                &Real::from(offset),
                &CurveContext::APPROXIMATE_512
            )),
            expected
        );
    }
}

/// Importing both the selected point and its center into the recursive
/// field requires the branch proof even when the field is already cached.
#[test]
fn chord_frame_replays_branch_policy() {
    let point = qualified_vertical_contact();
    let (map, contact) = point.map_contact();
    assert!(
        qualified_replay(|| map.recursive_contact_frame(contact, &CurveContext::APPROXIMATE_512))
            .is_some()
    );
}

/// A denied sibling blocks reuse of the retained cross sign. An exact
/// construction under terminal permission can still supply a strict sign.
#[test]
fn chord_cross_refusal_and_retry() {
    let policy = CurveContext::APPROXIMATE_512;
    let point = cusp_contact::vertical_contact(2, &policy);
    let (map, contact) = point.map_contact();
    assert_eq!(map.data.policy, CurveContext::STRICT);
    let query = || {
        map.retained_tangent_cross_dot_linear_combination_sign(
            contact,
            &Real::one(),
            &Real::zero(),
            &policy,
        )
    };
    after_denial(|| {
        assert_eq!(
            query().unwrap(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        )
    });
    let result = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.strict_predicate_pass(query)
    });
    assert_eq!(result.certainty(), CurveCertainty::Certified);
    assert_eq!(decided_ok(result.into_unverified()), RealSign::Negative);
}

/// The point (0,2) is the radial double of the retained contact. Both
/// local and ordinary enclosures have to include that image.
#[test]
fn scaled_bounds_replay_branch_policy() {
    let q = qualified_vertical_contact()
        .radial_scaled(Real::from(2))
        .unwrap();
    let policy = CurveContext::APPROXIMATE_512;
    for depth in [0, 8] {
        for local in [false, true] {
            let bounds = qualified_replay(|| {
                Ok(if local {
                    q.conservative_local_bounds_refined(depth, &policy)
                } else {
                    q.conservative_bounds_refined(depth, &policy)
                })
            });
            assert!(bounds.contains_point(&pt!(0, 2)).unwrap());
        }
    }
}

/// Reuse the contact at twice the radius on its original ray. Its squared
/// residual against the unit circle is three, strictly positive.
#[test]
fn scaled_incidence_replays_branch_policy() {
    let point = qualified_vertical_contact();
    let q = point.radial_scaled(Real::from(2)).unwrap();
    let circle = &point.map_contact().0.data.semicircle;
    assert_eq!(
        qualified_replay(
            || q.concentric_circle_incidence_sign(circle, &CurveContext::APPROXIMATE_512)
        ),
        Some(RealSign::Positive)
    );
}

/// Relative to the upper cut on the positive y axis, (0,2) lies
/// farther along the chord. Reversing the axis reverses the order.
#[test]
fn scaled_axis_replays_branch_policy() {
    let point = qualified_vertical_contact();
    let q = point.radial_scaled(Real::from(2)).unwrap();
    let (map, contact) = point.map_contact();
    for (direction, branch, sign) in [
        (
            BezierAlgebraicChordAxisDirection2::PositiveY,
            contact.branch,
            RealSign::Negative,
        ),
        (
            BezierAlgebraicChordAxisDirection2::NegativeY,
            -contact.branch,
            RealSign::Positive,
        ),
    ] {
        assert_eq!(
            qualified_replay(|| q.concentric_axis_contact_minus_point_sign(
                &map.data.semicircle,
                direction,
                branch,
                &CurveContext::APPROXIMATE_512
            )),
            Some(sign)
        );
    }
}

/// Identical transforms and distinct descriptions of the same point
/// both reuse the retained contact. A further unit shift separates them.
#[test]
fn same_transform_replays_branch_policy() {
    let q = qualified_vertical_contact()
        .radial_scaled(Real::from(2))
        .unwrap();
    for (scale, y, equal) in [(2, 0, true), (1, 1, true), (1, 2, false)] {
        assert_eq!(
            qualified_replay(|| Ok(q.same_source_transform(
                &Real::from(scale),
                &Real::zero(),
                &Real::zero(),
                &Real::from(y),
                &CurveContext::APPROXIMATE_512
            ))),
            equal
        );
    }
}

/// Structural identity is a shortcut for equality after admitting both
/// inputs. Comparing an independently constructed exact copy also needs
/// the qualified input in either operand position.
#[test]
fn same_image_replays_branch_policy() {
    let q = qualified_vertical_contact()
        .radial_scaled(Real::from(2))
        .unwrap();
    let p = cusp_contact::vertical_contact(2, &CurveContext::STRICT)
        .radial_scaled(Real::from(2))
        .unwrap();
    for (first, second) in [(&q, &q), (&p, &q), (&q, &p)] {
        assert!(qualified_replay(|| Ok(
            first.same_point(second, &CurveContext::APPROXIMATE_512)
        )));
    }
}

/// Reuse the scaled point as a new chord endpoint. Its incidence must
/// retain the original selection even when storage identity proves it.
#[test]
fn shared_endpoint_replays_branch_policy() {
    let policy = CurveContext::APPROXIMATE_512;
    let q = qualified_vertical_contact()
        .radial_scaled(Real::from(2))
        .unwrap();
    let chord = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
            q.clone().into(),
            pt!(0, 3).into(),
            BezierAlgebraicChordAxisDirection2::PositiveY,
            &policy,
        )
        .unwrap()
    })
    .into_unverified();
    assert_eq!(
        qualified_replay(|| q.oriented_side_to_chord(&chord, &policy)),
        crate::classify::LineSide::On
    );
}

/// Order along a ray can cancel the center and source coordinate work.
/// Both scale factors still refer to the same qualified selection.
#[test]
fn radial_difference_replays_branch_policy() {
    let point = qualified_vertical_contact();
    let p = point.radial_scaled(Real::one()).unwrap();
    let q = point.radial_scaled(Real::from(2)).unwrap();
    let policy = CurveContext::APPROXIMATE_512;
    for (first, second, expected) in [
        (&p, &q, RealSign::Positive),
        (&q, &p, RealSign::Negative),
        (&q, &q, RealSign::Zero),
    ] {
        let query = || first.common_untranslated_radial_difference_sign(second, &policy);
        check_optional_contact(query, expected);
    }
}

/// Zero scale maps every source cut to the shared center. Both the
/// complementary angle and common-radius shortcuts rely on that frame.
#[test]
fn collapsed_radius_replays_branch_policy() {
    let q = qualified_vertical_contact()
        .radial_scaled(Real::zero())
        .unwrap();
    let policy = CurveContext::APPROXIMATE_512;
    for axis in [Axis2::X, Axis2::Y] {
        check_optional_contact(
            || q.common_radial_source_axis_order(&q, axis, &policy),
            Equal,
        );
        check_optional_contact(
            || q.complementary_mapped_axis_order(&q, axis, &policy),
            Equal,
        );
    }
}

/// Optional evidence may decline during a forced strict pass. A denied
/// scope must retain its reason on the fallible projection channel.
pub(super) fn check_optional_contact<T: std::fmt::Debug + PartialEq>(
    query: impl Fn() -> CurveResult<Option<T>>,
    expected: T,
) {
    for _ in 0..2 {
        let result = evaluate_under(PredicatePolicy::APPROXIMATE_512, &query);
        assert_eq!(result.certainty(), CurveCertainty::Approximate512Consumed);
        assert_eq!(result.into_unverified().unwrap().as_ref(), Some(&expected));
        after_denial(|| {
            assert!(matches!(
                query(),
                Err(CurveError::Blocked {
                    reason: UncertaintyReason::BudgetExhausted
                })
            ))
        });
        assert!(
            CurveContext::APPROXIMATE_512
                .strict_predicate_pass(&query)
                .unwrap()
                .is_none()
        );
    }
}

/// Bounds are optional at a particular depth. Exhausted work must not
/// turn into an ordinary failure to separate the value at every depth.
#[test]
fn refined_order_preserves_denial() {
    let q = cusp_contact::vertical_contact(2, &CurveContext::STRICT)
        .radial_scaled(Real::from(2))
        .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query =
            || q.refined_linear_order_to_real(&Real::zero(), &Real::one(), &Real::one(), &policy);
        after_denial(|| {
            assert_eq!(
                query(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            )
        });
        assert_eq!(query(), Classification::Decided(Greater));
    }
}

/// Comparing the derived point against exact coordinates consumes the
/// branch even when a single axis proves separation.
#[test]
fn derived_exact_equality_replays_branch_policy() {
    let q = qualified_vertical_contact()
        .radial_scaled(Real::from(2))
        .unwrap();
    for (point, equal) in [(pt!(0, 2), true), (pt!(1, 2), false), (pt!(0, 3), false)] {
        let other = CurvePoint2::from(point);
        assert_eq!(
            qualified_replay(|| Ok(q.same_point_evidence(&other, &CurveContext::APPROXIMATE_512))),
            equal
        );
    }
}

/// An explicitly incompatible request is a policy error. A strict
/// subpass of an approximate request was tested separately above.
#[test]
fn incompatible_derived_query_keeps_policy_error() {
    let p = qualified_vertical_contact();
    let q = p.radial_scaled(Real::from(2)).unwrap();
    let strict = &CurveContext::STRICT;
    let (map, contact) = p.map_contact();
    for answer in [
        map.contact_order_to_real(contact, &r!(1 / 2), strict),
        q.linear_order_to_real(&Real::one(), &Real::zero(), &Real::zero(), strict),
        q.axis_coordinate_order_to_real(Axis2::Y, &Real::from(2), strict),
    ] {
        assert!(
            matches!(answer, Err(CurveError::IncompatiblePredicatePolicy)),
            "{answer:?}"
        );
    }
    assert_eq!(
        q.same_point(&q, strict),
        Classification::Uncertain(UncertaintyReason::Unsupported)
    );
}

/// Either coordinate may encounter a representation limit while its
/// sibling loses a required resource. Preserve the resource blocker.
#[test]
fn compact_projection_preserves_resource_failure() {
    for reason in [
        UncertaintyReason::BudgetExhausted,
        UncertaintyReason::StorageUnavailable,
    ] {
        for (x, y) in [
            (reason, UncertaintyReason::Unsupported),
            (UncertaintyReason::Predicate, reason),
        ] {
            assert_eq!(
                compact_contact_coordinates(
                    Classification::Uncertain(x),
                    Classification::Uncertain(y)
                ),
                Classification::Uncertain(reason)
            );
        }
    }
}

/// On the same axis and circle, the branch order proves coincidence.
/// The qualified endpoint remains a dependency even on this shortcut.
#[test]
fn axis_clip_replays_branch_policy() {
    let point = qualified_vertical_contact();
    let endpoint = CurvePoint2(CurvePointData2::AlgebraicCuspChord(point.clone()));
    let (map, contact) = point.map_contact();
    let circle = &map.data.semicircle;
    let chord = &map.data.chord;
    let direction = map.axis_direction().unwrap();
    let policy = CurveContext::APPROXIMATE_512;
    let system =
        decided_ok(circle.axis_chord_system_for_support_point(chord.start(), direction, &policy));
    assert_eq!(
        qualified_replay(|| circle.axis_chord_contact_minus_point_sign_cached(
            chord,
            &system,
            chord.start(),
            &endpoint,
            &mut None,
            direction,
            contact.branch,
            &policy,
        )),
        RealSign::Zero
    );
}

/// Publishing a contact on both carriers uses the selected branch even
/// when neither endpoint needs to be evaluated.
#[test]
fn retain_chord_cut_replays_branch_policy() {
    let point = qualified_vertical_contact();
    let (map, contact) = point.map_contact();
    let cuts = qualified_replay(|| {
        map.data.semicircle.retain_chord_intersections(
            &map.data.chord,
            BezierAlgebraicCuspSemicircleChordIntersections2::Contacts {
                contacts: vec![contact.clone()],
                parameter_map: map.clone(),
            },
            &CurveContext::APPROXIMATE_512,
        )
    });
    assert_eq!(cuts.len(), 1);
    assert_eq!(cuts[0].tangent_cross_sign, RealSign::Negative);
}

/// The origin is the intersection of two strict supports, but its
/// construction has its own qualification. The upper unit cut is
/// above it. Reusing the perpendicular support must retain that fact
/// and the qualification on both cold and warm comparisons.
#[test]
fn axis_clip_replays_pair_policy() {
    use crate::classify::LineSide::{Left, Right};
    use std::cell::RefCell;
    let strict = CurveContext::STRICT;
    let policy = CurveContext::APPROXIMATE_512;
    let circle = synthetic_independent_unit_cusp_semicircle(&strict);
    let direction = BezierAlgebraicChordAxisDirection2::PositiveY;
    let vertical = BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
        pt!(0, -2).into(),
        pt!(0, 2).into(),
        direction,
        &strict,
    )
    .unwrap();
    let horizontal = BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
        pt!(-2, 0).into(),
        pt!(2, 0).into(),
        BezierAlgebraicChordAxisDirection2::PositiveX,
        &strict,
    )
    .unwrap();
    let endpoint = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        CurvePoint2::from(
            BezierAlgebraicChordPairPoint2::new(
                horizontal,
                vertical.clone(),
                [Left, Right],
                [Right, Left],
                RealSign::Positive,
                &policy,
            )
            .unwrap(),
        )
    })
    .into_unverified();
    let system = decided_ok(circle.axis_chord_system_for_support_point(
        vertical.start(),
        direction,
        &strict,
    ));
    let cached = RefCell::new(None);
    assert_eq!(
        qualified_replay(|| circle.axis_chord_contact_minus_point_sign_cached(
            &vertical,
            &system,
            vertical.start(),
            &endpoint,
            &mut cached.borrow_mut(),
            direction,
            1,
            &policy,
        )),
        RealSign::Positive
    );
    assert!(cached.into_inner().is_some());
}

/// The left half of the unit circle about (√2, 0) cuts the unit line
/// at x = √2 − 1. Its offset ancestor runs from x = 0 to x = 4.
/// Keep the finite line's parameter even when the ancestor could supply
/// the same contact in a different chart.
#[test]
fn finite_line_contact_keeps_its_own_recursive_parameter() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let centers =
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(pt!(0, 0), pt!(2, 0)).unwrap())
                .unwrap()
                .parallel_left(r!(0))
                .unwrap();
        let circle = decided_ok(
            BezierAlgebraicCuspSemicircle2::from_selected_parallel_normal(
                centers,
                BezierParameter2::Algebraic(crate::test_support::sqrt_half_parameter()).into(),
                r!(1),
                false,
                &policy,
            ),
        )
        .unwrap();
        let ancestor = decided_ok(BezierAlgebraicChord2::try_new(
            pt!(0, -1).into(),
            pt!(4, -1).into(),
            &policy,
        ))
        .parallel_left_retained(r!(1), &policy)
        .unwrap();
        let line = ancestor
            .chord_between_certified_ordered_support_points(
                pt!(0, 0).into(),
                pt!(1, 0).into(),
                &policy,
            )
            .unwrap();
        for (finite, polynomial) in [
            (line.clone(), [r!(-1), r!(2), r!(1)]),
            (line.reversed().unwrap(), [r!(2), r!(-4), r!(1)]),
        ] {
            let solve = || circle.chord_intersections_prefer_exact_line(&finite, true, &policy);
            after_denial(|| {
                assert!(matches!(
                    solve(),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ))
            });
            let contacts = decided_ok(solve());
            let [contact] = contacts.as_slice() else {
                panic!("one interior contact")
            };
            let scalar = contact
                .point
                .as_algebraic_cusp_chord()
                .and_then(|p| p.recursive_quadratic_line_parameter())
                .expect("the finite line must retain its recursive contact parameter");
            let parameter = CurveParameter2::from_recursive_projective(scalar);
            assert_eq!(
                decided_ok(parameter.polynomial_sign(&polynomial, &policy)),
                RealSign::Zero
            );
            assert_eq!(
                decided_ok(parameter.cmp_by_refinement(&r!(0).into(), &policy)),
                Greater
            );
            assert_eq!(
                decided_ok(parameter.cmp_by_refinement(&r!(1).into(), &policy)),
                Less
            );
        }
        let short = ancestor
            .chord_between_certified_ordered_support_points(
                pt!(0, 0).into(),
                Point2::new(r!(1 / 4), r!(0)).into(),
                &policy,
            )
            .unwrap();
        assert!(
            decided_ok(circle.chord_intersections_prefer_exact_line(&short, true, &policy))
                .is_empty()
        );
    }
}

/// The tangent y = 1 selects just (0,1) on the upper unit half. Each
/// coordinate owns a separate polynomial row. Refusing either copy
/// withholds both coordinates and leaves the selected contact available.
#[test]
fn circle_cut_oblique_coordinate_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let circle = synthetic_independent_unit_cusp_semicircle(&policy);
        let chord = decided_ok(BezierAlgebraicChord2::try_new(
            pt!(-1, 1).into(),
            pt!(1, 1).into(),
            &policy,
        ));
        let contacts = decided_ok(
            circle.retained_represented_oblique_chord_intersections_in_domain(
                &chord, true, None, &policy,
            ),
        );
        let [contact] = contacts.as_slice() else {
            panic!("expected one point of tangency")
        };
        let CurvePoint2(CurvePointData2::AlgebraicCuspChord(point)) = &contact.point else {
            panic!("expected a retained circle contact")
        };
        let (map, branch) = point.map_contact();
        let original = &map.represented_oblique_contact(branch).unwrap().point;
        let query = || point.represented_coordinates(&policy);
        for (index, root) in original.iter().enumerate() {
            let len = root.polynomial_coefficients.len();
            let skip = usize::from(index == 1 && original[0].polynomial_coefficients.len() == len);
            assert_eq!(
                crate::bezier_offset::refuse_matching_row::<Real, _>(len, skip, query),
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            );
            assert_eq!(&decided_ok(query()), original);
        }
        crate::test_support::assert_same_point(&contact.point, &pt!(0, 1).into(), &policy);
    }
}

/// Translate (0,1) twice through the endpoint adapter. Both the first
/// displacement and its accumulation need a new affine owner. Neither
/// refusal may consume the source selection or publish a shifted point.
#[test]
fn affine_owner_translation_retry() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let contact = cusp_contact::vertical_contact(2, &policy);
        let mut point = CurvePoint2::from(contact);
        for expected in [pt!(3, -1), pt!(6, -3)] {
            let query = || {
                BezierAlgebraicChord2::translated_endpoint(
                    &point,
                    &Real::from(3),
                    &Real::from(-2),
                    &policy,
                )
            };
            assert!(matches!(
                crate::storage::interrupt_owner::<BezierAlgebraicCuspChordDerivedPointData2, _>(
                    0, None, query,
                ),
                Err(CurveError::StorageUnavailable)
            ));
            point = decided_ok(query());
            crate::test_support::assert_same_point(&point, &expected.into(), &policy);
        }
    }
}

/// A signed scale of −2 carries the upper unit cut to (0,−2).
/// Cancelling at owner creation must discard the image, even after
/// allocation succeeded, and leave the original branch available.
#[test]
fn affine_owner_radial_retry() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let point = cusp_contact::vertical_contact(2, &policy);
        let query = || point.radial_scaled(Real::from(-2));
        assert!(matches!(
            crate::storage::interrupt_owner::<BezierAlgebraicCuspChordDerivedPointData2, _>(
                0, None, query,
            ),
            Err(CurveError::StorageUnavailable)
        ));
        let token = CancellationToken::new();
        let attempt = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            let result = crate::storage::interrupt_owner::<
                BezierAlgebraicCuspChordDerivedPointData2,
                _,
            >(0, Some(token.clone()), query);
            assert!(matches!(
                result,
                Err(CurveError::Blocked {
                    reason: UncertaintyReason::BudgetExhausted
                })
            ));
        });
        assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
        let image = query().unwrap();
        let BezierAlgebraicCuspDerivedPointSource2::Chord(source) = &image.data.source else {
            panic!("a scaled contact must keep its chord")
        };
        assert!(source.shares_storage(&point));
        crate::test_support::assert_same_point(&image.into(), &pt!(0, -2).into(), &policy);
    }
}

/// A rational quarter-circle overlap uses a selected parameter even at
/// its terminal point. An unavailable point owner cannot mean that the
/// contact lacks evidence. Retry keeps the same joint selection.
#[test]
fn affine_owner_selected_retry() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (_, quarter, overlap) = selected_fiber_rational_quarter_overlap(&policy);
        let contact = overlap.map.contact(
            overlap.other_end.clone(),
            BezierAlgebraicCuspSemicircleContactLocation2::Interior,
            RealSign::Zero,
        );
        let query = || contact.point_evidence();
        assert!(matches!(
            crate::storage::interrupt_owner::<BezierAlgebraicCuspChordDerivedPointData2, _>(
                0, None, query,
            ),
            Err(CurveError::StorageUnavailable)
        ));
        after_denial(|| {
            assert!(matches!(
                query(),
                Err(CurveError::Blocked {
                    reason: UncertaintyReason::BudgetExhausted
                })
            ))
        });
        let point = query().unwrap();
        let CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(image)) = &point else {
            panic!("a selected contact must retain its map")
        };
        let BezierAlgebraicCuspDerivedPointSource2::Mapped { parameter, .. } = &image.data.source
        else {
            panic!("a selected contact must keep its parameter")
        };
        assert!(Arc::ptr_eq(parameter, &contact.data));
        crate::test_support::assert_same_point(&point, &quarter.end().clone().into(), &policy);
    }
}
