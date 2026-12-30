//! Side decisions for displaced chords, including finite cuts and reversed normals.

use super::chord_builders::horizontal;
use super::chord_contact_replay::check_optional_contact;
use super::chord_pair_replay::qualified_horizontal;
use super::side_replay::signed_point;
use super::*;
use crate::classify::LineSide::{self, Left, On, Right};
use crate::test_support::{after_denial, decided_ok};
use crate::{PredicatePolicy, evaluate_under};

/// Move a directed source along its left normal without any Cartesian shift.
fn displaced(
    source: BezierAlgebraicChord2,
    distance: i32,
    policy: &CurveContext,
) -> (
    BezierAlgebraicChordParallelPoint2,
    BezierAlgebraicChordParallelPoint2,
) {
    BezierAlgebraicChordParallelPoint2::new_pair(
        source,
        Real::from(distance),
        Real::zero(),
        Real::zero(),
        policy,
    )
    .unwrap()
}

/// Translate the eastward segment y=1 to y=3. When requested, retain
/// the displacement and the resulting chord in a qualified observation.
fn east(qualified: bool) -> BezierAlgebraicChord2 {
    let policy = CurveContext::APPROXIMATE_512;
    evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        if qualified {
            policy.observe_approximate_512();
        }
        let (a, b) = displaced(horizontal(-3, 3), 2, &policy);
        BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
            a.into(),
            b.into(),
            BezierAlgebraicChordAxisDirection2::PositiveX,
            &policy,
        )
        .unwrap()
    })
    .into_unverified()
}

/// Check the recursive formula, structural dispatcher and prepared evaluator.
/// Reversal negates a nonzero side and preserves incidence.
fn check_side(
    point: &BezierAlgebraicChordParallelPoint2,
    support: &BezierAlgebraicChord2,
    forward: LineSide,
    backward: LineSide,
) {
    let image = CurvePoint2::from(point.clone());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (support, expected) in [(support, forward), (&support.reversed().unwrap(), backward)] {
            assert_eq!(
                decided_ok(point.normal_offset_oriented_side_to_chord(support, &policy)),
                Some(expected)
            );
            assert_eq!(
                support
                    .retained_procedural_point_side(&image, &policy)
                    .unwrap(),
                Some(expected)
            );
            let evaluator = decided_ok(BezierAlgebraicChordSupportPredicate2::try_new(
                support, &policy,
            ));
            assert_eq!(
                decided_ok(evaluator.oriented_side(&image, &policy)),
                expected
            );
        }
    }
}

/// The cut begins at x=1. The displacement changes only y, so the
/// resulting point lies right of the northward line x=0.
#[test]
fn cut_origin() {
    let policy = CurveContext::STRICT;
    let base = horizontal(-3, 3);
    let suffix = base
        .chord_between_certified_ordered_support_points(
            pt!(1, 1).into(),
            base.end().clone(),
            &policy,
        )
        .unwrap();
    let north = BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
        pt!(1, -4).into(),
        pt!(1, 4).into(),
        BezierAlgebraicChordAxisDirection2::PositiveY,
        &policy,
    )
    .unwrap();
    let (a, b) = displaced(north, 1, &policy);
    let support = BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
        a.into(),
        b.into(),
        BezierAlgebraicChordAxisDirection2::PositiveY,
        &policy,
    )
    .unwrap();
    for query in [
        displaced(suffix.clone(), 2, &policy).0,
        displaced(suffix.reversed().unwrap(), -2, &policy).1,
    ] {
        check_side(&query, &support, Right, Left);
    }
}

/// Westward distance −3 and eastward distance 3 both give y=4.
#[test]
fn reversed_query() {
    let base = horizontal(-3, 3);
    let (a, b) = displaced(base.reversed().unwrap(), -3, &CurveContext::STRICT);
    for point in [a, b] {
        check_side(&point, &east(false), Left, Right);
    }
}

/// A westward source with distance −2 carries y=3, traversed west.
/// The query at y=2 is on its left.
#[test]
fn reversed_source() {
    let policy = CurveContext::STRICT;
    let (a, b) = displaced(horizontal(-3, 3).reversed().unwrap(), -2, &policy);
    let support = BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
        a.into(),
        b.into(),
        BezierAlgebraicChordAxisDirection2::NegativeX,
        &policy,
    )
    .unwrap();
    let point = displaced(horizontal(0, 2), 1, &policy).0;
    check_side(&point, &support, Left, Right);
}

/// The negative homogeneous weight at the start cannot reverse the
/// direction of the eastward source or its normal.
#[test]
fn signed_direction() {
    for scale in [1, -1] {
        let source = decided_ok(BezierAlgebraicChord2::try_new(
            signed_point(scale, 1),
            pt!(3, 1).into(),
            &CurveContext::STRICT,
        ));
        let (a, b) = displaced(source, 3, &CurveContext::STRICT);
        for point in [b, a] {
            check_side(&point, &east(false), Left, Right);
        }
    }
}

/// A negative-weight anchor on the supporting chord is still at y=1.
/// Its translated support is y=3 in both homogeneous charts.
#[test]
fn signed_support() {
    for scale in [1, -1] {
        let policy = CurveContext::STRICT;
        let source = decided_ok(BezierAlgebraicChord2::try_new(
            signed_point(scale, 1),
            pt!(3, 1).into(),
            &policy,
        ));
        let (a, b) = displaced(source, 2, &policy);
        let support = BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
            a.into(),
            b.into(),
            BezierAlgebraicChordAxisDirection2::PositiveX,
            &policy,
        )
        .unwrap();
        let point = displaced(horizontal(0, 2), 3, &policy).0;
        check_side(&point, &support, Left, Right);
    }
}

/// At the shared endpoint even structural incidence uses the chord.
#[test]
fn tangent_endpoint() {
    let support = qualified_horizontal();
    assert_eq!(
        qualified_replay(|| Ok(
            support.certified_tangent_side(support.start(), &CurveContext::APPROXIMATE_512)
        )),
        On
    );
}

/// A refused axis shortcut must stop before a box can decide the sign.
#[test]
fn tangent_denial() {
    let support = horizontal(-3, 3);
    let query = || support.certified_tangent_side(&pt!(0, 2).into(), &CurveContext::STRICT);
    after_denial(|| {
        assert_eq!(
            query(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        )
    });
    assert_eq!(query(), Classification::Decided(Left));
}

/// The displaced endpoint is structurally on its qualified carrier.
#[test]
fn shared_displacement() {
    let support = east(true);
    check_optional_contact(
        || support.retained_procedural_point_side(support.start(), &CurveContext::APPROXIMATE_512),
        On,
    );
}

/// The local enclosure uses the displacement even at refinement zero.
#[test]
fn local_side() {
    let support = east(true);
    check_optional_contact(
        || {
            support.normal_offset_point_side_by_local_refinement(
                &pt!(0, 4).into(),
                &CurveContext::APPROXIMATE_512,
            )
        },
        Left,
    );
}

/// The radical formula consumes the same translation as the local proof.
#[test]
fn recursive_side() {
    let support = east(true);
    assert_eq!(
        qualified_replay(|| support
            .normal_offset_recursive_point_side(&pt!(0, 2).into(), &CurveContext::APPROXIMATE_512)),
        Some(Right)
    );
}

/// Recovering a structural frame still needs the translation receipt.
#[test]
fn structural_frame() {
    let support = east(true);
    check_optional_contact(
        || {
            chord_parallel_support_source(&support, &CurveContext::APPROXIMATE_512)
                .map(|s| s.map(|s| s.distance))
        },
        Real::from(2),
    );
}

/// The query point alone can carry the prior qualification.
#[test]
fn selected_query() {
    let support = east(false);
    let point = east(true);
    let CurvePoint2(CurvePointData2::AlgebraicChordParallel(point)) = point.start() else {
        unreachable!()
    };
    assert_eq!(
        qualified_replay(
            || point.normal_offset_oriented_side_to_chord(&support, &CurveContext::APPROXIMATE_512)
        ),
        Some(On)
    );
}

/// An exact query at y=4 still consumes the qualified support at y=3.
#[test]
fn selected_support() {
    let support = east(true);
    let point = displaced(horizontal(-2, 2), 3, &CurveContext::STRICT).1;
    assert_eq!(
        qualified_replay(
            || point.normal_offset_oriented_side_to_chord(&support, &CurveContext::APPROXIMATE_512)
        ),
        Some(Left)
    );
}

/// At y=3/5 the upper unit half meets its secant at x=±4/5.
/// The traversal changes tangent signs, never the selected contact.
fn secant(trim: bool, reverse: bool, finite: bool) {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let circle = synthetic_independent_unit_cusp_semicircle(&policy);
        let diameter = decided_ok(BezierAlgebraicChord2::try_new(
            pt!(-1, 0).into(),
            pt!(1, 0).into(),
            &policy,
        ));
        let source = if trim {
            diameter
                .chord_between_certified_ordered_support_points(
                    pt!(0, 0).into(),
                    diameter.end().clone(),
                    &policy,
                )
                .unwrap()
        } else {
            diameter
        };
        let chord = source.parallel_left_retained(r!(3 / 5), &policy).unwrap();
        let chord = if reverse {
            chord.reversed().unwrap()
        } else {
            chord
        };
        let contacts = decided_ok(
            circle.represented_parallel_support_chord_intersections_in_domain(
                &chord, finite, &policy,
            ),
        )
        .unwrap();
        assert_eq!(contacts.len(), if finite && trim { 1 } else { 2 });
        let mut signs = Vec::new();
        for contact in contacts {
            let positive = contact.tangent_cross_sign
                == if reverse {
                    RealSign::Positive
                } else {
                    RealSign::Negative
                };
            assert_ne!(contact.tangent_cross_sign, RealSign::Zero);
            assert!(!signs.contains(&positive));
            signs.push(positive);
            assert!(!finite || !trim || positive);
            let expected = if positive { r!(4 / 5) } else { -r!(4 / 5) };
            let coordinates = decided_ok(represented_point_evidence_coordinates(
                &contact.point,
                &policy,
            ));
            for (actual, value) in coordinates.iter().zip([expected.clone(), r!(3 / 5)]) {
                assert_eq!(
                    represented_order(
                        actual,
                        &AlgebraicRootRepresentation::from_exact_value(&value).unwrap()
                    ),
                    Classification::Decided(std::cmp::Ordering::Equal),
                    "expected {value:?}, got {actual:?}"
                );
            }
            let expected = Point2::new(expected, r!(3 / 5)).into();
            assert_eq!(
                contact.point.same_point(&expected, &policy),
                Classification::Decided(true)
            );
        }
    }
}

/// On the full forward diameter both rational secant points survive.
#[test]
fn forward_secant() {
    secant(false, false, true);
}

/// The reversed support must attach each inverse coordinate to its own branch.
#[test]
fn reversed_secant() {
    secant(false, true, true);
}

/// A displaced right-hand radius has only the positive abscissa.
#[test]
fn finite_secant() {
    secant(true, false, true);
    secant(true, true, true);
}

/// Extending the support of the radius restores the negative abscissa.
#[test]
fn complete_secant() {
    secant(true, false, false);
    secant(true, true, false);
}

/// A certified affine cut of the offset itself retains its own unit domain.
#[test]
fn interpolate_after_displacement() {
    let base = east(false);
    let cut = base
        .chord_between_certified_ordered_support_points(
            pt!(1, 3).into(),
            base.end().clone(),
            &CurveContext::STRICT,
        )
        .unwrap();
    check_interpolation(&cut);
}

/// Displacing the cut (1,1) to (3,1) leaves its finite length equal to two.
#[test]
fn interpolate_before_displacement() {
    let policy = CurveContext::STRICT;
    let base = horizontal(-3, 3);
    let cut = base
        .chord_between_certified_ordered_support_points(
            pt!(1, 1).into(),
            base.end().clone(),
            &policy,
        )
        .unwrap();
    check_interpolation(&cut.parallel_left_retained(Real::from(2), &policy).unwrap());
}

/// The quarter points of the segment from (1,3) to (3,3) are at x=3/2 and 5/2.
fn check_interpolation(chord: &BezierAlgebraicChord2) {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (line, expected) in [(chord, r!(3 / 2)), (&chord.reversed().unwrap(), r!(5 / 2))] {
            let coordinates = decided_ok(represented_chord_parameter_coordinates(
                line,
                &BezierParameter2::Exact(r!(1 / 4)),
                &policy,
            ));
            for (actual, value) in coordinates.iter().zip([expected, Real::from(3)]) {
                assert_eq!(
                    represented_order(
                        actual,
                        &AlgebraicRootRepresentation::from_exact_value(&value).unwrap()
                    ),
                    Classification::Decided(std::cmp::Ordering::Equal),
                    "expected {value:?}, got {actual:?}"
                );
            }
        }
    }
}

/// An ordinary segment still carries the policy used to select its limits.
#[test]
fn qualified_interpolation() {
    let line = qualified_horizontal();
    let coordinates = qualified_replay(|| {
        represented_chord_parameter_coordinates(
            &line,
            &BezierParameter2::Exact(r!(1 / 2)),
            &CurveContext::APPROXIMATE_512,
        )
    });
    for (coordinate, value) in coordinates.iter().zip([Real::zero(), Real::one()]) {
        assert_eq!(
            represented_order(
                coordinate,
                &AlgebraicRootRepresentation::from_exact_value(&value).unwrap()
            ),
            Classification::Decided(std::cmp::Ordering::Equal)
        );
    }
}

/// The traversal signs put the mapped point at the correct chord end
/// when both secant hits are also the endpoints of the reversed chord.
#[test]
fn reversed_endpoint_aliases() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let circle = synthetic_independent_unit_cusp_semicircle(&policy);
        let base = decided_ok(BezierAlgebraicChord2::try_new(
            Point2::new(-r!(4 / 5), Real::zero()).into(),
            Point2::new(r!(4 / 5), Real::zero()).into(),
            &policy,
        ));
        let line = base
            .parallel_left_retained(r!(3 / 5), &policy)
            .unwrap()
            .reversed()
            .unwrap();
        let contacts = decided_ok(
            circle.represented_parallel_support_chord_intersections_in_domain(&line, true, &policy),
        )
        .unwrap();
        assert_eq!(contacts.len(), 2);
        for contact in contacts {
            let BezierAlgebraicCuspSemicircleParameter2::Mapped(data) = contact.cusp_parameter
            else {
                panic!("the endpoints are interior to the arc")
            };
            let expected = if contact.tangent_cross_sign == RealSign::Positive {
                line.start()
            } else {
                line.end()
            };
            assert_eq!(&contact.point, expected);
            assert_eq!(data.retained_point_evidence(), Some(expected));
        }
    }
}

/// The ordinary circle dispatcher must enforce the same finite extent
/// after displacement, including when both operands reverse.
#[test]
fn dispatched_radius() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let circle = synthetic_independent_unit_cusp_semicircle(&policy);
        let base = decided_ok(BezierAlgebraicChord2::try_new(
            pt!(-1, 0).into(),
            pt!(1, 0).into(),
            &policy,
        ));
        let chord = base
            .chord_between_certified_ordered_support_points(
                pt!(0, 0).into(),
                base.end().clone(),
                &policy,
            )
            .unwrap()
            .parallel_left_retained(r!(3 / 5), &policy)
            .unwrap();
        let expected = Point2::new(r!(4 / 5), r!(3 / 5)).into();
        for (arc, support, sign) in [
            (&circle, &chord, RealSign::Negative),
            (&circle, &chord.reversed().unwrap(), RealSign::Positive),
            (
                &circle.reversed().unwrap(),
                &chord.reversed().unwrap(),
                RealSign::Negative,
            ),
        ] {
            let contacts = decided_ok(arc.chord_intersections(support, &policy));
            assert_eq!(contacts.len(), 1);
            assert_eq!(contacts[0].tangent_cross_sign, sign);
            assert_eq!(
                contacts[0].point.same_point(&expected, &policy),
                Classification::Decided(true)
            );
        }
    }
}

/// The source speed is six even when its selection was qualified.
#[test]
fn finite_speed() {
    let chord = qualified_horizontal();
    let (_, speed) = qualified_replay(|| {
        represented_chord_direction_speed(&chord, &CurveContext::APPROXIMATE_512)
    });
    assert_eq!(
        represented_order(
            &speed,
            &AlgebraicRootRepresentation::from_exact_value(&Real::from(6)).unwrap()
        ),
        Classification::Decided(std::cmp::Ordering::Equal)
    );
}

/// The restricted chord has length two but follows a length-six support.
#[test]
fn support_speed() {
    let base = horizontal(-3, 3);
    let policy = CurveContext::APPROXIMATE_512;
    let cut = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        base.chord_between_certified_ordered_support_points(
            pt!(1, 1).into(),
            base.end().clone(),
            &policy,
        )
        .unwrap()
    })
    .into_unverified();
    let ([dx, _], speed) = qualified_replay(|| {
        represented_chord_support_direction_speed(&cut.reversed().unwrap(), &policy)
    });
    for (component, value) in [(dx, -6), (speed, 6)] {
        assert_eq!(
            represented_order(
                &component,
                &AlgebraicRootRepresentation::from_exact_value(&Real::from(value)).unwrap()
            ),
            Classification::Decided(std::cmp::Ordering::Equal)
        );
    }
}

/// Providing a known speed cannot discharge the chord's qualification.
#[test]
fn known_speed() {
    let chord = qualified_horizontal();
    let speed = AlgebraicRootRepresentation::from_exact_value(&Real::from(6)).unwrap();
    let tensor = qualified_replay(|| {
        represented_chord_direction_tensor(
            &chord,
            &[],
            Some(speed.clone()),
            &CurveContext::APPROXIMATE_512,
        )
    });
    assert_eq!(
        represented_order(&tensor.speed, &speed),
        Classification::Decided(std::cmp::Ordering::Equal)
    );
}

/// A cached eastward direction gives the northward unit normal.
#[test]
fn unit_direction() {
    let chord = qualified_horizontal();
    let [x, y] = qualified_replay(|| {
        represented_chord_unit_direction(
            &chord,
            BezierAlgebraicChordUnitDisplacement2::LeftNormal,
            &CurveContext::APPROXIMATE_512,
        )
    });
    for (component, value) in [(x, 0), (y, 1)] {
        assert_eq!(
            represented_order(
                &component,
                &AlgebraicRootRepresentation::from_exact_value(&Real::from(value)).unwrap()
            ),
            Classification::Decided(std::cmp::Ordering::Equal)
        );
    }
}

/// The midpoint and the exterior point use the same qualified segment.
#[test]
fn finite_incidence() {
    let chord = qualified_horizontal();
    for (point, inside) in [(pt!(0, 1), true), (pt!(5, 1), false)] {
        let point = point.into();
        assert_eq!(
            qualified_replay(|| chord.contains_point(&point, &CurveContext::APPROXIMATE_512)),
            inside
        );
    }
}

/// Clipping a support hit to a closed segment consumes its limits.
#[test]
fn finite_parameter() {
    let chord = qualified_horizontal();
    let result = qualified_replay(|| {
        chord.parameter_at_certified_point(pt!(0, 1).into(), &CurveContext::APPROXIMATE_512)
    });
    assert_eq!(result.unwrap().point(), &pt!(0, 1).into());
}

/// Local clipping can accept an identical endpoint before building any box.
#[test]
fn local_parameter() {
    let chord = qualified_horizontal();
    let result = qualified_replay(|| {
        chord.parameter_at_certified_support_point_by_local_evidence(
            chord.end().clone(),
            &CurveContext::APPROXIMATE_512,
        )
    });
    assert_eq!(result.unwrap().endpoint_of(&chord), Some(true));
}

/// A support parameter outside the segment is valid, but still belongs
/// to this qualified traversal.
#[test]
fn exterior_parameter() {
    let chord = qualified_horizontal();
    let policy = CurveContext::APPROXIMATE_512;
    let query = || chord.parameter_at_certified_support_point(pt!(5, 1).into(), &policy);
    let result = super::chord_builders::required_replay(query);
    assert_eq!(result.point(), &CurvePoint2::from(pt!(5, 1)));
}

/// The northward ray through x=0 crosses the eastward segment downwards
/// in ray coordinates. Reversing the segment changes the winding sign.
#[test]
fn ray_crossing() {
    let chord = qualified_horizontal();
    for (support, expected) in [(&chord, -1), (&chord.reversed().unwrap(), 1)] {
        assert_eq!(
            qualified_replay(|| support.forward_ray_winding_delta(
                &pt!(0, 0),
                &Real::zero(),
                &Real::one(),
                &CurveContext::APPROXIMATE_512
            )),
            expected
        );
    }
}

/// The left normal of a westward line points south. Equal positive
/// distances on opposite traversals put these offsets four units apart.
#[test]
fn opposite_normals() {
    let support = east(false);
    let point = displaced(
        horizontal(-3, 3).reversed().unwrap(),
        2,
        &CurveContext::STRICT,
    )
    .0;
    assert!(!support.retains_normal_offset_point_incidence(&point.clone().into()));
    check_side(&point, &support, Right, Left);
}

/// Negating both the base direction and displacement preserves the line.
#[test]
fn equivalent_normals() {
    let support = east(false);
    let point = displaced(
        horizontal(-3, 3).reversed().unwrap(),
        -2,
        &CurveContext::STRICT,
    )
    .1;
    assert!(support.retains_normal_offset_point_incidence(&point.clone().into()));
    check_side(&point, &support, On, On);
}

/// Changing the length of the reference chord must not rescale the
/// unit diameter. At (0,1) the projection on the chosen normal is ±1.
#[test]
fn trimmed_anchor() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let circle = dense_chord_normal_unit_semicircle(&policy);
        let frame = circle.data.frame.chord_normal().unwrap();
        let short = frame
            .anchor
            .chord_between_certified_ordered_support_points(
                pt!(0, -1).into(),
                frame.anchor.end().clone(),
                &policy,
            )
            .unwrap();
        let target = decided_ok(BezierAlgebraicChord2::try_new(
            pt!(0, 1).into(),
            pt!(1, 1).into(),
            &policy,
        ));
        for (anchor, projection) in [
            (frame.anchor.clone(), 1),
            (short.clone(), 1),
            (short.reversed().unwrap(), -1),
        ] {
            let circle = decided_ok(
                BezierAlgebraicCuspSemicircle2::from_retained_center_and_chord_normal(
                    frame.center.clone(),
                    anchor,
                    Real::one(),
                    true,
                    &policy,
                ),
            )
            .unwrap();
            let system =
                decided_ok(circle.chord_normal_projective_chord_system(&target, &policy)).unwrap();
            let sign = decided_ok(system.map.diameter_parameter_sign(
                &BezierParameter2::Exact(Real::zero()),
                &Real::one(),
                &Real::from(projection),
                &policy,
            ));
            assert_eq!(sign, RealSign::Zero);
        }
    }
}

/// The angular system is selected by its anchor even when all
/// coordinates of the radius and target line are rational.
#[test]
fn angular_frame() {
    let anchor = qualified_horizontal();
    let center =
        [0, 0].map(|x| AlgebraicRootRepresentation::from_exact_value(&Real::from(x)).unwrap());
    let start =
        [0, 1].map(|x| AlgebraicRootRepresentation::from_exact_value(&Real::from(x)).unwrap());
    let system = qualified_replay(|| {
        represented_chord_normal_line_angular_system(
            &anchor,
            &start,
            &center,
            &center,
            &Real::one(),
            &Real::one(),
            &CurveContext::APPROXIMATE_512,
        )
    });
    for (branch, location) in [
        (-1, BezierAlgebraicCuspSemicircleContactLocation2::Start),
        (1, BezierAlgebraicCuspSemicircleContactLocation2::End),
    ] {
        let (actual, _) = decided_ok(system.contact_location_parameter(branch)).unwrap();
        assert_eq!(actual, location);
    }
}

/// A Cartesian midpoint inherits the traversal's qualification, even
/// though evaluating the affine average needs no new decision.
#[test]
fn qualified_midpoint() {
    let chord = qualified_horizontal();
    let point = qualified_replay(|| chord.representative_point(&CurveContext::APPROXIMATE_512));
    assert_eq!(point, pt!(0, 1).into());
}

/// A separated pair of exact boxes still cannot supply a fresh witness
/// after a work refusal. The opposite axis order has the same midpoint.
#[test]
fn interior_coordinate_denial() {
    for chord in [horizontal(-3, 3), horizontal(-3, 3).reversed().unwrap()] {
        let query = || {
            algebraic_chord_strict_coordinate_between(
                chord.start(),
                chord.end(),
                chord.data.parameter_axis,
                &CurveContext::STRICT,
            )
            .unwrap()
        };
        after_denial(|| {
            assert_eq!(
                query(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(query(), Classification::Decided(Real::zero()));
    }
}

/// Pulling y back from a displaced chord endpoint to its original
/// horizontal source must retain the displacement's qualification.
#[test]
fn qualified_projection_source() {
    let chord = east(true);
    let origin = pt!(0, 0).into();
    assert_eq!(
        qualified_replay(|| common_point_linear_order(
            chord.start(),
            &origin,
            &Real::zero(),
            &Real::one(),
            &CurveContext::APPROXIMATE_512,
        )),
        std::cmp::Ordering::Greater
    );
}

/// Subtraction at one qualified displaced endpoint cancels exactly,
/// but the guard and its selected support still determine admissibility.
#[test]
fn identical_projection_replays_displacement() {
    let chord = east(true);
    let a = chord.start();
    assert_eq!(
        qualified_replay(|| common_point_linear_order(
            a,
            a,
            &Real::zero(),
            &Real::one(),
            &CurveContext::APPROXIMATE_512,
        )),
        std::cmp::Ordering::Equal
    );
}
