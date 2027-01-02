//! Selected normal contacts must keep their construction dependencies
//! through changes of coordinates, inverse lookup and displacement.

use super::*;
use crate::test_support::{after_denial, decided_ok};
use crate::{CurveCertainty, PredicatePolicy, evaluate_under};
use std::cmp::Ordering::{Equal, Greater, Less};

/// The chord through C=(1,2) has direction (1,1). Its unit left normal
/// is (-t,t) with t the positive root of 2t²=1. Retain the interior cut
/// P=C+(-t,t) in that same field on the upper unit half.
pub(super) fn normal_cut(
    qualified: bool,
) -> (
    Arc<BezierAlgebraicCuspSemicircleMappedParameterData2>,
    BezierAlgebraicChord2,
    RationalBezierAlgebraicPointImage2,
) {
    let strict = CurveContext::STRICT;
    let policy = CurveContext::APPROXIMATE_512;
    let BezierParameter2::Algebraic(root) =
        algebraic_parameter(vec![Real::from(-1), Real::zero(), Real::from(2)])
    else {
        panic!("expected the selected quadratic root")
    };
    let image = |x, y| {
        RationalBezierAlgebraicPointImage2::from_retained_expression(
            root.clone(),
            parameter_representation(&root, &strict).unwrap(),
            x,
            y,
            vec![Real::one()],
            "normal cut",
        )
        .unwrap()
    };
    let center = CurvePoint2::from(image(vec![Real::one()], vec![Real::from(2)]));
    let point = image(
        vec![Real::one(), Real::from(-1)],
        vec![Real::from(2), Real::one()],
    );
    let circle = decided_ok(
        BezierAlgebraicCuspSemicircle2::from_retained_axis_aligned_center(
            &center,
            (1, 0),
            Real::one(),
            false,
            &strict,
        ),
    )
    .unwrap();
    let chord = decided_ok(BezierAlgebraicChord2::try_new(
        center,
        pt!(2, 3).into(),
        &strict,
    ));
    let outcome = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        if qualified {
            policy.observe_approximate_512();
        }
        decided_ok(circle.certified_chord_normal_contact_parameter(
            BezierSelectedChordNormalAnchor2::Represented((Real::zero(), Real::from(-1))),
            chord.clone(),
            point.clone().into(),
            Real::one(),
            true,
            &policy,
        ))
    });
    assert_eq!(
        outcome.certainty(),
        if qualified {
            CurveCertainty::Approximate512Consumed
        } else {
            CurveCertainty::Certified
        }
    );
    let parameter = outcome.into_unverified();
    assert_eq!(
        parameter.evidence_policy(),
        Some(if qualified { policy } else { strict })
    );
    let BezierAlgebraicCuspSemicircleParameter2::Mapped(data) = parameter else {
        panic!("the normal cut is internal to the selected half")
    };
    (data, chord, point)
}

/// The retained abscissa 1-t still depends on the selected circle
/// contact when read without reconstructing a point.
#[test]
fn retained_field_replays_cut() {
    let (data, _, point) = normal_cut(true);
    chord_contact_replay::check_optional_contact(
        || data.retained_one_field_point_image(&CurveContext::APPROXIMATE_512),
        point,
    );
}

/// C + 2(P-C) + J(P-C) + (3,-1) = (4-3t,1+t). Keep the original
/// root and compare exact power coefficients, including the weight.
#[test]
fn derived_field_replays_cut() {
    let (data, _, point) = normal_cut(true);
    let root = point.retained_parameter().unwrap().clone();
    let derived = BezierAlgebraicCuspChordDerivedPoint2::rotated_from_mapped_source(
        data,
        point.into(),
        Real::from(2),
        Real::one(),
    )
    .unwrap()
    .translated(&Real::from(3), &Real::from(-1))
    .unwrap();
    chord_contact_replay::check_optional_contact(
        || {
            Ok(derived
                .exact_one_field_point_image(&CurveContext::APPROXIMATE_512)?
                .map(|image| {
                    let (x, y, w) = image.retained_coordinate_polynomials().unwrap().unwrap();
                    (
                        image.retained_parameter().unwrap().clone(),
                        x.to_vec(),
                        y.to_vec(),
                        w.to_vec(),
                    )
                }))
        },
        (
            root,
            vec![Real::from(4), Real::from(-3)],
            vec![Real::one(), Real::one()],
            vec![Real::one()],
        ),
    );
}

/// A radial probe joins C to P. Both the point and the chord depend
/// on the original selection even though the endpoints are distinct.
#[test]
fn probe_replays_cut() {
    let (data, chord, point) = normal_cut(true);
    let (probe, retained) =
        qualified_replay(|| data.retained_point_probe_chord(&CurveContext::APPROXIMATE_512))
            .unwrap();
    assert_eq!(probe.start(), chord.start());
    assert_eq!(probe.end(), &retained);
    assert_eq!(retained, CurvePoint2::from(point));
    assert_eq!(probe.policy(), CurveContext::APPROXIMATE_512);
}

/// The target (1-u,2+u) reaches the normal cut at u=t. Inverting
/// the selected point must replay its dependency before returning t.
#[test]
fn rational_inverse_replays_cut() {
    let (data, _, point) = normal_cut(true);
    let target =
        RationalBezier2::try_new(vec![pt!(1, 2), pt!(0, 3)], vec![Real::one(), Real::one()])
            .unwrap();
    let cuts = qualified_replay(|| {
        data.retained_point_parameter_candidates_on_rational_target(
            &target,
            &CurveParameterRange2::unit(),
            &CurveContext::APPROXIMATE_512,
        )
    })
    .unwrap();
    assert_eq!(cuts.len(), 1);
    let root = CurveParameter2::from(BezierParameter2::Algebraic(
        point.retained_parameter().unwrap().clone(),
    ));
    // The comparison itself consumes the selected inverse. Keep that
    // observation separate from later constructions on the same thread.
    assert!(decided_ok(crate::test_support::qualified_observation(
        || cuts[0].same_value(&root, &CurveContext::APPROXIMATE_512)
    )));
}

/// Compare C+2N to the chord displaced by d along the same left normal.
/// Either construction can be the only qualified operand. Reversing
/// the support and negating d keeps its physical endpoint.
fn normal_images(
    qualified_cut: bool,
    distance: Real,
    reversed: bool,
) -> (
    BezierAlgebraicCuspChordDerivedPoint2,
    BezierAlgebraicChordParallelPoint2,
) {
    let (data, chord, point) = normal_cut(qualified_cut);
    let derived = BezierAlgebraicCuspChordDerivedPoint2::from_mapped_source(
        data,
        Some(point.into()),
        Real::from(2),
    )
    .unwrap();
    let parallel = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        if !qualified_cut {
            CurveContext::APPROXIMATE_512.observe_approximate_512();
        }
        let (chord, distance) = if reversed {
            (chord.reversed().unwrap(), -distance)
        } else {
            (chord, distance)
        };
        let (start, end) = BezierAlgebraicChordParallelPoint2::new_pair(
            chord,
            distance,
            Real::zero(),
            Real::zero(),
            &CurveContext::APPROXIMATE_512,
        )
        .unwrap();
        if reversed { end } else { start }
    })
    .into_unverified();
    (derived, parallel)
}

/// The distance identity is a geometric proof even on a storage hit.
#[test]
fn normal_equality_replays_both_operands() {
    let policy = CurveContext::APPROXIMATE_512;
    for qualified_cut in [true, false] {
        for reversed in [false, true] {
            for (d, expected) in [
                (Real::from(2), true),
                (Real::from(2) + r!(1 / 1_000_000_000_000_i64), false),
            ] {
                let (derived, parallel) = normal_images(qualified_cut, d, reversed);
                assert_eq!(
                    qualified_replay(|| Ok(derived
                        .same_selected_chord_normal_parallel_point(&parallel, &policy)
                        .unwrap())),
                    expected
                );
            }
        }
    }
}

/// Increasing the normal distance decreases x and increases y.
#[test]
fn normal_order_replays_both_operands() {
    let policy = CurveContext::APPROXIMATE_512;
    for qualified_cut in [true, false] {
        for reversed in [false, true] {
            for (d, x, y) in [(1, Less, Greater), (2, Equal, Equal), (3, Greater, Less)] {
                let (derived, parallel) = normal_images(qualified_cut, Real::from(d), reversed);
                for (axis, expected) in [(Axis2::X, x), (Axis2::Y, y)] {
                    assert_eq!(
                        qualified_replay(|| derived
                            .selected_chord_normal_parallel_axis_order(&parallel, axis, &policy)
                            .unwrap()),
                        expected
                    );
                }
            }
        }
    }
}

/// The outer equality dispatch also uses the parallel's selection.
#[test]
fn normal_point_evidence_replays_displacement() {
    let (derived, parallel) = normal_images(false, Real::from(2), false);
    let point = CurvePoint2::from(parallel);
    assert!(qualified_replay(|| Ok(
        derived.same_point_evidence(&point, &CurveContext::APPROXIMATE_512)
    )));
}

/// A strict cut's affine image stays certified under either policy.
/// Denied work must stop the conversion before any output is published.
#[test]
fn certified_conversion_refuses_denied_work() {
    let (data, _, point) = normal_cut(false);
    let derived = BezierAlgebraicCuspChordDerivedPoint2::from_mapped_source(
        data,
        Some(point.into()),
        Real::from(2),
    )
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        after_denial(|| {
            assert!(matches!(
                derived.exact_one_field_point_image(&policy),
                Err(CurveError::Blocked {
                    reason: UncertaintyReason::BudgetExhausted
                })
            ))
        });
        let result = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
            derived.exact_one_field_point_image(&policy)
        });
        assert_eq!(result.certainty(), CurveCertainty::Certified);
        assert!(result.into_unverified().unwrap().is_some());
    }
}

/// An independently authored backward chord has no reversal flag
/// relative to its own root support. Its left normal is still -N.
#[test]
fn independent_reverse_keeps_signed_distance() {
    let (data, chord, point) = normal_cut(false);
    let derived = BezierAlgebraicCuspChordDerivedPoint2::from_mapped_source(
        data,
        Some(point.into()),
        Real::from(2),
    )
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let backward = decided_ok(BezierAlgebraicChord2::try_new(
            chord.end().clone(),
            chord.start().clone(),
            &policy,
        ));
        assert_eq!(backward.shared_tangent_orientation(&chord), Some(true));
        for (d, expected) in [(-2, true), (2, false)] {
            let (_, end) = BezierAlgebraicChordParallelPoint2::new_pair(
                backward.clone(),
                Real::from(d),
                Real::zero(),
                Real::zero(),
                &policy,
            )
            .unwrap();
            assert_eq!(
                derived.same_point_evidence(&end.into(), &policy),
                Classification::Decided(expected)
            );
        }
    }
}

/// Compare both axes after rebuilding the reverse independently.
/// Displacement -3 on the reverse gives C+3N. Displacement +2
/// gives C-2N, strictly on the other side of the center.
#[test]
fn independent_reverse_keeps_coordinate_order() {
    let (data, chord, point) = normal_cut(false);
    let derived = BezierAlgebraicCuspChordDerivedPoint2::from_mapped_source(
        data,
        Some(point.into()),
        Real::from(2),
    )
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let backward = decided_ok(BezierAlgebraicChord2::try_new(
            chord.end().clone(),
            chord.start().clone(),
            &policy,
        ));
        for (d, x, y) in [(-3, Greater, Less), (-2, Equal, Equal), (2, Less, Greater)] {
            let (_, end) = BezierAlgebraicChordParallelPoint2::new_pair(
                backward.clone(),
                Real::from(d),
                Real::zero(),
                Real::zero(),
                &policy,
            )
            .unwrap();
            for (axis, expected) in [(Axis2::X, x), (Axis2::Y, y)] {
                assert_eq!(
                    decided_ok(
                        derived
                            .selected_chord_normal_parallel_axis_order(&end, axis, &policy)
                            .unwrap()
                    ),
                    expected
                );
            }
        }
    }
}

/// An identity radial map can expose its original point only while
/// the selected contact remains admissible.
#[test]
fn identity_replays_cut() {
    let (data, _, point) = normal_cut(true);
    let derived = BezierAlgebraicCuspChordDerivedPoint2::from_mapped_source(
        data,
        Some(point.clone().into()),
        Real::one(),
    )
    .unwrap();
    chord_contact_replay::check_optional_contact(
        || derived.identity_source_point(&CurveContext::APPROXIMATE_512),
        CurvePoint2::from(point),
    );
}

/// A displacement from the center by one unit lies on the circle.
/// Using its squared length alone still depends on that displacement.
#[test]
fn concentric_radius_replays_displacement() {
    let (data, chord, _) = normal_cut(false);
    let policy = CurveContext::APPROXIMATE_512;
    let center = chord.start().clone();
    let displacement = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        BezierAlgebraicChordParallelPoint2::normal_displaced_point(
            chord,
            center,
            Real::one(),
            &policy,
        )
        .unwrap()
    })
    .into_unverified();
    assert_eq!(
        qualified_replay(|| Ok(displacement
            .concentric_circle_incidence_sign(data.semicircle_carrier(), &policy, &policy)?
            .unwrap())),
        RealSign::Zero
    );
}

/// The displaced contact (4-3t,1+t) satisfies x+3y=7 even when the
/// projection erases the selected root. The cut still qualifies the result.
#[test]
fn derived_projection_replays_cut() {
    let (data, _, point) = normal_cut(true);
    let derived = BezierAlgebraicCuspChordDerivedPoint2::rotated_from_mapped_source(
        data,
        point.into(),
        Real::from(2),
        Real::one(),
    )
    .unwrap()
    .translated(&Real::from(3), &Real::from(-1))
    .unwrap();
    let image = CurvePoint2::from(derived);
    let reference = pt!(7, 0).into();
    assert_eq!(
        qualified_replay(|| common_point_linear_order(
            &image,
            &reference,
            &Real::one(),
            &Real::from(3),
            &CurveContext::APPROXIMATE_512,
        )),
        Equal
    );
}

/// The strict contact displaced to C+2N has x < 1 and y > 2.
/// A refused point on either comparison line cannot decide the order.
#[test]
fn affine_level_storage() {
    let (data, _, point) = normal_cut(false);
    let source = CurvePoint2::from(
        BezierAlgebraicCuspChordDerivedPoint2::from_mapped_source(
            data,
            Some(point.into()),
            Real::from(2),
        )
        .unwrap(),
    );
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (a, b, c, order) in [(1, 0, 1, Less), (0, 1, 2, Greater)] {
            let compare = || {
                point_affine_form_order_to_real(
                    &source,
                    &Real::from(a),
                    &Real::from(b),
                    &Real::from(c),
                    &policy,
                )
            };
            assert_eq!(
                Point2::refuse_storage(0, compare).unwrap_err(),
                CurveError::StorageUnavailable
            );
            assert_eq!(decided_ok(compare()), order);
        }
    }
}

/// A constant form still needs storage for its represented image (7,0).
#[test]
fn affine_constant_storage() {
    let source = CurvePoint2::from(pt!(1, 2));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || {
            point_affine_form_image(
                &source,
                &[Real::zero(), Real::zero(), Real::from(7)],
                &policy,
            )
        };
        assert_eq!(
            Point2::refuse_storage(0, query).unwrap_err(),
            CurveError::StorageUnavailable
        );
        assert_eq!(decided_ok(query()), CurvePoint2::from(pt!(7, 0)));
    }
}

/// Scaling by two and translating by (3,-1) puts the support center
/// at (4,1). The point (9,0) cannot lie on that radius-two circle.
/// Both Cartesian owners must succeed before a residual can reject it.
#[test]
fn derived_circle_center_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (data, _, point) = normal_cut(false);
        let derived = BezierAlgebraicCuspChordDerivedPoint2::from_mapped_source(
            data,
            Some(point.into()),
            r!(2),
        )
        .unwrap()
        .translated(&r!(3), &r!(-1))
        .unwrap();
        let line = RationalBezier2::try_new(vec![pt!(8, 0), pt!(10, 0)], vec![r!(1); 2]).unwrap();
        let other = BezierAnalyticParallelPoint2::new(
            line.parallel_left(r!(0)).unwrap(),
            BezierParameter2::Exact(r!(1 / 2)),
            &policy,
        )
        .into();
        let query = || derived.same_point_evidence(&other, &policy);
        for skip in 0..2 {
            assert_eq!(
                Point2::refuse_storage(skip, query),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(query(), Classification::Decided(false));
            assert_eq!(
                derived.exact_supporting_circle(&policy).unwrap(),
                Some((pt!(4, 1), r!(4)))
            );
        }
    }
}

/// The selected root t lies in [1/2,3/4], so (4−2t,1+2t) lies in
/// [5/2,3] × [2,5/2]. Require storage for the source enclosure,
/// center and both output corners even in the local pass.
#[test]
fn derived_box_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (data, _, point) = normal_cut(false);
        let derived = BezierAlgebraicCuspChordDerivedPoint2::from_mapped_source(
            data,
            Some(point.into()),
            r!(2),
        )
        .unwrap()
        .translated(&r!(3), &r!(-1))
        .unwrap();
        for local in [false, true] {
            let query = || derived.affine_bounds_refined_impl(0, &policy, local);
            for skip in 0..5 {
                assert_eq!(
                    Point2::refuse_storage(skip, query),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                );
                assert_eq!(
                    query(),
                    Classification::Decided(Aabb2::new_unchecked(
                        pt!(r!(5 / 2), 2),
                        pt!(3, r!(5 / 2))
                    ))
                );
            }
        }
    }
}
