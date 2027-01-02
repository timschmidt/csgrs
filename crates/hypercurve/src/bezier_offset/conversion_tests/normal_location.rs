//! Resource refusal and evidence reuse at circle contacts and mapped visits.

use super::pair_radial_replay::retry;
use super::*;
use crate::test_support::{after_denial, decided_ok, sqrt_half_parameter};
use BezierAlgebraicCuspSemicircleContactLocation2::{End, Interior, Start};

/// At zero the parabola (t,t²) has upward left normal. Its unit parallel
/// gives the center (0,1). A quarter-unit displacement reaches either pole
/// of the diameter parallel to that normal. Certify the construction
/// in its own observation even on a thread that has replayed a
/// qualified cut.
fn normal_pair(policy: &CurveContext) -> (BezierAlgebraicCuspSemicircle2, BezierParallel2) {
    crate::test_support::certified(crate::policy::resolve_certified_value(policy, |policy| {
        let source = QuadraticBezier2::new(pt!(0, 0), Point2::new(r!(1 / 2), r!(0)), pt!(1, 1))
            .parallel_left(r!(1))
            .unwrap();
        let center = BezierAnalyticParallelPoint2::new(
            source.clone(),
            BezierParameter2::Exact(r!(0)),
            policy,
        );
        let anchor = BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
            pt!(0, 0).into(),
            pt!(1, 0).into(),
            BezierAlgebraicChordAxisDirection2::PositiveX,
            policy,
        )
        .unwrap();
        let circle = decided_ok(
            BezierAlgebraicCuspSemicircle2::from_retained_center_and_chord_normal(
                center.into(),
                anchor,
                r!(1 / 4),
                false,
                policy,
            ),
        )
        .unwrap();
        (circle, source)
    }))
}

/// A prior terminal on the same thread belongs to the surrounding
/// operation. The independent normal construction must still supply
/// strict evidence, and the enclosing receipt must remain qualified.
#[test]
fn normal_after_qualified_replay() {
    let policy = CurveContext::APPROXIMATE_512;
    qualified_observation(|| {
        policy.observe_approximate_512();
        let (circle, source) = normal_pair(&policy);
        let target = source.with_distance(r!(5 / 4)).unwrap();
        assert_eq!(
            decided_ok(circle.retained_parallel_normal_contact(
                &target,
                &BezierParameter2::Exact(r!(0)),
                &policy,
            )),
            Some((r!(0).into(), r!(1 / 4)))
        );
    });
}

/// A native normal witness keeps the exact source parameter and signed displacement.
#[test]
fn normal_witness() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (circle, source) = normal_pair(&policy);
        for distance in [r!(1 / 4), -r!(1 / 4)] {
            let target = source.with_distance(&distance + Real::one()).unwrap();
            retry(
                || {
                    circle.retained_parallel_normal_contact(
                        &target,
                        &BezierParameter2::Exact(r!(0)),
                        &policy,
                    )
                },
                Some((r!(0).into(), distance)),
            );
        }
    }
}

/// A different radius may decline the shortcut only while work is allowed.
#[test]
fn normal_miss() {
    let (circle, source) = normal_pair(&CurveContext::STRICT);
    retry(
        || {
            circle.retained_parallel_normal_contact(
                &source,
                &BezierParameter2::Exact(r!(0)),
                &CurveContext::STRICT,
            )
        },
        None,
    );
}

/// Parallel and antiparallel radii select opposite endpoints.
#[test]
fn normal_endpoint() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (circle, source) = normal_pair(&policy);
        for (distance, expected) in [(r!(1 / 4), Start), (-r!(1 / 4), End)] {
            let target = source.with_distance(&distance + Real::one()).unwrap();
            retry(
                || {
                    circle.retained_parallel_normal_contact_location(
                        &target,
                        &r!(0).into(),
                        &distance,
                        &policy,
                    )
                },
                Some(expected),
            );
        }
    }
}

/// Use the represented frame of the counterclockwise half starting
/// at (3,−1). Its leftmost point is (2,−2).
fn qualified_half() -> (
    BezierAlgebraicCuspSemicircle2,
    BezierRepresentedSelectedRadialCircleFrame2,
) {
    let circle = cusp_center::qualified_center_circle();
    let frame = qualified_observation(|| {
        decided_ok(circle.represented_circle_frame(&CurveContext::APPROXIMATE_512))
    });
    (circle, frame)
}

/// Even a ruled-out point uses the selected half and its construction receipt.
#[test]
fn represented_selection() {
    let (circle, frame) = qualified_half();
    for (point, expected) in [
        (pt!(3, -1), Some(Start)),
        (pt!(3, -3), Some(End)),
        (pt!(2, -2), Some(Interior)),
        (pt!(4, -2), None),
    ] {
        let point = CurvePoint2::from(point);
        assert_eq!(
            qualified_replay(|| circle.represented_rational_contact_location(
                &frame,
                &point,
                &CurveContext::APPROXIMATE_512
            )),
            expected
        );
    }
}

/// A retained frame still owns the policy of the incidence equations.
#[test]
fn represented_schedule() {
    let (circle, frame) = qualified_half();
    let line = RationalBezier2::try_new(vec![pt!(1, -2), pt!(5, -2)], vec![r!(1), r!(1)]).unwrap();
    let system = qualified_replay(|| {
        circle.represented_rational_system(
            &line,
            &CurveParameterRange2::unit(),
            Some(frame.clone()),
            &CurveContext::APPROXIMATE_512,
        )
    });
    assert_eq!(system.frame.signed_radius, r!(1));
}

/// The negative-weight horizontal diameter meets the retained half only
/// at its left intersection. That interior contact owns an angular map.
#[test]
fn represented_visit() {
    let (circle, frame) = qualified_half();
    let line =
        RationalBezier2::try_new(vec![pt!(1, -2), pt!(5, -2)], vec![-r!(1), -r!(1)]).unwrap();
    let (outcome, map) = qualified_replay(|| {
        circle.represented_rational_intersections_internal(
            &line,
            &CurveParameterRange2::unit(),
            true,
            Some(frame.clone()),
            "represented-test",
            &CurveContext::APPROXIMATE_512,
        )
    });
    let BezierAlgebraicCuspSemicircleRationalIntersections2::Mapped { contacts, overlaps } =
        outcome
    else {
        panic!("finite secant")
    };
    assert!(overlaps.is_empty());
    assert!(map.is_some());
    assert_eq!(contacts.len(), 1);
    assert_eq!(contacts[0].location, Interior);
    assert_eq!(contacts[0].tangent_cross_sign, RealSign::Positive);
    assert!(decided_ok(
        contacts[0]
            .other_parameter
            .same_value(&r!(1 / 4).into(), &CurveContext::APPROXIMATE_512)
    ));
}

/// Keep a qualified visit on the rational unit quarter. At t=1/2
/// the homogeneous coordinates are proportional to (3,4,5).
fn mapped(parameter: BezierParameter2) -> BezierAlgebraicCuspSemicircleMappedPointSource2 {
    BezierAlgebraicCuspSemicircleMappedPointSource2::Rational {
        curve: finite_chart_unit_quarter(),
        parameter: BezierAlgebraicCuspSemicircleMappedPointParameter2::Ordinary(parameter),
        policy: CurveContext::APPROXIMATE_512,
    }
}

/// Evaluating an exact parameter still needs its map's selection.
#[test]
fn mapped_exact() {
    let source = mapped(BezierParameter2::Exact(r!(1 / 2)));
    assert_eq!(
        qualified_replay(|| source.exact_point(&CurveContext::APPROXIMATE_512)),
        Some(Point2::new(r!(3 / 5), r!(4 / 5)))
    );
}

/// The two isolated coordinates must replay the same receipt as the point.
#[test]
fn mapped_coordinates() {
    let source = mapped(BezierParameter2::Exact(r!(1 / 2)));
    let [x, y] =
        qualified_replay(|| source.represented_coordinates(&CurveContext::APPROXIMATE_512));
    assert_eq!(x.exact_point_witness(), Some(&r!(3 / 5)));
    assert_eq!(y.exact_point_witness(), Some(&r!(4 / 5)));
}

/// The lazy image at t²=1/2 keeps its source and cannot escape a refusal.
#[test]
fn mapped_image() {
    let source = mapped(BezierParameter2::Algebraic(sqrt_half_parameter()));
    let policy = CurveContext::APPROXIMATE_512;
    chord_contact_replay::check_optional_contact(
        || {
            source
                .algebraic_point_image(&policy)
                .map(|point| point.map(|_| true))
        },
        true,
    );
}

/// The point (3/5,4/5) at the parameter midpoint has exactly one
/// preimage on this regular quarter circle.
#[test]
fn mapped_inverse() {
    let source = mapped(BezierParameter2::Exact(r!(1 / 2)));
    let target = finite_chart_unit_quarter().parallel_left(r!(0)).unwrap();
    let policy = CurveContext::APPROXIMATE_512;
    let cuts = qualified_replay(|| {
        source.point_parameter_candidates(&target, &CurveParameterRange2::unit(), &policy)
    })
    .unwrap();
    assert_eq!(cuts.len(), 1);
    assert!(decided_ok(cuts[0].same_value(&r!(1 / 2).into(), &policy)));
}

/// A deferred rational evaluation at t²=1/2 has x=1/3.
/// Test both cold promotion and reuse of the completed image.
#[test]
fn deferred_coordinates() {
    let policy = CurveContext::STRICT;
    let point = CurvePoint2::from(
        RationalBezierAlgebraicPointImage2::from_parametric_source(
            finite_chart_unit_quarter(),
            sqrt_half_parameter(),
            &policy,
        )
        .unwrap(),
    );
    for _ in 0..2 {
        let query = || represented_point_evidence_coordinates(&point, &policy);
        after_denial(|| {
            assert!(matches!(
                query(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ))
        });
        let [x, _] = decided_ok(query());
        assert_eq!(
            represented_order_to_real(&x, &r!(1 / 3), &policy),
            Classification::Decided(std::cmp::Ordering::Equal)
        );
    }
}

/// The normalized chart of a negative-weight point has positive weight
/// even though its retained homogeneous polynomials have negative weight.
#[test]
fn axis_normalization() {
    let policy = CurveContext::STRICT;
    let point = side_replay::signed_point(-1, 1);
    let query = || algebraic_axis_point_coordinates(&point, &policy);
    after_denial(|| {
        assert!(matches!(
            query(),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        ))
    });
    let axis = decided_ok(query());
    assert_eq!(axis.y, axis.denominator);
    assert_eq!(
        decided_ok(signed_coefficients_at_parameter(
            &axis.denominator,
            &axis.parameter,
            &policy
        )),
        RealSign::Positive
    );
}

/// A pole at 1/2 is a boundary failure even if the caller only asked
/// for standalone roots. Neither coordinate is a finite selected value.
#[test]
fn deferred_pole() {
    let curve = RationalBezier2::try_new(vec![pt!(0, 0), pt!(1, 0)], vec![r!(1), -r!(1)]).unwrap();
    let parameter = crate::test_support::strict_parameter(vec![r!(-1), r!(2)], r!(0), r!(1));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let point = CurvePoint2::from(
            RationalBezierAlgebraicPointImage2::from_parametric_source(
                curve.clone(),
                parameter.clone(),
                &policy,
            )
            .unwrap(),
        );
        assert!(matches!(
            represented_point_evidence_coordinates(&point, &policy).unwrap(),
            Classification::Uncertain(UncertaintyReason::Boundary)
        ));
    }
}

/// Even a scalar point requires a live work scope when supplying
/// coordinates to a two-field inverse. Retry with both exact values.
#[test]
fn exact_coordinates() {
    let point = CurvePoint2::from(pt!(3, 4));
    let policy = CurveContext::STRICT;
    retry(
        || {
            represented_point_evidence_coordinates(&point, &policy)
                .map(|r| r.map(|xy| xy.map(|c| c.exact_point_witness().cloned())))
        },
        [Some(r!(3)), Some(r!(4))],
    );
}

/// The tangent and its visit are a single dependency. Scaling the
/// tangent numerator by the squared weight keeps its orientation.
#[test]
fn mapped_tangent() {
    let policy = CurveContext::APPROXIMATE_512;
    let source = mapped(BezierParameter2::Exact(r!(1 / 2)));
    chord_contact_replay::check_optional_contact(
        || {
            source.tangent_power_source(&policy).map(|candidate| {
                candidate.map(|(_, tangent, receipt)| {
                    (tangent.map(|p| Real::eval_poly(&p, &r!(1 / 2))), receipt)
                })
            })
        },
        ([-r!(2), r!(3 / 2)], policy),
    );
}

/// A strict request cannot reuse a qualified map. Policy mismatch and
/// malformed topology have separate diagnostics.
#[test]
fn wrong_policy() {
    let source = mapped(BezierParameter2::Exact(r!(1 / 2)));
    let policy = CurveContext::STRICT;
    assert!(matches!(
        source.exact_point(&policy),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
    assert!(matches!(
        source.represented_coordinates(&policy),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
    assert!(matches!(
        source.algebraic_point_image(&policy),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
    assert!(matches!(
        source.tangent_power_source(&policy),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
    let target = finite_chart_unit_quarter().parallel_left(r!(0)).unwrap();
    assert!(matches!(
        source.point_parameter_candidates(&target, &CurveParameterRange2::unit(), &policy),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
}

/// A zero-distance analytic source at the same visit must reproduce
/// the selected scalar coordinates and the same qualification.
#[test]
fn parallel_visit() {
    let policy = CurveContext::APPROXIMATE_512;
    let parallel = finite_chart_unit_quarter().parallel_left(r!(0)).unwrap();
    let source = BezierAlgebraicCuspSemicircleMappedPointSource2::Parallel {
        parallel: parallel.clone(),
        parameter: BezierAlgebraicCuspSemicircleMappedPointParameter2::Ordinary(
            BezierParameter2::Exact(r!(1 / 2)),
        ),
        policy,
    };
    assert_eq!(
        qualified_replay(|| source.exact_point(&policy)),
        Some(Point2::new(r!(3 / 5), r!(4 / 5)))
    );
    let cuts = qualified_replay(|| {
        source.point_parameter_candidates(&parallel, &CurveParameterRange2::unit(), &policy)
    })
    .unwrap();
    assert_eq!(cuts.len(), 1);
    assert!(decided_ok(cuts[0].same_value(&r!(1 / 2).into(), &policy)));
}

/// A non-scalar selected fourth root carries the source policy even
/// when no ordinary scalar witness exists. Its inverse on the line is unique.
#[test]
fn selected_visit() {
    let policy = CurveContext::APPROXIMATE_512;
    let curve = RationalBezier2::try_new(vec![pt!(0, 0), pt!(1, 0)], vec![r!(1), r!(1)]).unwrap();
    let source = BezierAlgebraicCuspSemicircleMappedPointSource2::Rational {
        curve: curve.clone(),
        parameter: BezierAlgebraicCuspSemicircleMappedPointParameter2::Selected(
            compact_point_inverse_parameter(&policy),
        ),
        policy,
    };
    assert_eq!(qualified_replay(|| source.exact_point(&policy)), None);
    let target = curve.parallel_left(r!(0)).unwrap();
    let cuts = qualified_replay(|| {
        source.point_parameter_candidates(&target, &CurveParameterRange2::unit(), &policy)
    })
    .unwrap();
    assert_eq!(cuts.len(), 1);
    let beta = r!(1 / 2).sqrt().unwrap().sqrt().unwrap();
    assert!(qualified_observation(|| decided_ok(
        cuts[0].same_value(&beta.into(), &policy)
    )));
}

/// The diagonal u=v projects the positive fourth root to itself. The
/// image must carry the source receipt into fresh comparisons, while a
/// strict pass within the qualified policy cannot admit a new selection.
#[test]
fn qualified_projection() {
    use crate::policy::resolve_certified_value;
    let policy = CurveContext::APPROXIMATE_512;
    let source = resolve_certified_value(&policy, |p| {
        p.observe_approximate_512();
        compact_point_inverse_parameter(p)
    })
    .value;
    let relation = BivariatePolynomial::new(vec![vec![r!(0), r!(-1)], vec![r!(1)]]);
    let projected = qualified_replay(|| {
        selected_fiber_polynomial_relation_parameters(
            &source,
            &relation,
            &CurveParameterRange2::unit(),
            &policy,
        )
    })
    .unwrap();
    let [cut] = projected.as_slice() else {
        panic!("one positive diagonal visit")
    };
    assert_eq!(
        qualified_replay(|| cut.order_to_real(&r!(3 / 4), &policy)),
        std::cmp::Ordering::Greater
    );
    assert_eq!(
        qualified_replay(|| cut.order_to_real(&r!(7 / 8), &policy)),
        std::cmp::Ordering::Less
    );
    let beta = r!(1 / 2).sqrt().unwrap().sqrt().unwrap();
    assert_eq!(
        qualified_replay(|| cut.order_to_real(&beta, &policy)),
        std::cmp::Ordering::Equal
    );
}

/// Even with a certified source, an earlier qualification in this
/// observation must survive isolating and clipping its image to the
/// closed range. The selected upper limit includes the common visit.
#[test]
fn qualified_clipping() {
    let policy = CurveContext::APPROXIMATE_512;
    let source = compact_point_inverse_parameter(&policy);
    let relation = BivariatePolynomial::new(vec![vec![r!(0), r!(-1)], vec![r!(1)]]);
    let boundary = crate::policy::resolve_certified_value(&policy, |p| {
        p.observe_approximate_512();
        compact_point_inverse_parameter(p)
    })
    .value;
    let range = CurveParameterRange2::new_validated(
        r!(0).into(),
        CurveParameter2::from_selected_fiber(boundary),
    );
    let cuts = qualified_replay(|| {
        selected_fiber_polynomial_relation_parameters(&source, &relation, &range, &policy)
    })
    .unwrap();
    assert_eq!(cuts.len(), 1);
    let beta = r!(1 / 2).sqrt().unwrap().sqrt().unwrap();
    assert_eq!(
        qualified_replay(|| cuts[0].order_to_real(&beta, &policy)),
        std::cmp::Ordering::Equal
    );
}

/// At t=1/2 the rational quarter has singleton bounds at (3/5,4/5).
/// A caller with denied work may not publish that box.
#[test]
fn rational_box() {
    let quarter = finite_chart_unit_quarter();
    let point = Point2::new(r!(3 / 5), r!(4 / 5));
    retry(
        || {
            Ok(rational_bezier_point_bounds_refined(
                &quarter,
                &BezierParameter2::Exact(r!(1 / 2)),
                0,
                &CurveContext::STRICT,
            ))
        },
        Aabb2::new_unchecked(point.clone(), point),
    );
}

/// The horizontal tangent at zero sends the left normal upward.
/// A tangent displacement of two and translation by (3,4) give (5,5).
#[test]
fn displaced_box() {
    let (_, source) = normal_pair(&CurveContext::STRICT);
    retry(
        || {
            Ok(analytic_parallel_point_bounds_refined(
                &source,
                &BezierParameter2::Exact(r!(0)),
                &r!(2),
                &r!(3),
                &r!(4),
                0,
                &CurveContext::STRICT,
            ))
        },
        Aabb2::new_unchecked(pt!(5, 5), pt!(5, 5)),
    );
}

/// Reusing the retained frame at zero must respect denial even if
/// the unit normal and translated coordinates are already exact.
#[test]
fn retained_box() {
    let policy = CurveContext::STRICT;
    let (_, source) = normal_pair(&policy);
    let parameter = BezierParameter2::Exact(r!(0));
    let point = BezierAnalyticParallelPoint2::new(source, parameter.clone(), &policy);
    retry(
        || {
            Ok(retained_analytic_parallel_point_bounds_at_bezier_parameter(
                &point, &parameter,
            ))
        },
        Aabb2::new_unchecked(pt!(0, 1), pt!(0, 1)),
    );
}

/// A zero radius declines the selected half. A nonzero radius can retain
/// its center. Neither decision may hide a pre-existing work refusal.
#[test]
fn center_radius() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for radius in [0, 1] {
            retry(
                || {
                    BezierAlgebraicCuspSemicircle2::from_retained_center_frame(
                        &pt!(0, 0).into(),
                        (r!(1), r!(0)),
                        Real::from(radius),
                        false,
                        &policy,
                    )
                    .map(|decision| decision.map(|v| v.is_some()))
                },
                radius == 1,
            );
        }
    }
}

/// Map the qualified fourth root β through v=u² in both directions.
/// Transport the source to 2+3u and the image to 5v−4. The local
/// rank and the inherited receipt must survive both chart changes.
#[test]
fn qualified_component() {
    use CurveResultantParameter::{First, Second};
    let policy = CurveContext::APPROXIMATE_512;
    let overlap = decided_ok(
        nonlinear_parameter_component_overlap_for_test(&policy).in_parameter_charts(
            [
                ParameterComponentAffineMap2 {
                    scale: r!(3),
                    offset: r!(2),
                },
                ParameterComponentAffineMap2 {
                    scale: r!(5),
                    offset: r!(-4),
                },
            ],
            &policy,
        ),
    );
    let source = crate::policy::resolve_certified_value(&policy, |p| {
        p.observe_approximate_512();
        CurveParameter2::from_selected_fiber(compact_point_inverse_parameter(p))
    })
    .value;
    let cut = qualified_replay(|| source.affine_image_unbounded(&r!(3), &r!(2), &policy));
    let image = qualified_replay(|| overlap.map_curve_parameter(First, &cut, &policy)).unwrap();
    let square = r!(1 / 2).sqrt().unwrap();
    let expected = CurveParameter2::from(r!(5) * &square - r!(4));
    assert!(qualified_replay(|| image.same_value(&expected, &policy)));
    let back = qualified_replay(|| overlap.map_curve_parameter(Second, &image, &policy)).unwrap();
    let expected = CurveParameter2::from(r!(2) + r!(3) * square.sqrt().unwrap());
    assert!(qualified_replay(|| back.same_value(&expected, &policy)));
    assert!(matches!(
        overlap.map_curve_parameter(First, &cut, &CurveContext::STRICT),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
}
