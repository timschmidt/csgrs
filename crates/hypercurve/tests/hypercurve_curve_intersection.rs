//! Check curve and path intersections, split topology and reuse of selected
//! parameters. Keep isolated contacts distinct from shared components and
//! check both source charts when reversing or restricting a curve.

#[path = "support/semicircle.rs"]
mod semicircle;
mod support;
use hypercurve::{
    BezierParameter2, CurveCertainty, CurveFamily2, CurveOperation2, ExactCurveError,
    QuadraticBezier2, RationalQuadraticBezier2, RegionPointLocation, UncertaintyReason,
};
use hypercurve::{
    BooleanOp, CircularArc2, Classification, CubicBezier2, Curve2, CurveGeometry2,
    CurveOverlapOrientation2, CurvePath2, CurveRegion2, CurveRegionLoopRole, FillRule, LineSeg2,
    Point2, PredicatePolicy, RationalBezier2, Real,
};

/// Lift a signed fixture integer to an exact scalar.
fn r(value: i32) -> Real {
    value.into()
}

/// Form an exact ratio, panicking on a zero denominator.
fn q(numerator: i32, denominator: i32) -> Real {
    (r(numerator) / r(denominator)).unwrap()
}

/// Build a point with exact integer coordinates.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Join the origin to (width, 1) around a unit-height rectangle, starting
/// along the horizontal edge. Expect all four segments to construct.
fn symbolic_rectangle_path(width: Real) -> CurvePath2 {
    let points = [
        Point2::new(Real::zero(), Real::zero()),
        Point2::new(width.clone(), Real::zero()),
        Point2::new(width, Real::one()),
        Point2::new(Real::zero(), Real::one()),
    ];
    CurvePath2::try_new(
        (0..points.len())
            .map(|index| {
                Curve2::try_from(
                    LineSeg2::try_new(
                        points[index].clone(),
                        points[(index + 1) % points.len()].clone(),
                    )
                    .unwrap(),
                )
                .unwrap()
            })
            .collect(),
    )
    .unwrap()
}

use crate::support::decided;

/// Compare an unresolved representation of zero with literal zero. Terminal
/// equality must leave strict comparison uncertain while self-comparison
/// still certifies equality.
#[test]
fn curve_parameter_comparison_reports_terminal_certainty() {
    let zero = hypercurve::CurveParameter2::from(Real::zero());
    let unresolved = hypercurve::CurveParameter2::from(support::terminally_unresolved_zero());
    let approximate =
        crate::support::under_outcome_classified(&PredicatePolicy::APPROXIMATE_512, || {
            zero.compare(&unresolved)
        })
        .unwrap();
    assert_eq!(
        approximate.certainty,
        CurveCertainty::Approximate512Consumed
    );
    assert_eq!(
        approximate.value,
        Classification::Decided(std::cmp::Ordering::Equal)
    );
    let strict = crate::support::under_outcome_classified(&PredicatePolicy::STRICT, || {
        zero.compare(&unresolved)
    })
    .unwrap();
    assert_eq!(strict.certainty, CurveCertainty::Certified);
    assert!(matches!(strict.value, Classification::Uncertain(_)));
    let identity = crate::support::under_outcome_classified(&PredicatePolicy::STRICT, || {
        unresolved.compare(&unresolved)
    })
    .unwrap();
    assert_eq!(identity.certainty, CurveCertainty::Certified);
    assert_eq!(
        identity.value,
        Classification::Decided(std::cmp::Ordering::Equal)
    );
}

/// Promote a single material loop with even-odd fill under the requested
/// policy. Panic on error and return only the region for geometry checks.
fn path_region(path: &CurvePath2, policy: &PredicatePolicy) -> CurveRegion2 {
    crate::support::under(policy, || {
        CurveRegion2::try_from_boundary_paths_with_loop_semantics(
            std::slice::from_ref(path),
            &[CurveRegionLoopRole::Material],
            &[FillRule::EvenOdd],
        )
    })
    .expect("test path must define an exact region")
    .into_value()
}

/// Promote each input separately and apply the region Boolean under one
/// policy. Expect success and return the geometry without its receipt.
fn boolean_paths(
    first: &CurvePath2,
    second: &CurvePath2,
    operation: BooleanOp,
    policy: &PredicatePolicy,
) -> CurveRegion2 {
    crate::support::under(policy, || {
        path_region(first, policy).boolean_region(&path_region(second, policy), operation)
    })
    .expect("test region Boolean must complete exactly")
    .into_value()
}

/// Compare lossy approximations within an absolute tolerance, panicking
/// if either conversion fails. This check cannot certify exact equality.
fn assert_real_close(left: &Real, right: &Real, tolerance: f64) {
    let left = left.to_f64_lossy().expect("left Real is approximable");
    let right = right.to_f64_lossy().expect("right Real is approximable");
    assert!(
        (left - right).abs() <= tolerance,
        "expected {left} to be within {tolerance} of {right}"
    );
}

/// Intersect a unit-weight parabola with y = 1/4. The unique contact at
/// (1/2, 1/4) must bisect both parameter domains and split both curves.
#[test]
fn top_level_rational_intersection_immediately_returns_sources_and_topology() {
    let first = Curve2::try_from(CurveGeometry2::RationalBezier(
        RationalBezier2::try_new(
            vec![Point2::new(r(0), r(0)), Point2::new(q(1, 2), r(0)), p(1, 1)],
            vec![r(1), r(1), r(1)],
        )
        .unwrap(),
    ))
    .unwrap();
    let second = Curve2::try_from(CurveGeometry2::RationalBezier(
        RationalBezier2::try_new(
            vec![Point2::new(r(0), q(1, 4)), Point2::new(r(1), q(1, 4))],
            vec![r(1), r(1)],
        )
        .unwrap(),
    ))
    .unwrap();

    let topology = first.intersection_topology(&second).unwrap();
    let evidence = topology.result();
    assert_eq!(evidence.span_pair_count(), 1);
    assert!(evidence.is_complete());
    assert!(!evidence.is_disjoint());
    assert_eq!(evidence.contacts().len(), 1);
    assert!(evidence.blockers().is_empty());
    let contact = &evidence.contacts()[0];
    assert_eq!(
        decided(
            crate::support::under_classified_result(&PredicatePolicy::STRICT, || contact
                .first()
                .parameter())
            .unwrap()
        )
        .scalar()
        .cloned(),
        Some(q(1, 2))
    );
    assert_eq!(
        decided(
            crate::support::under_classified_result(&PredicatePolicy::STRICT, || contact
                .second()
                .parameter())
            .unwrap()
        )
        .scalar()
        .cloned(),
        Some(q(1, 2))
    );
    assert!(
        matches!((contact.point()).coordinates(), Some(point) if point == &Point2::new(q(1, 2), q(1, 4)))
    );
    assert_eq!(topology.first().len(), 2);
    assert_eq!(topology.second().len(), 2);
    assert_eq!(topology.first().len() + topology.second().len(), 4);
}

/// Intersect a nodal cubic with its middle four fifths. Keep both transverse
/// parameter pairs in addition to the continuous overlap under both policies.
#[test]
fn top_level_retained_noninjective_overlap_keeps_isolated_branch_contacts() {
    let controls = vec![p(9, 0), p(-7, 3), p(-7, -10), p(9, 9)];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let curve = RationalBezier2::try_new(controls.clone(), vec![Real::one(); 4]).unwrap();
        let middle = decided(
            crate::support::under_classified_result(&policy, || {
                curve.subcurve_between_exact(&q(1, 10), &q(9, 10))
            })
            .unwrap(),
        );
        let result = crate::support::under(&policy, || {
            Curve2::try_from(curve)
                .unwrap()
                .intersect_curve(&Curve2::try_from(middle).unwrap())
        })
        .unwrap()
        .into_value();
        assert!(result.is_complete(), "{:#?}", result.blockers());
        assert_eq!(result.contacts().len(), 2);
        assert_eq!(result.overlaps().len(), 1);
        assert!(
            result
                .contacts()
                .iter()
                .all(|contact| contact.is_certified_transverse())
        );
    }
}

/// The common x coordinate 12t² forces equal unit parameters. The
/// vertical difference is 12(2t²−1)² for the quartic and 12(2t²−1)
/// for the second cubic. Both select the same root and point. Only
/// the cubic pair crosses, with determinant 576 in forward order.
#[test]
fn square_free_projections_do_not_turn_a_tangency_into_a_crossing() {
    use hypercurve::{CurveParameter2, RealSign, evaluate_under};
    let curve = |controls: Vec<Point2>| {
        let weights = vec![Real::one(); controls.len()];
        Curve2::try_from(RationalBezier2::try_new(controls, weights).unwrap()).unwrap()
    };
    let source = curve(vec![p(0, 0), p(0, 0), p(4, 0), p(12, 12)]);
    let tangent = curve(vec![p(0, 12), p(0, 12), p(2, 4), p(6, -9), p(12, 24)]);
    let crossing = curve(vec![p(0, -12), p(0, -12), p(4, -4), p(12, 24)]);
    let root = q(1, 2).sqrt().unwrap();
    let parameter = CurveParameter2::from(root.clone());
    let expected = Point2::new(r(6), &r(6) * &root).into();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (first, second, sign) in [
            (&source, &tangent, RealSign::Zero),
            (&tangent, &source, RealSign::Zero),
            (&source, &crossing, RealSign::Positive),
            (&crossing, &source, RealSign::Negative),
        ] {
            evaluate_under(policy, || {
                let result = first.intersect_curve(second).unwrap();
                assert!(result.is_complete());
                assert!(result.overlaps().is_empty());
                assert!(result.parameter_components().is_empty());
                let [contact] = result.contacts() else {
                    panic!("one interior contact")
                };
                for location in [contact.first(), contact.second()] {
                    assert_eq!(
                        location.parameter().unwrap().compare(&parameter).unwrap(),
                        std::cmp::Ordering::Equal
                    );
                }
                assert!(contact.point().coincides_with(&expected).unwrap());
                assert_eq!(contact.is_certified_transverse(), sign != RealSign::Zero);
                assert_eq!(contact.tangent_cross_sign(), Some(sign));
                let topology = first.intersection_topology(second).unwrap();
                assert_eq!(topology.first().len(), 2);
                assert_eq!(topology.second().len(), 2);
                let [split] = topology.result().contacts() else {
                    panic!("split lost the contact")
                };
                assert_eq!(split.tangent_cross_sign(), Some(sign));
                assert_eq!(split.is_certified_transverse(), sign != RealSign::Zero);
            })
            .certified()
            .unwrap();
        }
    }
}

/// Require a certified transverse crossing of a rational quarter circle
/// and a vertical cubic line at x = 3/5.
#[test]
fn top_level_intersection_retains_implicit_conic_transversality() {
    let conic = Curve2::try_from(
        RationalBezier2::try_new(vec![p(1, 0), p(1, 1), p(0, 1)], vec![r(1), r(1), r(2)]).unwrap(),
    )
    .unwrap();
    let cubic_line = Curve2::try_from(
        RationalBezier2::try_new(
            vec![
                Point2::new(q(3, 5), r(-1)),
                Point2::new(q(3, 5), r(0)),
                Point2::new(q(3, 5), r(1)),
                Point2::new(q(3, 5), r(2)),
            ],
            vec![r(1); 4],
        )
        .unwrap(),
    )
    .unwrap();

    let result = conic.intersect_curve(&cubic_line).unwrap();
    assert_eq!(result.contacts().len(), 1);
    assert!(result.contacts()[0].is_certified_transverse());
}

/// Count the peak of a two-span linear NURBS at y = 1 only once. The
/// knot parameter 1 and line parameter 1/2 must each give two pieces.
#[test]
fn top_level_nurbs_intersection_deduplicates_a_shared_knot_contact() {
    let spline = Curve2::try_nurbs(
        1,
        vec![p(0, 0), p(1, 1), p(2, 0)],
        vec![r(1), r(1), r(1)],
        vec![r(0), r(0), r(1), r(2), r(2)],
    )
    .unwrap();
    let line = Curve2::try_from(LineSeg2::try_new(p(0, 1), p(2, 1)).unwrap()).unwrap();

    let topology = spline.intersection_topology(&line).unwrap();
    let evidence = topology.result();
    assert_eq!(evidence.span_pair_count(), 2);
    assert!(evidence.is_complete(), "{:?}", evidence.blockers());
    assert_eq!(evidence.contacts().len(), 1, "{evidence:?}");
    let contact = &evidence.contacts()[0];
    assert_eq!(
        decided(
            crate::support::under_classified_result(&PredicatePolicy::STRICT, || contact
                .first()
                .parameter())
            .unwrap()
        )
        .scalar()
        .cloned(),
        Some(r(1))
    );
    assert_eq!(
        decided(
            crate::support::under_classified_result(&PredicatePolicy::STRICT, || contact
                .second()
                .parameter())
            .unwrap()
        )
        .scalar()
        .cloned(),
        Some(q(1, 2))
    );
    assert_eq!(topology.first().len(), 2);
    assert_eq!(topology.second().len(), 2);
    assert_eq!(topology.first().len() + topology.second().len(), 4);
}

/// Intersect four encodings of x = t² with x = 1/2 in both orders and
/// directions. Recover √(1/2) in the appropriate chart from curve and path
/// contacts, evaluate the point and certify both ends introduced by splitting.
#[test]
fn selected_intersection_locations_reenter_evaluation_and_subdivision() {
    // x(t) = t^2 meets x = 1/2 at the positive root sqrt(1/2).
    // Spline charts map that same root into the authored interval [2, 5].
    let controls = vec![p(0, 0), p(0, 0), p(1, 0)];
    let root = q(1, 2).sqrt().unwrap();
    let point = Point2::new(q(1, 2), Real::zero());
    let crossing = Curve2::try_from(
        LineSeg2::try_new(Point2::new(q(1, 2), r(-1)), Point2::new(q(1, 2), r(1))).unwrap(),
    )
    .unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let rational = RationalBezier2::try_new(controls.clone(), vec![Real::one(); 3]).unwrap();
        let knots = vec![r(2), r(2), r(2), r(5), r(5), r(5)];
        let curves = [
            Curve2::try_from(QuadraticBezier2::new(p(0, 0), p(0, 0), p(1, 0))).unwrap(),
            Curve2::try_from(rational.elevated_to_degree(5).unwrap()).unwrap(),
            crate::support::under(&policy, || {
                Curve2::try_polynomial_bspline(2, controls.clone(), knots.clone())
            })
            .unwrap()
            .into_value(),
            crate::support::under(&policy, || {
                Curve2::try_nurbs(2, controls.clone(), vec![Real::one(); 3], knots)
            })
            .unwrap()
            .into_value(),
        ];
        for (index, original) in curves.into_iter().enumerate() {
            for reversed in [false, true] {
                let curve = if reversed {
                    crate::support::under(&policy, || original.reversed())
                        .unwrap()
                        .into_value()
                } else {
                    original.clone()
                };
                let local = if reversed {
                    Real::one() - &root
                } else {
                    root.clone()
                };
                let expected_parameter = if index < 2 {
                    local
                } else {
                    r(2) + r(3) * local
                };
                for swapped in [false, true] {
                    let (first, second) = if swapped {
                        (&crossing, &curve)
                    } else {
                        (&curve, &crossing)
                    };
                    let outcome =
                        crate::support::under(&policy, || first.intersect_curve(second)).unwrap();
                    assert_eq!(outcome.certainty, CurveCertainty::Certified);
                    let result = outcome.value;
                    assert!(result.is_complete(), "{:?}", result.blockers());
                    assert!(result.overlaps().is_empty());
                    assert_eq!(result.contacts().len(), 1);
                    let first_path = CurvePath2::try_new(vec![first.clone()]).unwrap();
                    let second_path = CurvePath2::try_new(vec![second.clone()]).unwrap();
                    let path_outcome =
                        crate::support::under(&policy, || first_path.intersect_path(&second_path))
                            .unwrap();
                    assert_eq!(path_outcome.certainty, CurveCertainty::Certified);
                    let path_result = path_outcome.value;
                    assert!(path_result.is_complete(), "{:?}", path_result.blockers());
                    assert!(path_result.overlaps().is_empty());
                    assert_eq!(path_result.contacts().len(), 1);
                    assert_eq!(path_result.contacts()[0].first_curve_index(), 0);
                    assert_eq!(path_result.contacts()[0].second_curve_index(), 0);
                    for contact in [&result.contacts()[0], path_result.contacts()[0].contact()] {
                        let location = if swapped {
                            contact.second()
                        } else {
                            contact.first()
                        };
                        let parameter = decided(
                            crate::support::under_classified_result(&policy, || {
                                location.parameter()
                            })
                            .unwrap(),
                        );
                        let comparison = crate::support::under_outcome_classified(
                            &PredicatePolicy::STRICT,
                            || parameter.compare(&expected_parameter.clone().into()),
                        )
                        .unwrap();
                        assert_eq!(comparison.certainty, CurveCertainty::Certified);
                        assert_eq!(
                            comparison.value,
                            Classification::Decided(std::cmp::Ordering::Equal)
                        );
                        if index < 2 {
                            assert_eq!(&parameter, location.local_parameter());
                        }
                        let evaluated =
                            crate::support::under(&policy, || curve.point_at(&parameter)).unwrap();
                        assert_eq!(evaluated.certainty, CurveCertainty::Certified);
                        assert_eq!(
                            crate::support::under_outcome_classification(
                                &PredicatePolicy::STRICT,
                                || evaluated.value.coincides_with(&point.clone().into())
                            )
                            .value,
                            Classification::Decided(true),
                        );
                        let split =
                            crate::support::under(&policy, || curve.split_at(parameter)).unwrap();
                        assert_eq!(split.certainty, CurveCertainty::Certified);
                        for endpoint in [split.value.0.end(), split.value.1.start()] {
                            assert_eq!(
                                crate::support::under_outcome_classification(
                                    &PredicatePolicy::STRICT,
                                    || endpoint.coincides_with(&point.clone().into())
                                )
                                .value,
                                Classification::Decided(true),
                            );
                        }
                    }
                }
            }
        }
    }
}

/// Retain the parabola above y = 1/2. Across four encodings, exclude the
/// x = 1/2 crossing, recover the selected end and split at x = 3/4. Compare
/// curve and path contacts in both orders and traversals.
#[test]
fn retained_source_intersections_clip_contacts_and_reuse_selected_locations() {
    // Q(t) = (t, t^2). Keep the selected root of y = 1/2 as the
    // lower boundary, rather than rebuilding a control net at sqrt(1/2).
    let controls = vec![p(0, 0), Point2::new(q(1, 2), r(0)), p(1, 1)];
    let selecting = Curve2::try_from(
        LineSeg2::try_new(Point2::new(r(-1), q(1, 2)), Point2::new(r(2), q(1, 2))).unwrap(),
    )
    .unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let knots = vec![r(2), r(2), r(2), r(5), r(5), r(5)];
        let sources = [
            Curve2::try_from(QuadraticBezier2::new(
                controls[0].clone(),
                controls[1].clone(),
                controls[2].clone(),
            ))
            .unwrap(),
            Curve2::try_from(
                RationalBezier2::try_new(controls.clone(), vec![Real::one(); 3])
                    .unwrap()
                    .elevated_to_degree(5)
                    .unwrap(),
            )
            .unwrap(),
            crate::support::under(&policy, || {
                Curve2::try_polynomial_bspline(2, controls.clone(), knots.clone())
            })
            .unwrap()
            .into_value(),
            crate::support::under(&policy, || {
                Curve2::try_nurbs(2, controls.clone(), vec![Real::one(); 3], knots)
            })
            .unwrap()
            .into_value(),
        ];
        for (index, source) in sources.into_iter().enumerate() {
            let selection =
                crate::support::under(&policy, || source.intersect_curve(&selecting)).unwrap();
            assert_eq!(selection.certainty, CurveCertainty::Certified);
            assert!(selection.value.is_complete());
            assert_eq!(selection.value.contacts().len(), 1);
            let cut = decided(
                crate::support::under_classified_result(&policy, || {
                    selection.value.contacts()[0].first().parameter()
                })
                .unwrap(),
            );
            assert!(cut.scalar().is_none());
            let tail = crate::support::under(&policy, || source.split_at(cut.clone()))
                .unwrap()
                .into_value()
                .1;
            for reversed in [false, true] {
                let curve = if reversed {
                    crate::support::under(&policy, || tail.reversed())
                        .unwrap()
                        .into_value()
                } else {
                    tail.clone()
                };
                for (other, expected) in [
                    (
                        Curve2::try_from(
                            LineSeg2::try_new(
                                Point2::new(q(3, 4), r(-1)),
                                Point2::new(q(3, 4), r(2)),
                            )
                            .unwrap(),
                        )
                        .unwrap(),
                        Some((
                            Point2::new(q(3, 4), q(9, 16)),
                            if index < 2 {
                                q(3, 4).into()
                            } else {
                                q(17, 4).into()
                            },
                            true,
                        )),
                    ),
                    (
                        Curve2::try_from(
                            LineSeg2::try_new(
                                Point2::new(q(1, 2), r(-1)),
                                Point2::new(q(1, 2), r(2)),
                            )
                            .unwrap(),
                        )
                        .unwrap(),
                        None,
                    ),
                    (
                        selecting.clone(),
                        Some((
                            Point2::new(q(1, 2).sqrt().unwrap(), q(1, 2)),
                            cut.clone(),
                            false,
                        )),
                    ),
                ] {
                    for swapped in [false, true] {
                        let (first, second) = if swapped {
                            (&other, &curve)
                        } else {
                            (&curve, &other)
                        };
                        let outcome =
                            crate::support::under(&policy, || first.intersect_curve(second))
                                .unwrap();
                        assert_eq!(outcome.certainty, CurveCertainty::Certified);
                        let result = outcome.value;
                        assert!(
                            result.is_complete(),
                            "{index} reversed={reversed} swapped={swapped}: {:?}",
                            result.blockers()
                        );
                        assert!(result.overlaps().is_empty());
                        assert_eq!(result.contacts().len(), usize::from(expected.is_some()));
                        let paths = crate::support::under(&policy, || {
                            CurvePath2::try_new(vec![first.clone()])
                                .unwrap()
                                .intersect_path(&CurvePath2::try_new(vec![second.clone()]).unwrap())
                        })
                        .unwrap();
                        assert_eq!(paths.certainty, CurveCertainty::Certified);
                        assert!(paths.value.is_complete(), "{:?}", paths.value.blockers());
                        assert_eq!(paths.value.contacts().len(), result.contacts().len());
                        assert!(paths.value.overlaps().is_empty());
                        let Some((point, expected_parameter, interior)) = &expected else {
                            continue;
                        };
                        for contact in [
                            result.contacts().first().unwrap(),
                            paths.value.contacts()[0].contact(),
                        ] {
                            assert!(decided(
                                crate::support::under_outcome_classification(
                                    &PredicatePolicy::STRICT,
                                    || contact.point().coincides_with(&point.clone().into())
                                )
                                .value
                            ));
                            let location = if swapped {
                                contact.second()
                            } else {
                                contact.first()
                            };
                            let parameter = decided(
                                crate::support::under_classified_result(&policy, || {
                                    location.parameter()
                                })
                                .unwrap(),
                            );
                            let compared = crate::support::under_outcome_classified(
                                &PredicatePolicy::STRICT,
                                || parameter.compare(expected_parameter),
                            )
                            .unwrap();
                            assert_eq!(compared.certainty, CurveCertainty::Certified);
                            assert_eq!(
                                compared.value,
                                Classification::Decided(std::cmp::Ordering::Equal)
                            );
                            let evaluated =
                                crate::support::under(&policy, || curve.point_at(&parameter))
                                    .unwrap();
                            assert_eq!(evaluated.certainty, CurveCertainty::Certified);
                            assert!(decided(
                                crate::support::under_outcome_classification(
                                    &PredicatePolicy::STRICT,
                                    || evaluated.value.coincides_with(&point.clone().into())
                                )
                                .value
                            ));
                            if *interior {
                                let split =
                                    crate::support::under(&policy, || curve.split_at(parameter))
                                        .unwrap();
                                assert_eq!(split.certainty, CurveCertainty::Certified);
                                for endpoint in [split.value.0.end(), split.value.1.start()] {
                                    assert!(decided(
                                        crate::support::under_outcome_classification(
                                            &PredicatePolicy::STRICT,
                                            || endpoint.coincides_with(&point.clone().into())
                                        )
                                        .value
                                    ));
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}

/// Compare a selected tail with two independently constructed restrictions
/// and its complementary prefix. Distinguish closed oriented overlaps from
/// the single shared endpoint and evaluate each operand’s own range.
#[test]
fn retained_source_overlaps_preserve_independent_ranges_and_singleton_contacts() {
    let root = q(1, 2).sqrt().unwrap();
    let source = Curve2::try_from(QuadraticBezier2::new(
        p(0, 0),
        Point2::new(q(1, 2), r(0)),
        p(1, 1),
    ))
    .unwrap();
    let selecting = Curve2::try_from(
        LineSeg2::try_new(Point2::new(r(-1), q(1, 2)), Point2::new(r(2), q(1, 2))).unwrap(),
    )
    .unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let selection = crate::support::under(&policy, || source.intersect_curve(&selecting))
            .unwrap()
            .into_value();
        let cut = decided(
            crate::support::under_classified_result(&policy, || {
                selection.contacts()[0].first().parameter()
            })
            .unwrap(),
        );
        let (prefix, tail) = crate::support::under(&policy, || source.split_at(cut))
            .unwrap()
            .into_value();
        for reversed in [false, true] {
            let tail = if reversed {
                crate::support::under(&policy, || tail.reversed())
                    .unwrap()
                    .into_value()
            } else {
                tail.clone()
            };
            for (other, expected_endpoints) in [
                (
                    Curve2::try_from(QuadraticBezier2::new(
                        Point2::new(root.clone(), q(1, 2)),
                        Point2::new((Real::one() + &root) * q(1, 2), root.clone()),
                        p(1, 1),
                    ))
                    .unwrap(),
                    Some([Point2::new(root.clone(), q(1, 2)), p(1, 1)]),
                ),
                (
                    Curve2::try_from(QuadraticBezier2::new(
                        Point2::new(q(3, 4), q(9, 16)),
                        Point2::new(q(7, 8), q(3, 4)),
                        p(1, 1),
                    ))
                    .unwrap(),
                    Some([Point2::new(q(3, 4), q(9, 16)), p(1, 1)]),
                ),
                (prefix.clone(), None),
            ] {
                for swapped in [false, true] {
                    let (first, second) = if swapped {
                        (&other, &tail)
                    } else {
                        (&tail, &other)
                    };
                    let outcome =
                        crate::support::under(&policy, || first.intersect_curve(second)).unwrap();
                    assert_eq!(outcome.certainty, CurveCertainty::Certified);
                    let result = outcome.value;
                    assert!(
                        result.is_complete(),
                        "reversed={reversed} swapped={swapped}: {:?}",
                        result.blockers()
                    );
                    if let Some(expected) = &expected_endpoints {
                        assert_eq!(result.overlaps().len(), 1);
                        assert!(result.contacts().is_empty());
                        let overlap = &result.overlaps()[0];
                        assert_eq!(
                            overlap.orientation(),
                            if reversed {
                                CurveOverlapOrientation2::Reversed
                            } else {
                                CurveOverlapOrientation2::Same
                            }
                        );
                        assert!(overlap.includes_start());
                        assert!(overlap.includes_end());
                        for (curve, range) in [
                            (first, overlap.first_range()),
                            (second, overlap.second_range()),
                        ] {
                            let points = [
                                crate::support::under(&policy, || curve.point_at(range.start()))
                                    .unwrap()
                                    .into_value(),
                                crate::support::under(&policy, || curve.point_at(range.end()))
                                    .unwrap()
                                    .into_value(),
                            ];
                            for point in &points {
                                assert!(expected.iter().any(|expected| {
                                    decided(
                                        crate::support::under_outcome_classification(
                                            &PredicatePolicy::STRICT,
                                            || point.coincides_with(&expected.clone().into()),
                                        )
                                        .value,
                                    )
                                }));
                            }
                            assert!(!decided(
                                crate::support::under_outcome_classification(
                                    &PredicatePolicy::STRICT,
                                    || points[0].coincides_with(&points[1])
                                )
                                .value
                            ));
                        }
                    } else {
                        assert!(result.overlaps().is_empty());
                        assert_eq!(result.contacts().len(), 1);
                        assert!(!result.contacts()[0].is_certified_transverse());
                        assert!(decided(
                            crate::support::under_outcome_classification(
                                &PredicatePolicy::STRICT,
                                || result.contacts()[0]
                                    .point()
                                    .coincides_with(&Point2::new(root.clone(), q(1, 2)).into())
                            )
                            .value
                        ));
                    }
                }
            }
        }
    }
}

/// Compare the unit-chamfer tail with a quadratic built from the positive
/// root of `s⁴ + 4s² = 1`. Check the oriented closed overlap and evaluate
/// both ends of each chart against the independent endpoints.
#[test]
fn generated_chamfer_tails_reuse_paired_overlap_boundaries() {
    use hypercurve::{CurveCornerMode2, CurveCornerSolutions2};
    // The setback selects s^4 + 4s^2 = 1 on Q(t) = (t^2, 2t).
    // The independent tail has exact radical controls, not shared lineage.
    let squared = r(5).sqrt().unwrap() - r(2);
    let root = squared.clone().sqrt().unwrap();
    let independent = Curve2::try_from(QuadraticBezier2::new(
        Point2::new(squared, r(2) * &root),
        Point2::new(root.clone(), Real::one() + &root),
        p(1, 2),
    ))
    .unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let path = CurvePath2::try_new(vec![
            Curve2::try_from(LineSeg2::try_new(p(-4, 0), p(0, 0)).unwrap()).unwrap(),
            Curve2::try_from(QuadraticBezier2::new(p(0, 0), p(0, 1), p(1, 2))).unwrap(),
        ])
        .unwrap();
        let chamfer = crate::support::under(&policy, || {
            path.chamfer_vertex_by_setbacks(1, Real::one(), Real::one(), CurveCornerMode2::TrimOnly)
        })
        .unwrap();
        assert_eq!(chamfer.certainty, CurveCertainty::Certified);
        let CurveCornerSolutions2::Unique(chamfer) = chamfer.value else {
            panic!("one unit setback on each incident curve");
        };
        let tail = chamfer.curves().last().unwrap();
        assert!(tail.geometry().is_none());
        for reversed in [false, true] {
            let tail = if reversed {
                crate::support::under(&policy, || tail.reversed())
                    .unwrap()
                    .into_value()
            } else {
                tail.clone()
            };
            for swapped in [false, true] {
                let (first, second) = if swapped {
                    (&independent, &tail)
                } else {
                    (&tail, &independent)
                };
                let outcome =
                    crate::support::under(&policy, || first.intersect_curve(second)).unwrap();
                assert_eq!(outcome.certainty, CurveCertainty::Certified);
                assert!(
                    outcome.value.is_complete(),
                    "{:?}",
                    outcome.value.blockers()
                );
                assert!(outcome.value.contacts().is_empty());
                assert_eq!(outcome.value.overlaps().len(), 1);
                let overlap = &outcome.value.overlaps()[0];
                assert_eq!(
                    overlap.orientation(),
                    if reversed {
                        CurveOverlapOrientation2::Reversed
                    } else {
                        CurveOverlapOrientation2::Same
                    }
                );
                assert!(overlap.includes_start() && overlap.includes_end());
                for (curve, range) in [
                    (first, overlap.first_range()),
                    (second, overlap.second_range()),
                ] {
                    for parameter in [range.start(), range.end()] {
                        let point =
                            crate::support::under(&policy, || curve.point_at(parameter)).unwrap();
                        assert_eq!(point.certainty, CurveCertainty::Certified);
                        assert!(
                            [independent.start(), independent.end()]
                                .iter()
                                .any(|endpoint| {
                                    decided(
                                        crate::support::under_outcome_classification(
                                            &PredicatePolicy::STRICT,
                                            || point.value.coincides_with(endpoint),
                                        )
                                        .value,
                                    )
                                })
                        );
                    }
                }
            }
        }
    }
}

/// Return the line joining the two unit-setback cuts of a line–parabola
/// corner. Require a unique certified chamfer and no direct native geometry
/// on the generated chord.
fn generated_parabola_chord(policy: &PredicatePolicy) -> Curve2 {
    let path = CurvePath2::try_new(vec![
        Curve2::try_from(LineSeg2::try_new(p(-4, 0), p(0, 0)).unwrap()).unwrap(),
        Curve2::try_from(QuadraticBezier2::new(p(0, 0), p(0, 1), p(1, 2))).unwrap(),
    ])
    .unwrap();
    let outcome = crate::support::under(policy, || {
        path.chamfer_vertex_by_setbacks(
            1,
            Real::one(),
            Real::one(),
            hypercurve::CurveCornerMode2::TrimOnly,
        )
    })
    .unwrap();
    assert_eq!(outcome.certainty, CurveCertainty::Certified);
    let hypercurve::CurveCornerSolutions2::Unique(path) = outcome.value else {
        panic!("one chamfer");
    };
    let chord = path.curves()[1].clone();
    assert!(chord.geometry().is_none());
    assert_eq!(chord.family(), CurveFamily2::Line);
    chord
}

/// Require two connected pieces preserving the outer endpoints and meeting
/// at the prescribed contact. Check certified evaluation at both ends of each
/// domain and reconstruction as a path.
fn assert_single_contact_curve_pieces(
    source: &Curve2,
    pieces: &[Curve2],
    contact: &Point2,
    policy: &PredicatePolicy,
) {
    assert_eq!(pieces.len(), 2);
    for (actual, expected) in [
        (pieces[0].start(), source.start()),
        (pieces[1].end(), source.end()),
        (pieces[0].end(), contact.clone().into()),
        (pieces[1].start(), contact.clone().into()),
    ] {
        assert!(decided(
            crate::support::under_outcome_classification(&PredicatePolicy::STRICT, || actual
                .coincides_with(&expected))
            .value
        ));
    }
    for piece in pieces {
        let domain = piece.parameter_domain();
        for parameter in [domain.start(), domain.end()] {
            let point = crate::support::under(policy, || piece.point_at(parameter)).unwrap();
            assert_eq!(point.certainty, CurveCertainty::Certified);
            assert!([piece.start(), piece.end()].iter().any(|endpoint| {
                decided(
                    crate::support::under_outcome_classification(&PredicatePolicy::STRICT, || {
                        point.value.coincides_with(endpoint)
                    })
                    .value,
                )
            }));
        }
    }
    CurvePath2::try_new(pieces.to_vec())
        .expect("the returned pieces preserve the continuous source");
}

/// Cut the generated chord at x = −1/2 in every operand order and direction.
/// Check four reusable pieces from curve and path topology and re-intersect
/// each curve piece with the opposite operand.
#[test]
fn generated_chord_topology_publishes_reusable_curve_pieces() {
    let squared = r(5).sqrt().unwrap() - r(2);
    let root = squared.clone().sqrt().unwrap();
    let point = Point2::new(-q(1, 2), (&root / (Real::one() + squared)).unwrap());
    let crossing = Curve2::try_from(
        LineSeg2::try_new(Point2::new(-q(1, 2), r(-1)), Point2::new(-q(1, 2), r(2))).unwrap(),
    )
    .unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let original = generated_parabola_chord(&policy);
        for reverse_first in [false, true] {
            let chord = if reverse_first {
                crate::support::under(&policy, || original.reversed())
                    .unwrap()
                    .into_value()
            } else {
                original.clone()
            };
            for reverse_second in [false, true] {
                let crossing = if reverse_second {
                    crate::support::under(&policy, || crossing.reversed())
                        .unwrap()
                        .into_value()
                } else {
                    crossing.clone()
                };
                for swapped in [false, true] {
                    let (first, second) = if swapped {
                        (&crossing, &chord)
                    } else {
                        (&chord, &crossing)
                    };
                    let outcome =
                        crate::support::under(&policy, || first.intersection_topology(second))
                            .unwrap();
                    assert_eq!(outcome.certainty, CurveCertainty::Certified);
                    let topology = outcome.value;
                    assert_eq!(topology.result().contacts().len(), 1);
                    assert!(topology.result().is_complete());
                    assert_eq!(topology.first().len() + topology.second().len(), 4);
                    for (source, pieces, other) in [
                        (first, topology.first(), second),
                        (second, topology.second(), first),
                    ] {
                        assert_single_contact_curve_pieces(source, pieces, &point, &policy);
                        for piece in pieces {
                            let replay =
                                crate::support::under(&policy, || piece.intersect_curve(other))
                                    .unwrap();
                            assert_eq!(replay.certainty, CurveCertainty::Certified);
                            assert!(replay.value.is_complete(), "{:?}", replay.value.blockers());
                            assert_eq!(replay.value.contacts().len(), 1);
                            assert!(replay.value.overlaps().is_empty());
                            assert!(decided(
                                crate::support::under_outcome_classification(
                                    &PredicatePolicy::STRICT,
                                    || replay.value.contacts()[0]
                                        .point()
                                        .coincides_with(&point.clone().into())
                                )
                                .value
                            ));
                        }
                    }
                    let paths = [
                        CurvePath2::try_new(vec![first.clone()]).unwrap(),
                        CurvePath2::try_new(vec![second.clone()]).unwrap(),
                    ];
                    let outcome = crate::support::under(&policy, || {
                        paths[0].intersection_topology(&paths[1])
                    })
                    .unwrap();
                    assert_eq!(outcome.certainty, CurveCertainty::Certified);
                    assert_eq!(path_piece_count(&outcome.value), 4);
                    assert_single_contact_curve_pieces(
                        first,
                        outcome.value.first()[0].curves(),
                        &point,
                        &policy,
                    );
                    assert_single_contact_curve_pieces(
                        second,
                        outcome.value.second()[0].curves(),
                        &point,
                        &policy,
                    );
                }
            }
        }
    }
}

/// Split the horizontal image x = t² at x = 1/2, then intersect the tail at
/// x = 3/4. Check certified curve and path subdivisions for direct and reversed
/// Bézier and spline tails, including nonunit knot domains.
#[test]
fn selected_tail_topology_keeps_reversed_and_nonunit_source_charts() {
    let controls = vec![p(0, 0), p(0, 0), p(1, 0)];
    let vertical = |x: Real| {
        Curve2::try_from(
            LineSeg2::try_new(Point2::new(x.clone(), r(-1)), Point2::new(x, r(1))).unwrap(),
        )
        .unwrap()
    };
    let selecting = vertical(q(1, 2));
    let crossing = vertical(q(3, 4));
    let point = Point2::new(q(3, 4), r(0));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let knots = vec![r(2), r(2), r(2), r(5), r(5), r(5)];
        let curves = [
            Curve2::try_from(QuadraticBezier2::new(p(0, 0), p(0, 0), p(1, 0))).unwrap(),
            Curve2::try_from(
                RationalBezier2::try_new(controls.clone(), vec![Real::one(); 3])
                    .unwrap()
                    .elevated_to_degree(5)
                    .unwrap(),
            )
            .unwrap(),
            crate::support::under(&policy, || {
                Curve2::try_polynomial_bspline(2, controls.clone(), knots.clone())
            })
            .unwrap()
            .into_value(),
            crate::support::under(&policy, || {
                Curve2::try_nurbs(2, controls.clone(), vec![Real::one(); 3], knots)
            })
            .unwrap()
            .into_value(),
        ];
        for original in curves {
            let selected =
                crate::support::under(&policy, || original.intersect_curve(&selecting)).unwrap();
            assert_eq!(selected.certainty, CurveCertainty::Certified);
            let parameter = decided(
                crate::support::under_classified_result(&policy, || {
                    selected.value.contacts()[0].first().parameter()
                })
                .unwrap(),
            );
            let tail = crate::support::under(&policy, || original.split_at(parameter))
                .unwrap()
                .into_value()
                .1;
            for reversed in [false, true] {
                let tail = if reversed {
                    crate::support::under(&policy, || tail.reversed())
                        .unwrap()
                        .into_value()
                } else {
                    tail.clone()
                };
                for swapped in [false, true] {
                    let (first, second) = if swapped {
                        (&crossing, &tail)
                    } else {
                        (&tail, &crossing)
                    };
                    let outcome =
                        crate::support::under(&policy, || first.intersection_topology(second))
                            .unwrap();
                    assert_eq!(outcome.certainty, CurveCertainty::Certified);
                    let topology = outcome.value;
                    assert_eq!(topology.result().contacts().len(), 1);
                    assert_single_contact_curve_pieces(first, topology.first(), &point, &policy);
                    assert_single_contact_curve_pieces(second, topology.second(), &point, &policy);
                    let paths = [
                        CurvePath2::try_new(vec![first.clone()]).unwrap(),
                        CurvePath2::try_new(vec![second.clone()]).unwrap(),
                    ];
                    let outcome = crate::support::under(&policy, || {
                        paths[0].intersection_topology(&paths[1])
                    })
                    .unwrap();
                    assert_eq!(outcome.certainty, CurveCertainty::Certified);
                    assert_single_contact_curve_pieces(
                        first,
                        outcome.value.first()[0].curves(),
                        &point,
                        &policy,
                    );
                    assert_single_contact_curve_pieces(
                        second,
                        outcome.value.second()[0].curves(),
                        &point,
                        &policy,
                    );
                }
            }
        }
    }
}

/// At a triple knot keep the distinct limits (2,0) and (10,0) in traversal
/// order. Split the line into three, then recover one contact from each of
/// the two B-spline or NURBS pieces.
#[test]
fn split_topology_preserves_both_sides_of_a_discontinuous_spline_knot() {
    use hypercurve::{NurbsCurve2, PolynomialSplineCurve2};

    let crossing = Curve2::try_from(LineSeg2::try_new(p(-1, 0), p(13, 0)).unwrap()).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let controls = vec![p(0, 0), p(1, 1), p(2, 0), p(10, 0), p(11, 1), p(12, 0)];
        let knots = [-2, -1, 0, 1, 1, 1, 2, 3, 4]
            .into_iter()
            .map(r)
            .collect::<Vec<_>>();
        let polynomial = crate::support::under(&policy, || {
            PolynomialSplineCurve2::try_new(2, controls.clone(), knots.clone())
        })
        .unwrap()
        .value;
        let rational = crate::support::under(&policy, || {
            NurbsCurve2::try_new(
                2,
                controls,
                vec![r(1), r(2), r(3), r(5), r(7), r(11)],
                knots,
            )
        })
        .unwrap()
        .value;
        for curve in [
            Curve2::try_from(polynomial).unwrap(),
            Curve2::try_from(rational).unwrap(),
        ] {
            for reversed in [false, true] {
                let source = if reversed {
                    crate::support::under(&policy, || curve.reversed())
                        .unwrap()
                        .value
                } else {
                    curve.clone()
                };
                for swapped in [false, true] {
                    let (first, second) = if swapped {
                        (&crossing, &source)
                    } else {
                        (&source, &crossing)
                    };
                    let outcome =
                        crate::support::under(&policy, || first.intersection_topology(second))
                            .unwrap();
                    assert_eq!(outcome.certainty, CurveCertainty::Certified);
                    let topology = outcome.value;
                    assert!(topology.result().is_complete());
                    assert_eq!(topology.result().contacts().len(), 2);
                    assert!(topology.result().overlaps().is_empty());
                    let (pieces, line_pieces) = if swapped {
                        (topology.second(), topology.first())
                    } else {
                        (topology.first(), topology.second())
                    };
                    assert_eq!(pieces.len(), 2);
                    assert_eq!(line_pieces.len(), 3);
                    let sides = if reversed {
                        [p(10, 0), p(2, 0)]
                    } else {
                        [p(2, 0), p(10, 0)]
                    };
                    for (actual, expected) in [
                        (pieces[0].start(), source.start()),
                        (pieces[0].end(), sides[0].clone().into()),
                        (pieces[1].start(), sides[1].clone().into()),
                        (pieces[1].end(), source.end()),
                        (line_pieces[0].end(), p(2, 0).into()),
                        (line_pieces[1].start(), p(2, 0).into()),
                        (line_pieces[1].end(), p(10, 0).into()),
                        (line_pieces[2].start(), p(10, 0).into()),
                    ] {
                        assert!(decided(
                            crate::support::under_outcome_classification(
                                &PredicatePolicy::STRICT,
                                || actual.coincides_with(&expected)
                            )
                            .value
                        ));
                    }
                    for (piece, expected) in pieces.iter().zip(&sides) {
                        let replay =
                            crate::support::under(&policy, || piece.intersect_curve(&crossing))
                                .unwrap();
                        assert_eq!(replay.certainty, CurveCertainty::Certified);
                        assert!(replay.value.is_complete());
                        assert_eq!(replay.value.contacts().len(), 1);
                        assert!(decided(
                            crate::support::under_outcome_classification(
                                &PredicatePolicy::STRICT,
                                || replay.value.contacts()[0]
                                    .point()
                                    .coincides_with(&expected.clone().into())
                            )
                            .value
                        ));
                    }
                    let counts = [topology.first().len(), topology.second().len()];
                    assert_eq!(counts, if swapped { [3, 2] } else { [2, 3] });
                }
            }
        }
    }
}

/// Check the two endpoints, an interior crossing and a miss on the generated
/// chord. Evaluate both source locations from curve and path contacts and
/// reuse the interior parameters for certified splits.
#[test]
fn generated_chords_keep_open_contacts_and_general_locations() {
    let squared = r(5).sqrt().unwrap() - r(2);
    let root = squared.clone().sqrt().unwrap();
    let middle = Point2::new(-q(1, 2), (&root / (Real::one() + &squared)).unwrap());
    let end = Point2::new(squared, r(2) * root);
    let line = |x: Real| {
        Curve2::try_from(
            LineSeg2::try_new(Point2::new(x.clone(), r(-1)), Point2::new(x, r(2))).unwrap(),
        )
        .unwrap()
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let original = generated_parabola_chord(&policy);
        for reverse_chord in [false, true] {
            let chord = if reverse_chord {
                crate::support::under(&policy, || original.reversed())
                    .unwrap()
                    .into_value()
            } else {
                original.clone()
            };
            for (other, expected, interior) in [
                (line(-q(1, 2)), Some(middle.clone()), true),
                (line(r(-1)), Some(p(-1, 0)), false),
                (
                    Curve2::try_from(QuadraticBezier2::new(p(0, 0), p(0, 1), p(1, 2))).unwrap(),
                    Some(end.clone()),
                    false,
                ),
                (line(r(1)), None, false),
            ] {
                for reverse_other in [false, true] {
                    let other = if reverse_other {
                        crate::support::under(&policy, || other.reversed())
                            .unwrap()
                            .into_value()
                    } else {
                        other.clone()
                    };
                    for swapped in [false, true] {
                        let (first, second) = if swapped {
                            (&other, &chord)
                        } else {
                            (&chord, &other)
                        };
                        let outcome =
                            crate::support::under(&policy, || first.intersect_curve(second))
                                .unwrap();
                        assert_eq!(outcome.certainty, CurveCertainty::Certified);
                        let result = outcome.value;
                        assert!(
                            result.is_complete(),
                            "reversed={reverse_chord}/{reverse_other} swapped={swapped}: {:?}",
                            result.blockers()
                        );
                        assert!(result.overlaps().is_empty());
                        assert_eq!(result.contacts().len(), usize::from(expected.is_some()));
                        let paths = crate::support::under(&policy, || {
                            CurvePath2::try_new(vec![first.clone()])
                                .unwrap()
                                .intersect_path(&CurvePath2::try_new(vec![second.clone()]).unwrap())
                        })
                        .unwrap();
                        assert_eq!(paths.certainty, CurveCertainty::Certified);
                        assert!(paths.value.is_complete(), "{:?}", paths.value.blockers());
                        assert_eq!(paths.value.contacts().len(), result.contacts().len());
                        let Some(point) = &expected else {
                            continue;
                        };
                        for contact in [
                            result.contacts().first().unwrap(),
                            paths.value.contacts()[0].contact(),
                        ] {
                            assert!(decided(
                                crate::support::under_outcome_classification(
                                    &PredicatePolicy::STRICT,
                                    || contact.point().coincides_with(&point.clone().into())
                                )
                                .value
                            ));
                            for (curve, location) in
                                [(first, contact.first()), (second, contact.second())]
                            {
                                let parameter = decided(
                                    crate::support::under_classified_result(&policy, || {
                                        location.parameter()
                                    })
                                    .unwrap(),
                                );
                                let evaluated =
                                    crate::support::under(&policy, || curve.point_at(&parameter))
                                        .unwrap();
                                assert_eq!(evaluated.certainty, CurveCertainty::Certified);
                                assert!(decided(
                                    crate::support::under_outcome_classification(
                                        &PredicatePolicy::STRICT,
                                        || evaluated.value.coincides_with(&point.clone().into())
                                    )
                                    .value
                                ));
                                if interior {
                                    let split = crate::support::under(&policy, || {
                                        curve.split_at(parameter)
                                    })
                                    .unwrap();
                                    assert_eq!(split.certainty, CurveCertainty::Certified);
                                    for endpoint in [split.value.0.end(), split.value.1.start()] {
                                        assert!(decided(
                                            crate::support::under_outcome_classification(
                                                &PredicatePolicy::STRICT,
                                                || endpoint.coincides_with(&point.clone().into())
                                            )
                                            .value
                                        ));
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}

/// Match the generated chord to an independent line, a fresh chord and a
/// tail cut at √(1/2). Check paired range ends under independent reversals.
/// Only the partial overlap should introduce an interior split.
#[test]
fn generated_chord_overlaps_retain_independent_and_selected_boundaries() {
    let squared = r(5).sqrt().unwrap() - r(2);
    let root = squared.clone().sqrt().unwrap();
    let end = Point2::new(squared.clone(), r(2) * &root);
    let selecting = Curve2::try_from(QuadraticBezier2::new(p(0, 0), p(0, 0), p(1, 0))).unwrap();
    let selecting_line = Curve2::try_from(
        LineSeg2::try_new(Point2::new(q(1, 2), r(-1)), Point2::new(q(1, 2), r(1))).unwrap(),
    )
    .unwrap();
    let alpha = q(1, 2).sqrt().unwrap();
    let selected_point = Point2::new(
        -Real::one() + &alpha * (Real::one() + squared),
        r(2) * &alpha * root,
    );
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let original = generated_parabola_chord(&policy);
        let independent =
            Curve2::try_from(LineSeg2::try_new(p(-1, 0), end.clone()).unwrap()).unwrap();
        let selected =
            crate::support::under(&policy, || selecting.intersect_curve(&selecting_line))
                .unwrap()
                .into_value();
        let cut = decided(
            crate::support::under_classified_result(&policy, || {
                selected.contacts()[0].first().parameter()
            })
            .unwrap(),
        );
        let tail = crate::support::under(&policy, || independent.split_at(cut))
            .unwrap()
            .into_value()
            .1;
        for (case, (other, expected)) in [
            (independent, [p(-1, 0), end.clone()]),
            (generated_parabola_chord(&policy), [p(-1, 0), end.clone()]),
            (tail, [selected_point.clone(), end.clone()]),
        ]
        .into_iter()
        .enumerate()
        {
            for reverse_chord in [false, true] {
                let chord = if reverse_chord {
                    crate::support::under(&policy, || original.reversed())
                        .unwrap()
                        .into_value()
                } else {
                    original.clone()
                };
                for reverse_other in [false, true] {
                    let other = if reverse_other {
                        crate::support::under(&policy, || other.reversed())
                            .unwrap()
                            .into_value()
                    } else {
                        other.clone()
                    };
                    for swapped in [false, true] {
                        let (first, second) = if swapped {
                            (&other, &chord)
                        } else {
                            (&chord, &other)
                        };
                        let outcome =
                            crate::support::under(&policy, || first.intersect_curve(second))
                                .unwrap();
                        assert_eq!(outcome.certainty, CurveCertainty::Certified);
                        assert!(
                            outcome.value.is_complete(),
                            "case={case} reverse_chord={reverse_chord} reverse_other={reverse_other} swapped={swapped}: {:?}",
                            outcome.value.blockers()
                        );
                        assert!(outcome.value.contacts().is_empty());
                        assert_eq!(outcome.value.overlaps().len(), 1);
                        let overlap = &outcome.value.overlaps()[0];
                        assert_eq!(
                            overlap.orientation(),
                            if reverse_chord != reverse_other {
                                CurveOverlapOrientation2::Reversed
                            } else {
                                CurveOverlapOrientation2::Same
                            }
                        );
                        assert!(overlap.includes_start() && overlap.includes_end());
                        for (first_parameter, second_parameter) in [
                            (
                                overlap.first_range().start(),
                                overlap.second_range().start(),
                            ),
                            (overlap.first_range().end(), overlap.second_range().end()),
                        ] {
                            let first_point =
                                crate::support::under(&policy, || first.point_at(first_parameter))
                                    .unwrap();
                            let second_point = crate::support::under(&policy, || {
                                second.point_at(second_parameter)
                            })
                            .unwrap();
                            assert_eq!(first_point.certainty, CurveCertainty::Certified);
                            assert_eq!(second_point.certainty, CurveCertainty::Certified);
                            assert!(decided(
                                crate::support::under_outcome_classification(
                                    &PredicatePolicy::STRICT,
                                    || first_point.value.coincides_with(&second_point.value)
                                )
                                .value
                            ));
                        }
                        for (curve, range) in [
                            (first, overlap.first_range()),
                            (second, overlap.second_range()),
                        ] {
                            let points = [
                                crate::support::under(&policy, || curve.point_at(range.start()))
                                    .unwrap()
                                    .into_value(),
                                crate::support::under(&policy, || curve.point_at(range.end()))
                                    .unwrap()
                                    .into_value(),
                            ];
                            for (boundary, point) in points.iter().enumerate() {
                                assert!(
                                    expected.iter().any(|expected| {
                                        decided(
                                            crate::support::under_outcome_classification(
                                                &PredicatePolicy::STRICT,
                                                || point.coincides_with(&expected.clone().into()),
                                            )
                                            .value,
                                        )
                                    }),
                                    "case={case} reverse_chord={reverse_chord} reverse_other={reverse_other} swapped={swapped} boundary={boundary} point bounds={:?}",
                                    crate::support::under_outcome_classification(&policy, || point
                                        .bounds())
                                    .value
                                    .map(|b| [
                                        b.min_x().to_f64_lossy(),
                                        b.max_x().to_f64_lossy(),
                                        b.min_y().to_f64_lossy(),
                                        b.max_y().to_f64_lossy()
                                    ])
                                );
                            }
                            assert!(!decided(
                                crate::support::under_outcome_classification(
                                    &PredicatePolicy::STRICT,
                                    || points[0].coincides_with(&points[1])
                                )
                                .value
                            ));
                        }
                        let assert_pieces = |first_pieces: &[Curve2], second_pieces: &[Curve2]| {
                            for (source, pieces, has_cut) in [
                                (first, first_pieces, case == 2 && !swapped),
                                (second, second_pieces, case == 2 && swapped),
                            ] {
                                if has_cut {
                                    assert_single_contact_curve_pieces(
                                        source,
                                        pieces,
                                        &selected_point,
                                        &policy,
                                    );
                                } else {
                                    assert_eq!(pieces.len(), 1);
                                    for (actual, expected) in [
                                        (pieces[0].start(), source.start()),
                                        (pieces[0].end(), source.end()),
                                    ] {
                                        assert!(decided(
                                            crate::support::under_outcome_classification(
                                                &PredicatePolicy::STRICT,
                                                || actual.coincides_with(&expected)
                                            )
                                            .value
                                        ));
                                    }
                                }
                            }
                        };
                        let outcome =
                            crate::support::under(&policy, || first.intersection_topology(second))
                                .unwrap();
                        assert_eq!(outcome.certainty, CurveCertainty::Certified);
                        assert_pieces(outcome.value.first(), outcome.value.second());
                        assert_eq!(
                            outcome.value.first().len() + outcome.value.second().len(),
                            if case == 2 { 3 } else { 2 }
                        );
                        let paths = [
                            CurvePath2::try_new(vec![first.clone()]).unwrap(),
                            CurvePath2::try_new(vec![second.clone()]).unwrap(),
                        ];
                        let outcome = crate::support::under(&policy, || {
                            paths[0].intersection_topology(&paths[1])
                        })
                        .unwrap();
                        assert_eq!(outcome.certainty, CurveCertainty::Certified);
                        assert_pieces(
                            outcome.value.first()[0].curves(),
                            outcome.value.second()[0].curves(),
                        );
                    }
                }
            }
        }
    }
}

/// Transfer a chord cut at x = −1/2 to an independent line via the overlap
/// range. Complementary pieces must meet at one evaluable contact with zero
/// tangent cross product and require no further splitting.
#[test]
fn generated_chord_cuts_reenter_collinear_endpoint_intersections() {
    let squared = r(5).sqrt().unwrap() - r(2);
    let root = squared.clone().sqrt().unwrap();
    let end = Point2::new(squared.clone(), r(2) * &root);
    let expected = Point2::new(-q(1, 2), (&root / (Real::one() + squared)).unwrap());
    let selecting = Curve2::try_from(
        LineSeg2::try_new(Point2::new(-q(1, 2), r(-1)), Point2::new(-q(1, 2), r(2))).unwrap(),
    )
    .unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let original = generated_parabola_chord(&policy);
        let independent =
            Curve2::try_from(LineSeg2::try_new(p(-1, 0), end.clone()).unwrap()).unwrap();
        let selected =
            crate::support::under(&policy, || original.intersect_curve(&selecting)).unwrap();
        assert_eq!(selected.certainty, CurveCertainty::Certified);
        assert!(selected.value.is_complete());
        assert_eq!(selected.value.contacts().len(), 1);
        let cut = decided(
            crate::support::under_classified_result(&policy, || {
                selected.value.contacts()[0].first().parameter()
            })
            .unwrap(),
        );
        let split = crate::support::under(&policy, || original.split_at(cut)).unwrap();
        assert_eq!(split.certainty, CurveCertainty::Certified);
        let (left, right) = split.value;

        let overlap =
            crate::support::under(&policy, || left.intersect_curve(&independent)).unwrap();
        assert_eq!(overlap.certainty, CurveCertainty::Certified);
        assert!(
            overlap.value.is_complete(),
            "{:?}",
            overlap.value.blockers()
        );
        assert!(overlap.value.contacts().is_empty());
        assert_eq!(overlap.value.overlaps().len(), 1);
        let cut = overlap.value.overlaps()[0].second_range().end().clone();
        let split = crate::support::under(&policy, || independent.split_at(cut)).unwrap();
        assert_eq!(split.certainty, CurveCertainty::Certified);
        let (prefix, tail) = split.value;

        for (case, (first, second)) in [(&left, &right), (&left, &tail), (&right, &prefix)]
            .into_iter()
            .enumerate()
        {
            for reverse_first in [false, true] {
                let first = if reverse_first {
                    crate::support::under(&policy, || first.reversed())
                        .unwrap()
                        .into_value()
                } else {
                    first.clone()
                };
                for reverse_second in [false, true] {
                    let second = if reverse_second {
                        crate::support::under(&policy, || second.reversed())
                            .unwrap()
                            .into_value()
                    } else {
                        second.clone()
                    };
                    for swapped in [false, true] {
                        let (first, second) = if swapped {
                            (&second, &first)
                        } else {
                            (&first, &second)
                        };
                        let outcome =
                            crate::support::under(&policy, || first.intersect_curve(second))
                                .unwrap();
                        assert_eq!(outcome.certainty, CurveCertainty::Certified);
                        let result = outcome.value;
                        assert!(
                            result.is_complete(),
                            "case={case} reverse_first={reverse_first} reverse_second={reverse_second} swapped={swapped}: {:?}",
                            result.blockers()
                        );
                        assert!(result.overlaps().is_empty());
                        assert_eq!(result.contacts().len(), 1);
                        let contact = &result.contacts()[0];
                        assert!(!contact.is_certified_transverse());
                        assert_eq!(
                            contact.tangent_cross_sign(),
                            Some(hyperreal::RealSign::Zero)
                        );
                        let topology =
                            crate::support::under(&policy, || first.intersection_topology(second))
                                .unwrap();
                        assert_eq!(topology.certainty, CurveCertainty::Certified);
                        assert_eq!(
                            topology.value.first().len() + topology.value.second().len(),
                            2
                        );
                        for (source, pieces) in [
                            (first, topology.value.first()),
                            (second, topology.value.second()),
                        ] {
                            assert_eq!(
                                pieces.len(),
                                1,
                                "endpoint-only contacts do not split a curve"
                            );
                            for (actual, expected) in [
                                (pieces[0].start(), source.start()),
                                (pieces[0].end(), source.end()),
                            ] {
                                assert!(decided(
                                    crate::support::under_outcome_classification(
                                        &PredicatePolicy::STRICT,
                                        || actual.coincides_with(&expected)
                                    )
                                    .value
                                ));
                            }
                        }
                        assert!(
                            decided(
                                crate::support::under_outcome_classification(
                                    &PredicatePolicy::STRICT,
                                    || contact.point().coincides_with(&expected.clone().into())
                                )
                                .value
                            ),
                            "case={case} reverse_first={reverse_first} reverse_second={reverse_second} swapped={swapped} point bounds={:?}",
                            crate::support::under_outcome_classification(&policy, || contact
                                .point()
                                .bounds())
                            .value
                            .map(|b| [
                                b.min_x().to_f64_lossy(),
                                b.max_x().to_f64_lossy(),
                                b.min_y().to_f64_lossy(),
                                b.max_y().to_f64_lossy()
                            ])
                        );
                        for (curve, location) in
                            [(first, contact.first()), (second, contact.second())]
                        {
                            let parameter = decided(
                                crate::support::under_classified_result(&policy, || {
                                    location.parameter()
                                })
                                .unwrap(),
                            );
                            let point =
                                crate::support::under(&policy, || curve.point_at(&parameter))
                                    .unwrap();
                            assert_eq!(point.certainty, CurveCertainty::Certified);
                            assert!(decided(
                                crate::support::under_outcome_classification(
                                    &PredicatePolicy::STRICT,
                                    || point.value.coincides_with(&expected.clone().into())
                                )
                                .value
                            ));
                        }
                    }
                }
            }
        }
    }
}

/// Trim a linear spline at √(1/2). Recover the shared knot at 2 once and
/// the two interior parameters 3/2 and 5/2 at height 1/2, even after reversal.
#[test]
fn reversed_retained_spline_charts_deduplicate_seams_and_map_interior_contacts() {
    let selecting = Curve2::try_from(QuadraticBezier2::new(p(0, 0), p(0, 0), p(1, 0))).unwrap();
    let crossing = Curve2::try_from(
        LineSeg2::try_new(Point2::new(q(1, 2), r(-1)), Point2::new(q(1, 2), r(1))).unwrap(),
    )
    .unwrap();
    let controls = vec![p(0, 0), p(1, 1), p(2, 0), p(3, 1)];
    let knots = vec![r(0), r(0), r(1), r(2), r(3), r(3)];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let selection = crate::support::under(&policy, || selecting.intersect_curve(&crossing))
            .unwrap()
            .into_value();
        let cut = decided(
            crate::support::under_classified_result(&policy, || {
                selection.contacts()[0].first().parameter()
            })
            .unwrap(),
        );
        for source in [
            crate::support::under(&policy, || {
                Curve2::try_polynomial_bspline(1, controls.clone(), knots.clone())
            })
            .unwrap()
            .into_value(),
            crate::support::under(&policy, || {
                Curve2::try_nurbs(1, controls.clone(), vec![Real::one(); 4], knots.clone())
            })
            .unwrap()
            .into_value(),
        ] {
            let tail = crate::support::under(&policy, || source.split_at(cut.clone()))
                .unwrap()
                .into_value()
                .1;
            for reversed in [false, true] {
                let curve = if reversed {
                    crate::support::under(&policy, || tail.reversed())
                        .unwrap()
                        .into_value()
                } else {
                    tail.clone()
                };
                for (height, expected) in [(r(0), vec![r(2)]), (q(1, 2), vec![q(3, 2), q(5, 2)])] {
                    let crossing = Curve2::try_from(
                        LineSeg2::try_new(
                            Point2::new(r(-1), height.clone()),
                            Point2::new(r(4), height.clone()),
                        )
                        .unwrap(),
                    )
                    .unwrap();
                    for swapped in [false, true] {
                        let (first, second) = if swapped {
                            (&crossing, &curve)
                        } else {
                            (&curve, &crossing)
                        };
                        let outcome =
                            crate::support::under(&policy, || first.intersect_curve(second))
                                .unwrap();
                        assert_eq!(outcome.certainty, CurveCertainty::Certified);
                        assert!(
                            outcome.value.is_complete(),
                            "{:?}",
                            outcome.value.blockers()
                        );
                        assert!(outcome.value.overlaps().is_empty());
                        assert_eq!(outcome.value.contacts().len(), expected.len());
                        for parameter in &expected {
                            let point = Point2::new(parameter.clone(), height.clone());
                            let contact = outcome
                                .value
                                .contacts()
                                .iter()
                                .find(|contact| {
                                    decided(
                                        crate::support::under_outcome_classification(
                                            &PredicatePolicy::STRICT,
                                            || {
                                                contact
                                                    .point()
                                                    .coincides_with(&point.clone().into())
                                            },
                                        )
                                        .value,
                                    )
                                })
                                .expect("every independent intersection is retained once");
                            let location = if swapped {
                                contact.second()
                            } else {
                                contact.first()
                            };
                            let mapped = decided(
                                crate::support::under_classified_result(&policy, || {
                                    location.parameter()
                                })
                                .unwrap(),
                            );
                            assert_eq!(
                                crate::support::under_outcome_classified(
                                    &PredicatePolicy::STRICT,
                                    || mapped.compare(&parameter.clone().into())
                                )
                                .unwrap()
                                .value,
                                Classification::Decided(std::cmp::Ordering::Equal)
                            );
                            let evaluated =
                                crate::support::under(&policy, || curve.point_at(&mapped)).unwrap();
                            assert_eq!(evaluated.certainty, CurveCertainty::Certified);
                            assert!(decided(
                                crate::support::under_outcome_classification(
                                    &PredicatePolicy::STRICT,
                                    || evaluated.value.coincides_with(&point.into())
                                )
                                .value
                            ));
                        }
                    }
                }
            }
        }
    }
}

/// Separate the node parameters 1/4 and 3/4 by a cut at √(1/2). Require two
/// contacts and recover the transverse one at the origin. Swapping operands
/// or reversing one traversal must flip its tangent cross sign.
#[test]
fn retained_noninjective_domains_keep_off_diagonal_contacts_and_traversal_signs() {
    let controls = vec![p(9, 0), p(-7, 3), p(-7, -10), p(9, 9)];
    // This cubic visits (0, 0) at 1/4 and 3/4. A selected cut at sqrt(1/2)
    // separates those two parameters, while its own boundary is also shared.
    let selecting = Curve2::try_from(QuadraticBezier2::new(p(0, 0), p(0, 0), p(1, 0))).unwrap();
    let crossing = Curve2::try_from(
        LineSeg2::try_new(Point2::new(q(1, 2), r(-1)), Point2::new(q(1, 2), r(1))).unwrap(),
    )
    .unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let selected = crate::support::under(&policy, || selecting.intersect_curve(&crossing))
            .unwrap()
            .into_value();
        let cut = decided(
            crate::support::under_classified_result(&policy, || {
                selected.contacts()[0].first().parameter()
            })
            .unwrap(),
        );
        let source = Curve2::try_from(
            RationalBezier2::try_new(controls.clone(), vec![Real::one(); 4]).unwrap(),
        )
        .unwrap();
        for independent in [false, true] {
            let other = if independent {
                Curve2::try_from(
                    RationalBezier2::try_new(controls.clone(), vec![Real::one(); 4]).unwrap(),
                )
                .unwrap()
            } else {
                source.clone()
            };
            let prefix =
                crate::support::under(&policy, || source.subcurve(r(0).into(), cut.clone()))
                    .unwrap()
                    .into_value();
            let tail = crate::support::under(&policy, || other.subcurve(cut.clone(), r(1).into()))
                .unwrap()
                .into_value();
            for reverse_first in [false, true] {
                let prefix = if reverse_first {
                    crate::support::under(&policy, || prefix.reversed())
                        .unwrap()
                        .into_value()
                } else {
                    prefix.clone()
                };
                for reverse_second in [false, true] {
                    let tail = if reverse_second {
                        crate::support::under(&policy, || tail.reversed())
                            .unwrap()
                            .into_value()
                    } else {
                        tail.clone()
                    };
                    for swapped in [false, true] {
                        let (first, second) = if swapped {
                            (&tail, &prefix)
                        } else {
                            (&prefix, &tail)
                        };
                        let outcome =
                            crate::support::under(&policy, || first.intersect_curve(second))
                                .unwrap();
                        assert_eq!(outcome.certainty, CurveCertainty::Certified);
                        let result = outcome.value;
                        assert!(result.is_complete(), "{:?}", result.blockers());
                        assert!(result.overlaps().is_empty());
                        assert_eq!(result.contacts().len(), 2);
                        let origin = result
                            .contacts()
                            .iter()
                            .find(|contact| {
                                decided(
                                    crate::support::under_outcome_classification(
                                        &PredicatePolicy::STRICT,
                                        || contact.point().coincides_with(&p(0, 0).into()),
                                    )
                                    .value,
                                )
                            })
                            .expect(
                                "off-diagonal self contact survives the disjoint source ranges",
                            );
                        assert!(origin.is_certified_transverse());
                        assert_eq!(
                            origin.tangent_cross_sign(),
                            Some(if reverse_first ^ reverse_second ^ swapped {
                                hyperreal::RealSign::Positive
                            } else {
                                hyperreal::RealSign::Negative
                            })
                        );
                        let parameters = if swapped {
                            [q(3, 4), q(1, 4)]
                        } else {
                            [q(1, 4), q(3, 4)]
                        };
                        for ((curve, location), expected) in
                            [(first, origin.first()), (second, origin.second())]
                                .into_iter()
                                .zip(parameters)
                        {
                            let parameter = decided(
                                crate::support::under_classified_result(&policy, || {
                                    location.parameter()
                                })
                                .unwrap(),
                            );
                            assert_eq!(
                                crate::support::under_outcome_classified(
                                    &PredicatePolicy::STRICT,
                                    || parameter.compare(&expected.into())
                                )
                                .unwrap()
                                .value,
                                Classification::Decided(std::cmp::Ordering::Equal)
                            );
                            let point =
                                crate::support::under(&policy, || curve.point_at(&parameter))
                                    .unwrap();
                            assert_eq!(point.certainty, CurveCertainty::Certified);
                            assert!(decided(
                                crate::support::under_outcome_classification(
                                    &PredicatePolicy::STRICT,
                                    || point.value.coincides_with(&p(0, 0).into())
                                )
                                .value
                            ));
                        }
                    }
                }
            }
        }
    }
}

/// Intersect the quarter-radius fillet with three horizontal line encodings
/// in both orders. Certify one tangency at the arc start, zero tangent cross
/// product, replay on both sources and complete split topology.
#[test]
fn selected_circle_tangency_reuses_retained_normal_evidence() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let path = CurvePath2::try_new(vec![
            LineSeg2::try_new(p(-4, 0), p(0, 0))
                .unwrap()
                .try_into()
                .unwrap(),
            QuadraticBezier2::new(p(0, 0), p(0, 1), p(1, 2))
                .try_into()
                .unwrap(),
        ])
        .unwrap();
        let path = {
            let solutions = crate::support::under(&policy, || {
                path.fillet_vertex(
                    1,
                    &hypercurve::CurveFillet2::new(q(1, 4)),
                    hypercurve::CurveCornerMode2::TrimOnly,
                )
            })
            .unwrap()
            .into_value();
            let mut candidates = solutions.into_solutions();
            assert_eq!(candidates.len(), 1, "expected one isolated fillet");
            candidates.pop().unwrap()
        };
        let circle = &path.curves()[1];
        assert!(circle.geometry().is_none());
        let endpoint = circle.start();
        for line in [
            Curve2::try_from(LineSeg2::try_new(p(-1, 0), p(1, 0)).unwrap()).unwrap(),
            Curve2::try_from(LineSeg2::try_new(p(2, 0), p(-2, 0)).unwrap()).unwrap(),
            Curve2::try_from(QuadraticBezier2::new(p(-3, 0), p(-1, 0), p(1, 0))).unwrap(),
        ] {
            for (first, second) in [(circle, &line), (&line, circle)] {
                let outcome =
                    crate::support::under(&policy, || first.intersect_curve(second)).unwrap();
                assert_eq!(outcome.certainty, CurveCertainty::Certified);
                assert!(
                    outcome.value.is_complete(),
                    "{:?}",
                    outcome.value.blockers()
                );
                let [contact] = outcome.value.contacts() else {
                    panic!("one tangency")
                };
                assert!(!contact.is_certified_transverse());
                assert_eq!(
                    contact.tangent_cross_sign(),
                    Some(hypercurve::RealSign::Zero)
                );
                assert!(decided(
                    crate::support::under_outcome_classification(&policy, || contact
                        .point()
                        .coincides_with(&endpoint))
                    .value
                ));
                for (curve, location) in [(first, contact.first()), (second, contact.second())] {
                    let parameter = decided(
                        crate::support::under_classified_result(&policy, || location.parameter())
                            .unwrap(),
                    );
                    let point =
                        crate::support::under(&policy, || curve.point_at(&parameter)).unwrap();
                    assert_eq!(point.certainty, CurveCertainty::Certified);
                    assert_eq!(
                        crate::support::under_outcome_classification(&policy, || point
                            .value
                            .coincides_with(contact.point()))
                        .value,
                        Classification::Decided(true),
                        "point replay on {:?}",
                        curve.family(),
                    );
                }
                let topology =
                    crate::support::under(&policy, || first.intersection_topology(second)).unwrap();
                assert_eq!(topology.certainty, CurveCertainty::Certified);
                assert!(topology.value.result().is_complete());
            }
        }
    }
}

/// Cross a quarter-radius fillet with (−t², t). Certify the unique transverse
/// contact on both sources, compare coordinates in both orders and recover
/// the crossing from each piece after splitting.
#[test]
fn selected_circle_crossings_replay_the_retained_rational_source() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let path = CurvePath2::try_new(vec![
            LineSeg2::try_new(p(-4, 0), p(0, 0))
                .unwrap()
                .try_into()
                .unwrap(),
            QuadraticBezier2::new(p(0, 0), p(0, 1), p(1, 2))
                .try_into()
                .unwrap(),
        ])
        .unwrap();
        let path = {
            let solutions = crate::support::under(&policy, || {
                path.fillet_vertex(
                    1,
                    &hypercurve::CurveFillet2::new(q(1, 4)),
                    hypercurve::CurveCornerMode2::TrimOnly,
                )
            })
            .unwrap()
            .into_value();
            let mut candidates = solutions.into_solutions();
            assert_eq!(candidates.len(), 1, "expected one isolated fillet");
            candidates.pop().unwrap()
        };
        let circle = &path.curves()[1];
        let parabola = Curve2::try_from(QuadraticBezier2::new(
            p(0, 0),
            Point2::new(r(0), q(1, 2)),
            p(-1, 1),
        ))
        .unwrap();
        for reverse in [false, true] {
            let circle = if reverse {
                crate::support::under(&policy, || circle.reversed())
                    .unwrap()
                    .value
            } else {
                circle.clone()
            };
            for (first, second) in [(&circle, &parabola), (&parabola, &circle)] {
                let outcome =
                    crate::support::under(&policy, || first.intersect_curve(second)).unwrap();
                assert_eq!(outcome.certainty, CurveCertainty::Certified);
                assert!(
                    outcome.value.is_complete(),
                    "{:?}",
                    outcome.value.blockers()
                );
                let [contact] = outcome.value.contacts() else {
                    panic!("one transverse crossing")
                };
                assert!(contact.is_certified_transverse());
                for (curve, location) in [(first, contact.first()), (second, contact.second())] {
                    let parameter = decided(
                        crate::support::under_classified_result(&policy, || location.parameter())
                            .unwrap(),
                    );
                    let point =
                        crate::support::under(&policy, || curve.point_at(&parameter)).unwrap();
                    assert_eq!(point.certainty, CurveCertainty::Certified);
                    for (point, contact) in [
                        (&point.value, contact.point()),
                        (contact.point(), &point.value),
                    ] {
                        let equal = crate::support::under_outcome_classification(&policy, || {
                            point.coincides_with(contact)
                        });
                        assert_eq!(equal.certainty, CurveCertainty::Certified);
                        assert_eq!(equal.value, Classification::Decided(true));
                        for axis in [hypercurve::Axis2::X, hypercurve::Axis2::Y] {
                            let order = crate::support::under_outcome_classified(&policy, || {
                                point.compare_coordinate(contact, axis)
                            })
                            .unwrap();
                            assert_eq!(order.certainty, CurveCertainty::Certified);
                            assert_eq!(
                                order.value,
                                Classification::Decided(std::cmp::Ordering::Equal)
                            );
                        }
                    }
                    let split =
                        crate::support::under(&policy, || curve.split_at(parameter)).unwrap();
                    assert_eq!(split.certainty, CurveCertainty::Certified);
                    let (prefix, tail) = split.value;
                    for endpoint in [prefix.end(), tail.start()] {
                        let equal = crate::support::under_outcome_classification(&policy, || {
                            endpoint.coincides_with(contact.point())
                        });
                        assert_eq!(equal.certainty, CurveCertainty::Certified);
                        assert_eq!(equal.value, Classification::Decided(true));
                    }
                    let other = if std::ptr::eq(curve, first) {
                        second
                    } else {
                        first
                    };
                    for piece in [prefix, tail] {
                        let result =
                            crate::support::under(&policy, || piece.intersect_curve(other))
                                .unwrap();
                        assert_eq!(result.certainty, CurveCertainty::Certified);
                        assert!(result.value.is_complete(), "{:?}", result.value.blockers());
                        let [child] = result.value.contacts() else {
                            panic!("one split contact")
                        };
                        let parameter = decided(
                            crate::support::under_classified_result(&policy, || {
                                child.first().parameter()
                            })
                            .unwrap(),
                        );
                        let point =
                            crate::support::under(&policy, || piece.point_at(&parameter)).unwrap();
                        assert_eq!(point.certainty, CurveCertainty::Certified);
                        let equal = crate::support::under_outcome_classification(&policy, || {
                            point.value.coincides_with(contact.point())
                        });
                        assert_eq!(equal.certainty, CurveCertainty::Certified);
                        assert_eq!(equal.value, Classification::Decided(true));
                    }
                }
                let unequal = crate::support::under_outcome_classification(&policy, || {
                    contact.point().coincides_with(&parabola.start())
                });
                assert_eq!(unequal.certainty, CurveCertainty::Certified);
                assert_eq!(unequal.value, Classification::Decided(false));
                let topology =
                    crate::support::under(&policy, || first.intersection_topology(second)).unwrap();
                assert_eq!(topology.certainty, CurveCertainty::Certified);
                assert!(topology.value.result().is_complete());
            }
        }
    }
}

/// Restrict opposite ends of `x = 4t(1−t)` to isolate the reversed pairing.
/// Recheck the paired endpoints through eight restrictions and intersect
/// fresh subcurves, including an independent degree-five representation.
#[test]
fn native_retraced_overlaps_survive_independent_restriction() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let source = Curve2::try_from(QuadraticBezier2::new(p(0, 0), p(2, 0), p(0, 0))).unwrap();
        let independent = Curve2::try_from(
            RationalBezier2::try_new(vec![p(0, 0), p(2, 0), p(0, 0)], vec![r(1); 3])
                .unwrap()
                .elevated_to_degree(5)
                .unwrap(),
        )
        .unwrap();
        for (first, second) in [
            (&source, &source),
            (&source, &independent),
            (&independent, &source),
        ] {
            let result = crate::support::under(&policy, || first.intersect_curve(second)).unwrap();
            assert_eq!(result.certainty, CurveCertainty::Certified);
            assert!(result.value.is_complete(), "{:?}", result.value.blockers());
            assert!(result.value.contacts().is_empty());
            // x=4t(1-t) has both t=u and t=1-u parameter components.
            // A single identity correspondence cannot be reused on opposite
            // restrictions even though their geometric images coincide.
            let mut restrictions = Vec::new();
            for overlap in result.value.overlaps() {
                if let Some(overlap) = decided(
                    crate::support::under_outcome_classified(&policy, || {
                        overlap
                            .restrict([r(0).into(), q(1, 4).into()], [q(3, 4).into(), r(1).into()])
                    })
                    .unwrap()
                    .into_value(),
                ) {
                    restrictions.push(overlap);
                }
            }
            assert_eq!(restrictions.len(), 1);
            let mut overlap = restrictions.pop().unwrap();
            assert_eq!(overlap.orientation(), CurveOverlapOrientation2::Reversed);
            for _ in 0..8 {
                overlap = decided(
                    crate::support::under_outcome_classified(&policy, || {
                        overlap.restrict(
                            [q(1, 8).into(), q(1, 4).into()],
                            [q(3, 4).into(), q(7, 8).into()],
                        )
                    })
                    .unwrap()
                    .into_value(),
                )
                .unwrap();
                for (a, b) in [
                    (
                        overlap.first_range().start(),
                        overlap.second_range().start(),
                    ),
                    (overlap.first_range().end(), overlap.second_range().end()),
                ] {
                    let a = crate::support::under(&policy, || first.point_at(a))
                        .unwrap()
                        .into_value();
                    let b = crate::support::under(&policy, || second.point_at(b))
                        .unwrap()
                        .into_value();
                    assert!(decided(
                        crate::support::under_outcome_classification(&policy, || a
                            .coincides_with(&b))
                        .value
                    ));
                }
            }
            let a =
                crate::support::under(&policy, || first.subcurve(q(1, 8).into(), q(1, 4).into()))
                    .unwrap()
                    .into_value();
            let b =
                crate::support::under(&policy, || second.subcurve(q(3, 4).into(), q(7, 8).into()))
                    .unwrap()
                    .into_value();
            let fresh = crate::support::under(&policy, || a.intersect_curve(&b)).unwrap();
            assert_eq!(fresh.certainty, CurveCertainty::Certified);
            assert!(fresh.value.is_complete(), "{:?}", fresh.value.blockers());
            assert_eq!(fresh.value.overlaps().len(), 1);
        }
    }
}

/// At (3,0) retain both ordered pairs of visits alongside the overlap of a
/// cubic with itself or its reversal. Require three pieces per operand and
/// complete intersections on replay of the first three.
#[test]
fn native_nodal_overlap_keeps_transverse_parameter_pairs_and_topology() {
    // x=12(2t-1)^2, y=12((2t-1)^3-(2t-1)/4).
    // The diagonal overlap coexists with the ordered visits (1/4,3/4)
    // and (3/4,1/4) to the transverse double point (3,0).
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let source = Curve2::try_from(CubicBezier2::new(
            p(12, -9),
            p(-4, 13),
            p(-4, -13),
            p(12, 9),
        ))
        .unwrap();
        for reversed in [false, true] {
            let second = if reversed {
                crate::support::under(&policy, || source.reversed())
                    .unwrap()
                    .into_value()
            } else {
                source.clone()
            };
            let result =
                crate::support::under(&policy, || source.intersect_curve(&second)).unwrap();
            assert_eq!(result.certainty, CurveCertainty::Certified);
            assert!(result.value.is_complete(), "{:?}", result.value.blockers());
            assert_eq!(result.value.contacts().len(), 2);
            assert_eq!(result.value.overlaps().len(), 1);
            for (a, b) in [(q(1, 4), q(3, 4)), (q(3, 4), q(1, 4))] {
                let b = if reversed { r(1) - b } else { b };
                let contact = result
                    .value
                    .contacts()
                    .iter()
                    .find(|contact| {
                        crate::support::under_outcome_classified(&policy, || {
                            decided(
                                crate::support::under_classified_result(&policy, || {
                                    contact.first().parameter()
                                })
                                .unwrap(),
                            )
                            .compare(&a.clone().into())
                        })
                        .unwrap()
                        .into_value()
                            == Classification::Decided(std::cmp::Ordering::Equal)
                    })
                    .unwrap();
                assert_eq!(
                    crate::support::under_outcome_classified(&policy, || decided(
                        crate::support::under_classified_result(&policy, || contact
                            .second()
                            .parameter())
                        .unwrap()
                    )
                    .compare(&b.into()))
                    .unwrap()
                    .into_value(),
                    Classification::Decided(std::cmp::Ordering::Equal)
                );
                assert!(contact.is_certified_transverse());
                assert!(decided(
                    crate::support::under_outcome_classification(&policy, || contact
                        .point()
                        .coincides_with(&p(3, 0).into()))
                    .value
                ));
            }
            let topology =
                crate::support::under(&policy, || source.intersection_topology(&second)).unwrap();
            assert_eq!(topology.certainty, CurveCertainty::Certified);
            assert!(topology.value.result().is_complete());
            assert_eq!(topology.value.first().len(), 3);
            assert_eq!(topology.value.second().len(), 3);
            for piece in topology.value.first() {
                let replay =
                    crate::support::under(&policy, || piece.intersect_curve(&second)).unwrap();
                assert_eq!(replay.certainty, CurveCertainty::Certified);
                assert!(replay.value.is_complete(), "{:?}", replay.value.blockers());
            }
        }
    }
}

/// On the authored knot interval `[2, 6]`, recover the nodal parameter pairs
/// (3,5) and (5,3) for cubic B-spline and NURBS operands in either order.
/// Evaluate both locations of each contact.
#[test]
fn native_nodal_spline_contacts_retain_authored_charts() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let controls = vec![p(12, -9), p(-4, 13), p(-4, -13), p(12, 9)];
        let knots = [2, 2, 2, 2, 6, 6, 6, 6].map(r).to_vec();
        let polynomial = crate::support::under(&policy, || {
            Curve2::try_polynomial_bspline(3, controls.clone(), knots.clone())
        })
        .unwrap()
        .into_value();
        let rational = crate::support::under(&policy, || {
            Curve2::try_nurbs(3, controls, vec![r(1); 4], knots)
        })
        .unwrap()
        .into_value();
        for (a, b) in [(&polynomial, &rational), (&rational, &polynomial)] {
            let result = crate::support::under(&policy, || a.intersect_curve(b)).unwrap();
            assert_eq!(result.certainty, CurveCertainty::Certified);
            assert!(result.value.is_complete(), "{:?}", result.value.blockers());
            assert_eq!(result.value.contacts().len(), 2);
            for expected in [(3, 5), (5, 3)] {
                let contact = result
                    .value
                    .contacts()
                    .iter()
                    .find(|contact| {
                        crate::support::under_outcome_classified(&policy, || {
                            decided(
                                crate::support::under_classified_result(&policy, || {
                                    contact.first().parameter()
                                })
                                .unwrap(),
                            )
                            .compare(&r(expected.0).into())
                        })
                        .unwrap()
                        .into_value()
                            == Classification::Decided(std::cmp::Ordering::Equal)
                    })
                    .unwrap();
                let first = decided(
                    crate::support::under_classified_result(&policy, || {
                        contact.first().parameter()
                    })
                    .unwrap(),
                );
                let second = decided(
                    crate::support::under_classified_result(&policy, || {
                        contact.second().parameter()
                    })
                    .unwrap(),
                );
                assert_eq!(
                    crate::support::under_outcome_classified(&policy, || second
                        .compare(&r(expected.1).into()))
                    .unwrap()
                    .into_value(),
                    Classification::Decided(std::cmp::Ordering::Equal)
                );
                for (curve, parameter) in [(a, first), (b, second)] {
                    let point =
                        crate::support::under(&policy, || curve.point_at(&parameter)).unwrap();
                    assert_eq!(point.certainty, CurveCertainty::Certified);
                    assert!(decided(
                        crate::support::under_outcome_classification(&policy, || point
                            .value
                            .coincides_with(contact.point()))
                        .value
                    ));
                }
            }
        }
    }
}

/// Split a retraced quadratic at √(1/2). Require one overlap and one contact,
/// check paired range ends, then re-intersect the pieces in both orders.
#[test]
fn retained_retraced_domains_retain_every_parameter_component() {
    let selecting = Curve2::try_from(QuadraticBezier2::new(p(0, 0), p(0, 0), p(1, 0))).unwrap();
    let crossing = Curve2::try_from(
        LineSeg2::try_new(Point2::new(q(1, 2), r(-1)), Point2::new(q(1, 2), r(1))).unwrap(),
    )
    .unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let selected = crate::support::under(&policy, || selecting.intersect_curve(&crossing))
            .unwrap()
            .into_value();
        let cut = decided(
            crate::support::under_classified_result(&policy, || {
                selected.contacts()[0].first().parameter()
            })
            .unwrap(),
        );
        let source = Curve2::try_from(QuadraticBezier2::new(p(0, 0), p(2, 0), p(0, 0))).unwrap();
        let (first, second) = crate::support::under(&policy, || source.split_at(cut))
            .unwrap()
            .into_value();
        let result = crate::support::under(&policy, || first.intersect_curve(&second))
            .unwrap()
            .into_value();
        // Both domains contain the segment from zero to 4s(1-s). The
        // anti-diagonal gives its correspondence; the diagonal also retains
        // the selected common endpoint as a distinct parameter pair.
        assert!(result.is_complete(), "{:?}", result.blockers());
        assert_eq!(result.overlaps().len(), 1);
        assert_eq!(result.contacts().len(), 1);
        for overlap in result.overlaps() {
            for (a, b) in [
                (
                    overlap.first_range().start(),
                    overlap.second_range().start(),
                ),
                (overlap.first_range().end(), overlap.second_range().end()),
            ] {
                let a = crate::support::under(&policy, || first.point_at(a)).unwrap();
                let b = crate::support::under(&policy, || second.point_at(b)).unwrap();
                assert_eq!(a.certainty, CurveCertainty::Certified);
                assert_eq!(b.certainty, CurveCertainty::Certified);
                assert_eq!(
                    crate::support::under_outcome_classification(&policy, || a
                        .value
                        .coincides_with(&b.value))
                    .value,
                    Classification::Decided(true)
                );
            }
        }
        for (a, b) in [(&first, &second), (&second, &first)] {
            let topology = crate::support::under(&policy, || a.intersection_topology(b)).unwrap();
            assert_eq!(topology.certainty, CurveCertainty::Certified);
            assert!(topology.value.result().is_complete());
            for piece in topology.value.first() {
                let replay = crate::support::under(&policy, || piece.intersect_curve(b)).unwrap();
                assert_eq!(replay.certainty, CurveCertainty::Certified);
                assert!(replay.value.is_complete(), "{:?}", replay.value.blockers());
            }
        }
    }
}

/// A line and its clone must share one equally oriented overlap with no
/// isolated contacts. Require one piece per operand and replay the overlap.
#[test]
fn top_level_shared_component_retains_certified_overlap() {
    let first = Curve2::try_from(LineSeg2::try_new(p(0, 0), p(2, 0)).unwrap()).unwrap();
    let second = first.clone();
    let topology = first.intersection_topology(&second).unwrap();
    let evidence = topology.result();

    assert!(evidence.is_complete());
    assert!(!evidence.is_disjoint());
    assert!(evidence.contacts().is_empty());
    assert!(evidence.blockers().is_empty());
    assert_eq!(evidence.overlaps().len(), 1);
    assert_eq!(
        evidence.overlaps()[0].orientation(),
        CurveOverlapOrientation2::Same
    );
    assert_eq!(topology.first().len() + topology.second().len(), 2);
    assert_pieces_share_one_overlap(
        &topology.first()[0],
        &topology.second()[0],
        &PredicatePolicy::STRICT,
    );
}

/// Rebuild a degree-five elevation from homogeneous controls. Require one
/// same-direction overlap covering both full domains of the rebuilt curve
/// and the weighted quadratic.
#[test]
fn independently_rebuilt_degree_elevated_rational_image_is_a_complete_overlap() {
    let base =
        RationalBezier2::try_new(vec![p(0, 0), p(2, 3), p(4, 0)], vec![r(1), r(2), r(1)]).unwrap();
    let elevated = base.elevated_to_degree(5).unwrap();
    let independent = decided(
        crate::support::under_classified_result(&PredicatePolicy::STRICT, || {
            RationalBezier2::from_homogeneous_controls(elevated.homogeneous_controls().to_vec())
        })
        .unwrap(),
    );
    let first = Curve2::try_from(base).unwrap();
    let second = Curve2::try_from(independent).unwrap();

    let evidence = first.intersect_curve(&second).unwrap();

    assert!(evidence.is_complete(), "{:?}", evidence.blockers());
    assert_eq!(evidence.overlaps().len(), 1);
    assert_eq!(
        evidence.overlaps()[0]
            .first_range()
            .start()
            .scalar()
            .unwrap(),
        &Real::zero()
    );
    assert_eq!(
        evidence.overlaps()[0].first_range().end().scalar().unwrap(),
        &Real::one()
    );
    assert_eq!(
        evidence.overlaps()[0]
            .second_range()
            .start()
            .scalar()
            .unwrap(),
        &Real::zero()
    );
    assert_eq!(
        evidence.overlaps()[0]
            .second_range()
            .end()
            .scalar()
            .unwrap(),
        &Real::one()
    );
    assert_eq!(
        evidence.overlaps()[0].orientation(),
        CurveOverlapOrientation2::Same
    );
}

/// Compare the first and last three quarters of a weighted cubic. Check the
/// local overlap ranges `[1/3, 1]` and `[0, 2/3]`, then replay the overlap
/// on the two matching pieces.
#[test]
fn top_level_partial_nonlinear_overlap_splits_at_retained_ranges() {
    let policy = PredicatePolicy::STRICT;
    let source = RationalBezier2::try_new(
        vec![p(0, 0), p(1, 3), p(3, 3), p(4, 0)],
        vec![r(1), r(2), r(3), r(4)],
    )
    .unwrap();
    let first_curve = decided(
        crate::support::under_classified_result(&policy, || {
            source.subcurve_between_exact(&Real::zero(), &q(3, 4))
        })
        .unwrap(),
    );
    let second_curve = decided(
        crate::support::under_classified_result(&policy, || {
            source.subcurve_between_exact(&q(1, 4), &Real::one())
        })
        .unwrap(),
    );
    let first = Curve2::try_from(CurveGeometry2::RationalBezier(first_curve)).unwrap();
    let second = Curve2::try_from(CurveGeometry2::RationalBezier(second_curve)).unwrap();

    let topology = crate::support::under(&policy, || first.intersection_topology(&second))
        .unwrap()
        .into_value();
    let evidence = topology.result();
    assert!(evidence.is_complete(), "{:?}", evidence.blockers());
    assert!(evidence.contacts().is_empty());
    assert_eq!(evidence.overlaps().len(), 1);
    let overlap = &evidence.overlaps()[0];
    assert_eq!(overlap.first_span_index(), 0);
    assert_eq!(overlap.second_span_index(), 0);
    assert_eq!(overlap.first_range().start().scalar().unwrap(), &q(1, 3));
    assert_eq!(overlap.first_range().end().scalar().unwrap(), &Real::one());
    assert_eq!(
        overlap.second_range().start().scalar().unwrap(),
        &Real::zero()
    );
    assert_eq!(overlap.second_range().end().scalar().unwrap(), &q(2, 3));

    assert_eq!(topology.first().len(), 2);
    assert_eq!(topology.second().len(), 2);
    assert_pieces_share_one_overlap(&topology.first()[1], &topology.second()[0], &policy);
}

/// For `x = (t + t²)/2`, retain the algebraic parameter at x = 1/2 where
/// a linear overlap starts. Only the quadratic should split in either curve
/// or path topology.
#[test]
fn top_level_line_image_overlap_preserves_algebraic_split_boundary() {
    let first = Curve2::try_from(CurveGeometry2::RationalBezier(
        RationalBezier2::try_new(
            vec![p(0, 0), Point2::new(q(1, 4), r(0)), p(1, 0)],
            vec![r(1), r(1), r(1)],
        )
        .unwrap(),
    ))
    .unwrap();
    let second = Curve2::try_from(CurveGeometry2::RationalBezier(
        RationalBezier2::try_new(vec![Point2::new(q(1, 2), r(0)), p(1, 0)], vec![r(1), r(1)])
            .unwrap(),
    ))
    .unwrap();

    let topology = first.intersection_topology(&second).unwrap();
    let evidence = topology.result();
    assert!(evidence.is_complete(), "{:?}", evidence.blockers());
    assert_eq!(evidence.overlaps().len(), 1);
    assert!(matches!(
        evidence.overlaps()[0]
            .first_range()
            .start()
            .as_bezier_parameter(),
        Some(BezierParameter2::Algebraic(_))
    ));

    assert_eq!(topology.first().len(), 2);
    assert!(decided(
        crate::support::under_outcome_classification(&PredicatePolicy::STRICT, || topology.first()
            [1]
        .start()
        .coincides_with(&Point2::new(q(1, 2), r(0)).into()))
        .value
    ));
    assert_eq!(topology.second().len(), 1);
    assert_eq!(topology.first().len() + topology.second().len(), 3);

    let first_path = CurvePath2::try_new(vec![first]).unwrap();
    let second_path = CurvePath2::try_new(vec![second]).unwrap();
    let path_topology = first_path.intersection_topology(&second_path).unwrap();
    assert_eq!(path_topology.first()[0].curves().len(), 2);
    assert_eq!(path_topology.second()[0].curves().len(), 1);
}

/// Join a unit square to a rectangle below its right half. The shared edge
/// starts at an algebraic parameter on the square. Require a single boundary
/// loop after strict union.
#[test]
fn promoted_region_boolean_consumes_algebraic_line_image_overlap_boundary() {
    let parameterized_bottom = Curve2::try_from(CurveGeometry2::RationalBezier(
        RationalBezier2::try_new(
            vec![p(0, 0), Point2::new(q(1, 4), r(0)), p(1, 0)],
            vec![r(1), r(1), r(1)],
        )
        .unwrap(),
    ))
    .unwrap();
    let first = CurvePath2::try_new(vec![
        parameterized_bottom,
        Curve2::try_from(LineSeg2::try_new(p(1, 0), p(1, 1)).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(1, 1), p(0, 1)).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(0, 1), p(0, 0)).unwrap()).unwrap(),
    ])
    .unwrap();
    let second = CurvePath2::try_new(vec![
        Curve2::try_from(
            LineSeg2::try_new(Point2::new(q(1, 2), r(0)), Point2::new(q(1, 2), r(-1))).unwrap(),
        )
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(Point2::new(q(1, 2), r(-1)), p(1, -1)).unwrap())
            .unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(1, -1), p(1, 0)).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(1, 0), Point2::new(q(1, 2), r(0))).unwrap()).unwrap(),
    ])
    .unwrap();

    let evidence = first.intersect_path(&second).unwrap();
    assert!(evidence.is_complete(), "{:?}", evidence.blockers());
    assert_eq!(evidence.overlaps().len(), 1);
    assert!(matches!(
        evidence.overlaps()[0]
            .overlap()
            .first_range()
            .start()
            .as_bezier_parameter(),
        Some(BezierParameter2::Algebraic(_))
    ));

    let region = boolean_paths(&first, &second, BooleanOp::Union, &PredicatePolicy::STRICT);
    assert_eq!(region.boundary_loops().len(), 1);
}

/// Unite regions sharing a parabolic arc with different parameterizations.
/// Check the algebraic overlap start on the reversed quartic and certify
/// boundary export retaining at least one piece without direct geometry.
#[test]
fn promoted_region_boolean_consumes_irrational_polynomial_graph_overlap() {
    let partial_parabola = Curve2::try_from(CurveGeometry2::RationalBezier(
        RationalBezier2::try_new(
            vec![
                Point2::new(q(1, 2), q(1, 4)),
                Point2::new(q(3, 4), q(1, 2)),
                p(1, 1),
            ],
            vec![r(1), r(1), r(1)],
        )
        .unwrap(),
    ))
    .unwrap();
    let nonlinear_parabola = RationalBezier2::try_new(
        vec![
            p(0, 0),
            Point2::new(q(1, 8), r(0)),
            Point2::new(q(1, 3), q(1, 24)),
            Point2::new(q(5, 8), q(1, 4)),
            p(1, 1),
        ],
        vec![r(1); 5],
    )
    .unwrap();
    let first = CurvePath2::try_new(vec![
        partial_parabola,
        Curve2::try_from(LineSeg2::try_new(p(1, 1), Point2::new(q(1, 2), q(1, 4))).unwrap())
            .unwrap(),
    ])
    .unwrap();
    let second = CurvePath2::try_new(vec![
        Curve2::try_from(CurveGeometry2::RationalBezier(
            nonlinear_parabola.reversed().unwrap(),
        ))
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(0, 0), p(0, -1)).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(0, -1), p(1, -1)).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(1, -1), p(1, 1)).unwrap()).unwrap(),
    ])
    .unwrap();

    let evidence = first.intersect_path(&second).unwrap();
    assert!(evidence.is_complete(), "{:?}", evidence.blockers());
    assert_eq!(evidence.overlaps().len(), 1);
    assert!(matches!(
        evidence.overlaps()[0]
            .overlap()
            .second_range()
            .start()
            .as_bezier_parameter(),
        Some(BezierParameter2::Algebraic(_))
    ));

    let region = boolean_paths(&first, &second, BooleanOp::Union, &PredicatePolicy::STRICT);
    let exported =
        crate::support::under(&PredicatePolicy::STRICT, || region.boundary_paths()).unwrap();
    assert_eq!(exported.certainty, hypercurve::CurveCertainty::Certified);
    let paths = exported.value;
    assert!(
        paths
            .iter()
            .flat_map(|path| path.curves())
            .any(|curve| curve.geometry().is_none())
    );
}

/// Promote two rectangles with terminally equal symbolic widths. Strict
/// union must block at the Boolean. The authorized terminal must produce
/// one loop and report its use.
#[test]
fn region_boolean_reports_terminal_use_after_explicit_path_promotion() {
    let (first_x, second_x) = support::terminally_equal_pair(Real::pi() + Real::e());
    let first = symbolic_rectangle_path(first_x);
    let second = symbolic_rectangle_path(second_x);
    let approximate = PredicatePolicy::APPROXIMATE_512;

    let strict_first = path_region(&first, &PredicatePolicy::STRICT);
    let strict_second = path_region(&second, &PredicatePolicy::STRICT);
    let strict = crate::support::under(&PredicatePolicy::STRICT, || {
        strict_first.boolean_region(&strict_second, BooleanOp::Union)
    })
    .unwrap_err();
    assert!(matches!(
        strict,
        ExactCurveError::Blocked(blocker)
            if blocker.operation() == CurveOperation2::Boolean
    ));

    let approximate_first = path_region(&first, &approximate);
    let approximate_second = path_region(&second, &approximate);
    let region = crate::support::under(&approximate, || {
        approximate_first.boolean_region(&approximate_second, BooleanOp::Union)
    })
    .expect("region Boolean must report the shared terminal");
    assert_eq!(region.certainty, CurveCertainty::Approximate512Consumed);
    assert_eq!(region.value.boundary_loops().len(), 1);
}

/// Check both local ranges and the two pieces per operand for overlapping
/// cubic trims. Reversing the second trim must change its overlap to run
/// from 1 to 1/3.
#[test]
fn top_level_polynomial_trims_reuse_certified_source_lineage() {
    let source = Curve2::try_from(CurveGeometry2::CubicBezier(CubicBezier2::new(
        p(0, 0),
        p(1, 3),
        p(3, 3),
        p(4, 0),
    )))
    .unwrap();
    let first = source
        .subcurve(Real::zero().into(), q(3, 4).into())
        .unwrap();
    let second = source.subcurve(q(1, 4).into(), Real::one().into()).unwrap();

    let topology = first.intersection_topology(&second).unwrap();
    let evidence = topology.result();
    assert!(evidence.is_complete(), "{:?}", evidence.blockers());
    assert_eq!(evidence.overlaps().len(), 1);
    assert_eq!(
        evidence.overlaps()[0]
            .first_range()
            .start()
            .scalar()
            .unwrap(),
        &q(1, 3)
    );
    assert_eq!(
        evidence.overlaps()[0].first_range().end().scalar().unwrap(),
        &Real::one()
    );
    assert_eq!(
        evidence.overlaps()[0]
            .second_range()
            .start()
            .scalar()
            .unwrap(),
        &Real::zero()
    );
    assert_eq!(
        evidence.overlaps()[0]
            .second_range()
            .end()
            .scalar()
            .unwrap(),
        &q(2, 3)
    );
    assert_eq!(topology.first().len(), 2);
    assert_eq!(topology.second().len(), 2);

    let reversed = second.reversed().unwrap();
    let reversed_evidence = first.intersect_curve(&reversed).unwrap();
    assert!(reversed_evidence.is_complete());
    assert_eq!(reversed_evidence.overlaps().len(), 1);
    assert_eq!(
        reversed_evidence.overlaps()[0]
            .second_range()
            .scalar_endpoints(),
        Some((&Real::one(), &q(1, 3)))
    );
    assert_eq!(
        reversed_evidence.overlaps()[0].orientation(),
        CurveOverlapOrientation2::Reversed
    );
}

/// Two horizontal unit segments separated vertically by two must yield a
/// complete disjoint result with no contacts or blockers.
#[test]
fn top_level_disjoint_curves_produce_a_complete_empty_evidence() {
    let first = Curve2::try_from(LineSeg2::try_new(p(0, 0), p(1, 0)).unwrap()).unwrap();
    let second = Curve2::try_from(LineSeg2::try_new(p(0, 2), p(1, 2)).unwrap()).unwrap();
    let evidence = first.intersect_curve(&second).unwrap();

    assert!(evidence.is_complete());
    assert!(evidence.is_disjoint());
    assert!(evidence.contacts().is_empty());
    assert!(evidence.blockers().is_empty());
}

/// Across four span pairs of two radius-five semicircles, retain only the
/// crossing at (4,3) with scalar local parameters on both operands.
#[test]
fn top_level_arc_dispatch_filters_circle_witnesses_and_retains_exact_parameters() {
    let first =
        Curve2::try_from(CircularArc2::try_from_center(p(5, 0), p(-5, 0), p(0, 0), false).unwrap())
            .unwrap();
    let second =
        Curve2::try_from(CircularArc2::try_from_center(p(3, 0), p(13, 0), p(8, 0), true).unwrap())
            .unwrap();
    let topology = first.intersection_topology(&second).unwrap();
    let evidence = topology.result();
    assert_eq!(evidence.span_pair_count(), 4);

    assert!(evidence.is_complete());
    assert_eq!(evidence.contacts().len(), 1);
    let contact = &evidence.contacts()[0];
    assert!(contact.first().local_parameter().scalar().is_some());
    assert!(contact.second().local_parameter().scalar().is_some());
    assert!(matches!((contact.point()).coordinates(), Some(point) if point == &p(4, 3)));
    assert_eq!(topology.result().contacts().len(), 1);
}

/// Hide a zero in the arc center. Require a qualified single contact for
/// curve, topology and path queries. Strict retries must still block on sign
/// after approximate use of the arc.
#[test]
fn curve_and_path_intersections_report_terminal_use_without_upgrading_arc_caches() {
    let (arc, line) = semicircle::ambiguous_semicircle_and_line();

    let approximate = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
        arc.intersect_curve(&line)
    })
    .expect("the authorized terminal must resolve the ambiguous semicircle");
    assert_eq!(
        approximate.certainty,
        CurveCertainty::Approximate512Consumed
    );
    assert!(approximate.value.is_complete());
    assert_eq!(approximate.value.contacts().len(), 1);
    assert!(
        (approximate.value.contacts()[0].point())
            .coordinates()
            .is_some()
    );

    let strict =
        crate::support::under(&PredicatePolicy::STRICT, || arc.intersect_curve(&line)).unwrap_err();
    assert!(matches!(
        strict,
        ExactCurveError::Blocked(blocker)
            if blocker.operation() == CurveOperation2::Intersection
                && blocker.reason() == UncertaintyReason::RealSign
    ));

    let topology = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
        arc.intersection_topology(&line)
    })
    .expect("topology must replay the authorized terminal from retained arc facts");
    assert_eq!(topology.certainty, CurveCertainty::Approximate512Consumed);
    assert!(topology.value.result().is_complete());
    assert_eq!(topology.value.result().contacts().len(), 1);

    let arc_path = CurvePath2::try_new(vec![arc]).unwrap();
    let line_path = CurvePath2::try_new(vec![line]).unwrap();
    let path_result = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
        arc_path.intersect_path(&line_path)
    })
    .expect("path intersection must preserve terminal certainty");
    assert_eq!(
        path_result.certainty,
        CurveCertainty::Approximate512Consumed
    );
    assert!(path_result.value.is_complete());
    assert_eq!(path_result.value.contacts().len(), 1);

    let strict_path = crate::support::under(&PredicatePolicy::STRICT, || {
        arc_path.intersection_topology(&line_path)
    })
    .unwrap_err();
    assert!(matches!(
        strict_path,
        ExactCurveError::Blocked(blocker)
            if blocker.operation() == CurveOperation2::Intersection
                && blocker.reason() == UncertaintyReason::RealSign
    ));
}

/// Intersect x = 4 with an upper semicircle at (4,3). Keep the line parameter
/// 7/8 and a scalar local arc parameter in either operand order. Check the
/// split counts for the line-first query.
#[test]
fn native_line_arc_dispatch_preserves_operand_order_and_exact_parameters() {
    let line = Curve2::try_from(LineSeg2::try_new(p(4, -4), p(4, 4)).unwrap()).unwrap();
    let arc =
        Curve2::try_from(CircularArc2::try_from_center(p(5, 0), p(-5, 0), p(0, 0), false).unwrap())
            .unwrap();
    let policy = PredicatePolicy::STRICT;

    let topology = crate::support::under(&policy, || line.intersection_topology(&arc))
        .unwrap()
        .into_value();
    let evidence = topology.result();
    assert_eq!(evidence.span_pair_count(), 2);
    assert!(evidence.is_complete());
    assert_eq!(evidence.contacts().len(), 1);
    assert_eq!(
        decided(
            crate::support::under_classified_result(&PredicatePolicy::STRICT, || evidence
                .contacts()[0]
                .first()
                .parameter())
            .unwrap()
        )
        .scalar()
        .cloned(),
        Some(q(7, 8))
    );
    assert!(
        evidence.contacts()[0]
            .second()
            .local_parameter()
            .scalar()
            .is_some()
    );
    assert!(
        matches!((evidence.contacts()[0].point()).coordinates(), Some(point) if point == &p(4, 3))
    );
    assert_eq!(topology.first().len(), 2);
    assert_eq!(topology.second().len(), 2);

    let reversed_evidence = crate::support::under(&policy, || arc.intersect_curve(&line))
        .unwrap()
        .into_value();
    assert_eq!(reversed_evidence.contacts().len(), 1);
    assert!(
        reversed_evidence.contacts()[0]
            .first()
            .local_parameter()
            .scalar()
            .is_some()
    );
    assert_eq!(
        decided(
            crate::support::under_classified_result(&PredicatePolicy::STRICT, || reversed_evidence
                .contacts()[0]
                .second()
                .parameter())
            .unwrap()
        )
        .scalar()
        .cloned(),
        Some(q(7, 8))
    );
}

/// The east endpoint is isolated from the shared west-to-south quarter-circle.
/// Both operand orders must account for it before publishing a complete result.
#[test]
fn same_circle_overlap_preserves_the_separate_endpoint() {
    let major = CircularArc2::try_from_center(p(1, 0), p(0, -1), p(0, 0), false).unwrap();
    let lower = CircularArc2::try_from_center(p(-1, 0), p(1, 0), p(0, 0), false).unwrap();
    for (first, second) in [(&major, &lower), (&lower, &major)] {
        let hypercurve::ArcArcIntersection::OverlapAndPoint { overlap, point } =
            first.intersect_arc(second).unwrap()
        else {
            panic!("expected a common quarter-circle and the isolated east endpoint");
        };
        assert_eq!(point.point, p(1, 0));
        assert_eq!(point.kind, hypercurve::IntersectionKind::Endpoint);
        assert_eq!(overlap.segment.start(), &p(-1, 0));
        assert_eq!(overlap.segment.end(), &p(0, -1));
        for (arc, range, isolated) in [
            (first, overlap.a_range, point.a_param),
            (second, overlap.b_range, point.b_param),
        ] {
            assert_eq!(
                arc.point_at_sweep_fraction(range.start()).unwrap(),
                p(-1, 0)
            );
            assert_eq!(arc.point_at_sweep_fraction(range.end()).unwrap(), p(0, -1));
            assert_eq!(arc.point_at_sweep_fraction(&isolated).unwrap(), p(1, 0));
        }
        let first = Curve2::try_from(first.clone()).unwrap();
        let second = Curve2::try_from(second.clone()).unwrap();
        let result =
            support::under(&PredicatePolicy::STRICT, || first.intersect_curve(&second)).unwrap();
        assert_eq!(result.certainty, CurveCertainty::Certified);
        let evidence = result.value;
        assert!(evidence.is_complete());
        let [overlap] = evidence.overlaps() else {
            panic!("expected the west-to-south quarter-circle");
        };
        assert_eq!(overlap.orientation(), CurveOverlapOrientation2::Same);
        for (curve, index, range) in [
            (&first, overlap.first_span_index(), overlap.first_range()),
            (&second, overlap.second_span_index(), overlap.second_range()),
        ] {
            for (local, expected) in [(range.start(), p(-1, 0)), (range.end(), p(0, -1))] {
                let parameter = curve.parameter_from_span(index, local).unwrap();
                let point = curve.point_at(&parameter).unwrap();
                assert!(point.coincides_with(&expected.into()).unwrap());
            }
        }
        assert_eq!(evidence.contacts().len(), 3);
        for expected in [p(-1, 0), p(0, -1), p(1, 0)] {
            let expected = expected.into();
            assert!(
                evidence
                    .contacts()
                    .iter()
                    .any(|contact| { contact.point().coincides_with(&expected).unwrap() })
            );
        }
    }
}

/// The seam of two coincident full turns represents both ends of their overlap.
#[test]
fn native_full_turn_shared_seam() {
    let circle = CircularArc2::try_from_center(p(1, 0), p(1, 0), p(0, 0), false).unwrap();
    for other in [circle.clone(), circle.reversed().unwrap()] {
        let hypercurve::ArcArcIntersection::Overlap {
            segment,
            a_range,
            b_range,
        } = circle.intersect_arc(&other).unwrap()
        else {
            panic!("expected the full unit circle");
        };
        assert_eq!(segment.start(), circle.start());
        assert_eq!(segment.end(), circle.end());
        assert_eq!(segment.is_clockwise(), circle.is_clockwise());
        assert_eq!((a_range.start(), a_range.end()), (&r(0), &r(1)));
        let (start, end) = if other.is_clockwise() { (1, 0) } else { (0, 1) };
        assert_eq!((b_range.start(), b_range.end()), (&r(start), &r(end)));
    }
}

/// A seam off the axes yields non-quarter angular fractions. Query both directed
/// source charts and reuse those values to evaluate every returned endpoint.
#[test]
fn native_full_turn_noncardinal_seams_replay_on_both_sources() {
    let a = CircularArc2::try_from_center(p(5, 0), p(5, 0), p(0, 0), false).unwrap();
    let b = CircularArc2::try_from_center(p(3, 4), p(3, 4), p(0, 0), true).unwrap();
    let hypercurve::ArcArcIntersection::TwoOverlaps(parts) = a.intersect_arc(&b).unwrap() else {
        panic!("expected paired ranges at the two distinct seams");
    };
    let first_cut = a.sweep_fraction(b.start()).unwrap();
    let second_cut = b.sweep_fraction(a.start()).unwrap();
    let [first, second] = parts.as_ref();
    assert_eq!(first.a_range.start(), &r(0));
    assert_eq!(first.a_range.end(), &first_cut);
    assert_eq!(second.a_range.start(), &first_cut);
    assert_eq!(second.a_range.end(), &r(1));
    assert_eq!(first.b_range.start(), &second_cut);
    assert_eq!(first.b_range.end(), &r(0));
    assert_eq!(second.b_range.start(), &r(1));
    assert_eq!(second.b_range.end(), &second_cut);
    for part in parts.iter() {
        for (source, range) in [(&a, &part.a_range), (&b, &part.b_range)] {
            assert_eq!(
                source.point_at_sweep_fraction(range.start()).unwrap(),
                *part.segment.start()
            );
            assert_eq!(
                source.point_at_sweep_fraction(range.end()).unwrap(),
                *part.segment.end()
            );
        }
    }
}

/// The two syntactically different seam coordinates have a certified zero
/// difference. They must close the same full turn and retain both chart ends.
#[test]
fn native_full_turn_geometrically_equal_seam() {
    let zero = support::proved_trigonometric_zero();
    let seam = Point2::new(r(1), zero);
    assert_ne!(seam, p(1, 0));
    let a = CircularArc2::try_from_center(p(1, 0), seam, p(0, 0), false).unwrap();
    let b = CircularArc2::try_from_center(p(1, 0), p(1, 0), p(0, 0), false).unwrap();
    let outcome = support::under(&PredicatePolicy::STRICT, || a.intersect_arc(&b)).unwrap();
    assert_eq!(outcome.certainty, CurveCertainty::Certified);
    let hypercurve::ArcArcIntersection::Overlap {
        a_range, b_range, ..
    } = outcome.value
    else {
        panic!("expected a certified common full turn");
    };
    assert_eq!((a_range.start(), a_range.end()), (&r(0), &r(1)));
    assert_eq!(a_range, b_range);
}

/// Cardinal points in counterclockwise quarter-turn order.
fn cardinal(index: i32) -> Point2 {
    match index.rem_euclid(4) {
        0 => p(1, 0),
        1 => p(0, 1),
        2 => p(-1, 0),
        _ => p(0, -1),
    }
}

/// Walk the common open quarter-arcs, coalescing neighbors only while their
/// endpoint parameters agree on both charts. The integer bounds count steps
/// along the original operands.
fn common_quarter_ranges(a_steps: i32, b_origin: i32, b_steps: i32) -> Vec<[i32; 4]> {
    let mut result: Vec<[i32; 4]> = Vec::new();
    for i in 0..a_steps.abs() {
        let a_edge = (i * a_steps.signum(), (i + 1) * a_steps.signum());
        for j in 0..b_steps.abs() {
            let b_edge = (
                b_origin + j * b_steps.signum(),
                b_origin + (j + 1) * b_steps.signum(),
            );
            let (start, end) = if a_steps.signum() == b_steps.signum() {
                if (a_edge.0 - b_edge.0).rem_euclid(4) != 0 {
                    continue;
                }
                (j, j + 1)
            } else {
                if (a_edge.0 - b_edge.1).rem_euclid(4) != 0 {
                    continue;
                }
                (j + 1, j)
            };
            if let Some(last) = result.last_mut()
                && last[1] == i
                && last[3] == start
            {
                last[1] = i + 1;
                last[3] = end;
            } else {
                result.push([i, i + 1, start, end]);
            }
        }
    }
    result
}

/// Intersect all signed cardinal sweeps. Compare shared edges and isolated
/// vertices independently, including each location in both directed charts.
#[test]
fn native_circle_ranges_and_points_match_quarter_arc_incidence() {
    use hypercurve::ArcArcIntersection;
    let arc = |origin: i32, steps: i32| {
        CircularArc2::try_from_center(
            cardinal(origin),
            cardinal(origin + steps),
            p(0, 0),
            steps < 0,
        )
        .unwrap()
    };
    let steps = [-4_i32, -3, -2, -1, 1, 2, 3, 4];
    for a_steps in steps {
        let a = arc(0, a_steps);
        for b_steps in steps {
            for origin in 0..4 {
                let expected = common_quarter_ranges(a_steps, origin, b_steps);
                let mut isolated = Vec::new();
                for i in 0..=a_steps.abs() {
                    if expected
                        .iter()
                        .any(|range| (range[0]..=range[1]).any(|k| (i - k).rem_euclid(4) == 0))
                    {
                        continue;
                    }
                    for j in 0..=b_steps.abs() {
                        if (i * a_steps.signum() - origin - j * b_steps.signum()).rem_euclid(4) == 0
                        {
                            isolated.push((
                                cardinal(i * a_steps.signum()),
                                q(i, a_steps.abs()),
                                q(j, b_steps.abs()),
                            ));
                        }
                    }
                }
                let b = arc(origin, b_steps);
                for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                    let outcome = support::under(&policy, || a.intersect_arc(&b)).unwrap();
                    assert_eq!(outcome.certainty, CurveCertainty::Certified);
                    let mut hits = Vec::new();
                    let parts = match outcome.value {
                        ArcArcIntersection::None => vec![],
                        ArcArcIntersection::Point(point) => {
                            hits.push(point);
                            vec![]
                        }
                        ArcArcIntersection::TwoPoints { first, second } => {
                            hits.extend([first, second]);
                            vec![]
                        }
                        ArcArcIntersection::OverlapAndPoint { overlap, point } => {
                            hits.push(point);
                            vec![(overlap.segment, overlap.a_range, overlap.b_range)]
                        }
                        ArcArcIntersection::Overlap {
                            segment,
                            a_range,
                            b_range,
                        } => vec![(segment, a_range, b_range)],
                        ArcArcIntersection::TwoOverlaps(parts) => parts
                            .into_iter()
                            .map(|part| (part.segment, part.a_range, part.b_range))
                            .collect(),
                        other => panic!("a={a_steps}, b={origin}+{b_steps}: {other:?}"),
                    };
                    assert_eq!(
                        hits.len(),
                        isolated.len(),
                        "a={a_steps}, b={origin}+{b_steps}"
                    );
                    for (point, a_param, b_param) in &isolated {
                        assert!(hits.iter().any(|hit| hit.kind
                            == hypercurve::IntersectionKind::Endpoint
                            && hit.point == *point
                            && hit.a_param == *a_param
                            && hit.b_param == *b_param));
                    }
                    assert_eq!(parts.len(), expected.len());
                    for ((segment, a_range, b_range), &[lo, hi, paired_start, paired_end]) in
                        parts.iter().zip(&expected)
                    {
                        assert_eq!(segment.start(), &cardinal(a_steps.signum() * lo));
                        assert_eq!(segment.end(), &cardinal(a_steps.signum() * hi));
                        assert_eq!(segment.center(), a.center());
                        assert_eq!(segment.radius_squared(), r(1));
                        assert_eq!(segment.is_clockwise(), a_steps < 0);
                        for (value, ticks, length) in [
                            (a_range.start(), lo, a_steps.abs()),
                            (a_range.end(), hi, a_steps.abs()),
                            (b_range.start(), paired_start, b_steps.abs()),
                            (b_range.end(), paired_end, b_steps.abs()),
                        ] {
                            let actual = BezierParameter2::Exact(value.clone());
                            let want = BezierParameter2::Exact(q(ticks, length));
                            assert_eq!(
                                actual.cmp_by_interval(&want).unwrap(),
                                std::cmp::Ordering::Equal
                            );
                        }
                    }
                }
            }
        }
    }
}

/// Keeps the overlap ranges and orientation when a native subarc is reversed.
#[test]
fn native_arc_dispatch_retains_partial_same_circle_overlap_ranges() {
    let first =
        Curve2::try_from(CircularArc2::try_from_center(p(5, 0), p(-5, 0), p(0, 0), false).unwrap())
            .unwrap();
    let second =
        Curve2::try_from(CircularArc2::try_from_center(p(4, 3), p(0, 5), p(0, 0), false).unwrap())
            .unwrap();
    let policy = PredicatePolicy::STRICT;
    let topology = crate::support::under(&policy, || first.intersection_topology(&second))
        .unwrap()
        .into_value();
    let evidence = topology.result();

    assert!(evidence.is_complete(), "{:?}", evidence.blockers());
    assert_eq!(evidence.contacts().len(), 2);
    assert_eq!(evidence.overlaps().len(), 1);
    let overlap = &evidence.overlaps()[0];
    assert_ne!(
        overlap.first_range().start().scalar().unwrap(),
        &Real::zero()
    );
    assert_eq!(overlap.first_range().end().scalar().unwrap(), &Real::one());
    assert_eq!(
        overlap.second_range().start().scalar().unwrap(),
        &Real::zero()
    );
    assert_eq!(overlap.second_range().end().scalar().unwrap(), &Real::one());
    assert_eq!(overlap.orientation(), CurveOverlapOrientation2::Same);

    assert_eq!(topology.first().len(), 3);
    assert_eq!(topology.second().len(), 1);

    let reversed =
        Curve2::try_from(CircularArc2::try_from_center(p(0, 5), p(4, 3), p(0, 0), true).unwrap())
            .unwrap();
    let reversed_evidence = crate::support::under(&policy, || first.intersect_curve(&reversed))
        .unwrap()
        .into_value();
    assert_eq!(reversed_evidence.overlaps().len(), 1);
    let reversed_overlap = &reversed_evidence.overlaps()[0];
    assert_eq!(
        reversed_overlap.second_range().start().scalar().unwrap(),
        &Real::one()
    );
    assert_eq!(
        reversed_overlap.second_range().end().scalar().unwrap(),
        &Real::zero()
    );
    assert_eq!(
        reversed_overlap.orientation(),
        CurveOverlapOrientation2::Reversed
    );
}

/// Compare a half disk with a contained circular segment sharing one arc.
/// Check loop contents and area availability for all four Booleans. Compare
/// lossy area values within an absolute tolerance of 1e−10.
#[test]
fn promoted_region_boolean_resolves_partial_same_circle_arc_boundaries() {
    let first = CurvePath2::try_new(vec![
        Curve2::try_from(CircularArc2::try_from_center(p(5, 0), p(-5, 0), p(0, 0), false).unwrap())
            .unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(-5, 0), p(5, 0)).unwrap()).unwrap(),
    ])
    .unwrap();
    let second = CurvePath2::try_new(vec![
        Curve2::try_from(CircularArc2::try_from_center(p(4, 3), p(0, 5), p(0, 0), false).unwrap())
            .unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(0, 5), p(4, 3)).unwrap()).unwrap(),
    ])
    .unwrap();
    let first_area = crate::support::under_outcome_classified(&PredicatePolicy::STRICT, || {
        first.boundary_loop().unwrap().signed_area()
    })
    .unwrap()
    .into_value();
    let first_area = decided(first_area).unwrap();
    let second_area = crate::support::under_outcome_classified(&PredicatePolicy::STRICT, || {
        second.boundary_loop().unwrap().signed_area()
    })
    .unwrap()
    .into_value();
    let second_area = decided(second_area).unwrap();
    let evidence = first.intersect_path(&second).unwrap();
    assert!(evidence.is_complete(), "{:?}", evidence.blockers());
    assert_eq!(evidence.overlaps().len(), 1);

    let cases = [
        (BooleanOp::Union, first_area.clone()),
        (BooleanOp::Intersection, second_area.clone()),
        (BooleanOp::Difference, &first_area - &second_area),
        (BooleanOp::Xor, &first_area - &second_area),
    ];
    for (operation, expected_area) in cases {
        let region = boolean_paths(&first, &second, operation, &PredicatePolicy::STRICT);
        assert!(
            region
                .boundary_loops()
                .iter()
                .all(|loop_| !loop_.is_empty())
        );
        let actual_area = region.signed_area().unwrap();
        let actual_area =
            actual_area.unwrap_or_else(|| panic!("{operation:?} did not retain an exact area"));
        assert_real_close(&actual_area, &expected_area, 1.0e-10);
    }
}

/// Walk the four sides between opposite integer corners, horizontal first.
/// Expect distinct x and y bounds so every segment constructs.
fn rectangle(x0: i32, y0: i32, x1: i32, y1: i32) -> CurvePath2 {
    let points = [p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)];
    CurvePath2::try_new(
        (0..4)
            .map(|index| {
                Curve2::try_from(
                    LineSeg2::try_new(points[index].clone(), points[(index + 1) % 4].clone())
                        .unwrap(),
                )
                .unwrap()
            })
            .collect(),
    )
    .unwrap()
}

/// Close a curve with vertical legs to a horizontal baseline at `lower_y`.
/// Require native endpoint coordinates and nondegenerate connecting edges.
fn closed_under_curve(curve: Curve2, lower_y: i32) -> CurvePath2 {
    let start = curve.start().clone();
    let end = curve.end().clone();
    let lower_end = Point2::new(
        end.coordinates().expect("native endpoint").x().clone(),
        r(lower_y),
    );
    let lower_start = Point2::new(
        start.coordinates().expect("native endpoint").x().clone(),
        r(lower_y),
    );
    CurvePath2::try_new(vec![
        curve,
        Curve2::try_from(
            LineSeg2::try_new(
                (end).coordinates().expect("native endpoint").clone(),
                lower_end.clone(),
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(lower_end, lower_start.clone()).unwrap()).unwrap(),
        Curve2::try_from(
            LineSeg2::try_new(
                lower_start,
                (start).coordinates().expect("native endpoint").clone(),
            )
            .unwrap(),
        )
        .unwrap(),
    ])
    .unwrap()
}

/// Close two overlapping cubic trims at different heights. Check the local
/// range boundaries at 1/3 and 2/3 and require nonempty loops and a
/// represented area for each strict Boolean.
#[test]
fn promoted_region_boolean_consumes_partial_nonlinear_shared_boundary() {
    let policy = PredicatePolicy::STRICT;
    let source = Curve2::try_from(CurveGeometry2::CubicBezier(CubicBezier2::new(
        p(0, 0),
        p(1, 3),
        p(3, 3),
        p(4, 0),
    )))
    .unwrap();
    let first_curve = source
        .subcurve(Real::zero().into(), q(3, 4).into())
        .unwrap();
    let second_curve = source.subcurve(q(1, 4).into(), Real::one().into()).unwrap();
    let first = closed_under_curve(first_curve, -5);
    let second = closed_under_curve(second_curve, -6);
    let evidence = crate::support::under(&policy, || first.intersect_path(&second))
        .unwrap()
        .into_value();
    assert!(evidence.is_complete(), "{:?}", evidence.blockers());
    assert_eq!(evidence.overlaps().len(), 1);
    assert_eq!(
        evidence.overlaps()[0]
            .overlap()
            .first_range()
            .start()
            .scalar()
            .unwrap(),
        &q(1, 3)
    );
    assert_eq!(
        evidence.overlaps()[0]
            .overlap()
            .second_range()
            .end()
            .scalar()
            .unwrap(),
        &q(2, 3)
    );

    for operation in [
        BooleanOp::Union,
        BooleanOp::Intersection,
        BooleanOp::Difference,
        BooleanOp::Xor,
    ] {
        let region = boolean_paths(&first, &second, operation, &policy);
        assert!(
            region
                .boundary_loops()
                .iter()
                .all(|loop_| !loop_.is_empty())
        );
        assert!(!region.boundary_loops().is_empty());
        assert!(
            crate::support::under(&PredicatePolicy::STRICT, || region.signed_area())
                .unwrap()
                .into_value()
                .is_some()
        );
    }
}

/// 65,536 connected segments per operand fit in a 32-bit path. Their Cartesian count
/// exceeds the report's capacity. Both public operations must stop before pair traversal.
#[cfg(target_pointer_width = "32")]
#[test]
fn path_pair_count_overflow_precedes_intersection_and_topology() {
    let square = rectangle(0, 0, 2, 2);
    let path = CurvePath2::try_new(
        square
            .curves()
            .iter()
            .cycle()
            .take(65_536)
            .cloned()
            .collect(),
    )
    .unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for error in [
            crate::support::under(&policy, || path.intersect_path(&path)).unwrap_err(),
            crate::support::under(&policy, || path.intersection_topology(&path)).unwrap_err(),
        ] {
            assert!(matches!(error, ExactCurveError::Blocked(b)
                if b.operation() == CurveOperation2::Intersection && b.family().is_none()
                && b.counterpart_family().is_none() && b.reason() == UncertaintyReason::StorageUnavailable));
        }
        let small = crate::support::under(&policy, || square.intersect_path(&square))
            .unwrap()
            .value;
        assert!(small.is_complete());
        assert_eq!(small.authored_curve_pair_count(), 16);
        assert_eq!(small.overlaps().len(), 4);
    }
}

/// Intersect two offset squares. Of sixteen authored edge pairs only two
/// should remain candidates. Check two contacts and six pieces per square.
#[test]
fn path_pair_immediate_topology_splits_each_authored_curve_once() {
    let first = rectangle(0, 0, 2, 2);
    let second = rectangle(1, -1, 3, 1);
    let topology = first.intersection_topology(&second).unwrap();
    let evidence = topology.result();
    assert_eq!(evidence.authored_curve_pair_count(), 16);
    assert_eq!(evidence.candidate_curve_pair_count(), 2);
    assert!(evidence.is_complete(), "{:?}", evidence.blockers());
    assert_eq!(evidence.contacts().len(), 2);
    assert!(evidence.overlaps().is_empty());

    assert_eq!(topology.first().len(), 4);
    assert_eq!(topology.second().len(), 4);
    assert_eq!(
        topology
            .first()
            .iter()
            .map(|split| split.curves().len())
            .sum::<usize>(),
        6
    );
    assert_eq!(
        topology
            .second()
            .iter()
            .map(|split| split.curves().len())
            .sum::<usize>(),
        6
    );
    assert_eq!(path_piece_count(&topology), 12);
}

/// Compare the four edge orientations of a square against its clone and
/// reversal. Both orders of traversal must give areas 4 for union and
/// intersection and 0 for difference and symmetric difference.
#[test]
fn path_overlap_orientation_feeds_canonical_region_boolean_side_logic() {
    let first = rectangle(0, 0, 2, 2);
    let same = first.clone();
    let reversed = first.reversed().unwrap();
    let policy = PredicatePolicy::STRICT;
    let same_evidence = crate::support::under(&policy, || first.intersect_path(&same))
        .unwrap()
        .into_value();
    let reversed_evidence = crate::support::under(&policy, || first.intersect_path(&reversed))
        .unwrap()
        .into_value();

    assert_eq!(same_evidence.overlaps().len(), 4);
    assert!(
        same_evidence
            .overlaps()
            .iter()
            .all(|overlap| { overlap.overlap().orientation() == CurveOverlapOrientation2::Same })
    );
    assert_eq!(reversed_evidence.overlaps().len(), 4);
    assert!(
        reversed_evidence.overlaps().iter().all(|overlap| {
            overlap.overlap().orientation() == CurveOverlapOrientation2::Reversed
        })
    );

    for (second, second_is_reversed) in [(&same, false), (&reversed, true)] {
        for (operation, expected_area) in [
            (BooleanOp::Union, r(4)),
            (BooleanOp::Intersection, r(4)),
            (BooleanOp::Difference, r(0)),
            (BooleanOp::Xor, r(0)),
        ] {
            let region = boolean_paths(&first, second, operation, &policy);
            let area = crate::support::under(&policy, || region.signed_area())
                .unwrap()
                .into_value()
                .expect("the polygon Boolean has a represented area");
            assert_eq!(
                area.certified_cmp_until(&expected_area, Real::DEFAULT_COMPARISON_FLOOR)
                    .ordering(),
                Some(std::cmp::Ordering::Equal),
                "{operation:?}, reversed second={second_is_reversed}"
            );
        }
    }
}

/// Check a half-length overlap between horizontal lines, two contacts and
/// two pieces per operand. Reversing the second line must pair 1 with 1/2
/// in descending order on its chart.
#[test]
fn native_line_dispatch_retains_partial_overlap_ranges_and_split_endpoints() {
    let first = Curve2::try_from(LineSeg2::try_new(p(0, 0), p(4, 0)).unwrap()).unwrap();
    let second = Curve2::try_from(LineSeg2::try_new(p(2, 0), p(6, 0)).unwrap()).unwrap();
    let topology = first.intersection_topology(&second).unwrap();
    let evidence = topology.result();

    assert!(evidence.is_complete(), "{:?}", evidence.blockers());
    assert_eq!(evidence.contacts().len(), 2);
    assert_eq!(evidence.overlaps().len(), 1);
    let overlap = &evidence.overlaps()[0];
    assert_eq!(overlap.first_range().start().scalar().unwrap(), &q(1, 2));
    assert_eq!(overlap.first_range().end().scalar().unwrap(), &r(1));
    assert_eq!(overlap.second_range().start().scalar().unwrap(), &r(0));
    assert_eq!(overlap.second_range().end().scalar().unwrap(), &q(1, 2));
    assert_eq!(overlap.orientation(), CurveOverlapOrientation2::Same);

    assert_eq!(topology.first().len(), 2);
    assert_eq!(topology.second().len(), 2);

    let reversed = Curve2::try_from(LineSeg2::try_new(p(6, 0), p(2, 0)).unwrap()).unwrap();
    let reversed_evidence = first.intersect_curve(&reversed).unwrap();
    let reversed_overlap = &reversed_evidence.overlaps()[0];
    assert_eq!(
        reversed_overlap.second_range().start().scalar().unwrap(),
        &r(1)
    );
    assert_eq!(
        reversed_overlap.second_range().end().scalar().unwrap(),
        &q(1, 2)
    );
    assert_eq!(
        reversed_overlap.orientation(),
        CurveOverlapOrientation2::Reversed
    );
}

/// Join two rectangles along the middle half of a vertical edge. Check the
/// opposing parameter ranges and the four regularized Boolean areas.
#[test]
fn promoted_region_boolean_resolves_partial_reversed_shared_line_boundaries() {
    let first = rectangle(0, 0, 2, 4);
    let second = rectangle(2, 1, 4, 3);
    let evidence = first.intersect_path(&second).unwrap();
    assert!(evidence.is_complete(), "{:?}", evidence.blockers());
    assert_eq!(evidence.overlaps().len(), 1);
    let overlap = evidence.overlaps()[0].overlap();
    assert_eq!(overlap.first_range().start().scalar().unwrap(), &q(1, 4));
    assert_eq!(overlap.first_range().end().scalar().unwrap(), &q(3, 4));
    assert_eq!(overlap.second_range().start().scalar().unwrap(), &r(1));
    assert_eq!(overlap.second_range().end().scalar().unwrap(), &r(0));
    assert_eq!(overlap.orientation(), CurveOverlapOrientation2::Reversed);

    let cases = [
        (BooleanOp::Union, r(12)),
        (BooleanOp::Intersection, r(0)),
        (BooleanOp::Difference, r(8)),
        (BooleanOp::Xor, r(12)),
    ];
    for (operation, expected_area) in cases {
        let region = boolean_paths(&first, &second, operation, &PredicatePolicy::STRICT);
        assert_eq!(
            crate::support::under(&PredicatePolicy::STRICT, || region.signed_area())
                .unwrap()
                .into_value(),
            Some(expected_area)
        );
    }
}

/// For two squares of area four sharing a unit square, check the four
/// regularized areas and reject empty loops. Repeat the union area check.
#[test]
fn promoted_region_boolean_materializes_exact_regularized_operation_matrix() {
    let first = rectangle(0, 0, 2, 2);
    let second = rectangle(1, -1, 3, 1);
    let policy = PredicatePolicy::STRICT;
    let cases = [
        (BooleanOp::Union, r(7)),
        (BooleanOp::Intersection, r(1)),
        (BooleanOp::Difference, r(3)),
        (BooleanOp::Xor, r(6)),
    ];

    for (operation, expected_area) in cases {
        let region = boolean_paths(&first, &second, operation, &policy);
        assert!(
            region
                .boundary_loops()
                .iter()
                .all(|loop_| !loop_.is_empty())
        );
        assert_eq!(
            crate::support::under(&policy, || region.signed_area())
                .unwrap()
                .into_value(),
            Some(expected_area)
        );
    }

    let direct = boolean_paths(&first, &second, BooleanOp::Union, &policy);
    assert_eq!(
        crate::support::under(&policy, || direct.signed_area())
            .unwrap()
            .into_value(),
        Some(r(7))
    );
}

/// Count four complete edge overlaps on coincident squares. Check areas of
/// 4 for union and intersection and 0 for difference and symmetric difference.
#[test]
fn promoted_region_boolean_consumes_complete_shared_boundaries() {
    let first = rectangle(0, 0, 2, 2);
    let second = first.clone();
    let evidence = first.intersect_path(&second).unwrap();
    assert_eq!(evidence.overlaps().len(), 4);
    let cases = [
        (BooleanOp::Union, r(4)),
        (BooleanOp::Intersection, r(4)),
        (BooleanOp::Difference, r(0)),
        (BooleanOp::Xor, r(0)),
    ];

    for (operation, expected_area) in cases {
        let region = boolean_paths(&first, &second, operation, &PredicatePolicy::STRICT);
        assert_eq!(
            crate::support::under(&PredicatePolicy::STRICT, || region.signed_area())
                .unwrap()
                .into_value(),
            Some(expected_area)
        );
    }
}

/// Promote unit circles four units apart. Require two union boundary loops
/// and an empty intersection.
#[test]
fn promoted_region_boolean_preserves_disjoint_exact_conic_boundaries() {
    let circle = |center_x: i32| {
        CurvePath2::try_new(vec![
            Curve2::try_from(
                CircularArc2::try_from_center(
                    p(center_x + 1, 0),
                    p(center_x + 1, 0),
                    p(center_x, 0),
                    false,
                )
                .unwrap(),
            )
            .unwrap(),
        ])
        .unwrap()
    };
    let first = circle(0);
    let second = circle(4);
    let union = boolean_paths(&first, &second, BooleanOp::Union, &PredicatePolicy::STRICT);
    assert_eq!(union.boundary_loops().len(), 2);

    let intersection = boolean_paths(
        &first,
        &second,
        BooleanOp::Intersection,
        &PredicatePolicy::STRICT,
    );
    assert!(intersection.is_empty());
}

/// With unit circles one unit apart, check scalar local parameters for both
/// crossings and a single loop without algebraic fragments for both union
/// and intersection.
#[test]
fn promoted_region_boolean_traverses_overlapping_circles_with_exact_radical_splits() {
    let circle = |center_x: i32| {
        CurvePath2::try_new(vec![
            Curve2::try_from(
                CircularArc2::try_from_center(
                    p(center_x + 1, 0),
                    p(center_x + 1, 0),
                    p(center_x, 0),
                    false,
                )
                .unwrap(),
            )
            .unwrap(),
        ])
        .unwrap()
    };
    let first = circle(0);
    let second = circle(1);
    let evidence = first.intersect_path(&second).unwrap();
    assert!(evidence.is_complete(), "{:?}", evidence.blockers());
    assert_eq!(evidence.contacts().len(), 2);
    assert!(evidence.contacts().iter().all(|contact| {
        contact
            .contact()
            .first()
            .local_parameter()
            .scalar()
            .is_some()
            && contact
                .contact()
                .second()
                .local_parameter()
                .scalar()
                .is_some()
    }));

    for operation in [BooleanOp::Union, BooleanOp::Intersection] {
        let region = boolean_paths(&first, &second, operation, &PredicatePolicy::STRICT);
        assert_eq!(region.boundary_loops().len(), 1);
        assert!(!region.boundary_loops()[0].has_algebraic_fragments());
    }
}

/// Split the parabola at (±√2, 2). For difference and symmetric difference,
/// check retained algebraic fragments and three point classifications before
/// and after reflection, nonuniform scaling and translation.
#[test]
fn path_difference_and_xor_reverse_algebraic_parabola_contacts_exactly() {
    let first = CurvePath2::try_new(vec![
        Curve2::try_from(QuadraticBezier2::new(p(-2, 4), p(0, -4), p(2, 4))).unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(2, 4), p(-2, 4)).unwrap()).unwrap(),
    ])
    .unwrap();
    let second = rectangle(-3, 2, 3, 5);
    let topology = first.intersection_topology(&second).unwrap();
    let evidence = topology.result();
    assert!(evidence.is_complete(), "{:?}", evidence.blockers());
    assert_eq!(evidence.contacts().len(), 2);
    let pieces = topology.first()[0].curves();
    assert_eq!(pieces.len(), 3);
    let root = r(2).sqrt().unwrap();
    for (piece, x) in pieces.iter().zip([-root.clone(), root]) {
        assert!(decided(
            crate::support::under_outcome_classification(&PredicatePolicy::STRICT, || piece
                .end()
                .coincides_with(&Point2::new(x, r(2)).into()))
            .value
        ));
    }

    for operation in [BooleanOp::Difference, BooleanOp::Xor] {
        let region = boolean_paths(&first, &second, operation, &PredicatePolicy::STRICT);
        assert!(region.has_algebraic_fragments());
        assert_eq!(
            crate::support::under(&PredicatePolicy::STRICT, || region
                .classify_point(&p(0, 1).into()))
            .unwrap()
            .into_value(),
            RegionPointLocation::Inside,
            "{operation:?} retained algebraic interior"
        );
        assert_eq!(
            crate::support::under(&PredicatePolicy::STRICT, || region
                .classify_point(&p(0, 3).into()))
            .unwrap()
            .into_value(),
            RegionPointLocation::Outside,
            "{operation:?} retained algebraic overlap interior"
        );
        assert_eq!(
            crate::support::under(&PredicatePolicy::STRICT, || region
                .classify_point(&p(0, 0).into()))
            .unwrap()
            .into_value(),
            RegionPointLocation::Boundary,
            "{operation:?} retained algebraic boundary"
        );
        let transformed = crate::support::under(&PredicatePolicy::STRICT, || {
            region.transform_affine(&r(-2), &r(0), &r(0), &r(3), &r(7), &r(-1))
        })
        .unwrap_or_else(|error| panic!("{operation:?} affine transform: {error:?}"))
        .into_value();
        assert!(transformed.has_algebraic_fragments());
        for (point, expected) in [
            (p(7, 2), RegionPointLocation::Inside),
            (p(7, 8), RegionPointLocation::Outside),
            (p(7, -1), RegionPointLocation::Boundary),
        ] {
            assert_eq!(
                crate::support::under(&PredicatePolicy::STRICT, || transformed
                    .classify_point(&point.clone().into()))
                .unwrap()
                .into_value(),
                expected,
                "{operation:?} transformed algebraic classification"
            );
        }
    }
}

/// Encode y = x² from x = −2 to 2 in six families, including a cubic degree
/// elevation, two rational Bézier forms and two clamped spline forms.
fn equivalent_parabola_curves() -> Vec<(CurveFamily2, Curve2)> {
    let controls = [p(-2, 4), p(0, -4), p(2, 4)];
    let elevated_controls = [
        controls[0].clone(),
        Point2::new(q(-2, 3), q(-4, 3)),
        Point2::new(q(2, 3), q(-4, 3)),
        controls[2].clone(),
    ];
    vec![
        (
            CurveFamily2::QuadraticBezier,
            Curve2::try_from(QuadraticBezier2::new(
                controls[0].clone(),
                controls[1].clone(),
                controls[2].clone(),
            ))
            .unwrap(),
        ),
        (
            CurveFamily2::CubicBezier,
            Curve2::try_from(CubicBezier2::new(
                elevated_controls[0].clone(),
                elevated_controls[1].clone(),
                elevated_controls[2].clone(),
                elevated_controls[3].clone(),
            ))
            .unwrap(),
        ),
        (
            CurveFamily2::RationalQuadraticBezier,
            Curve2::try_from(
                RationalQuadraticBezier2::try_new(
                    controls[0].clone(),
                    controls[1].clone(),
                    controls[2].clone(),
                    r(1),
                    r(1),
                    r(1),
                )
                .unwrap(),
            )
            .unwrap(),
        ),
        (
            CurveFamily2::RationalBezier,
            Curve2::try_from(RationalBezier2::try_new(controls.to_vec(), vec![r(1); 3]).unwrap())
                .unwrap(),
        ),
        (
            CurveFamily2::PolynomialBSpline,
            crate::support::under(&PredicatePolicy::STRICT, || {
                Curve2::try_polynomial_bspline(
                    2,
                    controls.to_vec(),
                    vec![r(0), r(0), r(0), r(1), r(1), r(1)],
                )
            })
            .unwrap()
            .into_value(),
        ),
        (
            CurveFamily2::Nurbs,
            crate::support::under(&PredicatePolicy::STRICT, || {
                Curve2::try_nurbs(
                    2,
                    controls.to_vec(),
                    vec![r(1); 3],
                    vec![r(0), r(0), r(0), r(1), r(1), r(1)],
                )
            })
            .unwrap()
            .into_value(),
        ),
    ]
}

/// For six encodings of the same parabola, close the upper chord and require
/// two contacts with a rectangle. Exercise all four strict Booleans for
/// completion only.
#[test]
fn equivalent_top_level_families_complete_independent_region_booleans() {
    let cutter = rectangle(-3, 2, 3, 5);
    let policy = PredicatePolicy::STRICT;
    for (family, curve) in equivalent_parabola_curves() {
        let source = CurvePath2::try_new(vec![
            curve,
            Curve2::try_from(LineSeg2::try_new(p(2, 4), p(-2, 4)).unwrap()).unwrap(),
        ])
        .unwrap();
        let evidence = crate::support::under(&policy, || source.intersect_path(&cutter))
            .unwrap()
            .into_value();
        assert!(
            evidence.is_complete(),
            "{family:?}: {:#?}",
            evidence.blockers()
        );
        assert_eq!(evidence.contacts().len(), 2, "{family:?}");

        for operation in [
            BooleanOp::Union,
            BooleanOp::Intersection,
            BooleanOp::Difference,
            BooleanOp::Xor,
        ] {
            let _region = boolean_paths(&source, &cutter, operation, &policy);
        }
    }
}

/// Intersect two copies of a selected radius-1/4 fillet, then repeat on
/// an interior restriction. Reversing exactly one copy must reverse the
/// single overlap. Both endpoint correspondences must replay exactly
/// without introducing isolated contacts.
#[test]
fn generated_fillet_arcs_intersect_themselves_after_restriction_and_reversal() {
    use hypercurve::CurveCornerMode2;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let source = CurvePath2::try_new(vec![
            LineSeg2::try_new(p(-4, 0), p(0, 0))
                .unwrap()
                .try_into()
                .unwrap(),
            QuadraticBezier2::new(p(0, 0), p(0, 1), p(1, 2))
                .try_into()
                .unwrap(),
        ])
        .unwrap();
        let fillet = crate::support::under(&policy, || {
            source.fillet_vertex(
                1,
                &hypercurve::CurveFillet2::new(q(1, 4)),
                CurveCornerMode2::TrimOnly,
            )
        })
        .unwrap();
        assert_eq!(fillet.certainty, CurveCertainty::Certified);
        let path = {
            let solutions = fillet.value;
            let mut candidates = solutions.into_solutions();
            assert_eq!(candidates.len(), 1, "expected one isolated fillet");
            candidates.pop().unwrap()
        };
        let circle = &path.curves()[1];
        assert_eq!(circle.family(), CurveFamily2::CircularArc);
        assert!(
            circle.geometry().is_none(),
            "fixture must retain its selected construction"
        );
        let domain = circle.parameter_domain();
        let interior = (1..16)
            .map(|n| hypercurve::CurveParameter2::from(q(n, 16)))
            .filter(|parameter| {
                let lower = crate::support::under_outcome_classified(&policy, || {
                    domain.start().compare(parameter)
                })
                .unwrap();
                let upper = crate::support::under_outcome_classified(&policy, || {
                    parameter.compare(domain.end())
                })
                .unwrap();
                assert_eq!(lower.certainty, CurveCertainty::Certified);
                assert_eq!(upper.certainty, CurveCertainty::Certified);
                decided(lower.value).is_lt() && decided(upper.value).is_lt()
            })
            .collect::<Vec<_>>();
        assert!(interior.len() >= 2);
        let restricted = crate::support::under(&policy, || {
            circle.subcurve(interior[0].clone(), interior.last().unwrap().clone())
        })
        .unwrap();
        assert_eq!(restricted.certainty, CurveCertainty::Certified);
        for source in [circle.clone(), restricted.value] {
            for first_reversed in [false, true] {
                for second_reversed in [false, true] {
                    let first = if first_reversed {
                        crate::support::under(&policy, || source.reversed())
                            .unwrap()
                            .value
                    } else {
                        source.clone()
                    };
                    let second = if second_reversed {
                        crate::support::under(&policy, || source.reversed())
                            .unwrap()
                            .value
                    } else {
                        source.clone()
                    };
                    let result =
                        crate::support::under(&policy, || first.intersect_curve(&second)).unwrap();
                    assert_eq!(result.certainty, CurveCertainty::Certified);
                    assert!(result.value.is_complete(), "{:?}", result.value.blockers());
                    assert!(result.value.contacts().is_empty());
                    assert_eq!(result.value.overlaps().len(), 1);
                    let overlap = &result.value.overlaps()[0];
                    assert_eq!(
                        overlap.orientation(),
                        if first_reversed ^ second_reversed {
                            CurveOverlapOrientation2::Reversed
                        } else {
                            CurveOverlapOrientation2::Same
                        }
                    );
                    for (a, b) in [
                        (
                            overlap.first_range().start(),
                            overlap.second_range().start(),
                        ),
                        (overlap.first_range().end(), overlap.second_range().end()),
                    ] {
                        let a = crate::support::under(&policy, || first.point_at(a)).unwrap();
                        let b = crate::support::under(&policy, || second.point_at(b)).unwrap();
                        assert_eq!(a.certainty, CurveCertainty::Certified);
                        assert_eq!(b.certainty, CurveCertainty::Certified);
                        let same = crate::support::under_outcome_classification(&policy, || {
                            a.value.coincides_with(&b.value)
                        });
                        assert_eq!(same.certainty, CurveCertainty::Certified);
                        assert_eq!(same.value, Classification::Decided(true));
                    }
                }
            }
        }
    }
}

/// Each trimmed neighbor of a line–quadratic fillet must meet the arc
/// once with zero tangent cross product and no overlap. Swap operands
/// and reverse each traversal independently, then reconstruct the same
/// contact from both reported parameters under both policies.
#[test]
fn generated_fillet_arcs_keep_tangent_contacts_with_their_trimmed_neighbors() {
    use hypercurve::CurveCornerMode2;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let path = CurvePath2::try_new(vec![
            LineSeg2::try_new(p(-4, 0), p(0, 0))
                .unwrap()
                .try_into()
                .unwrap(),
            QuadraticBezier2::new(p(0, 0), p(0, 1), p(1, 2))
                .try_into()
                .unwrap(),
        ])
        .unwrap();
        let result = crate::support::under(&policy, || {
            path.fillet_vertex(
                1,
                &hypercurve::CurveFillet2::new(q(1, 4)),
                CurveCornerMode2::TrimOnly,
            )
        })
        .unwrap();
        assert_eq!(result.certainty, CurveCertainty::Certified);
        let path = {
            let solutions = result.value;
            let mut candidates = solutions.into_solutions();
            assert_eq!(candidates.len(), 1, "expected one isolated fillet");
            candidates.pop().unwrap()
        };
        for index in [0, 2] {
            for (reversed, other_reversed) in
                [(false, false), (false, true), (true, false), (true, true)]
            {
                let circle = if reversed {
                    crate::support::under(&policy, || path.curves()[1].reversed())
                        .unwrap()
                        .value
                } else {
                    path.curves()[1].clone()
                };
                let other = if other_reversed {
                    crate::support::under(&policy, || path.curves()[index].reversed())
                        .unwrap()
                        .value
                } else {
                    path.curves()[index].clone()
                };
                let other = &other;
                for swapped in [false, true] {
                    let (first, second) = if swapped {
                        (other, &circle)
                    } else {
                        (&circle, other)
                    };
                    let result =
                        crate::support::under(&policy, || first.intersect_curve(second)).unwrap();
                    assert_eq!(result.certainty, CurveCertainty::Certified);
                    assert!(
                        result.value.is_complete(),
                        "neighbor {index}: {:?}",
                        result.value.blockers()
                    );
                    assert!(result.value.overlaps().is_empty());
                    assert_eq!(result.value.contacts().len(), 1);
                    let contact = &result.value.contacts()[0];
                    assert_eq!(
                        contact.tangent_cross_sign(),
                        Some(hyperreal::RealSign::Zero)
                    );
                    for (curve, location) in [(first, contact.first()), (second, contact.second())]
                    {
                        let parameter = decided(
                            crate::support::under_classified_result(&policy, || {
                                location.parameter()
                            })
                            .unwrap(),
                        );
                        let point =
                            crate::support::under(&policy, || curve.point_at(&parameter)).unwrap();
                        assert_eq!(point.certainty, CurveCertainty::Certified);
                        let same = crate::support::under_outcome_classification(&policy, || {
                            point.value.coincides_with(contact.point())
                        });
                        assert_eq!(same.certainty, CurveCertainty::Certified);
                        assert_eq!(
                            same.value,
                            Classification::Decided(true),
                            "neighbor {index}, reversed {reversed}/{other_reversed}, swapped {swapped}, replay {:?}",
                            curve.family()
                        );
                    }
                }
            }
        }
    }
}

/// Intersect a selected circular fillet with equivalent finite restrictions
/// of a normal parallel, including a rational source with a pole outside
/// the retained interval.
mod finite_selected_circle_domains {
    use hypercurve::*;

    /// Form an exact ratio, panicking on a zero denominator.
    fn q(n: i32, d: i32) -> Real {
        (Real::from(n) / Real::from(d)).unwrap()
    }

    /// Construct a fixture point from two integer values.
    fn p(x: i32, y: i32) -> Point2 {
        Point2::from_values(x, y)
    }

    /// Extract a decided value or panic with the uncertainty reason. This does
    /// not check whether the policy consumed an approximation.
    fn exact<T>(value: Classification<T>) -> T {
        match value {
            Classification::Decided(value) => value,
            Classification::Uncertain(reason) => panic!("{reason:?}"),
        }
    }

    /// Require a certified predicate receipt before extracting its payload.
    fn certified<T>(value: impl crate::support::IntoCertified<T>) -> T {
        value.into_certified()
    }

    /// Require certified, decided point coincidence under the supplied policy.
    fn same(first: &CurvePoint2, second: &CurvePoint2, policy: &PredicatePolicy) {
        assert_eq!(
            certified(crate::support::under_outcome_classification(policy, || {
                first.coincides_with(second)
            })),
            Classification::Decided(true)
        );
    }

    /// Extract the selected arc of a unique certified radius-1/4 fillet between
    /// a line and a parabola. Require the retained construction.
    fn circle(policy: &PredicatePolicy) -> Curve2 {
        let path = CurvePath2::try_new(vec![
            LineSeg2::try_new(p(-4, 0), p(0, 0))
                .unwrap()
                .try_into()
                .unwrap(),
            QuadraticBezier2::new(p(0, 0), p(0, 1), p(1, 2))
                .try_into()
                .unwrap(),
        ])
        .unwrap();
        let path = {
            let solutions = certified(
                crate::support::under(policy, || {
                    path.fillet_vertex(
                        1,
                        &hypercurve::CurveFillet2::new(q(1, 4)),
                        CurveCornerMode2::TrimOnly,
                    )
                })
                .unwrap(),
            );
            let mut candidates = solutions.into_solutions();
            assert_eq!(candidates.len(), 1, "expected one isolated fillet");
            candidates.pop().unwrap()
        };
        let circle = path.curves()[1].clone();
        println!(
            "generated circle: family={:?}, retained={}",
            circle.family(),
            circle.geometry().is_none()
        );
        assert_eq!(circle.family(), CurveFamily2::CircularArc);
        assert!(circle.geometry().is_none());
        circle
    }

    /// Build the left parallel at distance 1/64 to `(t² − 1/8, t)` for t in
    /// `[0, 1/8]`. Charts 0 and 1 are polynomial, 2 and 3 rational. The fourth
    /// keeps only `[2, 5/2]`, away from its pole. Other indices are invalid.
    fn cap(chart: u8, policy: &PredicatePolicy) -> Curve2 {
        // The four increasing charts cover P(t)=(-1/8+t^2,t), 0<=t<=1/8.
        // The last chart has a genuine unused native pole at s=1/2.
        let (parallel, start, end) = match chart {
            0 => (
                QuadraticBezier2::new(
                    Point2::new(q(-1, 8), Real::zero()),
                    Point2::new(q(-1, 8), q(1, 16)),
                    Point2::new(q(-7, 64), q(1, 8)),
                )
                .parallel_left(q(1, 64))
                .unwrap(),
                Real::zero(),
                Real::one(),
            ),
            1 => (
                QuadraticBezier2::new(
                    Point2::new(q(31, 8), (-2).into()),
                    Point2::new(q(15, 8), q(-3, 2)),
                    Point2::new(q(7, 8), (-1).into()),
                )
                .parallel_left(q(1, 64))
                .unwrap(),
                Real::from(2),
                q(17, 8),
            ),
            2 => (
                // t=u/(2u+6). Raw and reduced tangent frames must replay
                // the same point without global parameter reconstruction.
                RationalBezier2::try_new(
                    vec![
                        Point2::new(q(-1, 8), Real::zero()),
                        Point2::new(q(-1, 8), q(1, 16)),
                        Point2::new(q(-7, 64), q(1, 8)),
                    ],
                    vec![9.into(), 12.into(), 16.into()],
                )
                .unwrap()
                .parallel_left(q(1, 64))
                .unwrap(),
                Real::zero(),
                Real::one(),
            ),
            3 => (
                // t=(s-2)/(2s-1), W=(2s-1)^2. The retained [2,5/2]
                // cell is finite and regular despite the native pole.
                RationalBezier2::try_new(
                    vec![
                        Point2::new(q(31, 8), 2.into()),
                        Point2::new(q(-17, 8), q(1, 2)),
                        Point2::new(q(7, 8), (-1).into()),
                    ],
                    vec![1.into(), (-1).into(), 1.into()],
                )
                .unwrap()
                .parallel_left(q(1, 64))
                .unwrap(),
                Real::from(2),
                q(5, 2),
            ),
            _ => unreachable!(),
        };
        let range = exact(
            crate::support::under_classified_result(policy, || {
                BezierParameterRange2::try_new(
                    BezierParameter2::Exact(start),
                    BezierParameter2::Exact(end),
                )
            })
            .unwrap(),
        );
        crate::support::under(policy, || Curve2::try_analytic_parallel(parallel, range))
            .unwrap()
            .into_value()
    }

    /// Clone the input or require a certified reversal under the requested policy.
    fn oriented(curve: &Curve2, reverse: bool, policy: &PredicatePolicy) -> Curve2 {
        if reverse {
            certified(crate::support::under(policy, || curve.reversed()).unwrap())
        } else {
            curve.clone()
        }
    }
    // The fillet has center (c, 1/4), radius 1/4 and -1/4<c<-7/32.
    // On the parallel Q(t), t in [0,1/8], f=|Q-C|^2-1/16 satisfies
    // f(0)>25/4096, f(1/8)<-111/4096 and f'<-695/4096.
    // Thus there is exactly one interior transverse contact. Changing the
    // finite parameter chart, traversal or operand order cannot change it.
    /// Check one certified contact in all 64 combinations of chart, traversal,
    /// operand order and policy. Replay both source parameters and check the
    /// tangent cross sign whenever reported.
    #[test]
    fn retained_fillet_intersects_finite_analytic_parallel_in_all_charts() {
        let (mut cases, mut contacts, mut replays, mut failures) = (0, 0, 0, 0);
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let original_circle = circle(&policy);
            for chart in 0..4 {
                let original_cap = cap(chart, &policy);
                for reverse_circle in [false, true] {
                    for reverse_cap in [false, true] {
                        let circle = oriented(&original_circle, reverse_circle, &policy);
                        let cap = oriented(&original_cap, reverse_cap, &policy);
                        for swapped in [false, true] {
                            cases += 1;
                            let (first, second) = if swapped {
                                (&cap, &circle)
                            } else {
                                (&circle, &cap)
                            };
                            let label = format!(
                                "chart={chart} reverse_circle={reverse_circle} reverse_cap={reverse_cap} swapped={swapped} policy={policy:?}"
                            );
                            match crate::support::under(&policy, || first.intersect_curve(second)) {
                                Ok(outcome)
                                    if outcome.certainty == CurveCertainty::Certified
                                        && outcome.value.is_complete()
                                        && outcome.value.contacts().len() == 1
                                        && outcome.value.overlaps().is_empty()
                                        && outcome.value.parameter_components().is_empty() =>
                                {
                                    let contact = &outcome.value.contacts()[0];
                                    // Independent monotonicity proves one transverse
                                    // contact on the retained lower circle arc.
                                    if let Some(cross) = contact.tangent_cross_sign() {
                                        assert_eq!(
                                            cross,
                                            if reverse_circle ^ reverse_cap ^ swapped {
                                                RealSign::Negative
                                            } else {
                                                RealSign::Positive
                                            },
                                            "{label}"
                                        );
                                    }
                                    for (source, location) in
                                        [(first, contact.first()), (second, contact.second())]
                                    {
                                        let parameter = exact(
                                            crate::support::under_classified_result(
                                                &policy,
                                                || location.parameter(),
                                            )
                                            .unwrap(),
                                        );
                                        same(
                                            &certified(
                                                crate::support::under(&policy, || {
                                                    source.point_at(&parameter)
                                                })
                                                .unwrap(),
                                            ),
                                            contact.point(),
                                            &policy,
                                        );
                                        replays += 1;
                                    }
                                    contacts += 1;
                                    println!(
                                        "{label}: certified contact and public location replay"
                                    );
                                }
                                other => {
                                    failures += 1;
                                    println!("{label}: {other:?}");
                                }
                            }
                        }
                    }
                }
            }
        }
        println!(
            "{{\"cases\":{cases},\"contacts\":{contacts},\"point_replays\":{replays},\"failures\":{failures}}}"
        );
        assert_eq!(cases, 64);
        assert_eq!(failures, 0);
    }
}

/// Count all split curves across the per-edge results of both paths.
fn path_piece_count(topology: &hypercurve::CurvePathIntersectionTopology2) -> usize {
    topology
        .first()
        .iter()
        .chain(topology.second())
        .map(|split| split.curves().len())
        .sum()
}

/// Intersect the returned pieces again. Require one certified overlap,
/// complete evidence and no isolated contacts.
fn assert_pieces_share_one_overlap(first: &Curve2, second: &Curve2, policy: &PredicatePolicy) {
    let replay = crate::support::under(policy, || first.intersect_curve(second)).unwrap();
    assert_eq!(replay.certainty, CurveCertainty::Certified);
    assert!(replay.value.is_complete(), "{:?}", replay.value.blockers());
    assert!(replay.value.contacts().is_empty());
    assert_eq!(replay.value.overlaps().len(), 1);
}

/// Exercise inverse point queries on authored and generated curves. Distinguish
/// finite visits, repeated endpoint parameters and constant images.
mod point_locations {
    use super::{p, q, r};
    use crate::support::IntoCertified;
    use hypercurve::{
        Classification, CubicBezier2, Curve2, CurveParameter2, CurvePoint2, CurvePointLocations2,
        Point2, PredicatePolicy, QuadraticBezier2, RationalBezier2, Real,
    };

    /// Collect decided public parameters in reported order. Expect a finite list
    /// and fail on a blocked query or a continuous component. This helper does
    /// not inspect the policy receipt.
    fn locations(curve: &Curve2, point: Point2, policy: &PredicatePolicy) -> Vec<CurveParameter2> {
        let outcome =
            crate::support::under(policy, || curve.point_locations(&CurvePoint2::from(point)))
                .unwrap();
        let CurvePointLocations2::Locations(locations) = outcome.value else {
            panic!("a nonconstant curve has finitely many locations");
        };
        locations
            .iter()
            .map(|location| {
                match crate::support::under_classified_result(policy, || location.parameter())
                    .unwrap()
                {
                    Classification::Decided(parameter) => parameter,
                    Classification::Uncertain(reason) => panic!("{reason:?}"),
                }
            })
            .collect()
    }

    /// Clone scalar parameters in order, panicking if any lacks a scalar form.
    fn scalars(parameters: &[CurveParameter2]) -> Vec<Real> {
        parameters
            .iter()
            .map(|parameter| parameter.scalar().expect("represented parameter").clone())
            .collect()
    }

    /// Check a miss and rational and irrational visits to y = x². For a closed
    /// cubic keep both endpoint visits to the origin and a single midpoint visit.
    #[test]
    fn point_locations_report_every_exact_visit() {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            // (2t, 4t^2): the parabola y = x^2 on x in [0, 2].
            let parabola =
                Curve2::try_from(QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 4))).unwrap();
            assert_eq!(scalars(&locations(&parabola, p(1, 1), &policy)), [q(1, 2)]);
            assert!(locations(&parabola, p(1, 2), &policy).is_empty());
            // An irrational query point keeps an exact, unrounded parameter.
            let root_two = Real::from(2).sqrt().unwrap();
            let point = Point2::new(root_two, r(2));
            let visits = locations(&parabola, point.clone(), &policy);
            assert_eq!(visits.len(), 1);
            let expected = CurveParameter2::from(q(1, 2).sqrt().unwrap());
            let order = crate::support::under(&policy, || visits[0].compare(&expected))
                .unwrap()
                .into_certified();
            assert_eq!(order, std::cmp::Ordering::Equal);
            let replay = crate::support::under(&policy, || parabola.point_at(&visits[0]))
                .unwrap()
                .into_certified();
            assert!(
                crate::support::under(&policy, || replay.coincides_with(&point.into()))
                    .unwrap()
                    .into_certified()
            );

            // x = 3t(1-t), y = t(1-t)(2t-1) passes (0,0) at t = 0 and t = 1,
            // and (3/4, 0) at t = 1/2.
            let node = Curve2::try_from(CubicBezier2::new(
                p(0, 0),
                Point2::new(r(1), (-r(1) / r(3)).unwrap()),
                Point2::new(r(1), (r(1) / r(3)).unwrap()),
                p(0, 0),
            ))
            .unwrap();
            assert_eq!(scalars(&locations(&node, p(0, 0), &policy)), [r(0), r(1)]);
            assert_eq!(
                scalars(&locations(&node, Point2::new(q(3, 4), r(0)), &policy)),
                [q(1, 2)]
            );
        }
    }

    /// Count a shared linear spline knot once while retaining the two distinct
    /// end parameters at the retraced point.
    #[test]
    fn point_locations_report_continuous_spline_seams_once() {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            // Linear spline (1,0) -> (0,0) -> (1,0) with knots 0, 1, 2.
            let zigzag = crate::support::under(&policy, || {
                Curve2::try_polynomial_bspline(
                    1,
                    vec![p(1, 0), p(0, 0), p(1, 0)],
                    [0, 0, 1, 2, 2].map(Real::from).to_vec(),
                )
            })
            .unwrap()
            .into_value();
            assert_eq!(scalars(&locations(&zigzag, p(0, 0), &policy)), [r(1)]);
            assert_eq!(scalars(&locations(&zigzag, p(1, 0), &policy)), [r(0), r(2)]);
        }
    }

    /// Distinguish an entire constant curve from the unique preimage √(1/2)
    /// of a selected intersection point without stored coordinates. Evaluate
    /// that parameter back on the parabola.
    #[test]
    fn constant_and_unrepresented_queries_keep_exact_locations() {
        let policy = PredicatePolicy::STRICT;
        let constant = Curve2::try_from(QuadraticBezier2::new(p(1, 1), p(1, 1), p(1, 1))).unwrap();
        assert_eq!(
            crate::support::under(&policy, || constant
                .point_locations(&CurvePoint2::from(p(1, 1))))
            .unwrap()
            .value,
            CurvePointLocations2::EntireCurve
        );
        // The crossing of y = x^2 with y = 1/2 retains an algebraic point.
        let parabola = RationalBezier2::try_new(
            vec![p(0, 0), Point2::new(q(1, 2), r(0)), p(1, 1)],
            vec![r(1); 3],
        )
        .unwrap();
        let horizontal = RationalBezier2::try_new(
            vec![Point2::new(r(0), q(1, 2)), Point2::new(r(1), q(1, 2))],
            vec![r(1); 2],
        )
        .unwrap();
        let crossing = crate::support::under(&policy, || {
            Curve2::try_from(parabola.clone())
                .unwrap()
                .intersect_curve(&Curve2::try_from(horizontal).unwrap())
        })
        .unwrap()
        .value;
        assert!(crossing.is_complete() && crossing.contacts().len() == 1);
        let point = crossing.contacts()[0].point();
        assert!(point.coordinates().is_none());
        // C(t)=(t,t^2), 0<=t<=1, so t=sqrt(1/2) is the
        // unique preimage. Its selected query coordinates remain unmaterialized.
        let parabola = Curve2::try_from(parabola).unwrap();
        let outcome = crate::support::under(&policy, || parabola.point_locations(point)).unwrap();
        assert_eq!(outcome.certainty, hypercurve::CurveCertainty::Certified);
        let CurvePointLocations2::Locations(found) = outcome.value else {
            panic!("one exact preimage")
        };
        assert_eq!(found.len(), 1);
        let parameter = found[0].parameter().unwrap();
        assert_eq!(
            parameter.compare(&q(1, 2).sqrt().unwrap().into()).unwrap(),
            std::cmp::Ordering::Equal
        );
        assert!(
            parabola
                .point_at(&parameter)
                .unwrap()
                .coincides_with(point)
                .unwrap()
        );
    }

    /// Check hits and misses on an analytic parallel and a finite chord. Locate
    /// every directly represented start of a round lens offset on its own curve
    /// and require at least one such start.
    #[test]
    fn generated_curves_locate_their_exact_points() {
        use hypercurve::{
            BezierParameter2, BezierParameterRange2, CurvePath2, CurveRegion2, FillRule,
            OffsetCornerStyle2,
        };
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            // The left parallel at distance 1 of the x-axis quadratic is y = 1.
            let parallel = QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 0))
                .parallel_left(r(1))
                .unwrap();
            let range = match crate::support::under_classified_result(&policy, || {
                BezierParameterRange2::try_new(
                    BezierParameter2::Exact(r(0)),
                    BezierParameter2::Exact(r(1)),
                )
            })
            .unwrap()
            {
                Classification::Decided(range) => range,
                Classification::Uncertain(reason) => panic!("{reason:?}"),
            };
            let analytic =
                crate::support::under(&policy, || Curve2::try_analytic_parallel(parallel, range))
                    .unwrap()
                    .into_value();
            assert_eq!(scalars(&locations(&analytic, p(1, 1), &policy)), [q(1, 2)]);
            assert!(locations(&analytic, p(1, -1), &policy).is_empty());

            let chord = crate::support::under(&policy, || {
                Curve2::try_line(CurvePoint2::from(p(0, 0)), CurvePoint2::from(p(4, 2)))
            })
            .unwrap()
            .into_value();
            assert_eq!(locations(&chord, p(2, 1), &policy).len(), 1);
            assert!(locations(&chord, p(6, 3), &policy).is_empty());
            assert!(locations(&chord, p(2, 2), &policy).is_empty());

            // Every represented boundary start of a round offset is found on
            // its own generated curve.
            let lens = CurvePath2::try_new(vec![
                Curve2::try_from(QuadraticBezier2::new(p(0, 0), p(2, 4), p(4, 0))).unwrap(),
                Curve2::try_from(QuadraticBezier2::new(p(4, 0), p(2, -4), p(0, 0))).unwrap(),
            ])
            .unwrap();
            let region = crate::support::under(&policy, || {
                CurveRegion2::try_from_boundary_paths(&[lens], FillRule::EvenOdd)
            })
            .unwrap()
            .into_value();
            let offset = crate::support::under(&policy, || {
                region.offset(q(1, 4), &OffsetCornerStyle2::Round)
            })
            .unwrap();
            let mut checked = 0;
            for boundary in offset.value.boundary_loops() {
                for curve in boundary.curves().unwrap() {
                    let start = curve.start();
                    if start.coordinates().is_none() {
                        continue;
                    }
                    let outcome =
                        crate::support::under(&policy, || curve.point_locations(&start)).unwrap();
                    match outcome.value {
                        CurvePointLocations2::Locations(found) => assert!(!found.is_empty()),
                        CurvePointLocations2::EntireCurve | CurvePointLocations2::Components(_) => {
                            panic!("offset curves are not constant")
                        }
                    }
                    checked += 1;
                }
            }
            assert!(checked > 0);
        }
    }
}

/// Distinguish self-crossings and closed seams from ordinary span joints
/// on polynomial cubics and their knot-refined NURBS representations.
mod self_intersections {
    use super::{p, q, r};
    use hypercurve::{
        Classification, CubicBezier2, Curve2, CurveCertainty, CurveIntersectionResult2, LineSeg2,
        NurbsCurve2, Point2, PredicatePolicy, Real,
    };

    /// Require certified complete self-intersection evidence without overlaps.
    /// Leave the contact count and transversality to the caller.
    fn self_contacts(curve: &Curve2, policy: &PredicatePolicy) -> CurveIntersectionResult2 {
        let outcome = crate::support::under(policy, || curve.self_intersections()).unwrap();
        assert_eq!(outcome.certainty, CurveCertainty::Certified);
        assert!(outcome.value.is_complete(), "{:?}", outcome.value);
        assert!(outcome.value.overlaps().is_empty());
        outcome.value
    }

    /// The same cubic image refined at interior knots, so joints become span
    /// boundaries that must not be reported as contacts.
    fn refined(controls: [Point2; 4], knots: Vec<Real>, policy: &PredicatePolicy) -> Curve2 {
        let zero = Real::zero;
        let one = Real::one;
        let nurbs = crate::support::under(policy, || {
            crate::support::under(policy, || {
                NurbsCurve2::try_new(
                    3,
                    controls.to_vec(),
                    vec![r(1); 4],
                    vec![zero(), zero(), zero(), zero(), one(), one(), one(), one()],
                )
            })
            .unwrap()
            .into_value()
            .insert_knots(knots)
        })
        .unwrap()
        .into_value();
        Curve2::try_from(nurbs).unwrap()
    }

    /// `x = 14t^3 - 21t^2 + 9t - 1` is odd about the apex `t = 1/2`; the loop
    /// closes at the irrational pair `t = (1 +/- sqrt(3/7)) / 2`.
    fn loop_controls() -> [Point2; 4] {
        [p(-1, 0), p(2, 3), p(-2, 3), p(1, 0)]
    }

    /// Require one transverse crossing on the cubic loop with a nonscalar first
    /// local parameter and no directly stored point coordinates.
    #[test]
    fn authored_loop_reports_one_unordered_crossing() {
        let policy = PredicatePolicy::STRICT;
        let [a, b, c, d] = loop_controls();
        let curve = Curve2::try_from(CubicBezier2::new(a, b, c, d)).unwrap();
        let result = self_contacts(&curve, &policy);
        assert_eq!(result.contacts().len(), 1);
        let contact = &result.contacts()[0];
        assert!(contact.is_certified_transverse());
        assert!(contact.first().local_parameter().scalar().is_none());
        assert!(contact.point().coordinates().is_none());
    }

    /// Refine the loop to two or four spans. Only the transverse crossing should
    /// remain, ordered by increasing span index.
    #[test]
    fn span_joints_are_the_identity_not_contacts() {
        let policy = PredicatePolicy::STRICT;
        for knots in [vec![q(1, 2)], vec![q(1, 4), q(1, 2), q(3, 4)]] {
            let spans = knots.len() + 1;
            let curve = refined(loop_controls(), knots, &policy);
            let result = self_contacts(&curve, &policy);
            assert_eq!(result.contacts().len(), 1, "{spans} spans: {result:?}");
            let contact = &result.contacts()[0];
            assert!(contact.first().span_index() < contact.second().span_index());
            assert!(contact.is_certified_transverse());
        }
    }

    /// Before and after knot insertion, count the closed seam as one contact
    /// with distinct public parameters 0 and 1.
    #[test]
    fn closed_seams_join_distinct_parameters() {
        let policy = PredicatePolicy::STRICT;
        let controls = [p(0, 0), p(2, 2), p(-2, 2), p(0, 0)];
        let [a, b, c, d] = controls.clone();
        let authored = self_contacts(
            &Curve2::try_from(CubicBezier2::new(a, b, c, d)).unwrap(),
            &policy,
        );
        let refined = self_contacts(&refined(controls, vec![q(1, 3)], &policy), &policy);
        for result in [authored, refined] {
            assert_eq!(result.contacts().len(), 1, "{result:?}");
            let contact = &result.contacts()[0];
            let parameter = |location: &hypercurve::CurveLocation2| {
                let Classification::Decided(parameter) =
                    crate::support::under_classified_result(&policy, || location.parameter())
                        .unwrap()
                else {
                    panic!("seam parameters are exact");
                };
                parameter.scalar().cloned()
            };
            assert_eq!(
                (parameter(contact.first()), parameter(contact.second())),
                (Some(r(0)), Some(r(1)))
            );
        }
    }

    /// Require complete self-intersection results with no contacts for a line
    /// and a knot-refined cubic arch with increasing x.
    #[test]
    fn injective_curves_are_disjoint() {
        let policy = PredicatePolicy::STRICT;
        let line = Curve2::try_from(LineSeg2::try_new(p(0, 0), p(1, 2)).unwrap()).unwrap();
        assert!(self_contacts(&line, &policy).is_disjoint());
        let arch = refined([p(0, 0), p(1, 2), p(2, 2), p(3, 0)], vec![q(1, 2)], &policy);
        assert!(self_contacts(&arch, &policy).is_disjoint());
    }

    /// Arcs of one nodal cubic share an algebraic component. Each loop half is
    /// monotone in `y`, yet the halves cross at the node away from their
    /// parameter correspondence, which only the shared joint satisfies.
    #[test]
    fn shared_component_arcs_retain_their_node_crossing() {
        let policy = PredicatePolicy::STRICT;
        let [a, b, c, d] = loop_controls();
        let curve = Curve2::try_from(CubicBezier2::new(a, b, c, d)).unwrap();
        let (left, right) = crate::support::under(&policy, || curve.split_at(q(1, 2).into()))
            .unwrap()
            .into_value();
        for (first, second) in [(&left, &right), (&right, &left)] {
            let result = crate::support::under(&policy, || first.intersect_curve(second)).unwrap();
            assert_eq!(result.certainty, CurveCertainty::Certified);
            let result = result.value;
            assert!(result.is_complete() && result.overlaps().is_empty());
            assert_eq!(result.contacts().len(), 2, "{result:?}");
            assert_eq!(
                result
                    .contacts()
                    .iter()
                    .filter(|contact| contact.is_certified_transverse())
                    .count(),
                1
            );
        }

        // Overlapping arcs keep both the shared piece and the node crossing.
        let (early, _) = crate::support::under(&policy, || curve.split_at(q(11, 20).into()))
            .unwrap()
            .into_value();
        let (_, early) = crate::support::under(&policy, || early.split_at(q(3, 11).into()))
            .unwrap()
            .into_value();
        let (_, late) = crate::support::under(&policy, || curve.split_at(q(9, 20).into()))
            .unwrap()
            .into_value();
        let (late, _) = crate::support::under(&policy, || late.split_at(q(8, 11).into()))
            .unwrap()
            .into_value();
        let result = crate::support::under(&policy, || early.intersect_curve(&late))
            .unwrap()
            .value;
        assert!(result.is_complete(), "{result:?}");
        assert_eq!(result.overlaps().len(), 1, "{result:?}");
        assert_eq!(
            result
                .contacts()
                .iter()
                .filter(|contact| contact.is_certified_transverse())
                .count(),
            1,
            "{result:?}"
        );
    }
}
