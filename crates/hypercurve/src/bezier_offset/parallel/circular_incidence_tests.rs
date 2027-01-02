//! Exact circle-chart parallels, finite incidence and retained source parameters.

use super::*;
use crate::classify::is_zero;

/// Constructs a rational fixture coordinate from signed integers. All denominators here are nonzero.
fn q(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}

/// Builds the counterclockwise unit quarter-circle translated by `center`.
/// Scaling all three homogeneous weights by the same nonzero integer preserves
/// the chart and its orientation, including when the common factor is negative.
fn circular_source(center: &Point2, weight: i32) -> RationalBezier2 {
    let arc = crate::CircularArc2::try_from_center(
        center.translated(Real::one(), Real::zero()),
        center.translated(Real::zero(), Real::one()),
        center.clone(),
        false,
    )
    .unwrap();
    let (implicit, circle) = crate::arc_bezier::circular_conic_provenance(&arc).unwrap();
    // C + ((1-t^2)/(1+t^2), 2t/(1+t^2)), with the original parameter.
    RationalBezier2::try_new(
        vec![
            arc.start().clone(),
            center.translated(Real::one(), Real::one()),
            arc.end().clone(),
        ],
        vec![weight.into(), weight.into(), (2 * weight).into()],
    )
    .unwrap()
    .with_implicit_quadratic_conic(implicit, Some(circle))
}

/// The unit left parallel of (80t−40,14) crosses the radius-25 circle
/// at (±20,15). Only (20,15) belongs to the arc from (25,0) to (7,24).
/// The rational chart reaches it at its midpoint, with increasing y.
#[test]
fn circle_inverse_chart_preserves_refusal_and_retries() {
    use crate::test_support::{after_denial, assert_same_point, decided_ok};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = crate::QuadraticBezier2::new(pt!(-40, 14), pt!(0, 14), pt!(40, 14));
        let parallel = source.parallel_left(Real::one()).unwrap();
        let circle = RationalBezier2::try_new(
            vec![pt!(25, 0), Point2::new(25.into(), q(75, 4)), pt!(7, 24)],
            vec![Real::one(), q(4, 5), Real::one()],
        )
        .unwrap();
        let solve = || {
            parallel.rational_quadratic_circle_intersections_fast_path_with_tangent_field(
                &circle, None, None, &policy,
            )
        };
        // Cancel as the inverse reads its first source root. A second
        // chart must not mask cancellation during divisor selection.
        let conic = decided_ok(circle.materialized_quadratic_representative(&policy)).unwrap();
        let root = BezierParameter2::Exact(q(3, 4));
        let cancellation = hypersolve::work_budget::CancellationToken::new();
        let cancelled = hypersolve::work_budget::with_cancellable_budget(
            crate::WorkBudget::UNLIMITED,
            &cancellation,
            || {
                let roots = std::iter::once_with(|| {
                    cancellation.cancel();
                    &root
                });
                assert_eq!(
                    parallel
                        .circle_rational_quadratic_parameter_maps(
                            &pt!(0, 0),
                            &625.into(),
                            &conic,
                            None,
                            roots,
                            &policy,
                        )
                        .unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            },
        );
        assert_eq!(
            cancelled.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
        // Squaring admits both y=15 and y=13. Four projection rows
        // precede the first four-slot deflation of a represented root.
        assert_eq!(
            crate::storage::with_refused_workspace(4, 0, solve).unwrap(),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(
            crate::storage::with_refused_workspace(4, 4, solve).unwrap(),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        // Refuse root ordering, the batch of multiplicity checks,
        // the retained root list and the contact staging buffers.
        // No refusal may start a second solve.
        let intersect = || parallel.intersections(&circle, &policy);
        for (slots, skip) in [(4, 1), (4, 2), (4, 3), (4, 5), (4, 6), (4, 7), (2, 0)] {
            assert_eq!(
                crate::storage::with_refused_workspace(slots, skip, intersect).unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        after_denial(|| {
            assert_eq!(
                solve().unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
            assert_eq!(
                intersect().unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        let result = decided_ok(
            crate::evaluate_under(policy.predicate_policy(), solve)
                .certified()
                .unwrap(),
        )
        .expect("single circular chart");
        assert!(result.is_complete());
        assert!(result.overlaps().is_empty() && result.parameter_components().is_empty());
        let [contact] = result.contacts() else {
            panic!("one transverse contact on the retained arc")
        };
        assert_eq!(
            contact.parallel_parameter(),
            &BezierParameter2::Exact(q(3, 4))
        );
        assert_eq!(contact.other_parameter(), &BezierParameter2::Exact(q(1, 2)));
        assert_same_point(contact.point(), &pt!(20, 15).into(), &policy);
        assert_eq!(contact.tangent_cross_sign(), Some(RealSign::Positive));
        assert!(contact.is_certified_transverse());
        let retry = crate::evaluate_under(policy.predicate_policy(), intersect);
        assert_eq!(decided_ok(retry.certified().unwrap()), result);
    }
}

/// An injective degree-six circle chart loses its tangent at the midpoint. Both
/// traversals must preserve the undefined normal there.
#[test]
fn circular_component_does_not_fill_a_stationary_normal_parameter() {
    let policy = CurveContext::STRICT;
    let arc = crate::CircularArc2::try_from_center(pt!(1, 0), pt!(0, 1), pt!(0, 0), false).unwrap();
    let (implicit, circle) = crate::arc_bezier::circular_conic_provenance(&arc).unwrap();
    // C(s)=((1-s²)/(1+s²),2s/(1+s²)), s=4t³-6t²+3t.
    // This chart is injective, but ds/dt=3(2t-1)² vanishes at t=1/2.
    let bernstein = |coefficients: &[i32]| {
        crate::bezier_parameter::power_to_bernstein_coefficients(
            &coefficients
                .iter()
                .copied()
                .map(Real::from)
                .collect::<Vec<_>>(),
            6,
        )
        .unwrap()
    };
    let xs = bernstein(&[1, 0, -9, 36, -60, 48, -16]);
    let ys = bernstein(&[0, 6, -12, 8]);
    let weights = bernstein(&[1, 0, 9, -36, 60, -48, 16]);
    let controls = xs
        .iter()
        .zip(&ys)
        .zip(&weights)
        .map(|((x, y), weight)| Point2::new((x / weight).unwrap(), (y / weight).unwrap()))
        .collect();
    let source = RationalBezier2::try_new(controls, weights)
        .unwrap()
        .with_implicit_quadratic_conic(implicit, Some(circle));
    for source in [source.clone(), source.reversed().unwrap()] {
        assert_eq!(source.degree(), 6);
        let parallel = source.parallel_left(q(1, 4)).unwrap();
        assert!(matches!(
            parallel.point_at_with_policy(&q(1, 2), &policy),
            Ok(Classification::Uncertain(UncertaintyReason::Boundary))
        ));
        assert!(matches!(
            parallel.exact_rational_parallel_component(&policy).unwrap(),
            Classification::Decided(None)
        ));
    }
}

/// Checks the signed radius after offsets and reversal about rational and radical
/// centers. The exact pair solver separates nearby concentric supports, retains
/// coincident arcs, and distinguishes external tangency from a positive gap.
#[test]
fn circular_native_components_preserve_normal_side_and_contacts() {
    let policy = CurveContext::STRICT;
    let epsilon = (Real::one() / Real::from(1_000_000_000_000_i64)).unwrap();
    for center in [
        pt!(0, 0),
        Point2::new(Real::from(2).sqrt().unwrap(), Real::from(3).sqrt().unwrap()),
    ] {
        let source = circular_source(&center, 1);
        for reversed in [false, true] {
            let source = if reversed {
                source.reversed().unwrap()
            } else {
                source.clone()
            };
            for distance in [q(-1, 4), q(1, 4), q(3, 2)] {
                let scale = Real::one() - &distance;
                let signed_distance = if reversed {
                    -&distance
                } else {
                    distance.clone()
                };
                let parallel = source.parallel_left(signed_distance.clone()).unwrap();
                let Classification::Decided(Some(component)) =
                    parallel.exact_rational_parallel_component(&policy).unwrap()
                else {
                    panic!("a regular quadratic circular chart has an exact component");
                };
                for parameter in [Real::zero(), q(1, 3), Real::one()] {
                    let point = source.point_at(&parameter).unwrap();
                    let (x, y) = point.delta_from(&center);
                    let expected = center.translated(x * &scale, y * &scale);
                    assert_eq!(
                        CurvePoint2::from(component.point_at(&parameter).unwrap())
                            .same_point(&expected.into(), &policy),
                        Classification::Decided(true)
                    );
                }
                let other = source.parallel_left(&signed_distance + &epsilon).unwrap();
                for (first, second) in [(&parallel, &other), (&other, &parallel)] {
                    let Classification::Decided(Some(result)) = first
                        .rational_unit_parallel_pair_intersections(second, None, &policy)
                        .unwrap()
                    else {
                        panic!("distinct concentric circular images must decide");
                    };
                    assert!(result.is_empty());
                }
                let Classification::Decided(Some(coincident)) = parallel
                    .rational_unit_parallel_pair_intersections(&parallel, None, &policy)
                    .unwrap()
                else {
                    panic!("coincident images must preserve their correspondence");
                };
                assert!(coincident.is_complete() && !coincident.overlaps().is_empty());
            }
        }
        let first = source.parallel_left(q(1, 4)).unwrap();
        for gap in [Real::zero(), epsilon.clone()] {
            let other_center = center.translated(q(3, 2) + &gap, Real::zero());
            let other = circular_source(&pt!(0, 0), 1)
                .transformed_affine([
                    &-Real::one(),
                    &Real::zero(),
                    &Real::zero(),
                    &Real::one(),
                    other_center.x(),
                    other_center.y(),
                ])
                .unwrap()
                .parallel_left(q(-1, 4))
                .unwrap();
            for (first, second) in [(&first, &other), (&other, &first)] {
                let Classification::Decided(Some(result)) = first
                    .rational_unit_parallel_pair_intersections(second, None, &policy)
                    .unwrap()
                else {
                    panic!("tangent and disjoint finite circle pairs must decide");
                };
                assert!(result.is_complete() && result.overlaps().is_empty());
                if gap != Real::zero() {
                    assert!(result.contacts().is_empty());
                } else {
                    assert_eq!(result.contacts().len(), 1);
                    let contact = &result.contacts()[0];
                    assert_eq!(contact.first_parameter().scalar(), Some(&Real::zero()));
                    assert_eq!(contact.second_parameter().scalar(), Some(&Real::zero()));
                }
            }
        }
    }
}

/// Checks the two endpoint crossings, a tangent point and a separated circle
/// on either traversal, including elevated charts and offsets past the center.
#[test]
fn circular_parallel_incidence_keeps_points_order_and_normal_sheet() {
    let policy = CurveContext::STRICT;
    for center in [
        pt!(0, 0),
        Point2::new(Real::from(2).sqrt().unwrap(), Real::from(3).sqrt().unwrap()),
    ] {
        for degree in [2, 5] {
            for weight in [1, -3] {
                let source = circular_source(&center, weight)
                    .elevated_to_degree(degree)
                    .unwrap();
                for reverse in [false, true] {
                    let source = if reverse {
                        source.reversed().unwrap()
                    } else {
                        source.clone()
                    };
                    for distance in [Real::zero(), q(1, 2), q(3, 2)] {
                        let scale = Real::one() - &distance;
                        let distance = if reverse { -distance } else { distance };
                        let parallel = source.parallel_left(distance).unwrap();
                        let query_center = center.translated(scale.clone(), scale.clone());
                        let radius_squared = &scale * &scale;
                        let contacts = crate::test_support::decided_ok(
                            parallel.retained_circular_source_incidence(
                                &query_center,
                                &radius_squared,
                                &CurveParameterRange2::unit(),
                                &policy,
                            ),
                        )
                        .expect("the circular chart must retain its exact intersection points");
                        assert_eq!(contacts.len(), 2);
                        for (index, contact) in contacts.iter().enumerate() {
                            let expected_parameter = Real::from(u8::try_from(index).unwrap());
                            assert_eq!(
                                contact
                                    .parameter
                                    .cmp_by_refinement_with_policy(
                                        &BezierParameter2::Exact(expected_parameter),
                                        &policy
                                    )
                                    .unwrap(),
                                Classification::Decided(std::cmp::Ordering::Equal)
                            );
                            let at_x_axis = (index == 0) ^ reverse;
                            let expected = if at_x_axis {
                                center.translated(scale.clone(), Real::zero())
                            } else {
                                center.translated(Real::zero(), scale.clone())
                            };
                            assert_eq!(contact.point.as_ref(), Some(&expected));
                            assert_eq!(
                                is_zero(
                                    &(expected.distance_squared(&center) - &radius_squared),
                                    &policy
                                ),
                                Some(true)
                            );
                            assert_eq!(
                                is_zero(
                                    &(expected.distance_squared(&query_center) - &radius_squared),
                                    &policy
                                ),
                                Some(true)
                            );
                            assert_eq!(
                                contact.radial_crossing_sign,
                                Some(if index == 0 {
                                    RealSign::Negative
                                } else {
                                    RealSign::Positive
                                })
                            );
                        }
                        let trim =
                            CurveParameterRange2::new_validated(q(1, 4).into(), q(3, 4).into());
                        assert!(
                            crate::test_support::decided_ok(
                                parallel.retained_circular_source_incidence(
                                    &query_center,
                                    &radius_squared,
                                    &trim,
                                    &policy
                                )
                            )
                            .unwrap()
                            .is_empty()
                        );
                        let tangent_center =
                            center.translated(Real::from(2) * &scale, Real::zero());
                        let tangent = crate::test_support::decided_ok(
                            parallel.retained_circular_source_incidence(
                                &tangent_center,
                                &radius_squared,
                                &CurveParameterRange2::unit(),
                                &policy,
                            ),
                        )
                        .unwrap();
                        assert_eq!(tangent.len(), 1);
                        assert_eq!(
                            tangent[0].parameter.scalar(),
                            Some(&Real::from(u8::from(reverse)))
                        );
                        assert_eq!(tangent[0].radial_crossing_sign, Some(RealSign::Zero));
                        assert_eq!(
                            tangent[0].point,
                            Some(center.translated(scale.clone(), Real::zero()))
                        );
                        // A nearby but distinct circle is disjoint; no tolerance may merge it.
                        let exterior = center.translated(
                            (Real::from(2) + q(1, 1_000_000_000)) * &scale,
                            Real::zero(),
                        );
                        assert!(
                            crate::test_support::decided_ok(
                                parallel.retained_circular_source_incidence(
                                    &exterior,
                                    &radius_squared,
                                    &CurveParameterRange2::unit(),
                                    &policy
                                )
                            )
                            .unwrap()
                            .is_empty()
                        );
                    }
                }
            }
        }
    }
}

/// Checks the limits of the isolated circle-contact shortcut for an extended
/// parameter range, coincident supports and a parallel collapsed to its center.
#[test]
fn circular_parallel_recognition_defers_extensions_collapse_and_overlap() {
    let center = pt!(0, 0);
    let source = circular_source(&center, 1);
    let parallel = source.parallel_left(q(1, 2)).unwrap();
    let policy = CurveContext::STRICT;
    let extension = CurveParameterRange2::new_validated(Real::from(-1).into(), Real::one().into());
    assert!(
        crate::test_support::decided_ok(parallel.retained_circular_source_incidence(
            &pt!(1, 0),
            &q(1, 4),
            &extension,
            &policy
        ))
        .is_none()
    );
    assert!(
        crate::test_support::decided_ok(parallel.retained_circular_source_incidence(
            &center,
            &q(1, 4),
            &CurveParameterRange2::unit(),
            &policy
        ))
        .is_none()
    );
    assert!(
        crate::test_support::decided_ok(
            parallel
                .with_distance(Real::one())
                .unwrap()
                .retained_circular_source_incidence(
                    &pt!(1, 0),
                    &Real::one(),
                    &CurveParameterRange2::unit(),
                    &policy
                )
        )
        .is_none()
    );
}

/// Checks the exact touching point and its authored parameter at internal
/// tangency. A supplied tangent witness with zero multiplicity is invalid.
#[test]
fn circular_parallel_internal_tangency_retains_the_original_parameter() {
    // The center distance is 85/16; after a 1/16 outward offset the
    // clockwise source radius is 94/16 = 85/16 + 9/16. The two circles
    // therefore touch internally at (9/16)*(13/85, -84/85).
    let center = Point2::new(q(-13, 16), q(21, 4));
    let radius = q(93, 16);
    let start = center.translated(radius.clone(), Real::zero());
    let end = center.translated(Real::zero(), -&radius);
    let arc =
        crate::CircularArc2::try_from_center(start.clone(), end.clone(), center.clone(), true)
            .unwrap();
    let (implicit, circle) = crate::arc_bezier::circular_conic_provenance(&arc).unwrap();
    let source = RationalBezier2::try_new(
        vec![start, center.translated(radius.clone(), -radius), end],
        vec![Real::one(), Real::one(), Real::from(2)],
    )
    .unwrap()
    .with_implicit_quadratic_conic(implicit, Some(circle));
    let parallel = source.parallel_left(q(1, 16)).unwrap();
    let Classification::Decided(contacts) = parallel
        .circle_incidence_with_point_evidence(
            &pt!(0, 0),
            &q(81, 256),
            &CurveParameterRange2::unit(),
            &[],
            &CurveContext::STRICT,
        )
        .unwrap()
    else {
        panic!("internal tangency must retain its represented point");
    };
    assert_eq!(contacts.len(), 1);
    assert_eq!(contacts[0].parameter.scalar(), Some(&q(6, 7)));
    assert_eq!(
        contacts[0].point,
        Some(Point2::new(q(117, 1360), q(-189, 340)))
    );
    assert_eq!(contacts[0].radial_crossing_sign, Some(RealSign::Zero));
    assert!(matches!(
        parallel
            .circle_incidence_with_point_evidence(
                &pt!(0, 0),
                &q(81, 256),
                &CurveParameterRange2::unit(),
                &[(q(6, 7), 0)],
                &CurveContext::STRICT,
            )
            .unwrap(),
        Classification::Uncertain(UncertaintyReason::Boundary)
    ));
}

/// Both policies retain the positive intersection of the radius-1/2 circles
/// when the selected root of 3t²−1 is the lower trim endpoint.
#[test]
fn circular_parallel_incidence_certifies_the_selected_trim_boundary() {
    let parallel = circular_source(&pt!(0, 0), 1)
        .parallel_left(q(1, 2))
        .unwrap();
    let parameter = BezierParameter2::Algebraic(
        BezierAlgebraicParameter2::try_isolate(
            BezierParameterPolynomial::try_new_power_basis(vec![
                Real::from(-1),
                Real::zero(),
                Real::from(3),
            ])
            .unwrap(),
            BezierParameterInterval::try_new(q(1, 2), q(2, 3)).unwrap(),
        )
        .unwrap(),
    );
    let range = CurveParameterRange2::new_validated(parameter.into(), Real::one().into());
    // Two circles of radius 1/2, with centers (0,0) and (1/2,0), meet
    // at (1/4, +/-sqrt(3)/4). The first-quadrant chart retains only the
    // positive point, at t=1/sqrt(3), exactly the selected trim boundary.
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || {
            parallel
                .circle_incidence_with_point_evidence(
                    &Point2::new(q(1, 2), Real::zero()),
                    &q(1, 4),
                    &range,
                    &[],
                    &policy,
                )
                .unwrap()
        };
        let retry = crate::evaluate_with_budget(
            policy.predicate_policy(),
            crate::WorkBudget {
                refinements: 4096,
                promotions: 128,
            },
            query,
        );
        let Classification::Decided(contacts) = retry.result.unwrap().certified().unwrap() else {
            panic!("the selected trim boundary must retain its exact contact");
        };
        assert_eq!(contacts.len(), 1);
        let point = contacts[0].point.as_ref().unwrap();
        assert_eq!(point.x(), &q(1, 4));
        assert_eq!(
            is_zero(&(point.y() * point.y() - q(3, 16)), &CurveContext::STRICT),
            Some(true)
        );
        assert_eq!(
            real_sign(point.y(), &CurveContext::STRICT),
            Some(RealSign::Positive)
        );
        assert_eq!(contacts[0].radial_crossing_sign, Some(RealSign::Positive));
    }
}

/// A candidate just outside an algebraic trim needs refinement for exclusion.
/// Checks the denied work kind and the certified empty result on retry.
#[test]
fn circular_parallel_incidence_retries_after_exhausted_trim_comparison() {
    let policy = CurveContext::STRICT;
    let parallel = circular_source(&pt!(0, 0), 1)
        .parallel_left(q(1, 2))
        .unwrap();
    let parameter = BezierParameter2::Algebraic(
        BezierAlgebraicParameter2::try_isolate(
            BezierParameterPolynomial::try_new_power_basis(vec![
                Real::from(-1),
                Real::zero(),
                Real::from(2),
            ])
            .unwrap(),
            BezierParameterInterval::try_new(q(2, 3), q(3, 4)).unwrap(),
        )
        .unwrap(),
    );
    let range = CurveParameterRange2::new_validated(parameter.into(), Real::one().into());
    let t = q(353_553, 500_000);
    let square = &t * &t;
    let point = Point2::new(
        ((Real::one() - &square) / (Real::from(2) * (Real::one() + &square))).unwrap(),
        (&t / (Real::one() + &square)).unwrap(),
    );
    let center = Point2::new(Real::from(2) * point.x(), Real::from(2) * point.y());
    // The second radius-1/2 circle touches the parallel at this rational
    // parameter, just before the independently isolated sqrt(1/2) trim.
    assert_eq!(
        real_sign(&(square - q(1, 2)), &policy),
        Some(RealSign::Negative)
    );
    let query = || {
        parallel
            .circle_incidence_with_point_evidence(&center, &q(1, 4), &range, &[], &policy)
            .unwrap()
    };
    let native_denial = hypersolve::work_budget::with_budget(crate::WorkBudget::ZERO, || {
        assert!(matches!(
            parallel
                .retained_circular_source_incidence(&center, &q(1, 4), &range, &policy)
                .unwrap(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        ));
    });
    assert_eq!(
        native_denial.result.unwrap_err().kind(),
        crate::WorkKind::RootRefinement
    );
    let denied =
        crate::evaluate_with_budget(policy.predicate_policy(), crate::WorkBudget::ZERO, || {
            assert!(matches!(
                query(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
        });
    let Err(exhausted) = denied.result else {
        panic!("the unresolved trim comparison requires a refinement");
    };
    assert_eq!(exhausted.kind(), crate::WorkKind::RootRefinement);
    let retry = crate::evaluate_with_budget(
        policy.predicate_policy(),
        crate::WorkBudget {
            refinements: 4096,
            promotions: 128,
        },
        query,
    );
    let Classification::Decided(contacts) = retry.result.unwrap().certified().unwrap() else {
        panic!("an exhausted trim comparison must not poison its retry");
    };
    assert!(contacts.is_empty());
}

/// A denied request must reach both the rational component consumer and the
/// incidence query even when concentric-circle geometry is available on retry.
#[test]
fn denied_circular_component_cannot_publish_a_rational_image() {
    let source = circular_source(&pt!(0, 0), 1);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let parallel = source.parallel_left(q(1, 2)).unwrap();
        let denied = hypersolve::work_budget::with_budget(crate::WorkBudget::ZERO, || {
            hypersolve::work_budget::consume(crate::WorkKind::AlgebraicPromotion, 1).unwrap_err();
            assert!(matches!(
                parallel.exact_circular_parallel_component(&policy).unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
            assert!(matches!(
                parallel
                    .retained_circular_component_on_range(&CurveParameterRange2::unit(), &policy)
                    .unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
            assert!(matches!(
                parallel.exact_rational_parallel_component(&policy).unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
            assert!(matches!(
                parallel
                    .circle_incidence_with_point_evidence(
                        &pt!(3, 0),
                        &q(1, 4),
                        &CurveParameterRange2::unit(),
                        &[],
                        &policy
                    )
                    .unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            crate::WorkKind::AlgebraicPromotion
        );
        let curve =
            crate::test_support::decided_ok(parallel.exact_rational_parallel_component(&policy))
                .unwrap();
        assert_eq!(
            curve.point_at(&Real::zero()).unwrap(),
            Point2::new(q(1, 2), Real::zero())
        );
        let contacts =
            crate::test_support::decided_ok(parallel.circle_incidence_with_point_evidence(
                &pt!(3, 0),
                &q(1, 4),
                &CurveParameterRange2::unit(),
                &[],
                &policy,
            ));
        assert!(contacts.is_empty());
    }
}

/// Both unit parallels of (2t−1,0) touch the unit circle at t=1/2.
/// The squared eliminant is 4(2t−1)⁴. Increasing the certified order
/// from two to four must remove just the two remaining factors.
#[test]
fn circle_deflation_storage_refusal_preserves_tangent_order() {
    let parallel = crate::QuadraticBezier2::new(pt!(-1, 0), pt!(0, 0), pt!(1, 0))
        .parallel_left(Real::one())
        .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || {
            parallel.circle_incidence_with_tangent_field(
                &pt!(0, 0),
                &Real::one(),
                &CurveParameterRange2::unit(),
                &[(q(1, 2), 2), (q(1, 2), 4)],
                None,
                &policy,
            )
        };
        // The authored quadratic keeps its leading zero. Squaring
        // the radial polynomial and multiplying by squared speed
        // leaves eleven slots before the four divisions. Also check
        // the certificate list and the final single-contact result.
        for size in [10, 9, 8, 7, 2, 1] {
            assert_eq!(
                crate::storage::with_refused_workspace(size, 0, query).unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        // The first nine- and seven-slot rows now hold the squares
        // of the radial and normal terms. Reach both quotients too.
        for size in [9, 7] {
            assert_eq!(
                crate::storage::interrupt_workspace_for::<Real, _>(size, 1, None, query).unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        assert_eq!(
            crate::storage::refuse_workspace_for::<(BezierParameter2, Option<RealSign>), _>(
                1, query
            )
            .unwrap(),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(
            query().unwrap(),
            Classification::Decided(vec![(
                BezierParameter2::Exact(q(1, 2)),
                Some(RealSign::Zero)
            )])
        );
    }
}

/// A failed copy of X, Y or W must leave the shared differential empty.
/// On retry the unit chart has H = (−4t, 2−2t²) and H × H′ = 8+8t².
#[test]
fn derivative_storage_circle_chart() {
    use crate::storage::with_refused_workspace;
    let source = circular_source(&pt!(0, 0), 1);
    source.homogeneous_power_basis().unwrap();
    let parallel =
        BezierParallel2::from_source(BezierParallelSource2::Rational(source), q(1, 4)).unwrap();
    for skip in 0..3 {
        assert!(matches!(
            with_refused_workspace(3, skip, || parallel.differential()),
            Err(CurveError::StorageUnavailable)
        ));
        assert!(parallel.data.source.differential.get().is_none());
    }
    let diff = parallel.differential().unwrap();
    assert_eq!(diff.tangent_x, [0, -4, 0, 0].map(Real::from));
    assert_eq!(diff.tangent_y, [2, 0, -2].map(Real::from));
    assert_eq!(diff.tangent_derivative_x, [-4, 0, 0].map(Real::from));
    assert_eq!(diff.tangent_derivative_y, [0, -4].map(Real::from));
    assert_eq!(
        diff.turn_numerator().unwrap(),
        [8, 0, 8, 0, 0].map(Real::from)
    );
    assert!(std::ptr::eq(diff, parallel.differential().unwrap()));
}

/// Preserve both oriented tangent rows, including the explicit high zero,
/// across either refused copy of a regularized circle field.
#[test]
fn derivative_storage_regularized_field() {
    let field = BezierAnalyticParallelTangentField2 {
        x: [0, -4, 0].map(Real::from).to_vec(),
        y: [2, 0, -2].map(Real::from).to_vec(),
    };
    let run = || BezierParallelDifferential2::from_field(&field);
    for skip in 0..2 {
        assert!(matches!(
            crate::storage::with_refused_workspace(3, skip, run),
            Err(CurveError::StorageUnavailable)
        ));
    }
    let diff = run().unwrap();
    assert_eq!(diff.tangent_x, field.x);
    assert_eq!(diff.tangent_y, field.y);
    assert_eq!(diff.tangent_derivative_x, [-4, 0].map(Real::from));
    assert_eq!(diff.tangent_derivative_y, [0, -4].map(Real::from));
    assert_eq!(diff.turn_numerator().unwrap(), [8, 0, 8, 0].map(Real::from));
}

/// The inward half-radius offset has two endpoint crossings with
/// the circle centered at (1/2,1/2) and one tangency at (1/2,0)
/// with the circle centered at (1,0). Refuse the output buffer before
/// either solve can supply contacts or start a different solver.
#[test]
fn circular_contact_storage() {
    use crate::test_support::decided_ok;
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let parallel = circular_source(&pt!(0, 0), 1)
            .parallel_left(q(1, 2))
            .unwrap();
        let secant = Point2::new(q(1, 2), q(1, 2));
        let tangent = pt!(1, 0);
        let range = CurveParameterRange2::unit();
        let r2 = q(1, 4);
        for (center, n) in [(&secant, 2), (&tangent, 1)] {
            let solve =
                || parallel.circle_incidence_with_point_evidence(center, &r2, &range, &[], &policy);
            let interrupt = |token| {
                crate::storage::interrupt_growth::<BezierParallelCircleIncidence2, _>(
                    0, token, solve,
                )
            };
            assert!(matches!(
                interrupt(None),
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
            let cancel = CancellationToken::new();
            let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &cancel, || {
                assert!(matches!(
                    interrupt(Some(cancel.clone())),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ));
            });
            assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
            let hits = decided_ok(crate::test_support::check_rational_dispatch(
                (0, if n == 1 { 63 } else { 69 }),
                solve,
            ));
            assert_eq!(hits.len(), n);
            assert_eq!(hits[0].parameter.scalar(), Some(&Real::zero()));
            assert_eq!(hits[0].point, Some(Point2::new(q(1, 2), Real::zero())));
            assert_eq!(
                hits[0].radial_crossing_sign,
                Some(if n == 1 {
                    RealSign::Zero
                } else {
                    RealSign::Negative
                })
            );
            if n == 2 {
                assert_eq!(hits[1].parameter.scalar(), Some(&Real::one()));
                assert_eq!(hits[1].point, Some(Point2::new(Real::zero(), q(1, 2))));
                assert_eq!(hits[1].radial_crossing_sign, Some(RealSign::Positive));
            }
        }
    }
}

/// Prior denial blocks even a decline for an ordinary polynomial
/// line with no rational circular chart.
#[test]
fn circular_contact_decline_after_denial() {
    let line = crate::QuadraticBezier2::new(pt!(-1, 0), pt!(0, 0), pt!(1, 0))
        .parallel_left(Real::one())
        .unwrap();
    let policy = CurveContext::STRICT;
    let query = || {
        line.retained_circular_source_incidence(
            &pt!(0, 0),
            &Real::one(),
            &CurveParameterRange2::unit(),
            &policy,
        )
    };
    crate::test_support::after_denial(|| {
        assert!(matches!(
            query(),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        ));
        assert!(matches!(
            line.exact_circular_parallel_component(&policy),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        ));
    });
    assert!(crate::test_support::decided_ok(query()).is_none());
}

/// Cancellation while installing a nonzero concentric image must
/// prevent publication of an otherwise exact rational chart.
#[test]
fn circular_contact_cancel_owner() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let parallel = circular_source(&pt!(0, 0), 1)
        .parallel_left(q(1, 2))
        .unwrap();
    let policy = CurveContext::STRICT;
    let query = || parallel.exact_circular_parallel_component(&policy);
    let token = CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        assert!(matches!(
            crate::storage::interrupt_owner::<crate::rational_bezier::RationalQuadraticCircle2, _>(
                0,
                Some(token.clone()),
                query
            ),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        ));
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    let curve = crate::test_support::decided_ok(query()).unwrap();
    assert_eq!(
        curve.point_at(&Real::zero()).unwrap(),
        Point2::new(q(1, 2), Real::zero())
    );
}

/// Scaling a circle's provenance needs the signed radius relation,
/// never the source's implicit coefficients. Leave the first equation
/// reservation for the caller that actually asks for the image equation.
#[test]
fn circular_contact_equation_owner() {
    use crate::storage::interrupt_owner;
    let arc =
        || crate::CircularArc2::try_from_center(pt!(1, 0), pt!(0, 1), pt!(0, 0), false).unwrap();
    let (_, circle) = crate::arc_bezier::circular_conic_provenance(&arc()).unwrap();
    for source in [arc(), arc().with_retained_circular_conic(Some(circle))] {
        let scale = q(-1, 2);
        let image = interrupt_owner::<[Real; 6], _>(0, None, || {
            let image = crate::arc_bezier::concentric_image(&source, &scale).unwrap();
            assert!(matches!(
                image.implicit_coefficients(),
                Err(CurveError::StorageUnavailable)
            ));
            image
        });
        assert_eq!(image.center, pt!(0, 0));
        assert_eq!(image.radius_squared, q(1, 4));
        assert_eq!(
            &*image.implicit_coefficients().unwrap(),
            &[
                Real::one(),
                Real::zero(),
                Real::one(),
                Real::zero(),
                Real::zero(),
                q(-1, 4)
            ]
        );
    }
}

/// The closed suffix admits only the second crossing. A refused
/// insertion at the included endpoint must not look like an empty trim.
#[test]
fn circular_contact_clipped_retry() {
    let parallel = circular_source(&pt!(0, 0), -3)
        .parallel_left(q(1, 2))
        .unwrap();
    let center = Point2::new(q(1, 2), q(1, 2));
    let trim = CurveParameterRange2::new_validated(q(1, 4).into(), Real::one().into());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let solve =
            || parallel.retained_circular_source_incidence(&center, &q(1, 4), &trim, &policy);
        assert!(matches!(
            crate::storage::interrupt_growth::<BezierParallelCircleIncidence2, _>(0, None, solve),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        let hits = crate::test_support::decided_ok(solve()).unwrap();
        assert_eq!(hits.len(), 1);
        assert_eq!(hits[0].parameter.scalar(), Some(&Real::one()));
        assert_eq!(hits[0].radial_crossing_sign, Some(RealSign::Positive));
        assert_eq!(hits[0].point, Some(Point2::new(Real::zero(), q(1, 2))));
    }
}
