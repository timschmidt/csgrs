//! Reuse of the selected circle and analytic parallel at a known visit.

use super::*;
use crate::test_support::{after_denial, decided_ok};
use crate::{PredicatePolicy, evaluate_under};
use std::cmp::Ordering;

/// Q(t)=(t,t−1) meets the unit circle at t=0 and t=1. Both
/// points are on the counterclockwise half starting at (−a,−a)
/// with a²=1/2 and a positive. The tangent at Q(0) is (1,0).
pub(super) fn diagonal() -> BezierParallel2 {
    QuadraticBezier2::from_line_segment(LineSeg2::try_new(pt!(0, -1), pt!(1, 0)).unwrap())
        .unwrap()
        .parallel_left(Real::zero())
        .unwrap()
}

/// Keep the same recursive equations while varying whether the
/// two-root specialization is available.
fn system(
    policy: &CurveContext,
    direct: bool,
) -> triomphe::Arc<BezierRecursiveCircleTargetSystem2> {
    let circle = independent_pair_radial_unit_circle(policy);
    let mut system =
        decided_ok(circle.recursive_circle_target_system(&diagonal(), false, false, policy));
    assert!(system.direct_pair_fast_path.is_some());
    if !direct {
        triomphe::Arc::get_mut(&mut system)
            .unwrap()
            .direct_pair_fast_path = None;
    }
    system
}

/// Check a geometric result around a refused operation on the same inputs.
#[track_caller]
pub(super) fn retry<T: std::fmt::Debug + PartialEq>(
    query: impl Fn() -> CurveResult<Classification<T>>,
    expected: T,
) {
    assert_eq!(decided_ok(query()), expected);
    after_denial(|| {
        assert_eq!(
            query().unwrap(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    assert_eq!(decided_ok(query()), expected);
}

/// At t=0 both the cross and dot with (1,1) are positive.
#[test]
fn tangent() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for direct in [true, false] {
            let system = system(&policy, direct);
            retry(
                || {
                    system.tangent_cross_dot_source_sign(
                        &Real::zero().into(),
                        &Real::one(),
                        &Real::one(),
                        &policy,
                    )
                },
                RealSign::Positive,
            );
        }
    }
}

/// The start radial dotted with Q(0) is a positive and strictly
/// smaller than the squared radius. Neither sign may bypass refusal.
#[test]
fn diameter() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for direct in [true, false] {
            let system = system(&policy, direct);
            for (radial, expected) in [
                (Real::zero(), RealSign::Positive),
                (Real::one(), RealSign::Negative),
            ] {
                retry(
                    || {
                        system.diameter_parameter_sign(
                            &Real::zero().into(),
                            &Real::one(),
                            &radial,
                            &policy,
                        )
                    },
                    expected,
                );
            }
        }
    }
}

/// Denied work cannot produce a regular target witness.
#[test]
fn regularity() {
    let policy = CurveContext::STRICT;
    let system = system(&policy, true);
    let fast = system.direct_pair_fast_path.as_ref().unwrap();
    retry(
        || fast.target_is_regular(&BezierParameter2::Exact(Real::zero()), &policy),
        true,
    );
}

/// Both visits are interior regardless of the denied query between them.
#[test]
fn half_selection() {
    let policy = CurveContext::STRICT;
    let system = system(&policy, true);
    let fast = system.direct_pair_fast_path.as_ref().unwrap();
    for t in [Real::zero(), Real::one()] {
        retry(
            || fast.contact_location(&BezierParameter2::Exact(t.clone()), &policy),
            Some(BezierAlgebraicCuspSemicircleContactLocation2::Interior),
        );
    }
}

/// Qualify the map in its own observation. The visit at t=0 is
/// an independent finite endpoint with a positive tangent cross.
fn qualified_map() -> (
    BezierAlgebraicCuspSemicircleParallelParameterMap2,
    BezierAlgebraicCuspSemicircleParallelContact2,
) {
    let policy = CurveContext::APPROXIMATE_512;
    let circle = independent_pair_radial_unit_circle(&policy);
    let map = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        decided_ok(circle.parallel_parameter_map(&diagonal(), &policy))
    })
    .into_unverified();
    assert_eq!(map.data.policy, policy);
    (
        map,
        BezierAlgebraicCuspSemicircleParallelContact2 {
            parallel_parameter: BezierParameter2::Exact(Real::zero()),
            tangent_cross_sign: Some(RealSign::Positive),
            location: BezierAlgebraicCuspSemicircleContactLocation2::Interior,
            correlation: BezierAlgebraicCuspSemicircleParallelCorrelation2::Independent,
        },
    )
}

/// The positive tangent dot depends on the map even if the
/// underlying frame and the source parameter are exact.
#[test]
fn qualified_tangent() {
    let (map, contact) = qualified_map();
    assert_eq!(
        qualified_replay(|| map.tangent_cross_dot_source_sign(
            &contact,
            &Real::zero(),
            &Real::one(),
            &CurveContext::APPROXIMATE_512
        )),
        RealSign::Positive
    );
}

/// The selected visit is between the chart start and midpoint.
/// Even the endpoint shortcut relies on this contact's admission.
#[test]
fn qualified_order() {
    let (map, contact) = qualified_map();
    for (u, expected) in [
        (Real::zero(), Ordering::Greater),
        (r!(1 / 2), Ordering::Less),
        (Real::one(), Ordering::Less),
    ] {
        assert_eq!(
            qualified_replay(|| map.contact_order_to_real(
                &contact,
                &u,
                &CurveContext::APPROXIMATE_512
            )),
            expected
        );
    }
}

/// One bisection keeps the first half of the angular chart.
/// The warm bracket must replay the same construction receipt.
#[test]
fn qualified_bracket() {
    let (map, contact) = qualified_map();
    let bracket = qualified_replay(|| {
        map.contact_parameter_bracket(&contact, 1, &CurveContext::APPROXIMATE_512)
    });
    assert_eq!(
        cusp_semicircle_parameter_bracket_bounds(&bracket),
        (&Real::zero(), &r!(1 / 2))
    );
}

/// A refused source sign must survive even with a known one-sided
/// derivative. An ordinary decline still permits an optional tangent.
#[test]
fn scale_preserves_refusals() {
    let parallel = diagonal();
    let scale = |sign| {
        parallel
            .apply_parallel_derivative_scale_to_tangent_sign(
                sign,
                &BezierParameter2::Exact(Real::zero()),
                Some(RealSign::Negative),
                &CurveContext::STRICT,
            )
            .unwrap()
    };
    assert_eq!(
        scale(Classification::Decided(RealSign::Positive)),
        Classification::Decided(Some(RealSign::Negative))
    );
    assert_eq!(
        scale(Classification::Uncertain(UncertaintyReason::Predicate)),
        Classification::Decided(None)
    );
    for reason in [
        UncertaintyReason::StorageUnavailable,
        UncertaintyReason::BudgetExhausted,
    ] {
        assert_eq!(
            scale(Classification::Uncertain(reason)),
            Classification::Uncertain(reason)
        );
    }
}

/// Zero source cross stays zero through a reversal, but still
/// requires a live scope. A zero scale alone supplies no direction.
#[test]
fn scale_zero() {
    let parallel = diagonal();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (source, scale, expected) in [
            (
                RealSign::Zero,
                Some(RealSign::Negative),
                Some(RealSign::Zero),
            ),
            (RealSign::Positive, Some(RealSign::Zero), None),
            (RealSign::Negative, None, Some(RealSign::Negative)),
        ] {
            retry(
                || {
                    parallel.apply_parallel_derivative_scale_to_tangent_sign(
                        Classification::Decided(source),
                        &BezierParameter2::Exact(Real::zero()),
                        scale,
                        &policy,
                    )
                },
                expected,
            );
        }
    }
}

/// A one-field unit circle has a rational start at (1,0).
/// Its exact equations still require a live work scope.
#[test]
fn one_field_map() {
    let policy = CurveContext::STRICT;
    let circle = synthetic_independent_unit_cusp_semicircle(&policy);
    let parallel = diagonal();
    retry(
        || {
            circle
                .parallel_parameter_map(&parallel, &policy)
                .map(|map| map.map(|m| m.data.one_field_system().is_some()))
        },
        true,
    );
}

/// At the circle start the tangent (0,1) has positive dot
/// product with the diagonal's (1,1) at its final parameter.
#[test]
fn angular_dot() {
    let policy = CurveContext::STRICT;
    let circle = synthetic_independent_unit_cusp_semicircle(&policy);
    let contact = BezierAlgebraicCuspSemicircleParallelContact2 {
        parallel_parameter: BezierParameter2::Exact(Real::one()),
        tangent_cross_sign: Some(RealSign::Negative),
        location: BezierAlgebraicCuspSemicircleContactLocation2::Start,
        correlation: BezierAlgebraicCuspSemicircleParallelCorrelation2::Independent,
    };
    let parallel = diagonal();
    retry(
        || circle.parallel_contact_tangent_dot_sign(&parallel, &contact, &policy),
        RealSign::Positive,
    );
}

/// The center at the diagonal's midpoint and the contact on its
/// unit left parallel have the same source visit. At the start
/// the circle tangent points back along the diagonal and its
/// center is right of the forward parallel.
#[test]
fn qualified_endpoint() {
    let policy = CurveContext::APPROXIMATE_512;
    let support = diagonal();
    let other =
        QuadraticBezier2::from_line_segment(LineSeg2::try_new(pt!(0, -1), pt!(1, 0)).unwrap())
            .unwrap()
            .parallel_left(Real::one())
            .unwrap();
    let half = r!(1 / 2);
    let circle = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        decided_ok(
            BezierAlgebraicCuspSemicircle2::from_selected_parallel_normal(
                support,
                half.clone().into(),
                Real::one(),
                false,
                &policy,
            ),
        )
        .unwrap()
    })
    .into_unverified();
    let contact = BezierAlgebraicCuspSemicircleParallelContact2 {
        parallel_parameter: BezierParameter2::Exact(half),
        tangent_cross_sign: Some(RealSign::Zero),
        location: BezierAlgebraicCuspSemicircleContactLocation2::Start,
        correlation: BezierAlgebraicCuspSemicircleParallelCorrelation2::Independent,
    };
    assert_eq!(
        qualified_replay(
            || circle.parallel_contact_endpoint_tangent_topology(&other, &contact, &policy)
        ),
        Some((RealSign::Negative, crate::classify::LineSide::Right))
    );
}

/// The rational unit quarter visits (3/5,4/5) at 1/2 since its
/// homogeneous coordinates are (1−t²,2t,1+t²). Either end of the
/// selected diameter can be the unique interior crossing.
fn rotated_unit_frame(direction: i32) -> BezierRepresentedSelectedRadialCircleFrame2 {
    let exact = |value| AlgebraicRootRepresentation::from_exact_value(value).unwrap();
    BezierRepresentedSelectedRadialCircleFrame2 {
        center: [exact(&Real::zero()), exact(&Real::zero())],
        unit_radial: [exact(&r!(3 / 5)), exact(&r!(4 / 5))],
        signed_radius: Real::from(direction),
    }
}

/// Compare the selected root with the independently known midpoint.
fn midpoint(parameter: &BezierParameter2, policy: &CurveContext) {
    assert_eq!(
        decided_ok(
            parameter.cmp_by_refinement_with_policy(&BezierParameter2::Exact(r!(1 / 2)), policy)
        ),
        Ordering::Equal
    );
}

/// Reversing the quarter keeps its midpoint and swaps its endpoints.
/// Either signed radius gives the same inverse after a refused query.
#[test]
fn inverse() {
    let quarter = finite_chart_unit_quarter();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for curve in [quarter.clone(), quarter.reversed().unwrap()] {
            let controls = decided_ok(curve.quadratic_homogeneous_controls(&policy)).unwrap();
            for direction in [1, -1] {
                let inverse =
                    represented_quadratic_conic_inverse(&rotated_unit_frame(direction), &controls);
                let query = || inverse.interior_parameter(&policy);
                midpoint(&decided_ok(query()), &policy);
                after_denial(|| {
                    assert_eq!(
                        query().unwrap(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    )
                });
                midpoint(&decided_ok(query()), &policy);
            }
        }
    }
}

/// The right quarter crosses the diameter halfway through the
/// parameter range. A closed prefix ending there owns the same cut.
#[test]
fn component() {
    let quarter = finite_chart_unit_quarter();
    let frame = rotated_unit_frame(1);
    let rotation = Similarity2::try_from_real_affine(
        r!(3 / 5),
        -r!(4 / 5),
        r!(4 / 5),
        r!(3 / 5),
        Real::zero(),
        Real::zero(),
    )
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let circle = synthetic_independent_unit_cusp_semicircle(&policy)
            .transform_similarity(&rotation)
            .unwrap();
        for end in [r!(1 / 2), Real::one()] {
            let range = CurveParameterRange2::new_validated(Real::zero().into(), end.into());
            let query =
                || circle.represented_rational_component_system(&quarter, &range, &frame, &policy);
            let check = || {
                let system = decided_ok(query());
                let [parameter] = system.quadratic_selected_parameters.as_deref().unwrap() else {
                    panic!("the selected diameter cuts the closed range once")
                };
                midpoint(parameter, &policy);
            };
            check();
            after_denial(|| {
                assert!(matches!(
                    query(),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ))
            });
            check();
        }
    }
}

/// The diagonal has squared radius 1 + 2t(t−1). Its two endpoint
/// candidates survive projection, but only Q(1) = (1,0) belongs to
/// the upper semicircle. Denied work blocks even an exact center.
#[test]
fn represented_schedule() {
    let policy = CurveContext::STRICT;
    let circle = synthetic_independent_unit_cusp_semicircle(&policy);
    let frame = rotated_unit_frame(1);
    let parallel = diagonal();
    retry(
        || {
            let system = decided!(
                circle.represented_center_parallel_system(&parallel, &frame.center)?,
                Ok
            );
            assert_eq!(system.coordinates.len(), 2);
            let BezierAlgebraicFiberProjection2::Parameters(candidates) = decided!(
                selected_dense_last_axis_parameters(
                    &system.projection,
                    &system.sources,
                    SelectedThirdAxisDomain2::Finite(&CurveParameterRange2::unit()),
                    &policy,
                )?,
                Ok
            ) else {
                panic!("expected two isolated endpoint candidates")
            };
            assert_eq!(candidates.len(), 2);
            let mut visits = Vec::new();
            for (candidate, endpoint) in candidates.into_iter().zip([Real::zero(), Real::one()]) {
                assert!(decided_ok(
                    candidate.same_value(&BezierParameter2::Exact(endpoint), &policy)
                ));
                let contact = decided!(
                    circle
                        .parallel_contact_at_certified_parameter(&parallel, candidate, &policy)?,
                    Ok
                );
                visits.push(contact.map(|visit| (visit.location, visit.tangent_cross_sign)));
            }
            Ok(Classification::Decided(visits))
        },
        vec![
            None,
            Some((
                BezierAlgebraicCuspSemicircleContactLocation2::Start,
                Some(RealSign::Negative),
            )),
        ],
    );
}

/// A cache hit still uses the original pair's radial. Construct the
/// frame in its own qualified operation, warm the equations and ask
/// for them again with and without permission to replay that proof.
#[test]
fn qualified_equations() {
    let policy = CurveContext::APPROXIMATE_512;
    let (map, contact) = pair_contact_replay::upper_contact(&policy);
    let circle = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        decided_ok(BezierAlgebraicCuspSemicircle2::from_selected_circle_radial(
            &map.data.first_semicircle,
            map.first_contact_parameter(&contact),
            Real::one(),
            Real::one(),
            false,
            &policy,
        ))
        .unwrap()
    })
    .into_unverified();
    let other = diagonal();
    let query = || circle.recursive_circle_parallel_system(&other, &policy);
    let warm =
        decided_ok(evaluate_under(PredicatePolicy::APPROXIMATE_512, query).into_unverified());
    assert!(triomphe::Arc::ptr_eq(&warm, &qualified_replay(query)));
}

/// The projection can be cached independently of target regularity.
/// Denial after construction must also protect certified systems.
#[test]
fn warm_equations() {
    let policy = CurveContext::STRICT;
    let circle = independent_pair_radial_unit_circle(&policy);
    let other = diagonal();
    let query = || circle.recursive_circle_parallel_system(&other, &policy);
    let warm = decided_ok(query());
    after_denial(|| {
        assert!(matches!(
            query(),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        ))
    });
    assert!(triomphe::Arc::ptr_eq(&warm, &decided_ok(query())));
}

/// For the reversed start direction the first inverse candidate is
/// the antipode at t=−2 (t=3 after reversal). It belongs to the
/// supporting conic outside the segment. The end of the diameter is
/// at t=1/2 and must remain available to the component partition.
#[test]
fn antipode() {
    let frame = rotated_unit_frame(-1);
    let rotation = Similarity2::try_from_real_affine(
        r!(3 / 5),
        -r!(4 / 5),
        r!(4 / 5),
        r!(3 / 5),
        Real::zero(),
        Real::zero(),
    )
    .unwrap();
    let quarter = finite_chart_unit_quarter();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let circle = synthetic_selected_cusp_semicircle(
            vec![Real::zero()],
            vec![Real::zero()],
            r!(1 / 3),
            r!(1 / 2),
            r!(2 / 3),
            -Real::one(),
            false,
            &policy,
        )
        .transform_similarity(&rotation)
        .unwrap();
        for target in [quarter.clone(), quarter.reversed().unwrap()] {
            let solve = || {
                circle.represented_rational_component_system(
                    &target,
                    &CurveParameterRange2::unit(),
                    &frame,
                    &policy,
                )
            };
            let outcome = crate::policy::resolve_certified_value(&policy, |_| solve());
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
            let system = decided_ok(outcome.value);
            let [parameter] = system.quadratic_selected_parameters.as_deref().unwrap() else {
                panic!("the antipode outside the arc must leave one crossing")
            };
            midpoint(parameter, &policy);
            assert_eq!(
                decided_ok(system.sign(&system.selected_half_plane, parameter, &policy)),
                RealSign::Zero
            );
            assert_eq!(
                decided_ok(system.sign(&system.diameter, parameter, &policy)),
                RealSign::Negative
            );
        }
    }
}

/// v=(t−1/4)²(t−3/4) touches the upper half at 1/4 and enters it
/// at 3/4. A refused rational query must never authorize analytic
/// fallback. The same inputs retain both pieces on retry.
#[test]
fn rational_component_refusal_and_retry() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let target = rational_circle_with_isolated_visit();
        let circle = synthetic_independent_unit_cusp_semicircle(&policy);
        let range = CurveParameterRange2::unit();
        let query = || {
            circle.finite_parallel_intersections_from_rational_component(&target, &range, &policy)
        };
        for skip in [0, 1] {
            let refused = crate::storage::with_refused_workspace(1, skip, query);
            assert!(matches!(
                refused.unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
        }
        after_denial(|| {
            assert!(matches!(
                circle
                    .rational_intersections(&target, &range, &policy)
                    .unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
            assert!(matches!(
                query().unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
        });
        let Some(BezierAlgebraicCuspSemicircleParallelIntersections2::Mapped {
            contacts,
            overlaps,
        }) = decided_ok(query())
        else {
            panic!("expected the isolated touch and shared arc")
        };
        assert_eq!((contacts.len(), overlaps.len()), (1, 1));
        assert!(decided_ok(
            contacts[0]
                .parallel_parameter
                .same_value(&BezierParameter2::Exact(r!(1 / 4)), &policy)
        ));
        let other = overlaps[0].other_range();
        for (actual, expected) in [(other.start(), r!(3 / 4)), (other.end(), Real::one())] {
            assert_eq!(
                decided_ok(actual.cmp_by_refinement(&expected.into(), &policy)),
                Ordering::Equal
            );
        }
    }
}

/// An inconclusive box may fall back to a correlated proof. Refusal is
/// different, even for a constant sign or three already exact parameters.
#[test]
fn bounded_box_preserves_denial_and_decline() {
    let point = BezierParameter2::Exact(Real::zero());
    for (constant, expected) in [(1, Some(RealSign::Positive)), (0, None)] {
        let polynomial = trivariate_multi_affine([constant, 0, 0, 0, 0, 0, 0, 0]);
        retry(
            || trivariate_parameter_triple_bounded_box_sign(&polynomial, &point, &point, &point, 0),
            expected,
        );
    }
}

/// A refused cache key must leave a previously published pair usable.
/// Equal geometry in a fresh owner has its own identity. Retaining the
/// key must not retain the target or its source.
#[test]
fn parallel_equation_key_retry() {
    let policy = CurveContext::STRICT;
    let circle = independent_pair_radial_unit_circle(&policy);
    let first = diagonal();
    let query =
        |parallel: &BezierParallel2| circle.recursive_circle_parallel_system(parallel, &policy);
    let warm = decided_ok(query(&first));
    let second = diagonal();
    let owners = triomphe::Arc::strong_count(&second.data);
    assert!(matches!(
        crate::storage::interrupt_owner::<(), _>(0, None, || query(&second)),
        Err(CurveError::StorageUnavailable)
    ));
    assert!(second.data.equation_key.get().is_none());
    assert!(triomphe::Arc::ptr_eq(
        &warm,
        &decided_ok(query(&first.clone()))
    ));
    let next = decided_ok(query(&second));
    assert!(!triomphe::Arc::ptr_eq(&warm, &next));
    assert!(triomphe::Arc::ptr_eq(&next, &decided_ok(query(&second))));
    assert_eq!(triomphe::Arc::strong_count(&second.data), owners);
    let key = second.data.equation_key.get().unwrap().clone();
    drop(second);
    assert_eq!(triomphe::Arc::strong_count(&key), 2);
    let third = diagonal();
    assert!(!triomphe::Arc::ptr_eq(&next, &decided_ok(query(&third))));
    assert_eq!(triomphe::Arc::strong_count(&key), 1);
}
