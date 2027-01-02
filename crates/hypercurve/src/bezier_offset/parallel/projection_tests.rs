//! Ownership and resource failures when fixed-distance searches combine
//! a finite chart, an algebraic endpoint bridge and an open incident ray.

use super::*;
use crate::test_support::{bivariate, decided_ok, point, ratio, sqrt_half_parameter};
use BezierParameterRayDirection2::{Decreasing, Increasing};

/// The regular support P(t)=(2t,0) has no pole or speed barrier.
fn line() -> BezierParallel2 {
    QuadraticBezier2::new(point(0, 0), point(1, 0), point(2, 0))
        .parallel_left(Real::zero())
        .unwrap()
}

/// Select u=alpha with 2 alpha²=1 over the same positive base root.
/// The initial isolator gives the decreasing bridge its lower anchor 1/2.
fn diagonal(policy: &CurveContext) -> BezierAlgebraicSelectedFiberParameter2 {
    let base = sqrt_half_parameter();
    let root = IsolatedRootInterval {
        lower: base.interval().start().clone(),
        upper: base.interval().end().clone(),
        exact_root: None,
        distinct_root_count: 1,
    };
    BezierAlgebraicSelectedFiberAuthority2::new(bivariate(&[&[0, 1], &[-1]]), base, policy)
        .unwrap()
        .parameter(root)
        .unwrap()
}

/// For a quarter-unit setback the two roots are c±1/8. Each lies
/// strictly inside both orientations of the finite domain. Extending
/// from an interior center must not enumerate either contact twice.
fn check_overlap(center: CurveParameter2, policy: &CurveContext) {
    let support = line();
    for (start, end) in [(Real::zero(), Real::one()), (Real::one(), Real::zero())] {
        let range = CurveParameterRange2::new_validated(start.into(), end.into());
        for direction in [None, Some(Decreasing), Some(Increasing)] {
            let cuts = decided_ok(support.fixed_distance_incidence(
                &support,
                &center,
                &ratio(1, 4),
                &range,
                direction,
                policy,
            ));
            assert_eq!(cuts.len(), 2, "{direction:?}");
            for shift in [ratio(-1, 8), ratio(1, 8)] {
                let expected =
                    decided_ok(center.affine_image_unbounded(&Real::one(), &shift, policy));
                assert_eq!(
                    cuts.iter()
                        .filter(|cut| decided_ok(cut.cmp_by_refinement(&expected, policy)).is_eq())
                        .count(),
                    1
                );
            }
        }
    }
}

/// A represented center at 1/2 has one finite root on each open ray.
#[test]
fn represented_overlap() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        check_overlap(ratio(1, 2).into(), &policy);
    }
}

/// The same two contacts must survive once each for an ordinary
/// algebraic center and for its selected diagonal representation.
#[test]
fn algebraic_overlap() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        check_overlap(
            CurveParameter2::from_selected_fiber(diagonal(&policy)),
            &policy,
        );
        check_overlap(
            BezierParameter2::Algebraic(sqrt_half_parameter()).into(),
            &policy,
        );
    }
}

/// Roots of (4t−3)(2t−1)(t+1) in traversal groups. The decreasing
/// bridge owns 1/2 at the ray anchor. The open ray contributes −1.
#[test]
fn algebraic_bridge_and_ray() {
    let support = line();
    let center = sqrt_half_parameter();
    let range = CurveParameterRange2::new_validated(
        BezierParameter2::Algebraic(center.clone()).into(),
        Real::one().into(),
    );
    let equation = bivariate(&[&[3, -7, -2, 8]]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let project = || {
            support.fixed_distance_candidate_parameters(
                &equation,
                &center,
                &range,
                Some(Decreasing),
                &policy,
            )
        };
        let verify = || {
            let cuts = decided_ok(project());
            assert_eq!(cuts.len(), 3);
            for (cut, expected) in cuts.iter().zip([ratio(3, 4), ratio(1, 2), -Real::one()]) {
                assert!(decided_ok(cut.cmp_by_refinement(&expected.into(), &policy)).is_eq());
            }
        };
        verify();
        assert!(matches!(
            crate::storage::interrupt_growth::<CurveParameter2, _>(0, None, project),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        verify();
    }
}

/// A local image of 2t−1 selects exactly one point. Both the global
/// schedule and local isolation must stop on a refused finite list.
#[test]
fn selected_finite_list() {
    let support = line();
    let equation = bivariate(&[&[-1, 2]]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let center = diagonal(&policy);
        for global in [true, false] {
            let project = || {
                support.selected_fiber_image_parameters(
                    &center,
                    &equation,
                    global.then(|| equation.coefficients[0].clone()),
                    &CurveParameterRange2::unit(),
                    None,
                    &policy,
                )
            };
            for skip in 0..2 {
                assert!(matches!(
                    crate::storage::interrupt_workspace_for::<
                        BezierAlgebraicSelectedFiberParameter2,
                        _,
                    >(1, skip, None, project),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::StorageUnavailable
                    ))
                ));
                let cuts = decided_ok(project()).unwrap();
                assert_eq!(cuts.len(), 1);
                assert!(
                    decided_ok(
                        cuts[0]
                            .cmp_bezier_parameter(&BezierParameter2::Exact(ratio(1, 2)), &policy)
                    )
                    .is_eq()
                );
            }
        }
    }
}

/// A finite interval owns *both* closed endpoints even if an incident
/// ray from c=1/2 crosses one of them. Outside that interval the same
/// contact must be appended exactly once and retain its orientation.
#[test]
fn represented_shared_endpoints() {
    let support = line();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (direction, limit, other) in [(Decreasing, 3, 5), (Increasing, 5, 3)] {
            for inner in [limit, 4] {
                let range = CurveParameterRange2::new_validated(
                    ratio(inner, 8).into(),
                    ratio(other, 8).into(),
                );
                let run = || {
                    support.fixed_distance_incidence(
                        &support,
                        &ratio(1, 2).into(),
                        &ratio(1, 4),
                        &range,
                        Some(direction),
                        &policy,
                    )
                };
                let cuts = decided_ok(run());
                assert_eq!(cuts.len(), 2);
                for expected in [ratio(3, 8), ratio(5, 8)] {
                    assert!(cuts.iter().any(|cut| {
                        decided_ok(cut.cmp_by_refinement(&expected.clone().into(), &policy)).is_eq()
                    }));
                }
                if inner == 4 {
                    assert!(matches!(
                        crate::storage::interrupt_growth::<CurveParameter2, _>(0, None, run),
                        Ok(Classification::Uncertain(
                            UncertaintyReason::StorageUnavailable
                        ))
                    ));
                    let retry = decided_ok(run());
                    assert_eq!(retry, cuts);
                }
            }
        }
    }
}

/// Discarding a failed append must not publish just the retained
/// interval. Both the bridge anchor and the open ray are required.
#[test]
fn selected_bridge_and_ray() {
    let support = line();
    let equation = bivariate(&[&[3, -7, -2, 8]]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let center = diagonal(&policy);
        let range = CurveParameterRange2::new_validated(
            CurveParameter2::from_selected_fiber(center.clone()),
            Real::one().into(),
        );
        let project = || {
            support.selected_fiber_image_parameters(
                &center,
                &equation,
                None,
                &range,
                Some(Decreasing),
                &policy,
            )
        };
        let verify = || {
            let cuts = decided_ok(project()).unwrap();
            assert_eq!(cuts.len(), 3);
            for (cut, expected) in cuts.iter().zip([ratio(3, 4), ratio(1, 2), -Real::one()]) {
                assert!(
                    decided_ok(
                        cut.cmp_bezier_parameter(&BezierParameter2::Exact(expected), &policy)
                    )
                    .is_eq()
                );
                assert_eq!(
                    decided_ok(cut.predicate_sign(&equation, &policy)),
                    RealSign::Zero
                );
            }
        };
        verify();
        assert!(matches!(
            crate::storage::interrupt_growth::<BezierAlgebraicSelectedFiberParameter2, _>(
                0, None, project
            ),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        verify();
    }
}

/// With an affine selected center, both translated parameters use the
/// same two-slot output. Cancellation at reservation must stop the cut.
#[test]
fn selected_affine_cancel() {
    let support = line();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let center = CurveParameter2::from_selected_fiber(diagonal(&policy));
        let run = || {
            support.fixed_distance_incidence(
                &support,
                &center,
                &ratio(1, 4),
                &CurveParameterRange2::unit(),
                None,
                &policy,
            )
        };
        for skip in 0..2 {
            let blocked = crate::storage::interrupt_owner::<
                BezierAlgebraicSelectedFiberParameterData2,
                _,
            >(skip, None, run);
            assert!(matches!(
                blocked,
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
        }
        let token = crate::CancellationToken::new();
        let cancelled = crate::evaluate_with_cancellable_budget(
            policy.predicate_policy(),
            crate::WorkBudget::UNLIMITED,
            &token,
            || {
                let result = crate::storage::interrupt_workspace_for::<CurveParameter2, _>(
                    2,
                    0,
                    Some(token.clone()),
                    run,
                );
                assert!(
                    matches!(
                        result,
                        Ok(Classification::Uncertain(
                            UncertaintyReason::BudgetExhausted
                        ))
                    ),
                    "{result:?}"
                );
            },
        );
        assert_eq!(
            cancelled.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
        assert_eq!(decided_ok(run()).len(), 2);
    }
}

/// Between P(c)=(2c,0) and Q(t)=(2t,1) the squared distance
/// 17/16 gives t=c±1/8. The diagonal stays local. A translated
/// center can promote, but a refused promotion must stop the query.
#[test]
fn selected_cross_chart_projection() {
    let source = line();
    let target = QuadraticBezier2::new(point(0, 1), point(1, 1), point(2, 1))
        .parallel_left(Real::zero())
        .unwrap();
    let setback = ratio(17, 16).sqrt().unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let base = diagonal(&policy);
        for translated in [false, true] {
            let center = CurveParameter2::from_selected_fiber(if translated {
                base.translated(&ratio(-1, 8)).unwrap()
            } else {
                base.clone()
            });
            let run = || {
                target.fixed_distance_incidence(
                    &source,
                    &center,
                    &setback,
                    &CurveParameterRange2::unit(),
                    None,
                    &policy,
                )
            };
            if translated {
                let denied = hypersolve::work_budget::with_budget(
                    crate::WorkBudget {
                        promotions: 0,
                        ..crate::WorkBudget::UNLIMITED
                    },
                    || {
                        assert!(matches!(
                            run(),
                            Ok(Classification::Uncertain(
                                UncertaintyReason::BudgetExhausted
                            ))
                        ))
                    },
                );
                assert_eq!(
                    denied.result.unwrap_err().kind(),
                    crate::WorkKind::AlgebraicPromotion
                );
            }
            #[cfg(feature = "dispatch-trace")]
            let cuts = {
                use hyperreal::dispatch_trace;
                dispatch_trace::reset();
                let result = dispatch_trace::with_recording(run);
                let trace = dispatch_trace::take_trace();
                let count =
                    |path| trace.path_count("hypercurve", "selected-fiber-fixed-distance", path);
                assert_eq!(count("retained-local-image"), u64::from(!translated));
                assert_eq!(
                    count("bounded-ordinary-center-promotion"),
                    u64::from(translated)
                );
                decided_ok(result)
            };
            #[cfg(not(feature = "dispatch-trace"))]
            let cuts = decided_ok(run());
            assert_eq!(cuts.len(), 2);
            for shift in [ratio(-1, 8), ratio(1, 8)] {
                let expected =
                    decided_ok(center.affine_image_unbounded(&Real::one(), &shift, &policy));
                assert_eq!(
                    cuts.iter()
                        .filter(|cut| decided_ok(cut.cmp_by_refinement(&expected, &policy)).is_eq())
                        .count(),
                    1
                );
            }
        }
    }
}

/// On the unit left parallel of the horizontal line, the circle
/// centered at (1,1) of radius 1/4 meets t=3/8 and 5/8. Refusing
/// the contact records must stop both the crossing and cut consumers.
#[test]
fn shifted_contact_records() {
    let support = QuadraticBezier2::new(point(0, 0), point(1, 0), point(2, 0))
        .parallel_left(Real::one())
        .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let range = CurveParameterRange2::unit();
        let crossing =
            || support.circle_incidence(&point(1, 1), &ratio(1, 16), &range, &[], &policy);
        let project = || {
            support.fixed_distance_incidence(
                &support,
                &ratio(1, 2).into(),
                &ratio(1, 4),
                &range,
                Some(Increasing),
                &policy,
            )
        };
        assert!(matches!(
            crate::storage::refuse_workspace_for::<BezierParallelCircleIncidence2, _>(2, crossing),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        let hits = decided_ok(crossing());
        assert_eq!(hits.len(), 2);
        for ((hit, sign), (expected, orientation)) in hits.iter().zip([
            (ratio(3, 8), RealSign::Negative),
            (ratio(5, 8), RealSign::Positive),
        ]) {
            assert_eq!(*sign, Some(orientation));
            assert!(
                decided_ok(
                    hit.cmp_by_refinement_with_policy(&BezierParameter2::Exact(expected), &policy)
                )
                .is_eq()
            );
        }
        assert!(matches!(
            crate::storage::refuse_workspace_for::<BezierParallelCircleIncidence2, _>(2, project),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        let cuts = decided_ok(project());
        assert_eq!(cuts.len(), 2);
        for (cut, (hit, _)) in cuts.iter().zip(hits) {
            assert!(decided_ok(cut.cmp_by_refinement(&hit.into(), &policy)).is_eq());
        }
    }
}

/// The zero-offset source crosses the vertical line at t = 1/2.
/// A refused bound must stop the rational projection before it can
/// fall through to the general parallel equations.
#[test]
fn zero_offset_projection_storage() {
    let source = line();
    let target =
        RationalBezier2::try_new(vec![point(1, -1), point(1, 1)], vec![Real::one(); 2]).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run = || source.intersection_candidates(&target, &policy);
        let refusal = crate::bbox::tests::refuse_bound_point(0, run);
        assert!(
            matches!(
                refusal,
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ),
            "{refusal:?}"
        );
        let CurveIntersectionCandidates2::Candidates {
            first_parameters,
            second_parameters,
        } = decided_ok(run())
        else {
            panic!("one crossing")
        };
        for roots in [first_parameters, second_parameters] {
            let [root] = roots.as_slice() else {
                panic!("one root")
            };
            assert!(decided_ok(
                root.same_value(&BezierParameter2::Exact(ratio(1, 2)), &policy)
            ));
        }
    }
}

/// The interior point needs an exact root of 2t − 1. Refusal of
/// either coordinate polynomial or the Sturm sequence is inconclusive.
#[test]
fn point_incidence_storage() {
    let source =
        RationalBezier2::try_new(vec![point(0, 3), point(2, 3)], vec![Real::one(); 2]).unwrap();
    let middle = point(1, 3);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || source.contains_point_classified(&middle, &policy);
        let refused = Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        assert_eq!(
            crate::storage::interrupt_owner::<hypersolve::UnivariateSturmSequence, _>(
                0, None, query
            ),
            refused
        );
        for skip in 0..2 {
            assert_eq!(
                crate::storage::interrupt_workspace_for::<Real, _>(2, skip, None, query),
                refused
            );
        }
        assert_eq!(query(), Classification::Decided(true));
    }
}

/// Copy explicit weights before isolating any poles. On retry,
/// 1 + t has no unit root, while 1 − t vanishes at the closed end.
/// A zero weight stops at normalization, before any solver workspace.
#[test]
fn finite_weight_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (values, expected) in [
            (
                [0, 0],
                Classification::Uncertain(UncertaintyReason::Boundary),
            ),
            ([1, 1], Classification::Decided(())),
            (
                [1, -1],
                Classification::Uncertain(UncertaintyReason::Boundary),
            ),
        ] {
            let coefficients = values.map(Real::from);
            let check =
                || BezierParallel2::certify_finite_weight(Some(&coefficients), &policy).unwrap();
            assert_eq!(
                crate::storage::refuse_workspace_for::<Real, _>(2, check),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(check(), expected);
        }
    }
}

/// The parabola (2t,t²) and its left unit parallel meet their
/// respective starting points only at t = 0. Refuse each weighted
/// coordinate and displacement row after warming the source chart.
/// Neither branch may solve a partial system or poison the retry.
#[test]
fn parallel_point_equation_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for distance in [0, 1] {
            let source = crate::test_support::homogeneous_parabola()
                .parallel_left(Real::from(distance))
                .unwrap();
            let basis = source.source_power_basis().unwrap();
            assert_eq!(basis.weight.unwrap().len(), 3);
            let target = point(0, distance);
            let query = || source.point_incidence(&target, &CurveParameterRange2::unit(), &policy);
            for skip in 0..4 {
                assert!(matches!(
                    storage::interrupt_workspace_for::<Real, _>(3, skip, None, query),
                    Err(CurveError::StorageUnavailable)
                ));
            }
            let BezierParallelIncidence2::Parameters(roots) = decided_ok(query()) else {
                panic!("isolated start")
            };
            let [root] = roots.as_slice() else {
                panic!("unique parameter")
            };
            assert!(decided_ok(
                root.same_value(&BezierParameter2::Exact(Real::zero()), &policy)
            ));
        }
    }
}

/// The mixed cubic weights [15, −1, −1, 15] give
/// 3 + 48(t − 1/2)². The control hull cannot certify positivity.
/// Subtracting three introduces a double root inside every domain.
/// Losing the power row must prevent both answers until retry.
#[test]
fn nonzero_guard_power_row_retry() {
    use SelectedThirdAxisDomain2::{AffineLine, Finite, IncidentRay};
    let range = CurveParameterRange2::unit();
    let zero = Real::zero();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for domain in [
            Finite(&range),
            AffineLine,
            IncidentRay {
                anchor: &zero,
                direction: Increasing,
                barrier: None,
            },
        ] {
            for (c, expected) in [(15, true), (12, false)] {
                let row = [c, -48, 48, 0].map(Real::from);
                let query = || domain.polynomial_is_nonzero(&row, &policy);
                // Each of five finite hull attempts reserves a control
                // row and a binomial row. Then all domains need the
                // original power coefficients for isolation.
                let skip = if matches!(domain, Finite(_)) { 10 } else { 0 };
                assert_eq!(
                    storage::interrupt_workspace_for::<Real, _>(row.len(), skip, None, query),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::StorageUnavailable
                    ))
                );
                let token = crate::CancellationToken::new();
                let stopped = crate::evaluate_with_cancellable_budget(
                    policy.predicate_policy(),
                    crate::WorkBudget::UNLIMITED,
                    &token,
                    || {
                        let outcome = storage::interrupt_workspace_for::<Real, _>(
                            row.len(),
                            skip,
                            Some(token.clone()),
                            query,
                        );
                        assert_eq!(
                            outcome,
                            Ok(Classification::Uncertain(
                                UncertaintyReason::BudgetExhausted
                            ))
                        );
                    },
                );
                assert_eq!(
                    stopped.result.unwrap_err().kind(),
                    crate::WorkKind::Cancellation
                );
                assert_eq!(decided_ok(query()), expected);
            }
        }
    }
}

/// Each open ray of t³ − t contributes a root. The full line must
/// contain −1, zero and 1 in that order. Interrupt the merge after
/// both compact charts have retained their represented roots.
#[test]
fn affine_root_merge_retry() {
    let source =
        BezierParameterPolynomial::try_new_power_basis([0, -1, 0, 1].map(Real::from).to_vec())
            .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || SelectedThirdAxisDomain2::AffineLine.isolate(&source, &policy);
        assert_eq!(
            storage::interrupt_growth::<BezierParameter2, _>(2, None, query),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        );
        assert_eq!(
            decided_ok(query()),
            [-1, 0, 1].map(|n| BezierParameter2::Exact(Real::from(n)))
        );
    }
}

/// Two degree-two charts meet only at (1,0), with positive determinant.
/// A refused unit-weight embedding of either axis must stop the regular
/// pair route before a mixed or swapped search can mask the refusal.
#[test]
fn parallel_pair_image_storage() {
    let first = line();
    let second = QuadraticBezier2::new(point(1, -1), point(1, 0), point(1, 1))
        .parallel_left(Real::zero())
        .unwrap();
    let range = CurveParameterRange2::new_validated(ratio(1, 4).into(), ratio(3, 4).into());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run = || {
            first.rational_parallel_pair_intersections_in_regular_domains(
                &second,
                [CurveParameterDomain2::new(&range, None); 2],
                ParameterComponentQuery2::RetainFinite,
                &policy,
            )
        };
        let unit = || first.rational_unit_parallel_pair_intersections(&second, None, &policy);
        for skip in 0..2 {
            assert!(matches!(
                crate::storage::interrupt_workspace_for::<Point2, _>(3, skip, None, run),
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
        }
        let regular = crate::test_support::check_rational_dispatch((22, 294), run);
        let regular = decided_ok(regular).unwrap().intersections;
        let native = decided_ok(crate::test_support::check_rational_dispatch(
            (20, 100),
            unit,
        ))
        .unwrap();
        for set in [&regular, &native] {
            assert!(set.is_complete());
            let [contact] = set.contacts() else {
                panic!("expected one contact")
            };
            assert!(contact.is_certified_transverse());
            for parameter in [contact.first_parameter(), contact.second_parameter()] {
                assert!(decided_ok(
                    parameter.same_value(&ratio(1, 2).into(), &policy)
                ));
            }
        }
        let contact = &regular.contacts()[0];
        assert_eq!(contact.tangent_cross_sign(), Some(RealSign::Positive));
        assert_eq!(contact.tangent_dot_sign(), Some(RealSign::Zero));
    }
}

/// At zero displacement the cubic P(t)=(3t,0) keeps its four controls.
/// Both the affine control row and its unit weights must be available
/// even when only the zero-distance rational image is requested.
#[test]
fn parallel_pair_cubic_storage() {
    let cubic = CubicBezier2::new(point(0, 0), point(1, 0), point(2, 0), point(3, 0))
        .parallel_left(Real::zero())
        .unwrap();
    let embed = || cubic.source().to_rational_bezier();
    assert!(matches!(
        crate::storage::refuse_workspace_for::<Point2, _>(4, embed),
        Err(CurveError::StorageUnavailable)
    ));
    assert!(matches!(
        crate::storage::refuse_workspace_for::<Real, _>(4, embed),
        Err(CurveError::StorageUnavailable)
    ));
    let image = embed().unwrap();
    assert_eq!(
        image.affine_control_points().unwrap().unwrap(),
        &[point(0, 0), point(1, 0), point(2, 0), point(3, 0)]
    );
    assert_eq!(
        image.weights().cloned().collect::<Vec<_>>(),
        &[Real::one(), Real::one(), Real::one(), Real::one()]
    );
}

/// At zero the eastward and northward sources have left unit
/// offsets meeting at (0,1). Denied work is terminal during signed
/// replay, including a projection with no independent roots.
#[test]
fn parallel_pair_selected_work() {
    let first = QuadraticBezier2::new(point(0, 0), point(1, 0), point(2, 1))
        .parallel_left(Real::one())
        .unwrap();
    let second = QuadraticBezier2::new(point(1, 1), point(1, 2), point(2, 3))
        .parallel_left(Real::one())
        .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let system = decided_ok(parallel_pair_equation_system(
            &first, &second, false, &policy,
        ))
        .unwrap();
        let run = || {
            first.replay_parallel_pair_projection(
                &second,
                &system,
                BezierParallelPairProjection2 {
                    candidates: CurveIntersectionCandidates2::NoIntersection,
                    basis: BezierParallelPairProjectionBasis2::ProjectionEquations,
                    overlap: None,
                    component_overlap_evidence: Vec::new(),
                    selected_pairs: vec![BezierParallelIntersectionParameterPair2 {
                        parallel_parameter: BezierParameter2::Exact(Real::zero()),
                        other_parameter: BezierParameter2::Exact(Real::zero()),
                    }],
                    residual_equations: None,
                    radical_component_projection: None,
                },
                BezierParallelPairParameterSelection2::All,
                &policy,
            )
        };
        let token = crate::CancellationToken::new();
        let cancelled = crate::evaluate_with_cancellable_budget(
            policy.predicate_policy(),
            crate::WorkBudget::UNLIMITED,
            &token,
            || {
                token.cancel();
                assert!(matches!(
                    run(),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ));
            },
        );
        assert_eq!(
            cancelled.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
        let result = decided_ok(run());
        assert!(result.is_complete());
        let [contact] = result.contacts() else {
            panic!("one selected endpoint")
        };
        assert_eq!(contact.tangent_cross_sign(), Some(RealSign::Positive));
        assert_eq!(contact.tangent_dot_sign(), Some(RealSign::Zero));
    }
}

/// A direct fallback cannot turn refusal of a derivative row into
/// evidence of a tangent contact. The directions at zero cross.
#[test]
fn parallel_pair_derivative_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = RationalBezier2::try_new(
            vec![point(0, 0), point(1, 0), point(2, 1)],
            vec![Real::one(); 3],
        )
        .unwrap();
        let first = source.parallel_left(Real::one()).unwrap();
        let second = QuadraticBezier2::new(point(1, 1), point(1, 2), point(2, 3))
            .parallel_left(Real::one())
            .unwrap();
        let t = BezierParameter2::Exact(Real::zero());
        let run = || first.certified_transverse_parallel_contact(&second, &t, &t, &policy);
        let denied = crate::storage::refuse_workspace_for::<Real, _>(3, run);
        assert_eq!(
            denied,
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(run(), Classification::Decided(true));
    }
}

/// For P(t)=(2t,t²) at distance one, x' is at least one.
/// Removing the identity diagonal leaves no off-diagonal contacts.
#[test]
fn parallel_pair_diagonal_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = QuadraticBezier2::new(point(0, 0), point(1, 0), point(2, 1))
            .parallel_left(Real::one())
            .unwrap();
        let range = CurveParameterRange2::unit();
        let unit = || source.unit_self_intersections(&policy);
        let restricted = || {
            source.self_intersections_in_domain(
                [CurveParameterDomain2::new(&range, None); 2],
                ParameterComponentQuery2::RetainFinite,
                false,
                &policy,
            )
        };
        assert!(decided_ok(unit()).is_empty());
        assert!(decided_ok(restricted()).intersections.is_empty());
        let a = crate::storage::refuse_workspace_for::<Vec<Real>, _>(2, unit);
        assert!(matches!(
            a,
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        let b = crate::storage::refuse_workspace_for::<Vec<Real>, _>(2, restricted);
        assert!(matches!(
            b,
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
    }
}

/// P(t)=(2t,t²) has unit tangent (1,0) at zero. A left unit
/// parallel and translation (-1,2) put the anchor at (-1,3).
fn displaced_point(tangent: i8, policy: &CurveContext) -> BezierAnalyticParallelPoint2 {
    let source = QuadraticBezier2::new(point(0, 0), point(1, 0), point(2, 1));
    let image = BezierAnalyticParallelPoint2::new_with_tangent_distance(
        source.parallel_left(Real::one()).unwrap(),
        BezierParameter2::Exact(Real::zero()),
        Real::from(tangent),
        policy,
    )
    .translated(&Real::from(-1_i8), &Real::from(2_i8), policy)
    .unwrap();
    image.frame_tangent_power_basis().unwrap();
    image.data.parallel.source_power_basis().unwrap();
    image
}

/// At (1,3) the linear form x+2y is seven and the squared distance
/// to the origin is ten. Missing rows cannot certify either equality.
/// Increasing the tangent distance by one moves one unit east.
#[test]
fn point_replay_residuals() {
    use crate::storage::refuse_workspace_for;
    use crate::test_support::check_rational_dispatch;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let p = displaced_point(2, &policy);
        let q = displaced_point(3, &policy);
        let linear =
            || p.linear_residual_sign(&Real::one(), &Real::from(2_i8), &Real::from(7_i8), &policy);
        let circle = || p.circle_residual_sign_to_exact(&point(0, 0), &Real::from(10_i8), &policy);
        let form = || {
            p.shared_tangent_displacement_linear_form_sign(&q, &Real::one(), &Real::zero(), &policy)
                .unwrap()
        };
        assert!(matches!(
            refuse_workspace_for::<Real, _>(3, linear),
            Err(CurveError::StorageUnavailable)
        ));
        assert_eq!(
            decided_ok(check_rational_dispatch((0, 49), linear)),
            RealSign::Zero
        );
        assert!(matches!(
            refuse_workspace_for::<Real, _>(5, circle),
            Err(CurveError::StorageUnavailable)
        ));
        assert_eq!(
            decided_ok(check_rational_dispatch((0, 60), circle)),
            RealSign::Zero
        );
        assert!(matches!(
            refuse_workspace_for::<Real, _>(2, form),
            Err(CurveError::StorageUnavailable)
        ));
        assert_eq!(
            decided_ok(check_rational_dispatch((0, 4), form)),
            RealSign::Positive
        );
    }
}

/// Refuse the tangent speed and coordinate extents before publishing
/// the line y=3 or its anchor. The successful retry must retain both
/// coordinates in the same field and permit a warm clone to reuse it.
#[test]
fn point_replay_projection() {
    use crate::storage::refuse_workspace_for;
    use crate::test_support::check_rational_dispatch;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let p = displaced_point(2, &policy);
        let q = displaced_point(3, &policy);
        let tangent = || p.recursive_tangent_line_to(&q, &policy);
        let coordinates = || p.represented_coordinates(&policy);
        let project = || p.recursive_projective_point(&policy);
        assert!(matches!(
            refuse_workspace_for::<usize, _>(1, tangent),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        let line = decided_ok(check_rational_dispatch((3, 29), tangent)).unwrap();
        assert_eq!(decided_ok(line.x.sign(&policy)), RealSign::Zero);
        assert_eq!(decided_ok(line.y.sign(&policy)), RealSign::Positive);
        let at_three = line
            .y
            .scale(&Real::from(3_i8))
            .unwrap()
            .add(&line.denominator)
            .unwrap();
        assert_eq!(decided_ok(at_three.sign(&policy)), RealSign::Zero);
        assert!(matches!(
            refuse_workspace_for::<usize, _>(2, coordinates),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        // Debug validation of three canonical root witnesses adds
        // five exact rational comparisons per witness.
        let comparisons = if cfg!(debug_assertions) { 204 } else { 189 };
        let [x, y] = decided_ok(check_rational_dispatch((comparisons, 89), coordinates));
        assert_eq!(x.interval.exact_root, Some(Real::one()));
        assert_eq!(y.interval.exact_root, Some(Real::from(3_i8)));
        assert!(matches!(
            refuse_workspace_for::<usize, _>(1, project),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        assert!(p.data.recursive_projective_point.get().is_none());
        let image = decided_ok(check_rational_dispatch((4, 28), project)).unwrap();
        assert!(
            matches!(image.exact_point_with_retained_witnesses(),Classification::Decided(Some(value)) if value==point(1,3))
        );
        let warm = decided_ok(p.clone().recursive_projective_point(&policy)).unwrap();
        assert!(
            warm.denominator
                .field()
                .same_field(&image.denominator.field())
        );
    }
}

/// A quarter circle starts on the positive x axis.
#[test]
fn point_replay_quarter() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let arc =
            crate::CircularArc2::try_from_center(point(2, 0), point(0, 2), point(0, 0), false)
                .unwrap();
        let spans = decided_ok(arc.rational_bezier_decomposition_raw(&policy));
        let source = RationalBezier2::try_from(spans.spans()[0].curve()).unwrap();
        let p = BezierAnalyticParallelPoint2::new(
            source.parallel_left(Real::zero()).unwrap(),
            BezierParameter2::Exact(Real::zero()),
            &policy,
        )
        .translated(&Real::one(), &Real::one(), &policy)
        .unwrap();
        let query = point(3, 1);
        let run = || p.rational_circle_source_point_equality(&query, &policy);
        assert_eq!(run().unwrap(), Some(true));

        let denied = Point2::refuse_storage(0, run);
        assert!(matches!(denied, Err(CurveError::StorageUnavailable)));
        assert_eq!(
            crate::test_support::check_rational_dispatch((0, 12), run).unwrap(),
            Some(true)
        );
        assert_eq!(
            p.rational_circle_source_point_equality(&point(-1, 1), &policy)
                .unwrap(),
            Some(false)
        );
    }
}

/// Reflect across the y axis and double. The original point (1,3)
/// moves to (-2,6) and its left normal becomes a right normal.
/// Replay the qualified image in separate observations for denial
/// and retry so neither changes the next independent construction.
#[test]
fn point_replay_similarity() {
    let transform = Similarity2::try_from_real_affine(
        Real::from(-2_i8),
        Real::zero(),
        Real::zero(),
        Real::from(2_i8),
        Real::zero(),
        Real::zero(),
    )
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let p = displaced_point(2, &policy);
        let parallel = p.data.parallel.transform_similarity(&transform).unwrap();
        let image = CurvePoint2::from(
            BezierSimilarityPoint2::from_retained_policy(
                CurvePoint2::from(p),
                transform.clone(),
                &policy,
            )
            .unwrap(),
        );
        let q = BezierAnalyticParallelPoint2::new_with_tangent_distance(
            parallel,
            BezierParameter2::Exact(Real::zero()),
            Real::from(4_i8),
            &policy,
        )
        .translated(&Real::from(2_i8), &Real::from(4_i8), &policy)
        .unwrap();
        assert_eq!(decided_ok(q.represented_point(&policy)), Some(point(-2, 6)));
        let prior = policy.retained_object_policy();
        let run = || {
            let compare = || q.same_point_evidence(&image, &policy);
            if policy == CurveContext::APPROXIMATE_512 {
                crate::test_support::qualified_observation(compare)
            } else {
                compare()
            }
        };
        let denied = crate::storage::interrupt_owner::<BezierParallelData2, _>(0, None, run);
        assert_eq!(policy.retained_object_policy(), prior);
        assert_eq!(
            denied,
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(
            crate::test_support::check_rational_dispatch((0, 6), run),
            Classification::Decided(true)
        );
        assert_eq!(policy.retained_object_policy(), prior);
    }
}
