//! Regressions for the two parameter charts of a selected semicircle overlap.

use super::*;
use crate::test_support::decided_ok;
use crate::{CurveCertainty, PredicatePolicy, evaluate_under};
use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};

/// Reverse the other carrier's unit chart. The underlying map, including
/// its inverse cache, is shared by both descriptions of the same quarter.
fn reversed_quarter(
    overlap: &BezierAlgebraicCuspSemicircleMappedOverlap2,
) -> BezierAlgebraicCuspSemicircleMappedOverlap2 {
    assert_eq!(overlap.other_range(), &CurveParameterRange2::unit());
    BezierAlgebraicCuspSemicircleMappedOverlap2 {
        orientation: match overlap.orientation() {
            CurveOverlapOrientation2::Same => CurveOverlapOrientation2::Reversed,
            CurveOverlapOrientation2::Reversed => CurveOverlapOrientation2::Same,
        },
        map_reversed: !overlap.map_reversed,
        ..overlap.clone()
    }
}

/// A visit at t=1/3 on the opposite chart belongs to t=2/3 in the
/// original chart. A live inverse for t=1/3 must never answer both.
#[test]
fn inverse_cache_separates_opposite_charts() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (_, _, forward) = general_analytic_circle_overlap(&policy);
        let reversed = reversed_quarter(&forward);
        let t = CurveParameter2::from(r!(1 / 3));
        let complement = CurveParameter2::from(r!(2 / 3));
        for (a, b) in [(&forward, &reversed), (&reversed, &forward)] {
            let cut = decided_ok(a.cusp_parameter_for_other(&t, &policy));
            a.retain_inverse_authority(&Classification::Decided(t.clone()), &cut, &policy);
            let other = decided_ok(b.cusp_parameter_for_other(&t, &policy));
            assert_eq!(
                decided_ok(a.other_parameter_for_cusp(&other, &policy)),
                complement
            );
            let same = decided_ok(b.cusp_parameter_for_other(&complement, &policy));
            assert!(same.shares_exact_evidence(&cut));
        }
    }
}

/// Make a circle correspondence inside a qualified operation and consume
/// it outside that operation so ambient observation cannot mask a lost receipt.
fn qualified_overlap() -> BezierAlgebraicCuspSemicircleMappedOverlap2 {
    let policy = CurveContext::APPROXIMATE_512;
    let overlap = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        general_analytic_circle_overlap(&policy).2
    })
    .into_unverified();
    assert_eq!(overlap.map_policy(), policy);
    overlap
}

/// Even endpoint identities depend on the map's retained orientation.
#[test]
fn forward_overlap_inherits_map_policy() {
    let overlap = qualified_overlap();
    let policy = CurveContext::APPROXIMATE_512;
    for t in [r!(0), r!(1 / 3), r!(1)] {
        let parameter = t.into();
        let query = || overlap.cusp_parameter_for_other(&parameter, &policy);
        let observed = evaluate_under(PredicatePolicy::APPROXIMATE_512, query);
        assert_eq!(observed.certainty(), CurveCertainty::Approximate512Consumed);
        decided_ok(observed.into_unverified());
        assert!(matches!(
            policy.strict_predicate_pass(query),
            Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
        ));
    }
}

/// Inverting a mapped cut in a new operation consumes the same dependency.
#[test]
fn inverse_overlap_inherits_map_policy() {
    let overlap = qualified_overlap();
    let policy = CurveContext::APPROXIMATE_512;
    let cut = overlap.cusp_start_parameter();
    let query = || overlap.other_parameter_for_cusp(&cut, &policy);
    let observed = evaluate_under(PredicatePolicy::APPROXIMATE_512, query);
    assert_eq!(observed.certainty(), CurveCertainty::Approximate512Consumed);
    assert_eq!(
        decided_ok(observed.into_unverified()),
        overlap.other_parameter_at_cusp_endpoint(true)
    );
    assert!(matches!(
        policy.strict_predicate_pass(query),
        Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
    ));
}

/// On the rational quarter (1−t²,2t)/(1+t²), the semicircle chart
/// parameter is t/(1+t). The scalar witness keeps the creating receipt.
#[test]
fn mapped_scalar_inherits_policy() {
    let overlap = qualified_overlap();
    let policy = CurveContext::APPROXIMATE_512;
    let cut = decided_ok(overlap.cusp_parameter_for_other(&r!(1 / 3).into(), &policy));
    for _ in 0..2 {
        let observed = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
            cut.scalar_value(&policy)
        });
        assert_eq!(observed.certainty(), CurveCertainty::Approximate512Consumed);
        assert_eq!(decided_ok(observed.into_unverified()), Some(r!(1 / 4)));
    }
}

/// A denied scope cannot use either endpoint identity or the cached inverse.
/// Retrying with the same witnesses must still complete.
#[test]
fn overlap_refusal_precedes_endpoint_and_cached_inverse() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (_, _, overlap) = general_analytic_circle_overlap(&policy);
        for parameter in [r!(0), r!(1 / 3), r!(1)] {
            let other = CurveParameter2::from(parameter);
            let cut = decided_ok(overlap.cusp_parameter_for_other(&other, &policy));
            overlap.retain_inverse_authority(
                &Classification::Decided(other.clone()),
                &cut,
                &policy,
            );
            let denied = with_budget(WorkBudget::ZERO, || {
                consume(WorkKind::RootRefinement, 1).unwrap_err();
                assert!(matches!(
                    overlap.cusp_parameter_for_other(&other, &policy),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ));
                assert!(matches!(
                    overlap.other_parameter_for_cusp(&cut, &policy),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ));
            });
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
            assert_eq!(
                decided_ok(overlap.other_parameter_for_cusp(&cut, &policy)),
                other
            );
        }
    }
}

/// A cut of the full quarter outside a published subarc cannot reenter
/// that subarc merely because both share the same map.
#[test]
fn forward_overlap_respects_trim() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (_, _, full) = general_analytic_circle_overlap(&policy);
        let trim = middle_third(&full, &policy);
        for value in [r!(1 / 4), r!(3 / 4)] {
            assert!(matches!(
                trim.cusp_parameter_for_other(&value.into(), &policy),
                Err(CurveError::InvalidCurveParameter)
            ));
        }
    }
}

/// Recovering a previously stored t still requires membership in the trim.
#[test]
fn inverse_overlap_respects_trim() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (_, _, full) = general_analytic_circle_overlap(&policy);
        let trim = middle_third(&full, &policy);
        for value in [r!(1 / 4), r!(3 / 4)] {
            let cut = decided_ok(full.cusp_parameter_for_other(&value.into(), &policy));
            assert!(matches!(
                trim.other_parameter_for_cusp(&cut, &policy),
                Err(CurveError::InvalidCurveParameter)
            ));
        }
    }
}

/// Restrict the same regular map to the closed middle third of its other chart.
fn middle_third(
    full: &BezierAlgebraicCuspSemicircleMappedOverlap2,
    policy: &CurveContext,
) -> BezierAlgebraicCuspSemicircleMappedOverlap2 {
    let a = CurveParameter2::from(r!(1 / 3));
    let b = CurveParameter2::from(r!(2 / 3));
    let (first, last) = if full.orientation() == CurveOverlapOrientation2::Same {
        (&a, &b)
    } else {
        (&b, &a)
    };
    BezierAlgebraicCuspSemicircleMappedOverlap2 {
        cusp_start: decided_ok(full.cusp_parameter_for_other(first, policy)),
        cusp_end: decided_ok(full.cusp_parameter_for_other(last, policy)),
        other_range: CurveParameterRange2::new_validated(a, b),
        ..full.clone()
    }
}

/// The parallel (2t,1) crosses y=x only at t=1/2. Reinsert its
/// certified root after deflation in either traversal of [1/4,3/4].
#[test]
fn reversed_parallel_range_keeps_certified_crossing() {
    let parallel = QuadraticBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 0))
        .parallel_left(Real::one())
        .unwrap();
    let line = LineSeg2::try_new(pt!(0, 0), pt!(1, 1)).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (a, b) in [(r!(1 / 4), r!(3 / 4)), (r!(3 / 4), r!(1 / 4))] {
            let range = CurveParameterRange2::new_validated(a.into(), b.into());
            let incidence = decided_ok(parallel.supporting_line_incidence_with_certified_contacts(
                &line,
                None,
                None,
                &[r!(1 / 2)],
                &[],
                false,
                None,
                None,
                Some(&range),
                &policy,
            ));
            let BezierParallelIncidence2::Parameters(parameters) = incidence else {
                panic!("one isolated crossing")
            };
            assert_eq!(parameters, [BezierParameter2::Exact(r!(1 / 2))]);
        }
    }
}

/// Identity and order against a known scalar still consume the selected
/// map. Enter a fresh operation for each query, including a forced strict pass.
#[test]
fn mapped_order_inherits_policy() {
    let overlap = qualified_overlap();
    let policy = CurveContext::APPROXIMATE_512;
    let cut = decided_ok(overlap.cusp_parameter_for_other(&r!(1 / 3).into(), &policy));
    for (compare, order) in [
        (true, std::cmp::Ordering::Equal),
        (false, std::cmp::Ordering::Greater),
    ] {
        let query = || {
            if compare {
                cut.cmp_by_refinement(&cut, &policy)
            } else {
                cut.order_to_real(&Real::zero(), &policy)
            }
        };
        let result = evaluate_under(PredicatePolicy::APPROXIMATE_512, query);
        assert_eq!(decided_ok(result.into_unverified()), order);
        let result = evaluate_under(PredicatePolicy::APPROXIMATE_512, query);
        assert_eq!(result.certainty(), CurveCertainty::Approximate512Consumed);
        assert!(matches!(
            policy.strict_predicate_pass(query),
            Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
        ));
    }
}

/// Neither a warm scalar nor a shared angular cut can authorize a result
/// once work is denied. The original selection remains usable on retry.
#[test]
fn mapped_scalar_refusal_is_retryable() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (_, _, overlap) = general_analytic_circle_overlap(&policy);
        let cut = decided_ok(overlap.cusp_parameter_for_other(&r!(1 / 3).into(), &policy));
        let witness = decided_ok(cut.scalar_value(&policy));
        assert_eq!(witness, Some(r!(1 / 4)));
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            assert!(matches!(
                cut.scalar_value(&policy),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ));
            assert!(matches!(
                cut.cmp_by_refinement(&cut, &policy),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ));
            assert!(matches!(
                cut.order_to_real(&Real::one(), &policy),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ));
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(decided_ok(cut.scalar_value(&policy)), witness);
    }
}

/// At u=2t−1=0 the parabola (u,u²) has horizontal tangent and unit
/// left normal (0,1). Its 1/4 parallel touches y=1/4 there. Recover
/// the double root and its tangent kind on reversed and closed trims.
#[test]
fn reversed_parallel_range_keeps_certified_tangency() {
    let source = QuadraticBezier2::new(pt!(-1, 1), pt!(0, -1), pt!(1, 1));
    let parallel = source.parallel_left(r!(1 / 4)).unwrap();
    let line = LineSeg2::try_new(
        Point2::new(r!(-1), r!(1 / 4)),
        Point2::new(r!(1), r!(1 / 4)),
    )
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (a, b) in [
            (r!(1 / 4), r!(3 / 4)),
            (r!(3 / 4), r!(1 / 4)),
            (r!(3 / 4), r!(1 / 2)),
            (r!(1 / 2), r!(1 / 4)),
        ] {
            let range = CurveParameterRange2::new_validated(a.into(), b.into());
            let result = decided_ok(
                parallel.relation_to_supporting_line_on_regular_range_with_certified_contacts(
                    &line,
                    &range,
                    None,
                    &[r!(1 / 2)],
                    false,
                    &policy,
                ),
            );
            let BezierLineContactRelation::Contacts { contacts } = result else {
                panic!("one isolated tangency, got {result:?}")
            };
            assert_eq!(contacts.len(), 1);
            assert_eq!(contacts[0].parameter(), &BezierParameter2::Exact(r!(1 / 2)));
            assert_eq!(contacts[0].kind(), BezierLineContactKind::Tangent);
        }
    }
}

/// A refusal during unsquared replay takes precedence over both an empty
/// candidate list and a second root. A retry has one retained root.
#[test]
fn overlap_replay_denial_precedes_missing_witness() {
    let policy = CurveContext::STRICT;
    let candidates = vec![
        CurveParameter2::from(r!(1 / 3)),
        CurveParameter2::from(r!(2 / 3)),
    ];
    let range = CurveParameterRange2::unit();
    let denied = with_budget(WorkBudget::ZERO, || {
        let mut calls = 0;
        let outcome = retain_unique_overlap_parameter(
            candidates.clone(),
            &range,
            false,
            true,
            &policy,
            |_| {
                calls += 1;
                consume(WorkKind::RootRefinement, 1).unwrap_err();
                Ok(Classification::Decided(RealSign::Positive))
            },
        );
        assert!(
            matches!(
                outcome,
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ),
            "{outcome:?}"
        );
        assert_eq!(calls, 1);
    });
    assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
    let expected = candidates[0].clone();
    let retained = decided_ok(retain_unique_overlap_parameter(
        candidates,
        &range,
        false,
        true,
        &policy,
        |p| {
            Ok(Classification::Decided(if p == &expected {
                RealSign::Zero
            } else {
                RealSign::Positive
            }))
        },
    ));
    assert_eq!(retained, expected);
}

/// The germ of (3t,(2t−1)³) at t=1/2 changes sides only if both
/// halves are present. At a selected trim endpoint only the retained
/// side determines the contact, independently of traversal.
#[test]
fn selected_parallel_endpoint_uses_only_the_retained_side() {
    use crate::classify::LineSide;
    let source = CubicBezier2::new(pt!(0, -1), pt!(1, 1), pt!(2, -1), pt!(3, 1));
    let parallel = source.parallel_left(Real::zero()).unwrap();
    let line = LineSeg2::try_new(pt!(0, 0), pt!(3, 0)).unwrap();
    let BezierParameter2::Algebraic(base) =
        algebraic_parameter(vec![r!(-1 / 2), Real::zero(), Real::one()])
    else {
        panic!("irrational base")
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let half = CurveParameter2::from_selected_fiber(exact_selected_fiber_parameter_for_test(
            base.clone(),
            r!(1 / 2),
            &policy,
        ));
        for (bound, side) in [(r!(1 / 4), LineSide::Right), (r!(3 / 4), LineSide::Left)] {
            let bound = CurveParameter2::from(bound);
            for (a, b) in [(&half, &bound), (&bound, &half)] {
                let range = CurveParameterRange2::new_validated(a.clone(), b.clone());
                let result = decided_ok(
                    parallel
                        .relation_to_supporting_line_on_regular_range(&line, &range, None, &policy),
                );
                let BezierLineContactRelation::Contacts { contacts } = result else {
                    panic!("one retained contact: {result:?}")
                };
                assert_eq!(contacts.len(), 1);
                assert_eq!(contacts[0].kind(), BezierLineContactKind::Tangent);
                assert_eq!(contacts[0].tangent_side(), Some(side));
                assert!(decided_ok(half.same_value(
                    &CurveParameter2::from(contacts[0].parameter().clone()),
                    &policy
                )));
            }
        }
    }
}

/// Reversing the coincident half changes t/(1+t) to 1/(1+t).
/// Test the original trim on both sides and at each boundary, even
/// when the transported scalar is outside the entire original quarter.
#[test]
fn pair_transport_checks_the_trim_in_its_own_chart() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (circle, _, full) = general_analytic_circle_overlap(&policy);
        let reversed = synthetic_independent_unit_cusp_semicircle(&policy).reversed();
        let BezierAlgebraicCuspSemicirclePairIntersections2::Overlap(pair) =
            decided_ok(circle.pair_intersections(&reversed, &policy))
        else {
            panic!("the two halves coincide");
        };
        assert_eq!(pair.orientation(), CurveOverlapOrientation2::Reversed);
        let trim = middle_third(&full, &policy);
        for (t, inside) in [
            (r!(1 / 4), false),
            (r!(1 / 3), true),
            (r!(1 / 2), true),
            (r!(2 / 3), true),
            (r!(3 / 4), false),
        ] {
            let t = CurveParameter2::from(t);
            let original = decided_ok(full.cusp_parameter_for_other(&t, &policy));
            let transported = pair.map_parameter(&original, true);
            assert_eq!(
                decided_ok(transported.order_to_real(&r!(1 / 2), &policy)),
                std::cmp::Ordering::Greater
            );
            let result = trim.other_parameter_for_cusp(&transported, &policy);
            if inside {
                assert_eq!(decided_ok(result), t);
            } else {
                assert!(matches!(result, Err(CurveError::InvalidCurveParameter)));
            }
        }
    }
}

/// A selected fiber query must consume the map's own orientation proof
/// even when the two angular endpoints compare by exact scalar identity.
#[test]
fn selected_overlap_endpoint_inherits_qualified_map() {
    let policy = CurveContext::APPROXIMATE_512;
    let overlap = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        selected_fiber_rational_quarter_overlap(&policy).2
    })
    .into_unverified();
    assert_eq!(overlap.map.data.policy, policy);
    let cut = overlap.cusp_start_parameter();
    let query = || overlap.other_parameter_for_cusp(&cut, &policy);
    let result = evaluate_under(PredicatePolicy::APPROXIMATE_512, query);
    assert_eq!(result.certainty(), CurveCertainty::Approximate512Consumed);
    assert_eq!(
        decided_ok(result.into_unverified()),
        overlap.other_start_parameter()
    );
    assert!(matches!(
        policy.strict_predicate_pass(query),
        Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
    ));
    let source = overlap.other_start_parameter();
    let forward = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        overlap.cusp_parameter_for_other(&source, &policy)
    });
    assert_eq!(forward.certainty(), CurveCertainty::Approximate512Consumed);
    assert!(decided_ok(forward.into_unverified()).shares_exact_evidence(&cut));
    let point = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        overlap.point_evidence_for_other(&source, &policy)
    });
    assert_eq!(point.certainty(), CurveCertainty::Approximate512Consumed);
    decided_ok(point.into_unverified());
}

/// Extending the rational chart past u=1 leaves this quarter. Neither
/// point publication nor angular mapping may label u=2 as interior.
#[test]
fn selected_overlap_rejects_other_parameter_outside_the_cell() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (_, _, overlap) = selected_fiber_rational_quarter_overlap(&policy);
        let exterior = BezierAlgebraicSelectedFiberAuthority2::exact_parameter(
            overlap
                .other_start
                .data
                .authority
                .data
                .retained_parameter
                .clone(),
            Real::from(2),
            &policy,
        );
        assert!(matches!(
            overlap.cusp_parameter_for_other(&exterior, &policy),
            Err(CurveError::InvalidCurveParameter)
        ));
        assert!(matches!(
            overlap.point_evidence_for_other(&exterior, &policy),
            Err(CurveError::InvalidCurveParameter)
        ));
    }
}

/// A denied solve must stop before a selected endpoint or a live
/// inverse can publish a result. Retry the same cuts on the same map.
#[test]
fn selected_overlap_refusal_is_retryable() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (_, _, overlap) = selected_fiber_rational_quarter_overlap(&policy);
        let middle = BezierAlgebraicSelectedFiberAuthority2::exact_parameter(
            overlap
                .other_start
                .data
                .authority
                .data
                .retained_parameter
                .clone(),
            r!(1 / 2),
            &policy,
        );
        for parameter in [
            overlap.other_start_parameter(),
            middle,
            overlap.other_end_parameter(),
        ] {
            let cut = decided_ok(overlap.cusp_parameter_for_other(&parameter, &policy));
            let inverse = || overlap.other_parameter_for_cusp(&cut, &policy);
            let forward = || overlap.cusp_parameter_for_other(&parameter, &policy);
            assert_eq!(decided_ok(inverse()), parameter);
            let denied = with_budget(WorkBudget::ZERO, || {
                consume(WorkKind::RootRefinement, 1).unwrap_err();
                assert!(matches!(
                    inverse(),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ));
                assert!(matches!(
                    forward(),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ));
                assert!(matches!(
                    overlap.point_evidence_for_other(&parameter, &policy),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ));
            });
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
            assert_eq!(decided_ok(inverse()), parameter);
            assert!(decided_ok(forward()).shares_exact_evidence(&cut));
            decided_ok(overlap.point_evidence_for_other(&parameter, &policy));
        }
    }
}
