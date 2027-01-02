//! Regressions for the two parameter charts of a selected semicircle overlap.

use super::*;
use crate::test_support::{decided_ok, qualified_observation};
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
            a.retain_inverse_authority(&Classification::Decided(t.clone()), &cut, &policy)
                .unwrap();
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
pub(super) fn qualified_overlap() -> BezierAlgebraicCuspSemicircleMappedOverlap2 {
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
    let cut = decided_ok(qualified_observation(|| {
        overlap.cusp_parameter_for_other(&r!(1 / 3).into(), &policy)
    }));
    assert_eq!(policy.retained_object_policy(), CurveContext::STRICT);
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
            overlap
                .retain_inverse_authority(&Classification::Decided(other.clone()), &cut, &policy)
                .unwrap();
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

/// The squared equation for (2t,1) on y=x has two linear factors.
/// The authored quadratic keeps its zero leading terms in the eliminant.
/// Leave the caller's previous contact kinds untouched through refusal.
#[test]
fn parallel_deflation_storage_refusal_keeps_contact_kinds() {
    let parallel = QuadraticBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 0))
        .parallel_left(Real::one())
        .unwrap();
    let line = LineSeg2::try_new(pt!(0, 0), pt!(1, 1)).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let mut kinds = vec![Some(BezierLineContactKind::Tangent)];
        let query = |output: &mut Vec<_>| {
            parallel.supporting_line_incidence_with_certified_contacts(
                &line,
                None,
                None,
                &[r!(1 / 2)],
                &[],
                false,
                Some(output),
                None,
                None,
                &policy,
            )
        };
        // Deny the padded quotient, its copy for root isolation and
        // the two-coefficient polynomial left after trimming.
        for (size, skip) in [(6, 0), (6, 1), (2, 0)] {
            let refused =
                crate::storage::with_refused_workspace(size, skip, || query(&mut kinds)).unwrap();
            assert!(matches!(
                refused,
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
            assert_eq!(kinds, [Some(BezierLineContactKind::Tangent)]);
        }
        // After deflation only the exterior root −1/2 remains. Restoring
        // the known interior crossing grows both initially empty lists.
        let refuse = |restore_kind: bool| {
            let mut output = vec![Some(BezierLineContactKind::Tangent)];
            let attempt = || query(&mut output);
            let result = if restore_kind {
                crate::storage::interrupt_growth::<Option<BezierLineContactKind>, _>(
                    0, None, attempt,
                )
            } else {
                crate::storage::interrupt_growth::<BezierParameter2, _>(0, None, attempt)
            };
            assert!(matches!(
                result.unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
            assert_eq!(output, [Some(BezierLineContactKind::Tangent)]);
        };
        refuse(false);
        refuse(true);
        let BezierParallelIncidence2::Parameters(roots) = decided_ok(query(&mut kinds)) else {
            panic!("one crossing")
        };
        assert_eq!(roots, [BezierParameter2::Exact(r!(1 / 2))]);
        assert_eq!(kinds, [Some(BezierLineContactKind::Crossing)]);
    }
}

/// Identity and order against a known scalar still consume the selected
/// map. Enter a fresh operation for each query, including a forced strict pass.
#[test]
fn mapped_order_inherits_policy() {
    let overlap = qualified_overlap();
    let policy = CurveContext::APPROXIMATE_512;
    let cut = decided_ok(qualified_observation(|| {
        overlap.cusp_parameter_for_other(&r!(1 / 3).into(), &policy)
    }));
    assert_eq!(policy.retained_object_policy(), CurveContext::STRICT);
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
        let reversed = synthetic_independent_unit_cusp_semicircle(&policy)
            .reversed()
            .unwrap();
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
        )
        .unwrap();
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

/// A strict pass can exclude u=2 using the upper bound alone. The
/// alternate lower selection at zero requires a qualified comparison
/// and remains necessary for an interior point.
#[test]
fn selected_overlap_opposite_bound() {
    let policy = CurveContext::APPROXIMATE_512;
    let (_, _, mut overlap) = selected_fiber_rational_quarter_overlap(&CurveContext::STRICT);
    let base = overlap
        .other_start
        .data
        .authority
        .data
        .retained_parameter
        .clone();
    let cut = |value| {
        BezierAlgebraicSelectedFiberAuthority2::exact_parameter(base.clone(), value, &policy)
            .unwrap()
    };
    let outside = cut(r!(2));
    let inside = cut(r!(1 / 2));
    overlap.other_start = qualified_observation(|| {
        policy.observe_approximate_512();
        cut(r!(0))
    });
    let check = |parameter| overlap.contains_other_parameter(parameter, &policy);
    assert!(matches!(
        policy.strict_predicate_pass(|| check(&inside)),
        Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
    ));
    assert!(decided_ok(qualified_observation(|| check(&inside))));
    for forced in [true, false] {
        let query = || {
            assert!(!decided_ok(check(&outside)));
            assert!(matches!(
                overlap.cusp_parameter_for_other(&outside, &policy),
                Err(CurveError::InvalidCurveParameter)
            ));
            assert!(matches!(
                overlap.point_evidence_for_other(&outside, &policy),
                Err(CurveError::InvalidCurveParameter)
            ));
            let upper = overlap.other_end_parameter();
            let mapped = decided_ok(overlap.cusp_parameter_for_other(&upper, &policy));
            assert!(mapped.shares_exact_evidence(&overlap.cusp_end_parameter()));
        };
        evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
            if forced {
                policy.strict_predicate_pass(query)
            } else {
                query()
            }
        })
        .certified()
        .unwrap();
    }
    crate::test_support::after_denial(|| {
        assert!(matches!(
            check(&outside),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        ));
    });
    assert!(!decided_ok(check(&outside)));
}

/// A tangent equation can have roots at both cell ends. Only the
/// interior visit belongs to an open cell, in either chart direction.
#[test]
fn open_overlap_strips_both_endpoints() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            for (start, end) in [(r!(0), r!(1)), (r!(1), r!(0))] {
                let range = CurveParameterRange2::try_new(start.into(), end.into()).unwrap();
                let query = |closed| {
                    retain_unique_overlap_parameter(
                        vec![r!(0), r!(1 / 3), r!(1)],
                        &range,
                        reversed,
                        closed,
                        &policy,
                        |_| Ok(Classification::Decided(RealSign::Zero)),
                    )
                };
                assert!(matches!(query(true), Err(CurveError::Topology(_))));
                let expected = if reversed { r!(2 / 3) } else { r!(1 / 3) };
                assert_eq!(decided_ok(query(false)), CurveParameter2::from(expected));
            }
        }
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
        )
        .unwrap();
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

/// The two unit halves meet on the first quadrant. A source cut at
/// t = u/(1+u) maps to (1+u)/2 on the half starting at the south pole.
pub(super) fn quadrant_pair(
    policy: &CurveContext,
) -> (
    BezierAlgebraicCuspSemicircle2,
    BezierAlgebraicCuspSemicircle2,
    BezierAlgebraicCuspSemicircleMappedOverlap2,
) {
    let (first, _, quarter) = general_analytic_circle_overlap(policy);
    let rotate = Similarity2::try_from_real_affine(
        Real::zero(),
        Real::one(),
        -Real::one(),
        Real::zero(),
        Real::zero(),
        Real::zero(),
    )
    .unwrap();
    let second = synthetic_independent_unit_cusp_semicircle(policy)
        .transform_similarity(&rotate)
        .unwrap();
    (first, second, quarter)
}

/// Require a positive-length overlap in the supplied operand order.
pub(super) fn circle_pair_overlap(
    first: &BezierAlgebraicCuspSemicircle2,
    second: &BezierAlgebraicCuspSemicircle2,
    policy: &CurveContext,
) -> BezierAlgebraicCuspSemicirclePairOverlap2 {
    let BezierAlgebraicCuspSemicirclePairIntersections2::Overlap(pair) =
        decided_ok(first.pair_intersections(second, policy))
    else {
        panic!("expected coincident circle halves with a common arc")
    };
    pair
}

/// An interior cut of the destination chart can still be outside the
/// overlap. Its radial dot alone can select a reflected point of the source.
/// Observe each comparison separately. In the provisional pass only
/// equality at 3/4 (1/4 after reversal) consumes the terminal decision.
#[test]
fn partial_pair_orders_the_full_target_chart() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (first, second, quarter) = quadrant_pair(&policy);
        let source = decided_ok(quarter.cusp_parameter_for_other(&r!(1 / 2).into(), &policy));
        for reversed in [false, true] {
            let target = if reversed {
                second.reversed().unwrap()
            } else {
                second.clone()
            };
            for swapped in [false, true] {
                let (a, b) = if swapped {
                    (&target, &first)
                } else {
                    (&first, &target)
                };
                let pair = circle_pair_overlap(a, b, &policy);
                let image = pair.map_parameter(&source, !swapped);
                let expected = if reversed { r!(1 / 4) } else { r!(3 / 4) };
                for value in [
                    r!(1 / 8),
                    r!(7 / 8),
                    r!(1 / 2),
                    expected.clone(),
                    Real::zero(),
                    Real::one(),
                ] {
                    let order = evaluate_under(policy.predicate_policy(), || {
                        image.order_to_real(&value, &policy)
                    });
                    assert_eq!(
                        order.certainty(),
                        if policy.selects_approximate_512() && value == expected {
                            CurveCertainty::Approximate512Consumed
                        } else {
                            CurveCertainty::Certified
                        }
                    );
                    assert_eq!(
                        order.into_unverified().unwrap(),
                        Classification::Decided(compare_reals(&expected, &value, &policy).unwrap()),
                        "target {value:?}, reversed={reversed}, swapped={swapped}",
                    );
                    assert_eq!(policy.retained_object_policy(), CurveContext::STRICT);
                }
            }
        }
    }
}

/// Retain a qualified proof of coincidence whose chart bounds are exact.
fn qualified_pair() -> BezierAlgebraicCuspSemicirclePairOverlap2 {
    let policy = CurveContext::APPROXIMATE_512;
    let circle = synthetic_independent_unit_cusp_semicircle(&policy);
    let pair = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        circle_pair_overlap(&circle, &circle.reversed().unwrap(), &policy)
    })
    .into_unverified();
    assert_eq!(pair.data.policy, policy);
    pair
}

/// Publish the two oriented ranges as a closed single-span component.
fn public_circle_component(
    source: crate::curve_intersection::CurveCircleOverlap2,
) -> crate::CurveIntersectionOverlap2 {
    let (first_range, second) = source.parameter_ranges();
    let orientation = source.orientation();
    let second_range = if orientation == CurveOverlapOrientation2::Reversed {
        CurveParameterRange2::new_validated(second.end().clone(), second.start().clone())
    } else {
        second
    };
    crate::CurveIntersectionOverlap2 {
        first_span_index: 0,
        second_span_index: 0,
        first_range,
        second_range,
        orientation,
        endpoint_inclusion: [true, true],
        parameter_correspondence: crate::curve_intersection::CurveOverlapCorrespondence2::Circle {
            source,
            swapped: false,
        },
    }
}

/// Reuse of a full pair still consumes the evidence that the two
/// semicircles coincide, even if every exposed cut is zero or one.
#[test]
fn full_pair_clipping_inherits_coincidence_policy() {
    use crate::curve_intersection::CurveCircleOverlap2;
    let policy = CurveContext::APPROXIMATE_512;
    let pair = qualified_pair();
    let (a, b) = pair.parameter_ranges();
    let overlap = CurveCircleOverlap2::Pair(pair.clone());
    let clipped = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        overlap.clipped_ranges(&a, &b, &policy)
    });
    assert_eq!(clipped.certainty(), CurveCertainty::Approximate512Consumed);
    assert!(decided_ok(clipped.into_unverified()).is_some());
    let positive = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        pair.has_positive_overlap(&a, &b, &policy)
    });
    assert_eq!(positive.certainty(), CurveCertainty::Approximate512Consumed);
    assert!(decided_ok(positive.into_unverified()));
}

/// Even if the paired endpoint is a stored scalar, identifying its mate
/// uses the original correspondence in both directions.
#[test]
fn public_pair_lookup_inherits_coincidence_policy() {
    use crate::curve_intersection::CurveCircleOverlap2;
    let policy = CurveContext::APPROXIMATE_512;
    let selected = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        selected_fiber_rational_quarter_overlap(&policy).2
    })
    .into_unverified();
    for source in [
        CurveCircleOverlap2::Pair(qualified_pair()),
        CurveCircleOverlap2::Mapped(qualified_overlap()),
        CurveCircleOverlap2::Selected(selected),
    ] {
        let component = public_circle_component(source);
        for (a, b) in [
            (
                component.first_range.start(),
                component.second_range.start(),
            ),
            (component.first_range.end(), component.second_range.end()),
        ] {
            let result = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
                component.second_parameter(a)
            });
            assert_eq!(result.certainty(), CurveCertainty::Approximate512Consumed);
            assert_eq!(result.into_unverified().unwrap().as_ref(), Some(b));
            let result = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
                component.first_parameter(b)
            });
            assert_eq!(result.certainty(), CurveCertainty::Approximate512Consumed);
            assert_eq!(result.into_unverified().unwrap().as_ref(), Some(a));
            assert!(
                evaluate_under(PredicatePolicy::STRICT, || component.second_parameter(a))
                    .into_unverified()
                    .is_err()
            );
        }
    }
}

/// A restriction with unchanged bounds republishes the overlap proof.
#[test]
fn public_pair_restriction_inherits_coincidence_policy() {
    use crate::curve_intersection::CurveCircleOverlap2;
    let component = public_circle_component(CurveCircleOverlap2::Pair(qualified_pair()));
    let limits = |range: &CurveParameterRange2| [range.start().clone(), range.end().clone()];
    let query = || {
        component.restrict(
            limits(&component.first_range),
            limits(&component.second_range),
        )
    };
    let result = evaluate_under(PredicatePolicy::APPROXIMATE_512, query);
    assert_eq!(result.certainty(), CurveCertainty::Approximate512Consumed);
    assert!(result.into_unverified().unwrap().is_some());
    assert!(
        evaluate_under(PredicatePolicy::STRICT, query)
            .into_unverified()
            .is_err()
    );
}

/// Restrict an analytic quarter cut after changing the owning half.
/// The source arc [1/4,3/8] maps to [2/3,4/5], disjoint from [1/8,1/4].
/// A crossing trim ending at 3/4 must recover the preimage 1/3.
#[test]
fn partial_pair_restriction_preserves_analytic_cuts() {
    use crate::curve_intersection::CurveCircleOverlap2;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (first, second, quarter) = quadrant_pair(&policy);
        let pair = circle_pair_overlap(&first, &second, &policy);
        let component = public_circle_component(CurveCircleOverlap2::Pair(pair));
        let source = |u: Real| {
            CurveParameter2::from_algebraic_cusp(decided_ok(
                quarter.cusp_parameter_for_other(&u.into(), &policy),
            ))
        };
        let cut = |t: Real| {
            CurveParameter2::from_algebraic_cusp(BezierAlgebraicCuspSemicircleParameter2::Exact(t))
        };
        let span = [source(r!(1 / 3)), source(r!(3 / 5))];
        let restrict = |end: Real| {
            crate::tests::decided(
                component
                    .restrict_with_policy(span.clone(), [cut(r!(1 / 8)), cut(end)], &policy)
                    .unwrap()
                    .value,
            )
        };
        assert!(restrict(r!(1 / 4)).is_none());
        let clipped = restrict(r!(3 / 4)).unwrap();
        for (actual, expected) in [
            (clipped.first_range.start(), r!(1 / 4)),
            (clipped.first_range.end(), r!(1 / 3)),
            (clipped.second_range.start(), r!(2 / 3)),
            (clipped.second_range.end(), r!(3 / 4)),
        ] {
            assert_eq!(
                actual.same_value(&cut(expected), &policy).unwrap(),
                Classification::Decided(true)
            );
        }
    }
}

/// Two changes of angular chart must enclose the same cut even at depth
/// one. With u = 1/4, a clockwise frame rotation of tangent half-angle
/// 1/4 gives (u+1/4)/(1-u/4) = 8/15. A further clockwise quarter-turn
/// therefore puts the point at t = (1+8/15)/2 = 23/30.
#[test]
fn partial_pair_nested_brackets_cover_the_original_point() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (first, _, quarter) = general_analytic_circle_overlap(&policy);
        let rotate = |x: Real, y: Real| {
            Similarity2::try_from_real_affine(
                x.clone(),
                y.clone(),
                -y,
                x,
                Real::zero(),
                Real::zero(),
            )
            .unwrap()
        };
        let second = synthetic_independent_unit_cusp_semicircle(&policy)
            .transform_similarity(&rotate(r!(15 / 17), r!(8 / 17)))
            .unwrap();
        let third = second
            .transform_similarity(&rotate(Real::zero(), Real::one()))
            .unwrap();
        let ab = circle_pair_overlap(&first, &second, &policy);
        let bc = circle_pair_overlap(&second, &third, &policy);
        let original = decided_ok(quarter.cusp_parameter_for_other(&r!(1 / 4).into(), &policy));
        let intermediate = ab.map_parameter(&original, true);
        let image = bc.map_parameter(&intermediate, true);
        let expected = r!(23 / 30);
        for depth in [1, 2, 4, 8] {
            let bracket = decided_ok(image.parameter_bracket(depth, &policy));
            let (lo, hi) = cusp_semicircle_parameter_bracket_bounds(&bracket);
            assert!(
                compare_reals(lo, &expected, &policy).unwrap().is_le()
                    && compare_reals(hi, &expected, &policy).unwrap().is_ge(),
                "depth {depth} lost 23/30 in {bracket:?}"
            );
        }
    }
}

/// Completion of an inverse is a publication boundary even if there are
/// no isolated roots, or a duplicate can be recognized structurally.
#[test]
fn mapped_inverse_candidate_publication_respects_denial_and_retry() {
    let parameter = BezierParameter2::Exact(r!(1 / 3));
    let retained = BezierAlgebraicCuspSemicircleMappedPointParameterRef2::Ordinary(&parameter);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for count in 0..=2 {
            let finish = || {
                finish_mapped_point_parameter_candidates(
                    vec![CurveParameter2::from(parameter.clone()); count],
                    &[],
                    &[],
                    &[],
                    None,
                    retained,
                    true,
                    &policy,
                )
            };
            let denied = with_budget(WorkBudget::ZERO, || {
                consume(WorkKind::RootRefinement, 1).unwrap_err();
                assert!(matches!(
                    finish(),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ));
            });
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
            let candidates = decided_ok(finish()).unwrap();
            assert_eq!(
                candidates,
                vec![CurveParameter2::from(parameter.clone()); count.min(1)]
            );
        }
    }
}

/// A caller may transport a cut through the retained correspondence
/// directly, without clipping first. Even an identity needs the proof.
#[test]
fn direct_pair_transport_inherits_coincidence_policy() {
    use crate::curve_intersection::CurveCircleOverlap2;
    let policy = CurveContext::APPROXIMATE_512;
    let component = public_circle_component(CurveCircleOverlap2::Pair(qualified_pair()));
    let query = || {
        component.parameter_correspondence.map_parameter(
            component.first_range.start(),
            true,
            &policy,
        )
    };
    let result = evaluate_under(PredicatePolicy::APPROXIMATE_512, query);
    assert_eq!(result.certainty(), CurveCertainty::Approximate512Consumed);
    assert_eq!(
        decided_ok(result.into_unverified()).as_ref(),
        Some(component.second_range.start())
    );
    assert!(matches!(
        policy.strict_predicate_pass(query),
        Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
    ));
}

/// Two opposite half ranges on the reversed correspondence share only
/// their midpoint. A refusal during replay must leave the same cut reusable.
#[test]
fn full_pair_singleton_observes_denial_and_retry() {
    use crate::curve_intersection::CurveCircleOverlap2;
    let policy = CurveContext::APPROXIMATE_512;
    let source = CurveCircleOverlap2::Pair(qualified_pair());
    let cut =
        |t| CurveParameter2::from_algebraic_cusp(BezierAlgebraicCuspSemicircleParameter2::Exact(t));
    let half = cut(r!(1 / 2));
    let range = CurveParameterRange2::new_validated(cut(Real::zero()), half.clone());
    let query = || source.singleton_contact(&range, &range, &policy);
    let denied = with_budget(WorkBudget::ZERO, || {
        consume(WorkKind::RootRefinement, 1).unwrap_err();
        assert!(matches!(
            query(),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        ));
    });
    assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
    let result = evaluate_under(PredicatePolicy::APPROXIMATE_512, query);
    assert_eq!(result.certainty(), CurveCertainty::Approximate512Consumed);
    assert_eq!(
        decided_ok(result.into_unverified()),
        Some([half.clone(), half])
    );
}

/// At t = 1/3 on the inward unit parallel of the radius-two
/// quarter the semicircle coordinate t/(1+t) is 1/4. Neither a
/// refused vector slot nor cancellation during growth may warm it.
#[test]
fn mapped_cache_scalar_growth() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (_, _, overlap) = general_analytic_circle_overlap(&policy);
        let cut = decided_ok(overlap.cusp_parameter_for_other(&r!(1 / 3).into(), &policy));
        let query = || cut.scalar_value(&policy);
        interrupt_cache_growth::<BezierAlgebraicCuspSemicircleParameterCacheEntry2, _>(query);
        assert_eq!(decided_ok(query()), Some(r!(1 / 4)));
        assert_eq!(decided_ok(query()), Some(r!(1 / 4)));
    }
}

/// A qualified scalar needs its own box. Its refusal must leave
/// the same source available for an independent strict evaluation.
#[test]
fn mapped_cache_scalar_box() {
    let policy = CurveContext::APPROXIMATE_512;
    let (_, _, overlap) = general_analytic_circle_overlap(&policy);
    let cut = decided_ok(overlap.cusp_parameter_for_other(&r!(1 / 2).into(), &policy));
    let query = || {
        qualified_observation(|| {
            policy.observe_approximate_512();
            cut.scalar_value(&policy)
        })
    };
    assert!(matches!(
        crate::storage::refuse_box_for::<Option<Real>, _>(query),
        Err(CurveError::StorageUnavailable)
    ));
    assert_eq!(decided_ok(query()), Some(r!(1 / 3)));
    assert_eq!(
        decided_ok(cut.scalar_value(&CurveContext::STRICT)),
        Some(r!(1 / 3))
    );
}

/// Bisection on the semicircle reaches the exact dyadic coordinate
/// 1/4 after two steps. A refused bracket must leave no resume point.
#[test]
fn mapped_cache_bracket_publication() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (_, _, overlap) = general_analytic_circle_overlap(&policy);
        let cut = decided_ok(overlap.cusp_parameter_for_other(&r!(1 / 3).into(), &policy));
        let query = || cut.parameter_bracket(2, &policy);
        assert!(matches!(
            crate::storage::refuse_box_for::<BezierAlgebraicCuspSemicircleCachedParameterBracket2, _>(
                query
            ),
            Err(CurveError::StorageUnavailable)
        ));
        interrupt_cache_growth::<BezierAlgebraicCuspSemicircleParameterCacheEntry2, _>(query);
        for steps in [2, 1, 5] {
            let BezierAlgebraicCuspSemicircleParameterBracket2::Exact(value) =
                decided_ok(cut.parameter_bracket(steps, &policy))
            else {
                panic!("dyadic cut")
            };
            assert_eq!(value, r!(1 / 4));
        }
    }
}

/// Store the inverse in the original chart. Failure cannot install
/// a weak witness. Once it expires the exact correlation survives.
#[test]
fn mapped_cache_inverse_growth() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (_, _, overlap) = general_analytic_circle_overlap(&policy);
        let BezierAlgebraicCuspSemicircleMappedOverlapMap2::Parallel(map) = &overlap.parameter_map
        else {
            panic!("analytic quarter")
        };
        let cache = &map.data.parameter_cache;
        let t = CurveParameter2::from(r!(1 / 3));
        let cut = decided_ok(overlap.cusp_parameter_for_other(&t, &policy));
        let target = Classification::Decided(t.clone());
        let retain = || overlap.retain_inverse_authority(&target, &cut, &policy);
        interrupt_cache_growth::<BezierAlgebraicCuspSemicircleParameterCacheEntry2, _>(retain);
        assert!(cache.retained_cusp_parameter(&t, &policy).is_none());
        retain().unwrap();
        assert!(
            decided_ok(overlap.cusp_parameter_for_other(&t, &policy)).shares_exact_evidence(&cut)
        );
        drop(cut);
        assert!(matches!(
            cache.retained_cusp_parameter(&t, &policy),
            Some(None)
        ));
        let replay = decided_ok(overlap.cusp_parameter_for_other(&t, &policy));
        assert_eq!(decided_ok(replay.scalar_value(&policy)), Some(r!(1 / 4)));
    }
}

/// The inverse key for the reversed quarter is 1−√(1/2).
/// Losing the three-term pullback to storage refusal must stop
/// publication even though an unsupported key may skip caching.
#[test]
fn mapped_cache_reversed_key_refusal() {
    let policy = CurveContext::STRICT;
    let (_, _, overlap) = general_analytic_circle_overlap(&policy);
    let reversed = reversed_quarter(&overlap);
    let t = region_parameter(algebraic_parameter(vec![
        r!(-1 / 2),
        Real::zero(),
        Real::one(),
    ]));
    let cut = decided_ok(reversed.cusp_parameter_for_other(&t, &policy));
    let target = Classification::Decided(t.clone());
    let retain = || reversed.retain_inverse_authority(&target, &cut, &policy);
    assert!(matches!(
        crate::storage::refuse_workspace_for::<Real, _>(3, retain),
        Err(CurveError::StorageUnavailable)
    ));
    retain().unwrap();
    let original = t.unit_complement().unwrap().unwrap();
    assert!(
        decided_ok(overlap.cusp_parameter_for_other(&original, &policy))
            .shares_exact_evidence(&cut)
    );
}

/// Workers may publish a certified or qualified inverse for the same
/// analytic visit. Either order must leave the certified proof usable.
/// A denied attempt to replace it cannot change that proof.
#[test]
fn mapped_cache_shared_inverse() {
    let strict = CurveContext::STRICT;
    let permit = CurveContext::APPROXIMATE_512;
    let (_, _, overlap) = general_analytic_circle_overlap(&strict);
    let key = CurveParameter2::from(r!(1 / 3));
    let cut = decided_ok(overlap.cusp_parameter_for_other(&key, &strict));
    let cache = BezierAlgebraicCuspSemicircleParameterCache2::default();
    let record = |policy: &CurveContext| cache.retain_cusp_parameter(key.clone(), &cut, policy);
    let observations = crate::test_support::shared_reads(4, |worker| {
        let qualified = worker % 2 == 0;
        let policy = if qualified { permit } else { strict };
        evaluate_under(policy.predicate_policy(), || {
            if qualified {
                policy.observe_approximate_512();
            }
            record(&policy).unwrap();
            let live = cache
                .retained_cusp_parameter(&key, &policy)
                .unwrap()
                .unwrap();
            assert!(live.shares_exact_evidence(&cut));
        })
        .certainty()
    });
    assert_eq!(
        observations,
        [
            CurveCertainty::Approximate512Consumed,
            CurveCertainty::Certified,
            CurveCertainty::Approximate512Consumed,
            CurveCertainty::Certified,
        ]
    );
    crate::test_support::after_denial(|| {
        assert!(matches!(
            record(&strict),
            Err(CurveError::Blocked {
                reason: UncertaintyReason::BudgetExhausted
            })
        ));
    });
    assert_eq!(cache.entries.lock().unwrap().len(), 1);
    for policy in [strict, permit, strict] {
        let lookup = evaluate_under(policy.predicate_policy(), || {
            cache.retained_cusp_parameter(&key, &policy)
        });
        assert_eq!(lookup.certainty(), CurveCertainty::Certified);
        assert!(
            lookup
                .into_unverified()
                .unwrap()
                .unwrap()
                .shares_exact_evidence(&cut)
        );
    }
}

/// The only preimage of (1,1) on (2t,1) is the midpoint. Refusing
/// the region parameter row or cancelling its allocation must not
/// turn that visit into a miss.
#[test]
fn cusp_collection_exact_inverse() {
    let parallel = QuadraticBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 0))
        .parallel_left(Real::one())
        .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || {
            one_field_point_parameter_candidates(
                &pt!(1, 1).into(),
                &parallel,
                &CurveParameterRange2::unit(),
                &policy,
            )
        };
        assert!(matches!(
            crate::storage::refuse_workspace_for::<CurveParameter2, _>(1, query),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        let token = crate::CancellationToken::new();
        let cancelled =
            hypersolve::work_budget::with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                assert!(matches!(
                    crate::storage::interrupt_workspace_for::<CurveParameter2, _>(
                        1,
                        0,
                        Some(token.clone()),
                        query
                    ),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ));
            });
        assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert_eq!(
            decided_ok(query()).unwrap(),
            [CurveParameter2::from(r!(1 / 2))]
        );
    }
}

/// Keep repeated isolated visits in order. A refused first slot
/// or cancellation during growth discards the list. Retry recovers
/// the repeated parameters on either side of the middle visit.
#[test]
fn cusp_collection_isolated() {
    use BezierAlgebraicCuspSemicircleContactLocation2::{End, Start};
    let query = || {
        mapped_parameters_for_cusp_endpoint(
            [
                (Start, r!(2 / 3)),
                (End, r!(1)),
                (Start, r!(1 / 3)),
                (Start, r!(2 / 3)),
            ]
            .into_iter()
            .map(|(location, t)| (location, CurveParameter2::from(t))),
            vec![],
            &Real::zero(),
            &CurveContext::STRICT,
        )
    };
    assert!(matches!(
        crate::storage::interrupt_growth::<CurveParameter2, _>(0, None, query),
        Ok(Classification::Uncertain(
            UncertaintyReason::StorageUnavailable
        ))
    ));
    let token = crate::CancellationToken::new();
    let cancelled =
        hypersolve::work_budget::with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            assert!(matches!(
                crate::storage::interrupt_growth::<CurveParameter2, _>(
                    0,
                    Some(token.clone()),
                    query
                ),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ));
        });
    assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert_eq!(
        decided_ok(query()),
        [r!(2 / 3), r!(1 / 3), r!(2 / 3)].map(CurveParameter2::from)
    );
}

/// The first quadrant contains the start of the semicircle. Its
/// parameter is zero on the quarter and one on the reversed quarter.
/// Inverting a second copy of the cell adds no new visit.
#[test]
fn cusp_collection_overlap() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (_, _, quarter) = general_analytic_circle_overlap(&policy);
        for (cell, t) in [(&quarter, r!(0)), (&reversed_quarter(&quarter), r!(1))] {
            let query = || {
                mapped_parameters_for_cusp_endpoint(
                    std::iter::empty(),
                    vec![cell.clone(), cell.clone()],
                    &Real::zero(),
                    &policy,
                )
            };
            assert!(matches!(
                crate::storage::interrupt_growth::<CurveParameter2, _>(0, None, query),
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
            assert_eq!(decided_ok(query()), [CurveParameter2::from(t)]);
        }
    }
}

/// A cancelled iterator with no matching contact cannot certify a
/// miss. Stop before fetching any more input, even on the wrong side.
#[test]
fn cusp_collection_cancelled() {
    use BezierAlgebraicCuspSemicircleContactLocation2::End;
    let token = crate::CancellationToken::new();
    let result =
        hypersolve::work_budget::with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            let contacts = std::iter::once_with(|| {
                token.cancel();
                (End, CurveParameter2::from(r!(1)))
            })
            .chain(std::iter::once_with(|| panic!("read after cancellation")));
            assert!(matches!(
                mapped_parameters_for_cusp_endpoint(
                    contacts,
                    vec![],
                    &Real::zero(),
                    &CurveContext::STRICT
                ),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ));
        });
    assert_eq!(result.result.unwrap_err().kind(), WorkKind::Cancellation);
}
