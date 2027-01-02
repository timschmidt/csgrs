//! Policy selection, approximation receipts, cache isolation, and nesting fixtures.

use std::cell::Cell;

use super::principal_context;

use hyperreal::{Real, RealSign};

use super::{
    CurveCertainty, CurveContext, CurvePreviewOptions, PolicyClassificationCache,
    PolicyEvaluationCache, preview_tolerance, resolve_cached_classification,
    resolve_cached_evaluation, resolve_certified_operation,
};
use crate::{Classification, Point2, UncertaintyReason};

/// An already decided terminal has the same qualification when replayed in a
/// later scope. Only a caller that presently permits it may consume its sign.
#[test]
fn predicate_receipt_replay_checks_the_consumers_policy() {
    let provisional = CurveContext::APPROXIMATE_512;
    let terminal = hypersolve::classify_real_sign_predicate(
        &crate::test_support::terminally_unresolved_zero(),
        provisional.predicate_policy(),
    );
    assert!(matches!(
        terminal,
        hypersolve::PredicateOutcome::Decided {
            certainty: hypersolve::PredicateCertainty::Approximate,
            ..
        }
    ));
    let rejected = super::evaluate_under(hyperlimit::PredicatePolicy::STRICT, || {
        principal_context().consume_predicate(terminal)
    });
    assert_eq!(rejected.certified(), Some(None));
    super::with_strict_topology(|| assert!(provisional.consume_predicate(terminal).is_none()));
    let replay = super::provisional(|| principal_context().consume_predicate(terminal));
    assert_eq!(replay.certainty(), CurveCertainty::Approximate512Consumed);
    assert_eq!(
        replay.into_unverified(),
        Some(hypersolve::PredicateSign::Zero)
    );
}

#[test]
/// Storage failure must stop both policies after one attempt and leave room for a successful retry.
fn bounded_cache_does_not_retain_storage_failure_or_try_an_approximate_terminal() {
    use crate::{CurveFamily2, CurveOperation2, ExactCurveError};
    let cache: super::BoundedPolicyResultCache<u8, u8> = std::sync::OnceLock::new();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let calls = Cell::new(0);
        let error = super::resolve_bounded_cached_result(
            &cache,
            1,
            2,
            &policy,
            CurveOperation2::Intersection,
            CurveFamily2::ImplicitPolynomial,
            |_, _| {
                calls.set(calls.get() + 1);
                Err(ExactCurveError::blocked(
                    CurveOperation2::Intersection,
                    CurveFamily2::ImplicitPolynomial,
                    UncertaintyReason::StorageUnavailable,
                ))
            },
        )
        .unwrap_err();
        assert!(
            matches!(error, ExactCurveError::Blocked(b) if b.reason() == UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(calls.get(), 1);
        assert!(cache.get().unwrap().lock().unwrap().is_empty());
    }
    assert_eq!(
        super::resolve_bounded_cached_result(
            &cache,
            1,
            2,
            &CurveContext::STRICT,
            CurveOperation2::Intersection,
            CurveFamily2::ImplicitPolynomial,
            |_, _| Ok(29)
        )
        .unwrap(),
        29
    );
}

#[test]
/// Both selected-value caches must preserve a storage blocker without retry or publication.
fn storage_unavailability_cannot_consume_an_approximate_terminal_or_poison_retry() {
    let evaluation = PolicyEvaluationCache::new();
    let classification = PolicyClassificationCache::new();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let calls = Cell::new(0);
        let failure = resolve_certified_operation(&policy, |attempt| {
            resolve_cached_evaluation(&evaluation, attempt, |_| {
                calls.set(calls.get() + 1);
                Ok::<Classification<u8>, ()>(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable,
                ))
            })
        })
        .unwrap();
        assert_eq!(failure.certainty, CurveCertainty::Certified);
        assert_eq!(
            failure.value,
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(calls.get(), 1);
        assert!(evaluation.is_empty());
        let failure = resolve_cached_classification(&classification, &policy, |_| {
            Ok::<Classification<u8>, ()>(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable,
            ))
        })
        .unwrap();
        assert_eq!(
            failure,
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert!(classification.is_empty());
    }
    assert_eq!(
        resolve_cached_evaluation(&evaluation, &CurveContext::STRICT, |_| {
            Ok::<_, ()>(Classification::Decided(17_u8))
        })
        .unwrap(),
        Classification::Decided(&17),
    );
    assert_eq!(
        resolve_cached_classification(&classification, &CurveContext::STRICT, |_| {
            Ok::<_, ()>(Classification::Decided(23_u8))
        })
        .unwrap(),
        Classification::Decided(&23),
    );
}

#[test]
/// Check policy translation and the lifetime and validation of strict display tolerances.
fn curve_modes_name_both_hyperlimit_policies() {
    assert_eq!(
        CurveContext::STRICT.predicate_policy(),
        hyperlimit::PredicatePolicy::STRICT
    );
    assert_eq!(
        CurveContext::APPROXIMATE_512.predicate_policy(),
        hyperlimit::PredicatePolicy::APPROXIMATE_512
    );

    let strict_preview = CurvePreviewOptions::try_strict(1.0e-6, 2.0e-6).unwrap();
    assert!(!strict_preview.is_approximate_512());
    assert_eq!(preview_tolerance(), None);
    let escaped = strict_preview.evaluate(|| {
        let context = principal_context();
        assert!(context.is_edge_preview());
        assert_eq!(
            context.predicate_policy(),
            hyperlimit::PredicatePolicy::STRICT
        );
        assert_eq!(preview_tolerance().unwrap().absolute, 1.0e-6);
        assert_eq!(preview_tolerance().unwrap().relative, 2.0e-6);
        context
    });
    assert_eq!(preview_tolerance(), None);
    assert!(!escaped.is_edge_preview());

    assert!(
        CurvePreviewOptions::try_approximate_512(1.0e-6, 1.0e-6)
            .unwrap()
            .is_approximate_512()
    );
    assert_eq!(
        CurvePreviewOptions::try_strict(f64::NAN, 0.0),
        Err(crate::CurveError::InvalidPreviewOptions)
    );
}

#[test]
/// Strict passes suppress the terminal while retaining the requested replay identity across nested calls.
fn strict_predicate_pass_preserves_retained_policy_identity_and_restores_nesting() {
    let approximate = CurveContext::APPROXIMATE_512;
    assert_eq!(
        approximate.predicate_policy(),
        hyperlimit::PredicatePolicy::APPROXIMATE_512
    );
    assert!(!CurveContext::STRICT.selects_approximate_512());
    assert!(approximate.selects_approximate_512());
    assert!(approximate.permits_approximate_512());

    approximate.strict_predicate_pass(|| {
        assert_eq!(
            approximate.predicate_policy(),
            hyperlimit::PredicatePolicy::STRICT
        );
        assert!(approximate.selects_approximate_512());
        assert!(!approximate.permits_approximate_512());
        assert!(approximate.accepts_retained_policy(CurveContext::APPROXIMATE_512));

        approximate.strict_predicate_pass(|| {
            assert_eq!(
                approximate.predicate_policy(),
                hyperlimit::PredicatePolicy::STRICT
            );
            assert!(approximate.selects_approximate_512());
            assert!(!approximate.permits_approximate_512());
        });
        assert!(!approximate.permits_approximate_512());
    });

    assert_eq!(
        approximate.predicate_policy(),
        hyperlimit::PredicatePolicy::APPROXIMATE_512
    );
    assert!(approximate.permits_approximate_512());
}

#[test]
/// Restore the enclosing thresholds after nested previews. On unwinding
/// builds also check cleanup after a caught panic.
fn preview_tolerances_are_nested_and_unwind_safe() {
    let outer = CurvePreviewOptions::try_strict(1.0e-6, 2.0e-6).unwrap();
    let inner = CurvePreviewOptions::try_strict(3.0e-6, 4.0e-6).unwrap();

    outer.evaluate(|| {
        assert!(principal_context().is_edge_preview());
        assert_eq!(preview_tolerance().unwrap().absolute, 1.0e-6);
        inner.evaluate(|| {
            assert!(principal_context().is_edge_preview());
            assert_eq!(preview_tolerance().unwrap().absolute, 3.0e-6);
        });
        assert_eq!(preview_tolerance().unwrap().absolute, 1.0e-6);
    });
    assert_eq!(preview_tolerance(), None);

    #[cfg(panic = "unwind")]
    {
        let panic = std::panic::catch_unwind(|| {
            outer.evaluate(|| {
                assert!(principal_context().is_edge_preview());
                panic!("preview unwind sentinel");
            });
        });
        assert!(panic.is_err());
        assert_eq!(preview_tolerance(), None);
    }
}

#[test]
/// Exercise single evaluation, certified shortcuts, nested local receipts and upward terminal propagation.
fn approximate_operation_runs_once_and_records_only_a_consumed_terminal() {
    let calls = Cell::new(0_u8);
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let undecidable_zero = &sine * &sine + &cosine * &cosine - Real::one();
    // Preserve the original identity as a newly certified proof case.
    assert_eq!(
        undecidable_zero.exact_rational_normal_form(),
        Some(hyperreal::Rational::zero())
    );
    // A separate angle-addition identity retains the terminal-policy control.
    let undecidable_zero = crate::test_support::terminally_unresolved_zero();
    let outcome = resolve_certified_operation(&CurveContext::APPROXIMATE_512, |operation| {
        calls.set(calls.get() + 1);
        assert_eq!(
            crate::classify::real_sign(&undecidable_zero, operation),
            Some(RealSign::Zero)
        );
        Ok::<_, ()>(())
    })
    .unwrap();
    assert_eq!(calls.get(), 1);
    assert_eq!(outcome.certainty, CurveCertainty::Approximate512Consumed);

    let certified = resolve_certified_operation(&CurveContext::APPROXIMATE_512, |operation| {
        assert_eq!(
            crate::classify::real_sign(&Real::one(), operation),
            Some(RealSign::Positive)
        );
        Ok::<_, ()>(())
    })
    .unwrap();
    assert_eq!(certified.certainty, CurveCertainty::Certified);

    let nested = resolve_certified_operation(&CurveContext::APPROXIMATE_512, |outer_policy| {
        assert_eq!(
            crate::classify::real_sign(&undecidable_zero, outer_policy),
            Some(RealSign::Zero)
        );
        let inner = resolve_certified_operation(&CurveContext::APPROXIMATE_512, |inner_policy| {
            assert_eq!(
                crate::classify::real_sign(&Real::one(), inner_policy),
                Some(RealSign::Positive)
            );
            Ok::<_, ()>(())
        })?;
        assert_eq!(inner.certainty, CurveCertainty::Certified);
        Ok::<_, ()>(())
    })
    .unwrap();
    assert_eq!(nested.certainty, CurveCertainty::Approximate512Consumed);

    let propagated = resolve_certified_operation(&CurveContext::APPROXIMATE_512, |_outer_policy| {
        let inner = resolve_certified_operation(&CurveContext::APPROXIMATE_512, |inner_policy| {
            assert_eq!(
                crate::classify::real_sign(&undecidable_zero, inner_policy),
                Some(RealSign::Zero)
            );
            Ok::<_, ()>(())
        })?;
        assert_eq!(inner.certainty, CurveCertainty::Approximate512Consumed);
        Ok::<_, ()>(())
    })
    .unwrap();
    assert_eq!(propagated.certainty, CurveCertainty::Approximate512Consumed);
}

/// Keep the strict blocker until independent certification. Both the
/// initial fallback and its replay qualify their own operations without
/// weakening an unrelated object created later on this thread.
#[test]
fn approximate_cached_classification_never_answers_strict() {
    let cache = PolicyClassificationCache::new();
    let context = CurveContext::APPROXIMATE_512;
    let approximate = resolve_certified_operation(&context, |attempt| {
        resolve_cached_classification(&cache, attempt, |policy| {
            Ok::<_, ()>(if policy == &CurveContext::STRICT {
                Classification::Uncertain(UncertaintyReason::Predicate)
            } else {
                Classification::Decided(7_u8)
            })
        })
    })
    .unwrap();
    assert_eq!(approximate.value, Classification::Decided(&7));
    assert_eq!(
        approximate.certainty,
        CurveCertainty::Approximate512Consumed
    );
    assert_eq!(context.retained_object_policy(), CurveContext::STRICT);

    let replay = resolve_certified_operation(&context, |attempt| {
        resolve_cached_classification(&cache, attempt, |_| -> Result<Classification<u8>, ()> {
            panic!("a replay must use the retained approximate fact")
        })
    })
    .unwrap();
    assert_eq!(replay, approximate);
    assert_eq!(context.retained_object_policy(), CurveContext::STRICT);

    let strict = resolve_cached_classification(
        &cache,
        &CurveContext::STRICT,
        |_| -> Result<Classification<u8>, ()> {
            panic!("the retained strict blocker should be reused")
        },
    )
    .unwrap();
    assert_eq!(
        strict,
        Classification::Uncertain(UncertaintyReason::Predicate)
    );

    cache.certify(8);
    let upgraded = resolve_cached_classification(
        &cache,
        &CurveContext::STRICT,
        |_| -> Result<Classification<u8>, ()> {
            panic!("explicit certified evidence should supersede the approximate fact")
        },
    )
    .unwrap();
    assert_eq!(upgraded, Classification::Decided(&8));
}

#[test]
/// Check strict and approximate replay permissions within each topology or preview context.
fn requested_policy_reuses_only_equally_or_more_exact_retained_evidence() {
    assert!(CurveContext::STRICT.accepts_retained_policy(CurveContext::STRICT));
    assert!(CurveContext::APPROXIMATE_512.accepts_retained_policy(CurveContext::APPROXIMATE_512));
    assert!(CurveContext::APPROXIMATE_512.accepts_retained_policy(CurveContext::STRICT));
    assert!(!CurveContext::STRICT.accepts_retained_policy(CurveContext::APPROXIMATE_512));

    let strict_preview = CurveContext::STRICT.with_edge_preview();
    let approximate_preview = CurveContext::APPROXIMATE_512.with_edge_preview();
    assert!(approximate_preview.accepts_retained_policy(strict_preview));
    assert!(!strict_preview.accepts_retained_policy(approximate_preview));
    assert!(!CurveContext::APPROXIMATE_512.accepts_retained_policy(strict_preview));
}

#[test]
/// Explicit topology evaluation suspends the enclosing preview. Verify
/// restoration on return and, where supported, after unwinding.
fn explicit_policy_suspends_preview_and_restores_it_after_unwinding() {
    let preview = CurvePreviewOptions::try_approximate_512(0.01, 0.02).unwrap();
    preview.evaluate(|| {
        let context = principal_context();
        let tolerance = preview_tolerance();
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let result = super::evaluate_under(policy, || {
                assert!(!principal_context().is_edge_preview());
                assert_eq!(principal_context().predicate_policy(), policy);
                assert_eq!(preview_tolerance(), None);
                7
            });
            assert_eq!(result.certified(), Some(7));
            assert_eq!(principal_context(), context);
            assert_eq!(preview_tolerance(), tolerance);
        }
        #[cfg(panic = "unwind")]
        {
            let panic = std::panic::catch_unwind(|| {
                super::evaluate_under(hyperlimit::PredicatePolicy::STRICT, || {
                    panic!("exercise explicit policy scope restoration");
                });
            });
            assert!(panic.is_err());
        }

        assert_eq!(principal_context(), context);
        assert_eq!(preview_tolerance(), tolerance);
    });
    assert_eq!(preview_tolerance(), None);
}

#[test]
/// Check the retained-object policy before and after a real terminal-consumption observation.
fn strict_predicate_pass_retains_certified_object_policy_until_a_terminal_is_consumed() {
    let approximate = CurveContext::APPROXIMATE_512;
    approximate.strict_predicate_pass(|| {
        assert_eq!(approximate.retained_object_policy(), CurveContext::STRICT);
    });

    let outcome = resolve_certified_operation(&approximate, |policy| {
        policy.observe_approximate_512();
        policy.strict_predicate_pass(|| {
            assert_eq!(policy.retained_object_policy(), approximate);
        });
        Ok::<_, ()>(())
    })
    .unwrap();
    assert_eq!(outcome.certainty, CurveCertainty::Approximate512Consumed);
}

/// A terminal-qualified decision on this thread must keep its own receipt while
/// an independent, exactly constructed fiber remains available to a strict evaluator.
#[test]
fn completed_incidence_observation_leaves_an_independent_fiber_strictly_replayable() {
    let context = CurveContext::APPROXIMATE_512;
    let zero = crate::test_support::terminally_unresolved_zero();
    let result = super::resolve_certified_value(&context, |policy| {
        crate::classify::real_sign(&zero, policy)
    });
    assert_eq!(result.value, Some(RealSign::Zero));
    assert_eq!(result.certainty, CurveCertainty::Approximate512Consumed);

    let half = (Real::one() / Real::from(2)).unwrap();
    let fiber =
        crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(half, 64, &context);
    let parameter = crate::CurveParameter2::from_selected_fiber(fiber);
    let line =
        crate::Curve2::try_from(crate::LineSeg2::try_new(pt!(0, 0), pt!(4, 0)).unwrap()).unwrap();
    let evaluated = line
        .point_at_with_policy(&parameter, &CurveContext::STRICT)
        .unwrap();
    assert_eq!(evaluated.certainty, CurveCertainty::Certified);
}

/// A preview invoked after a terminal shares its enclosing receipt, including
/// when the preview callback exits with an error. A standalone preview restores
/// the previous thread state when it returns.
#[test]
fn preview_preserves_its_parent_receipt_and_scopes_standalone_terminals() {
    let context = CurveContext::APPROXIMATE_512;
    let preview = CurvePreviewOptions::try_approximate_512(0.0, 0.0).unwrap();
    let parent = super::resolve_certified_value(&context, |policy| {
        policy.observe_approximate_512();
        preview.evaluate(|| {
            let inner = principal_context();
            assert_eq!(inner.retained_object_policy(), inner);
            Err::<(), _>("preview error")
        })
    });
    assert_eq!(parent.value, Err("preview error"));
    assert_eq!(parent.certainty, CurveCertainty::Approximate512Consumed);
    preview.evaluate(|| principal_context().observe_approximate_512());
    assert_eq!(context.retained_object_policy(), CurveContext::STRICT);
}

#[test]
/// Keep a locally exact child bound to its parent’s weaker replay policy.
fn a_new_exact_operation_preserves_an_approximate_dependency() {
    let context = CurveContext::APPROXIMATE_512;
    let parent = resolve_certified_operation(&context, |policy| {
        policy.observe_approximate_512();
        Ok::<_, ()>(policy.retained_object_policy())
    })
    .unwrap();
    let child = resolve_certified_operation(&context, |policy| {
        Ok::<_, ()>(policy.strict_predicate_pass(|| {
            policy.retained_object_policy_with_dependencies([parent.value])
        }))
    })
    .unwrap();
    assert!(!CurveContext::STRICT.accepts_retained_policy(child.value));
    assert!(context.accepts_retained_policy(child.value));
}

#[test]
/// Check that the immutable slot avoids reevaluation while returning the strict blocker or qualified value.
fn compact_approximate_evaluation_cache_never_answers_strict() {
    let cache = PolicyEvaluationCache::new();
    let evaluations = Cell::new(0_u8);
    let approximate = resolve_certified_operation(&CurveContext::APPROXIMATE_512, |attempt| {
        resolve_cached_evaluation(&cache, attempt, |policy| {
            evaluations.set(evaluations.get() + 1);
            Ok::<_, ()>(if policy == &CurveContext::STRICT {
                Classification::Uncertain(UncertaintyReason::Predicate)
            } else {
                Classification::Decided(7_u8)
            })
        })
    })
    .unwrap();
    assert_eq!(
        approximate.certainty,
        CurveCertainty::Approximate512Consumed
    );
    assert_eq!(approximate.value, Classification::Decided(&7));
    assert_eq!(evaluations.get(), 2);

    let strict = resolve_certified_operation(&CurveContext::STRICT, |attempt| {
        resolve_cached_evaluation(&cache, attempt, |_| -> Result<Classification<u8>, ()> {
            panic!("the compact cache must retain its strict blocker")
        })
    })
    .unwrap();
    assert_eq!(strict.certainty, CurveCertainty::Certified);
    assert_eq!(
        strict.value,
        Classification::Uncertain(UncertaintyReason::Predicate)
    );

    let repeated = resolve_certified_operation(&CurveContext::APPROXIMATE_512, |attempt| {
        resolve_cached_evaluation(&cache, attempt, |_| -> Result<Classification<u8>, ()> {
            panic!("the compact cache must reuse its approximate value")
        })
    })
    .unwrap();
    assert_eq!(repeated.certainty, CurveCertainty::Approximate512Consumed);
    assert_eq!(repeated.value, Classification::Decided(&7));
}

/// A cold preview can request a borrowed carrier value, but its tolerance and
/// binary64 signs cannot enter the shared certified slot in either cache.
#[test]
fn preview_cannot_publish_display_evidence_in_carrier_caches() {
    for preview in [
        CurvePreviewOptions::try_strict(0.1, 0.1).unwrap(),
        CurvePreviewOptions::try_approximate_512(0.1, 0.1).unwrap(),
    ] {
        let evaluations = PolicyEvaluationCache::new();
        let classifications = PolicyClassificationCache::new();
        preview.evaluate(|| {
            let context = principal_context();
            let evidence = |attempt: &CurveContext| {
                Ok::<_, ()>(Classification::Decided(
                    attempt.is_edge_preview()
                        || principal_context().is_edge_preview()
                        || preview_tolerance().is_some(),
                ))
            };
            assert_eq!(
                resolve_cached_evaluation(&evaluations, &context, evidence).unwrap(),
                Classification::Decided(&false)
            );
            assert_eq!(
                resolve_cached_classification(&classifications, &context, evidence).unwrap(),
                Classification::Decided(&false)
            );
            assert!(principal_context().is_edge_preview());
        });
        assert_eq!(evaluations.certified(), Some(&false));
        assert_eq!(classifications.certified(), Some(&false));
    }
}

/// Warm certified entries remain reusable after a denied read, and the
/// refusal takes precedence over both lookup and fallback within its scope.
#[test]
fn denied_scope_blocks_borrowed_carrier_cache_hits() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
    let evaluations = PolicyEvaluationCache::new();
    let classifications = PolicyClassificationCache::new();
    evaluations.seed_certified(7);
    classifications.certify(11);
    let unexpected =
        |_: &CurveContext| -> Result<Classification<i32>, ()> { panic!("cache is warm") };
    let result = with_budget(WorkBudget::ZERO, || {
        consume(WorkKind::RootRefinement, 1).unwrap_err();
        let blocked = Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        assert_eq!(
            resolve_cached_evaluation(&evaluations, &CurveContext::STRICT, unexpected).unwrap(),
            blocked
        );
        assert_eq!(
            resolve_cached_classification(&classifications, &CurveContext::STRICT, unexpected)
                .unwrap(),
            blocked
        );
    });
    assert_eq!(result.result.unwrap_err().kind(), WorkKind::RootRefinement);
    assert_eq!(
        resolve_cached_evaluation(&evaluations, &CurveContext::STRICT, unexpected).unwrap(),
        Classification::Decided(&7)
    );
    assert_eq!(
        resolve_cached_classification(&classifications, &CurveContext::STRICT, unexpected).unwrap(),
        Classification::Decided(&11)
    );
}

/// A nested proof can fail before producing a classification. Only resource
/// errors become uncertain classifications. A zero denominator, invalid
/// selector or unresolved sign stays on the original error path.
#[test]
fn nested_proof_preserves_resource_and_validation_errors() {
    use super::classify_resource_errors;
    use crate::CurveError;

    for reason in [
        UncertaintyReason::BudgetExhausted,
        UncertaintyReason::StorageUnavailable,
    ] {
        let expected = Ok(Classification::Uncertain(reason));
        assert_eq!(
            classify_resource_errors::<()>(Err(CurveError::Blocked { reason })),
            expected
        );
        assert_eq!(
            classify_resource_errors::<()>(Err(crate::storage::proof_error(reason))),
            expected
        );
    }
    for error in [
        CurveError::ZeroRationalPointDenominator,
        CurveError::InvalidBezierAlgebraicParameter,
        CurveError::Blocked {
            reason: UncertaintyReason::RealSign,
        },
    ] {
        assert_eq!(
            classify_resource_errors::<()>(Err(error.clone())),
            Err(error)
        );
    }
}
