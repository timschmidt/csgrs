//! Check how optional predicates, exact caches and approximate retries propagate resource refusals.

use std::cell::Cell;

use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};

use super::*;

/// An already denied construction cannot start. Denial inside the callback
/// must also prevent publication, even if the callback returned a value.
#[test]
fn curve_construction_checks_work_on_entry_and_publication() {
    let blocked = |result: crate::CurveResult<u8>| {
        assert!(matches!(
            result,
            Err(crate::CurveError::UncertainFiniteCurveProjection {
                reason: UncertaintyReason::BudgetExhausted
            })
        ));
    };
    crate::test_support::after_denial(|| {
        blocked(curve_result_with_work(|| panic!("denied callback ran")));
    });
    let attempt = with_budget(WorkBudget::ZERO, || {
        blocked(curve_result_with_work(|| {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            Ok(42)
        }));
    });
    assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::RootRefinement);
    let retry = with_budget(WorkBudget::ZERO, || curve_result_with_work(|| Ok(42)));
    assert_eq!(retry.result.unwrap().unwrap(), 42);
}

/// A negative geometric answer supplies evidence. Only a geometric decline
/// opens the fallback. A refusal can survive the scope that recorded it.
#[test]
fn optional_predicate_preserves_explicit_resource_refusals() {
    use Classification::{Decided, Uncertain};
    assert_eq!(optional_predicate(Decided(false)), Decided(Some(false)));
    assert_eq!(
        optional_predicate::<bool>(Uncertain(UncertaintyReason::Predicate)),
        Decided(None)
    );
    for reason in [
        UncertaintyReason::BudgetExhausted,
        UncertaintyReason::StorageUnavailable,
    ] {
        assert_eq!(
            optional_predicate::<bool>(Uncertain(reason)),
            Uncertain(reason)
        );
    }
    let refused = with_budget(WorkBudget::ZERO, || {
        consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
        assert_eq!(
            optional_predicate(Decided(false)),
            Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    assert_eq!(
        refused.result.unwrap_err().kind(),
        WorkKind::AlgebraicPromotion
    );
}

#[test]
/// Propagate an inner scope’s resource reason even after the ambient budget guard has exited.
fn budget_blockers_remain_transient_after_an_inner_scope_returns() {
    let classification = PolicyClassificationCache::<u8>::new();
    let evaluation = PolicyEvaluationCache::<u8>::new();
    let operation = BoundedPolicyResultCache::<u8, u8>::new();
    let classify = |policy: &CurveContext| -> Result<Classification<u8>, ()> {
        assert_eq!(policy, &CurveContext::STRICT);
        let inner = with_budget(WorkBudget::ZERO, || consume(WorkKind::RootRefinement, 1));
        assert!(inner.result.is_err());
        assert!(hypersolve::work_budget::exhaustion().is_none());
        Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ))
    };
    let expected = Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    assert_eq!(
        resolve_cached_classification(&classification, &CurveContext::APPROXIMATE_512, classify)
            .unwrap(),
        expected
    );
    assert_eq!(
        resolve_cached_evaluation(&evaluation, &CurveContext::APPROXIMATE_512, classify).unwrap(),
        expected
    );
    assert!(classification.is_empty());
    assert!(evaluation.is_empty());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let result = resolve_bounded_cached_result(
            &operation,
            0,
            1,
            &policy,
            CurveOperation2::Classification,
            CurveFamily2::Nurbs,
            |_, context| {
                ExactCurveError::decided(
                    crate::CurveOperation2::Classification,
                    classify(context).unwrap(),
                )
            },
        );
        assert!(
            matches!(result, Err(ExactCurveError::Blocked(blocker)) if blocker.reason() == UncertaintyReason::BudgetExhausted)
        );
        assert!(operation.get().unwrap().lock().unwrap().is_empty());
    }
}

#[test]
/// A decided callback result after denied refinement cannot enter the classification cache. Retry under a sufficient budget.
fn exhausted_classification_cannot_seed_a_cache_or_start_an_approximate_retry() {
    let cache = PolicyClassificationCache::new();
    let calls = Cell::new(0);
    let exhausted = with_budget(WorkBudget::ZERO, || {
        let result = resolve_cached_classification(&cache, &CurveContext::APPROXIMATE_512, |_| {
            calls.set(calls.get() + 1);
            let _ = consume(WorkKind::RootRefinement, 1);
            Ok::<_, ()>(Classification::Decided(7))
        })
        .unwrap();
        assert_eq!(
            result,
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    assert!(exhausted.result.is_err());
    assert_eq!(calls.get(), 1);
    assert!(cache.is_empty());
    let retry = with_budget(
        WorkBudget {
            refinements: 1,
            promotions: 0,
        },
        || {
            resolve_cached_classification(&cache, &CurveContext::STRICT, |_| {
                consume(WorkKind::RootRefinement, 1).unwrap();
                Ok::<_, ()>(Classification::Decided(8))
            })
            .unwrap()
        },
    );
    assert_eq!(retry.result.unwrap(), Classification::Decided(&8));
    let cached = with_budget(WorkBudget::ZERO, || {
        resolve_cached_classification(
            &cache,
            &CurveContext::STRICT,
            |_| -> Result<Classification<i32>, ()> {
                panic!("the certified value must be reusable without new work")
            },
        )
        .unwrap()
    });
    assert_eq!(cached.result.unwrap(), Classification::Decided(&8));
}

#[test]
/// Reject an apparent decision after denied algebraic promotion and populate the evaluation cache on a later attempt.
fn exhausted_evaluation_cannot_seed_an_immutable_cache() {
    let cache = PolicyEvaluationCache::new();
    let calls = Cell::new(0);
    let exhausted = with_budget(WorkBudget::ZERO, || {
        let result = resolve_cached_evaluation(&cache, &CurveContext::APPROXIMATE_512, |_| {
            calls.set(calls.get() + 1);
            let _ = consume(WorkKind::AlgebraicPromotion, 1);
            Ok::<_, ()>(Classification::Decided(7))
        })
        .unwrap();
        assert_eq!(
            result,
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    assert!(exhausted.result.is_err());
    assert_eq!(calls.get(), 1);
    assert!(cache.is_empty());
    assert_eq!(
        resolve_cached_evaluation(&cache, &CurveContext::STRICT, |_| {
            Ok::<_, ()>(Classification::Decided(8))
        })
        .unwrap(),
        Classification::Decided(&8)
    );
}

#[test]
/// Bypass cache publication under bounded work or bounded dispatch and reuse the later certified value with zero new work.
fn work_limited_blockers_do_not_poison_the_operation_cache() {
    let cache = BoundedPolicyResultCache::new();
    let policy = CurveContext::STRICT;
    let exhausted = with_budget(WorkBudget::ZERO, || {
        resolve_bounded_cached_result(
            &cache,
            0,
            1,
            &policy,
            CurveOperation2::Classification,
            CurveFamily2::Nurbs,
            |_, _| {
                assert!(consume(WorkKind::RootRefinement, 1).is_err());
                Err(ExactCurveError::blocked_unattributed(
                    crate::CurveOperation2::Classification,
                    UncertaintyReason::BudgetExhausted,
                ))
            },
        )
    });
    assert!(exhausted.result.is_err());
    assert!(cache.get().unwrap().lock().unwrap().is_empty());
    let bounded = policy.bounded_exact_predicate_pass(|| {
        resolve_bounded_cached_result(
            &cache,
            0,
            1,
            &policy,
            CurveOperation2::Classification,
            CurveFamily2::Nurbs,
            |_, _| {
                Err(ExactCurveError::blocked_unattributed(
                    crate::CurveOperation2::Classification,
                    UncertaintyReason::Unsupported,
                ))
            },
        )
    });
    assert!(bounded.is_err());
    assert!(cache.get().unwrap().lock().unwrap().is_empty());
    assert_eq!(
        resolve_bounded_cached_result(
            &cache,
            0,
            1,
            &policy,
            CurveOperation2::Classification,
            CurveFamily2::Nurbs,
            |_, _| Ok(9)
        ),
        Ok(9)
    );
    let cached = with_budget(WorkBudget::ZERO, || {
        resolve_bounded_cached_result(
            &cache,
            0,
            1,
            &policy,
            CurveOperation2::Classification,
            CurveFamily2::Nurbs,
            |_, _| panic!("the completed operation must be reusable without new work"),
        )
    });
    assert_eq!(cached.result.unwrap(), Ok(9));
}

/// A callback that loses a work denial cannot publish a successful knot edit,
/// including when the active budget bypasses retained entries.
#[test]
fn keyed_cache_rejects_success_after_denied_work() {
    let cache = BoundedPolicyResultCache::new();
    let denied = with_budget(WorkBudget::ZERO, || {
        let result = resolve_bounded_cached_result(
            &cache,
            0,
            1,
            &CurveContext::STRICT,
            CurveOperation2::Classification,
            CurveFamily2::Nurbs,
            |_, _| {
                consume(WorkKind::RootRefinement, 1).unwrap_err();
                Ok(5)
            },
        );
        assert!(
            matches!(result, Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::BudgetExhausted)
        );
    });
    assert!(denied.result.is_err());
    assert_eq!(
        resolve_bounded_cached_result(
            &cache,
            0,
            1,
            &CurveContext::STRICT,
            CurveOperation2::Classification,
            CurveFamily2::Nurbs,
            |_, _| Ok(7)
        ),
        Ok(7)
    );
}

/// When a provisional caller fills a cold cache, principal queries inside the
/// strict attempt must see strict policy before any permitted fallback runs.
#[test]
fn keyed_cache_keeps_terminal_results_out_of_the_strict_slot() {
    let cache = BoundedPolicyResultCache::new();
    let zero = crate::test_support::terminally_unresolved_zero();
    let query = || {
        resolve_bounded_cached_result(
            &cache,
            0,
            1,
            &principal_context(),
            CurveOperation2::Classification,
            CurveFamily2::Nurbs,
            |_, _| {
                crate::classify::real_sign(&zero, &principal_context()).ok_or_else(|| {
                    ExactCurveError::blocked_unattributed(
                        crate::CurveOperation2::Classification,
                        UncertaintyReason::RealSign,
                    )
                })
            },
        )
    };
    let qualified = provisional(query);
    assert_eq!(
        qualified.certainty(),
        CurveCertainty::Approximate512Consumed
    );
    assert_eq!(
        qualified.into_unverified().unwrap(),
        hyperreal::RealSign::Zero
    );
    assert!(
        matches!(query(),Err(ExactCurveError::Blocked(b)) if b.reason()==UncertaintyReason::RealSign)
    );
    assert_eq!(
        provisional(query).certainty(),
        CurveCertainty::Approximate512Consumed
    );
}

/// Refusing the box for an invalid input or a provisional outcome
/// leaves the key available for retry and preserves the strict blocker.
#[test]
fn keyed_cache_storage_failures() {
    let cache = BoundedPolicyResultCache::new();
    let operation = CurveOperation2::KnotInsertion;
    let family = CurveFamily2::Nurbs;
    let failure =
        ExactCurveError::blocked(operation, family, UncertaintyReason::StorageUnavailable);
    let invalid =
        ExactCurveError::invalid(operation, family, crate::CurveError::InvalidCurveParameter);
    let blocker = ExactCurveError::blocked(operation, family, UncertaintyReason::RealSign);
    let query = |key, policy: &CurveContext| {
        resolve_bounded_cached_result(&cache, key, 2, policy, operation, family, |key, attempt| {
            if *key == 0 {
                Err(invalid.clone())
            } else if attempt.permits_approximate_512() {
                attempt.observe_approximate_512();
                Ok(42_u8)
            } else {
                Err(blocker.clone())
            }
        })
    };
    let strict = &CurveContext::STRICT;
    let fallback = || query(1, &CurveContext::APPROXIMATE_512);
    assert_eq!(
        crate::storage::refuse_box_for::<ExactCurveError, _>(|| query(0, strict)),
        Err(failure.clone())
    );
    assert!(cache.get().unwrap().lock().unwrap().is_empty());
    assert_eq!(query(0, strict), Err(invalid.clone()));
    assert_eq!(query(1, strict), Err(blocker.clone()));
    let attempt =
        provisional(|| crate::storage::refuse_box_for::<ApproximateResult<u8>, _>(fallback));
    assert_eq!(attempt.certainty(), CurveCertainty::Approximate512Consumed);
    assert_eq!(attempt.into_unverified(), Err(failure));
    assert_eq!(query(1, strict), Err(blocker.clone()));
    for _ in 0..2 {
        let retry = provisional(fallback);
        assert_eq!(retry.certainty(), CurveCertainty::Approximate512Consumed);
        assert_eq!(retry.into_unverified(), Ok(42));
        assert_eq!(query(1, strict), Err(blocker.clone()));
    }
}
