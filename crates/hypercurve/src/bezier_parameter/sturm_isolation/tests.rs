//! Partition ordering, work and storage regressions for the closed interval.

use super::*;
use crate::UncertaintyReason::{BudgetExhausted, StorageUnavailable};
use crate::storage::{interrupt_growth, refuse_workspace_for};
use crate::test_support::{decided_ok, terminally_unresolved_zero};
use hypersolve::work_budget::{WorkBudget, with_budget, with_cancellable_budget};

/// t(t − 1)(2t − 1)²(8t² − 8t + 1). Endpoint deflation leaves
/// a repeated midpoint. Removing it splits the two irrational roots.
fn five_roots() -> BezierParameterPolynomial {
    BezierParameterPolynomial::try_new_power_basis(
        [0, -1, 13, -56, 108, -96, 32].map(Real::from).to_vec(),
    )
    .unwrap()
}

/// The residual 4(8t² − 8t + 1) changes sign once in each listed
/// bracket. Its two selected roots must keep the same Sturm chain.
/// Replay parity against the original polynomial, including the
/// even visit at 1/2 that interrupted the first search.
fn check_five(source: &BezierParameterPolynomial, result: &BezierRootIsolationResult2) {
    let [zero, a, half, b, one] = result.roots() else {
        panic!("expected five distinct roots")
    };
    assert_eq!(zero, &BezierParameter2::Exact(r!(0)));
    assert_eq!(half, &BezierParameter2::Exact(r!(1 / 2)));
    assert_eq!(one, &BezierParameter2::Exact(r!(1)));
    let (BezierParameter2::Algebraic(left), BezierParameter2::Algebraic(right)) = (a, b) else {
        panic!("lost irrational selectors")
    };
    for (root, lo, hi) in [(left, r!(1 / 8), r!(1 / 4)), (right, r!(3 / 4), r!(7 / 8))] {
        assert_eq!(root.interval().start(), &lo);
        assert_eq!(root.interval().end(), &hi);
        assert_eq!(root.root_count(), 1);
        assert_eq!(root.polynomial().coefficients(), &[r!(4), r!(-32), r!(32)]);
    }
    assert!(Arc::ptr_eq(
        left.data.shared.sturm_sequence.get().unwrap(),
        right.data.shared.sturm_sequence.get().unwrap()
    ));
    for (root, expected) in result.roots().iter().zip([true, true, false, true, true]) {
        assert_eq!(source.changes_sign_at_root(root).unwrap(), expected);
    }
    assert_eq!(result.trace().sturm_sequence_builds(), 2);
    assert_eq!(result.trace().interval_root_counts(), 11);
    assert_eq!(result.trace().bisections(), 4);
    assert_eq!(result.trace().rational_reconstruction_refinements(), 0);
    assert_eq!(result.trace().maximum_depth(), 2);
}

/// The midpoint hit consumes one unit even though it creates no
/// children. The four remaining splits must all finish before any
/// of the five roots become visible.
#[test]
fn sturm_deflation_work_and_replay() {
    let source = five_roots();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || source.isolate_unit_interval_roots_with_trace_with_policy(&policy);
        for refinements in 0..5 {
            let denied = with_budget(
                WorkBudget {
                    refinements,
                    promotions: 0,
                },
                || {
                    assert_eq!(query(), Ok(Classification::Uncertain(BudgetExhausted)));
                },
            );
            assert_eq!(denied.usage.refinements, refinements);
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        }
        let complete = with_budget(
            WorkBudget {
                refinements: 5,
                promotions: 0,
            },
            query,
        );
        assert_eq!(complete.usage.refinements, 5);
        check_five(&source, &decided_ok(complete.result.unwrap()));
    }
}

/// The initial endpoint, separated irrational roots and combined
/// result each need a growth request. Interrupt each in turn, even
/// after a successful prefix, and retry with the same input.
#[test]
fn sturm_partition_storage_and_retry() {
    let source = five_roots();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || source.isolate_unit_interval_roots_with_trace_with_policy(&policy);
        for skip in 0..3 {
            assert_eq!(
                interrupt_growth::<BezierParameter2, _>(skip, None, query),
                Ok(Classification::Uncertain(StorageUnavailable))
            );
            let token = crate::CancellationToken::new();
            let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                assert_eq!(
                    interrupt_growth::<BezierParameter2, _>(skip, Some(token.clone()), query),
                    Ok(Classification::Uncertain(BudgetExhausted))
                );
            });
            assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
        }
        for denied in [
            refuse_workspace_for::<&Real, _>(4, query),
            refuse_workspace_for::<&Real, _>(5, query),
            refuse_workspace_for::<SturmCell, _>(1, query),
            refuse_workspace_for::<SturmCell, _>(2, query),
            refuse_workspace_for::<BezierParameter2, _>(5, query),
        ] {
            assert_eq!(denied, Ok(Classification::Uncertain(StorageUnavailable)));
        }
        check_five(&source, &decided_ok(query()));
    }
}

/// A split at 1/2 separates two live children of 8t² − 8t + 1.
/// The right child fits in the popped slot. Refusal to retain the
/// left one must drop both, as must losing a singleton certificate.
#[test]
fn sturm_child_and_polynomial_storage() {
    let source =
        BezierParameterPolynomial::try_new_power_basis(vec![r!(1), r!(-8), r!(8)]).unwrap();
    let query = || source.isolate_unit_interval_roots_with_trace();
    let error = interrupt_growth::<SturmCell, _>(0, None, query).unwrap_err();
    assert!(matches!(error,crate::ExactCurveError::Blocked(b) if b.reason()==StorageUnavailable));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let search = || {
            search_interval_roots(
                &source,
                &[],
                &r!(0),
                &r!(1),
                &policy,
                &mut BezierRootIsolationTrace2::default(),
            )
        };
        assert!(matches!(
            refuse_workspace_for::<Real, _>(3, search),
            Ok(Classification::Uncertain(StorageUnavailable))
        ));
        let RootSearch::Isolated(roots) = decided_ok(search()) else {
            panic!("expected two irrational roots")
        };
        assert_eq!(roots.len(), 2);
        assert_eq!(roots, query().unwrap().into_roots());
    }
}

/// An undecided comparison must not discard a removed root as
/// exterior. The terminal equality under the approximate policy
/// must be observable. A strict retry still needs a proof.
#[test]
fn sturm_refuses_unordered_boundary() {
    let polynomial =
        BezierParameterPolynomial::try_new_power_basis(vec![r!(-1), r!(0), r!(2)]).unwrap();
    let removed = [BezierParameter2::Exact(terminally_unresolved_zero())];
    let search = |policy: &CurveContext| {
        search_interval_roots(
            &polynomial,
            &removed,
            &r!(0),
            &r!(1),
            policy,
            &mut BezierRootIsolationTrace2::default(),
        )
    };
    for _ in 0..2 {
        assert!(matches!(
            search(&CurveContext::STRICT),
            Ok(Classification::Uncertain(UncertaintyReason::Ordering))
        ));
        let outcome = crate::evaluate_under(crate::PredicatePolicy::APPROXIMATE_512, || {
            search(&CurveContext::APPROXIMATE_512)
        });
        assert_eq!(
            outcome.certainty(),
            crate::CurveCertainty::Approximate512Consumed
        );
        assert!(
            matches!(decided_ok(outcome.into_unverified()),RootSearch::Isolated(roots) if roots.len()==1)
        );
    }
}

/// Check the predicate schedule separately from the work receipt.
/// One successful query includes two searches and one midpoint hit.
#[cfg(feature = "dispatch-trace")]
#[test]
fn sturm_partition_dispatch() {
    use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
    let source = five_roots();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        reset();
        let result =
            with_recording(|| source.isolate_unit_interval_roots_with_trace_with_policy(&policy));
        let trace = take_trace();
        assert_eq!(
            trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
            39
        );
        assert_eq!(
            trace.path_count(
                "hyperlimit",
                "resolve_real_sign_direct",
                "structural-real-facts"
            ),
            3
        );
        assert_eq!(
            trace.path_count("rational", "average_pair", "word-sized"),
            5
        );
        check_five(&source, &decided_ok(result));
    }
}

/// The positive square root of 1/2 and 3/4 share a bracket.
/// The linear polynomial vanishes only at the latter. Its crossing
/// cannot certify a crossing at the selected irrational root.
#[test]
fn shared_bracket_does_not_prove_incidence() {
    let selected = BezierParameter2::Algebraic(crate::test_support::sqrt_half_parameter());
    let other = BezierParameterPolynomial::try_new_power_basis(vec![r!(-3), r!(4)]).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        assert_eq!(
            other.changes_sign_at_root_with_policy(&selected, &policy),
            Err(CurveError::InvalidBezierAlgebraicParameter)
        );
        assert_eq!(
            other.sign_after_crossing_root(&selected, &policy),
            Err(CurveError::InvalidBezierAlgebraicParameter)
        );
    }
}

/// The selected positive root of 2t² − 1 is a double root of
/// its square. A failed incidence proof must not become tangency.
/// The negated polynomial has a negative outgoing sign there.
/// Multiplying the selector by t + 1 preserves the selected root
/// but prevents exact division of the square by its new carrier.
#[test]
fn crossing_incidence_storage_and_retry() {
    let root = BezierParameter2::Algebraic(crate::test_support::sqrt_half_parameter());
    let extended = BezierParameter2::Algebraic(crate::test_support::strict_parameter(
        vec![r!(-1), r!(-1), r!(2), r!(2)],
        r!(1 / 2),
        r!(1),
    ));
    let square =
        BezierParameterPolynomial::try_new_power_basis(vec![r!(1), r!(0), r!(-4), r!(0), r!(4)])
            .unwrap();
    let opposite =
        BezierParameterPolynomial::try_new_power_basis(vec![r!(1), r!(0), r!(-2)]).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let parity = || square.changes_sign_at_root_with_policy(&root, &policy);
        let direction = || square.sign_after_crossing_root(&root, &policy);
        assert_eq!(
            refuse_workspace_for::<Real, _>(5, parity),
            Ok(Classification::Uncertain(StorageUnavailable))
        );
        assert_eq!(
            refuse_workspace_for::<Real, _>(5, direction),
            Ok(Classification::Uncertain(StorageUnavailable))
        );
        let shared_parity = || square.changes_sign_at_root_with_policy(&extended, &policy);
        let shared_direction = || square.sign_after_crossing_root(&extended, &policy);
        assert_eq!(
            refuse_workspace_for::<BigInt, _>(5, shared_parity),
            Err(CurveError::StorageUnavailable)
        );
        assert_eq!(
            refuse_workspace_for::<BigInt, _>(5, shared_direction),
            Err(CurveError::StorageUnavailable)
        );
        assert!(!decided_ok(shared_parity()));
        assert_eq!(decided_ok(shared_direction()), None);
        crate::test_support::after_denial(|| {
            assert_eq!(parity(), Ok(Classification::Uncertain(BudgetExhausted)));
            assert_eq!(direction(), Ok(Classification::Uncertain(BudgetExhausted)));
        });
        assert!(!decided_ok(parity()));
        assert_eq!(decided_ok(direction()), None);
        assert!(decided_ok(
            opposite.changes_sign_at_root_with_policy(&root, &policy)
        ));
        assert_eq!(
            decided_ok(opposite.sign_after_crossing_root(&root, &policy)),
            Some(RealSign::Negative)
        );
    }
}

/// t(t + z) has a known factor t. If z is undecided at zero,
/// the next division and hence the parity must remain undecided.
#[test]
fn repeated_deflation_requires_a_decided_residual() {
    let source = BezierParameterPolynomial::try_new_power_basis(vec![
        r!(0),
        terminally_unresolved_zero(),
        r!(1),
    ])
    .unwrap();
    let policy = CurveContext::STRICT;
    assert_eq!(
        source.changes_sign_at_root_with_policy(&BezierParameter2::Exact(r!(0)), &policy),
        Ok(Classification::Uncertain(UncertaintyReason::RealSign))
    );
    assert_eq!(
        source.isolate_unit_interval_roots_with_policy(&policy),
        Ok(Classification::Uncertain(UncertaintyReason::RealSign))
    );
}
