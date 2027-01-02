//! Source multiplicity when several equations name the same algebraic roots.

use super::*;
use crate::test_support::decided_ok;

/// Both selected roots of (2t² − 1)(8t² − 1) are simple.
/// Multiplication by 2t² − 1 repeats only the larger positive
/// root. A cached certificate for the selector remains valid there
/// when the caller switches back to the original selection.
#[test]
fn multiplicity_belongs_to_the_source_equation() {
    let selector = polynomial(&[1, 0, -10, 0, 16]);
    let source = polynomial(&[-1, 0, 12, 0, -36, 0, 32]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let mut roots = decided_ok(selector.isolate_unit_interval_roots_with_policy(&policy));
        assert!(matches!(
            &roots[..],
            [
                BezierParameter2::Algebraic(_),
                BezierParameter2::Algebraic(_)
            ]
        ));
        let simple = Classification::Decided(true);
        let repeated = Classification::Decided(false);
        for order in [[simple, repeated], [repeated, simple]] {
            assert_eq!(
                selector.simple_root_classifications(&roots, &policy),
                Ok(vec![simple; 2])
            );
            assert_eq!(
                source.simple_root_classifications(&roots, &policy),
                Ok(order.to_vec())
            );
            assert_eq!(
                selector.simple_root_classifications(&roots, &policy),
                Ok(vec![simple; 2])
            );
            roots.reverse();
        }
    }
}

/// The selected positive root of 2t² − 1 has even multiplicity
/// in its square. On [1/2, 1] the selector changes sign and
/// its derivative 4t is positive. Check the explicit simplicity
/// certificate as well as ordinary isolation and denied work.
#[test]
fn multiplicity_of_a_squared_selector() {
    let selector = polynomial(&[-1, 0, 2]);
    let source = polynomial(&[1, 0, -4, 0, 4]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let certified = BezierAlgebraicParameter2::from_certified_simple_singleton(
            selector.clone(),
            BezierParameterInterval::try_new(r!(1 / 2), r!(1)).unwrap(),
        )
        .unwrap();
        assert_eq!(certified.data.shared.simple_root.get(), Some(&true));
        for root in [
            BezierParameter2::Algebraic(certified),
            algebraic_parameter(&selector),
            decided_ok(selector.isolate_unit_interval_roots_with_policy(&policy)).remove(0),
        ] {
            let query = || source.simple_root_classifications(std::slice::from_ref(&root), &policy);
            crate::test_support::after_denial(|| {
                assert_eq!(
                    query(),
                    Ok(vec![Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    )])
                );
            });
            assert_eq!(query(), Ok(vec![Classification::Decided(false)]));
            assert!(!decided_ok(
                source.changes_sign_at_root_with_policy(&root, &policy)
            ));
        }
    }
}

/// The extra double root at 3/4 lies in the selector's bracket
/// [1/2, 1]. It must not change multiplicity at √(1/2). A second
/// selection from a different carrier violates the batch contract
/// even if both represented points lie on the source.
#[test]
fn multiplicity_excludes_a_nearby_double_root() {
    let selector = polynomial(&[-1, 0, 2]);
    let source = polynomial(&[-9, 24, 2, -48, 32]);
    let root = algebraic_parameter(&selector);
    let other = algebraic_parameter(&polynomial(&[-3, 4]));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        assert_eq!(
            source.simple_root_classifications(std::slice::from_ref(&root), &policy),
            Ok(vec![Classification::Decided(true)])
        );
        for mixed in [[root.clone(), other.clone()], [other.clone(), root.clone()]] {
            assert_eq!(
                source.simple_root_classifications(&mixed, &policy),
                Err(CurveError::InvalidBezierAlgebraicParameter)
            );
        }
    }
}

/// A refused result vector leaves no place for individual blockers.
/// A refused derivative or GCD row blocks both roots. The original
/// source and its retained chain must still answer the next query.
#[test]
fn multiplicity_storage_and_retry() {
    use crate::bezier_offset::refuse_matching_row;
    use crate::storage::refuse_workspace_for;
    use UncertaintyReason::StorageUnavailable;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (source, len, expected) in [
            (polynomial(&[0, -1, 1]), 2, [true, true]),
            (polynomial(&[-1, 0, 12, 0, -36, 0, 32]), 3, [true, false]),
        ] {
            let roots = decided_ok(source.isolate_unit_interval_roots_with_policy(&policy));
            let query = || source.simple_root_classifications(&roots, &policy);
            let successful = Ok(expected.map(Classification::Decided).to_vec());
            assert_eq!(query(), successful);
            assert_eq!(
                refuse_workspace_for::<Classification<bool>, _>(2, query),
                Err(CurveError::Blocked {
                    reason: StorageUnavailable
                })
            );
            assert_eq!(
                refuse_matching_row::<Real, _>(len, 0, query),
                Ok(vec![Classification::Uncertain(StorageUnavailable); 2])
            );
            assert_eq!(query(), successful);
        }
    }
}

/// A rejected source copy cannot be replaced by the selector's
/// simplicity certificate. Cancellation at that same reservation
/// blocks the entire batch and leaves a larger retry possible.
#[test]
fn multiplicity_divisibility_requires_live_storage() {
    use crate::storage::{interrupt_workspace, refuse_workspace_for};
    use hypersolve::work_budget::{WorkBudget, with_cancellable_budget};
    let selector = polynomial(&[1, 0, -10, 0, 16]);
    let source = polynomial(&[-1, 0, 12, 0, -36, 0, 32]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let roots = decided_ok(selector.isolate_unit_interval_roots_with_policy(&policy));
        let query = || source.simple_root_classifications(&roots, &policy);
        assert_eq!(
            refuse_workspace_for::<Real, _>(7, query),
            Ok(vec![
                Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                );
                2
            ])
        );
        let token = crate::CancellationToken::new();
        let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            assert_eq!(
                interrupt_workspace(7, 0, Some(token.clone()), query),
                Ok(vec![
                    Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    );
                    2
                ])
            );
        });
        assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert_eq!(
            query(),
            Ok(vec![
                Classification::Decided(true),
                Classification::Decided(false)
            ])
        );
    }
}

/// A shift P = tᵏQ preserves multiplicity away from zero. If Q
/// already vanishes there, its simple zero becomes repeated in P.
/// Neither case depends on having the other roots in the batch.
#[test]
fn multiplicity_shift_requires_a_nonzero_constant() {
    use crate::bezier_offset::matching_rows;
    let shifted = polynomial(&[0, 0, -1, 0, 2]);
    let root = algebraic_parameter(&polynomial(&[-1, 0, 2]));
    let zero = BezierParameter2::Algebraic(crate::test_support::strict_parameter(
        vec![r!(0), r!(1)],
        r!(-1),
        r!(1),
    ));
    let square = polynomial(&[0, 0, 1]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || shifted.simple_root_classifications(std::slice::from_ref(&root), &policy);
        let expected = Ok(vec![Classification::Decided(true)]);
        assert_eq!(query(), expected);
        assert_eq!(
            matching_rows::<Real>(5, || assert_eq!(query(), expected)),
            0
        );
        assert_eq!(
            square.simple_root_classifications(std::slice::from_ref(&zero), &policy),
            Ok(vec![Classification::Decided(false)])
        );
    }
}

/// Remove both ends and the repeated midpoint of the five-root
/// polynomial. A filtered query lacks the represented factors and
/// must reach the same decisions using the original derivative.
/// Refusal during a trial deflation must never start that fallback.
#[test]
fn multiplicity_replays_only_complete_deflation() {
    use crate::storage::refuse_workspace_for;
    let source = polynomial(&[0, -1, 13, -56, 108, -96, 32]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let roots = decided_ok(source.isolate_unit_interval_roots_with_policy(&policy));
        let query = || source.simple_root_classifications(&roots, &policy);
        let wanted = [true, true, false, true, true].map(Classification::Decided);
        for len in 3..=7 {
            assert_eq!(
                refuse_workspace_for::<Real, _>(len, query),
                Ok(vec![
                    Classification::Uncertain(
                        UncertaintyReason::StorageUnavailable
                    );
                    5
                ])
            );
        }
        assert_eq!(query(), Ok(wanted.to_vec()));
        let filtered = [roots[3].clone(), roots[1].clone()];
        assert_eq!(
            source.simple_root_classifications(&filtered, &policy),
            Ok(vec![Classification::Decided(true); 2])
        );
    }
}

/// A second occurrence of 1/2 has the same order even though a
/// trial pass already divided it out. A nonroot after that prefix
/// invalidates the entire query. Keep every original selection.
#[test]
fn multiplicity_rechecks_partial_deflation() {
    let source = polynomial(&[0, -1, 13, -56, 108, -96, 32]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let roots = decided_ok(source.isolate_unit_interval_roots_with_policy(&policy));
        let batch = [
            roots[2].clone(),
            roots[1].clone(),
            roots[2].clone(),
            roots[4].clone(),
        ];
        let query = || source.simple_root_classifications(&batch, &policy);
        let expected = Ok([false, true, false, true]
            .map(Classification::Decided)
            .to_vec());
        assert_eq!(query(), expected);
        let mut invalid = batch.clone();
        invalid[2] = BezierParameter2::Exact(r!(2 / 3));
        assert_eq!(
            source.simple_root_classifications(&invalid, &policy),
            Err(CurveError::InvalidBezierParameter)
        );
        assert_eq!(query(), expected);
    }
}

/// Count selected predicate paths independently of allocator traffic.
/// Five-root replay removes four linear factors. The shifted mixed
/// case still counts GCD roots in the two retained intervals.
#[cfg(feature = "dispatch-trace")]
#[test]
fn multiplicity_proof_dispatch() {
    use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (source, expected, signs, comparisons) in [
            (
                polynomial(&[0, -1, 13, -56, 108, -96, 32]),
                &[true, true, false, true, true][..],
                3,
                0,
            ),
            (
                polynomial(&[0, -1, 0, 12, 0, -36, 0, 32]),
                &[true, true, false][..],
                1,
                12,
            ),
        ] {
            let roots = decided_ok(source.isolate_unit_interval_roots_with_policy(&policy));
            reset();
            let result = with_recording(|| source.simple_root_classifications(&roots, &policy));
            let trace = take_trace();
            assert_eq!(
                result.unwrap(),
                expected
                    .iter()
                    .copied()
                    .map(Classification::Decided)
                    .collect::<Vec<_>>()
            );
            assert_eq!(
                trace.path_count(
                    "hyperlimit",
                    "resolve_real_sign_direct",
                    "structural-real-facts"
                ),
                signs
            );
            assert_eq!(
                trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                comparisons
            );
        }
    }
}

/// A valid parameter can fail a root test inside its chart. The root
/// of 2t² − 1 and the root of 4t − 3 share a bracket but differ in value.
/// Reject the wrong equation without claiming a bad isolator or range.
#[test]
fn multiplicity_diagnostics_respect_the_selected_equation() {
    let source = polynomial(&[-3, 4]);
    let other = polynomial(&[-1, 0, 2]);
    let selected = algebraic_parameter(&other);
    assert_eq!(other.changes_sign_at_root(&selected), Ok(true));
    for (parameter, expected, message) in [
        (
            BezierParameter2::Exact(r!(1 / 2)),
            CurveError::InvalidBezierParameter,
            "Bezier parameter violates the domain or root requirements",
        ),
        (
            selected,
            CurveError::InvalidBezierAlgebraicParameter,
            "Bezier root selection is invalid for this operation",
        ),
    ] {
        let error = source.changes_sign_at_root(&parameter).unwrap_err();
        let crate::ExactCurveError::Invalid { cause, .. } = error else {
            panic!("a proved nonroot must fail validation");
        };
        assert_eq!(cause, expected);
        assert_eq!(cause.to_string(), message);
    }
}
