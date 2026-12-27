//! Allocation, cancellation and retry at the owner boundaries of a
//! selected root. Exercise both native isolation and imported evidence.

use super::*;
use crate::UncertaintyReason::{BudgetExhausted, StorageUnavailable};
use crate::storage::interrupt_owner;
use crate::test_support::{decided, decided_ok, sqrt_half_parameter, strict_parameter};
use hypersolve::work_budget::{WorkBudget, with_cancellable_budget};

/// The public boundary must report the resource reason even when the
/// underlying operation was construction of a validated singleton.
fn blocked<T: std::fmt::Debug>(result: crate::ExactCurveResult<T>, reason: UncertaintyReason) {
    let crate::ExactCurveError::Blocked(blocker) = result.unwrap_err() else {
        panic!("valid input became invalid")
    };
    assert_eq!(blocker.reason(), reason);
}

/// Refuse actual allocations for the two owners of an original root.
/// Triomphe stores one atomic reference count before its payload.
/// Construct all scalar and coefficient inputs before arming the allocator.
#[test]
fn singleton_allocations() {
    use crate::bezier_offset::refuse_matching_row;
    let source = sqrt_half_parameter();
    let select = || {
        let polynomial = source.polynomial().clone();
        let interval = source.interval().clone();
        move || BezierAlgebraicParameter2::from_certified_singleton(polynomial, interval)
    };
    for refused in [
        refuse_matching_row::<(usize, BezierAlgebraicParameterSharedData), _>(1, 0, select()),
        refuse_matching_row::<(usize, BezierAlgebraicParameterData), _>(1, 0, select()),
    ] {
        assert_eq!(refused, Err(CurveError::StorageUnavailable));
    }
    assert_eq!(select()().unwrap(), source);
    let query = || {
        BezierAlgebraicParameter2::try_isolate(
            source.polynomial().clone(),
            source.interval().clone(),
        )
    };
    blocked(
        interrupt_owner::<BezierAlgebraicParameterSharedData, _>(0, None, query),
        StorageUnavailable,
    );
    blocked(
        interrupt_owner::<BezierAlgebraicParameterData, _>(0, None, query),
        StorageUnavailable,
    );
    assert_eq!(query().unwrap(), source);
}

/// A constant row has no simple selector. Losing the owner after a
/// valid local proof must remain distinguishable from that decline.
#[test]
fn simple_basis_owner() {
    let source = sqrt_half_parameter();
    let make = |row| {
        BezierAlgebraicParameter2::from_certified_simple_power_basis(row, source.interval().clone())
    };
    assert_eq!(make(vec![r!(1), r!(0)]), Ok(None));
    let select = || make(vec![r!(-1), r!(0), r!(2), r!(0)]);
    assert_eq!(
        interrupt_owner::<BezierAlgebraicParameterSharedData, _>(0, None, select),
        Err(CurveError::StorageUnavailable)
    );
    let root = select().unwrap().unwrap();
    assert_eq!(root, source);
    assert_eq!(root.data.shared.simple_root.get(), Some(&true));
}

/// The second root cannot be dropped silently after a successful
/// first selection. The same third points are selected by the
/// square-free quadratic and by its product with π(t + 1).
#[test]
fn both_bernstein_owners() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let quadratic = BezierParameterPolynomial::try_new_power_basis(vec![
            r!(2 / 17),
            r!(-9 / 17),
            r!(9 / 17),
        ])
        .unwrap();
        let cubic = BezierParameterPolynomial::try_new_power_basis(
            [2, -7, 0, 9].map(|v| Real::from(v) * Real::pi()).to_vec(),
        )
        .unwrap();
        for source in [&quadratic, &cubic] {
            let query = || {
                if source.degree() == 2 {
                    source.isolate_square_free_unit_interval_roots(&policy)
                } else {
                    source.isolate_unit_interval_roots_with_policy(&policy)
                }
            };
            for skip in 0..2 {
                for attempt in [
                    interrupt_owner::<BezierAlgebraicParameterSharedData, _>(skip, None, query),
                    interrupt_owner::<BezierAlgebraicParameterData, _>(skip, None, query),
                ] {
                    assert_eq!(attempt, Err(CurveError::StorageUnavailable));
                }
            }
            let roots = decided_ok(query());
            assert_eq!(roots.len(), 2);
            for (root, value) in roots.iter().zip([r!(1 / 3), r!(2 / 3)]) {
                let BezierParameter2::Algebraic(selected) = root else {
                    panic!("lost source")
                };
                assert_eq!(selected.polynomial(), source);
                assert!(decided_ok(
                    root.same_value(&BezierParameter2::Exact(value), &policy)
                ));
            }
        }
    }
}

/// A refused partition chain stops isolation. A refused or cancelled
/// refinement chain cannot fill the cache, even though every Sturm
/// polynomial was computed successfully before requesting its owner.
#[test]
fn sturm_owners() {
    let polynomial =
        BezierParameterPolynomial::try_new_power_basis(vec![r!(1), r!(-8), r!(8)]).unwrap();
    let isolate = || polynomial.isolate_unit_interval_roots();
    blocked(
        interrupt_owner::<UnivariateSturmSequence, _>(0, None, isolate),
        StorageUnavailable,
    );
    assert_eq!(isolate().unwrap().len(), 2);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let selected = strict_parameter(vec![r!(1), r!(0), r!(-4), r!(0), r!(4)], r!(0), r!(1));
        let root = BezierParameter2::Algebraic(selected.clone());
        let query = || root.clone().refined_isolating_interval(3, &policy);
        assert_eq!(
            interrupt_owner::<UnivariateSturmSequence, _>(0, None, query),
            Err(CurveError::StorageUnavailable)
        );
        assert!(selected.data.shared.sturm_sequence.get().is_none());
        let token = crate::CancellationToken::new();
        let stop = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            assert_eq!(
                interrupt_owner::<UnivariateSturmSequence, _>(0, Some(token.clone()), query),
                Ok(Classification::Uncertain(BudgetExhausted))
            );
        });
        assert_eq!(stop.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert!(selected.data.shared.sturm_sequence.get().is_none());
        let BezierParameter2::Algebraic(refined) = decided_ok(query()) else {
            panic!("expected a double irrational root")
        };
        assert_eq!(refined.interval().start(), &r!(5 / 8));
        assert_eq!(refined.interval().end(), &r!(3 / 4));
        assert!(Arc::ptr_eq(
            selected.data.shared.sturm_sequence.get().unwrap(),
            refined.data.shared.sturm_sequence.get().unwrap()
        ));
        assert_eq!(decided_ok(query()), BezierParameter2::Algebraic(refined));
    }
}

/// Refusing the narrower bracket preserves the committed depth and
/// equation. Retrying to depth two selects sqrt(1/2) in (5/8, 3/4).
#[test]
fn refinement_commit() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let selected = sqrt_half_parameter();
        let root = BezierParameter2::Algebraic(selected.clone());
        let mut state = BezierParameterRefinement2::new(&root, &policy);
        let first = decided_ok(state.refine_to(1)).clone();
        assert_eq!(
            interrupt_owner::<BezierAlgebraicParameterData, _>(0, None, || state
                .refine_to(2)
                .map(|r| r.map(Clone::clone))),
            Err(CurveError::StorageUnavailable)
        );
        assert_eq!(state.completed_steps, 1);
        assert_eq!(decided_ok(state.refine_to(1)), &first);
        let BezierParameter2::Algebraic(next) = decided_ok(state.refine_to(2)) else {
            panic!("lost root")
        };
        assert_eq!(next.interval().start(), &r!(5 / 8));
        assert_eq!(next.interval().end(), &r!(3 / 4));
        assert!(std::ptr::eq(next.polynomial(), selected.polynomial()));
        assert_eq!(selected.interval().start(), &r!(1 / 2));
        assert_eq!(selected.interval().end(), &r!(1));
    }
}

/// A failed image must not lose its original source. Reversing the
/// chart twice recovers the value. Replaying an independent root
/// representation must also survive refusal and retry.
#[test]
fn chart_and_replay() {
    let selected = sqrt_half_parameter();
    let root = BezierParameter2::Algebraic(selected.clone());
    let image = || root.affine_image(&r!(-1), &r!(1));
    blocked(
        interrupt_owner::<BezierAlgebraicParameterProjectiveSource, _>(0, None, image),
        StorageUnavailable,
    );
    blocked(
        interrupt_owner::<BezierAlgebraicParameterSharedData, _>(0, None, image),
        StorageUnavailable,
    );
    blocked(
        interrupt_owner::<BezierAlgebraicParameterData, _>(0, None, image),
        StorageUnavailable,
    );
    let token = crate::CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        blocked(
            interrupt_owner::<BezierAlgebraicParameterData, _>(0, Some(token.clone()), image),
            BudgetExhausted,
        );
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    let mapped = image().unwrap();
    let BezierParameter2::Algebraic(value) = &mapped else {
        panic!("lost chart")
    };
    let (original, _, _) = value.source_chart().unwrap();
    assert!(Arc::ptr_eq(&original.data, &selected.data));
    assert!(selected.source_chart().is_none());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        assert!(decided_ok(
            mapped.unit_complement().unwrap().same_value(&root, &policy)
        ));
        let representation =
            decided(parameter_algebraic_representation(&root, None, &policy)).unwrap();
        let replay =
            || BezierParameter2::from_algebraic_root_representation(&representation, &policy);
        assert_eq!(
            interrupt_owner::<BezierAlgebraicParameterData, _>(0, None, replay),
            Err(CurveError::StorageUnavailable)
        );
        assert!(decided_ok(decided_ok(replay()).same_value(&root, &policy)));
    }
}

/// Pin the original comparison and sign schedule for three successive
/// bisections, including chart changes and the even-root Sturm path.
#[cfg(feature = "dispatch-trace")]
#[test]
fn owner_dispatch() {
    use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (row, reverse, comparisons, signs) in [
            (&[-1, 0, 2][..], false, 6, 9),
            (&[-1, 0, 2][..], true, 6, 9),
            (&[1, 0, -4, 0, 4][..], false, 24, 7),
        ] {
            let equation = BezierParameterPolynomial::try_new_power_basis(
                row.iter().map(|n| Real::from(*n) * r!(1 / 17)).collect(),
            )
            .unwrap();
            reset();
            let root = with_recording(|| {
                let interval = BezierParameterInterval::try_new(r!(0), r!(1)).unwrap();
                let selected = decided_ok(BezierAlgebraicParameter2::try_isolate_with_policy(
                    equation, interval, &policy,
                ));
                let mut root = BezierParameter2::Algebraic(selected);
                for _ in 0..3 {
                    if reverse {
                        root = root.unit_complement().unwrap();
                    }
                    root = decided_ok(root.refined_isolating_interval(1, &policy));
                }
                root
            });
            let trace = take_trace();
            assert_eq!(
                trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                comparisons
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
                trace.path_count("rational", "average_pair", "word-sized"),
                3
            );
            let BezierParameter2::Algebraic(selected) = root else {
                panic!("lost selection")
            };
            let (lo, hi) = if reverse {
                (r!(1 / 4), r!(3 / 8))
            } else {
                (r!(5 / 8), r!(3 / 4))
            };
            assert_eq!(selected.interval().start(), &lo);
            assert_eq!(selected.interval().end(), &hi);
        }
    }
}

/// For t³ + (a/32 + δ)t − 1 the shared angle-addition fixture δ
/// is zero but needs a terminal decision. The first interior control
/// on `[1/4, 1/2]` vanishes for a = 93. For a = 96 the zero occurs
/// on the initial net, and the final bracket has independent signs.
/// Both lists are qualified. Only the latter local proof can seed a
/// strict simplicity result or transport that proof through reversal.
#[test]
fn qualified_control_is_not_a_cached_proof() {
    for (a, expected) in [(93, None), (96, Some(true))] {
        let source = BezierParameterPolynomial::try_new_power_basis(vec![
            r!(-1),
            rational(a, 32) + crate::test_support::terminally_unresolved_zero(),
            r!(0),
            r!(1),
        ])
        .unwrap();
        let attempt = crate::provisional(|| source.isolate_unit_interval_roots().unwrap());
        assert_eq!(
            attempt.certainty(),
            crate::CurveCertainty::Approximate512Consumed
        );
        let roots = attempt.into_unverified();
        let [root @ BezierParameter2::Algebraic(selected)] = roots.as_slice() else {
            panic!("expected one interior root")
        };
        assert_eq!(selected.interval().start(), &r!(1 / 4));
        assert_eq!(selected.interval().end(), &r!(1 / 2));
        assert_eq!(selected.data.shared.simple_root.get().copied(), expected);
        let BezierParameter2::Algebraic(reversed) = root.unit_complement().unwrap() else {
            panic!("lost source chart")
        };
        assert_eq!(reversed.data.shared.simple_root.get().copied(), expected);
        let strict = source
            .simple_root_classifications(&roots, &CurveContext::STRICT)
            .unwrap();
        assert_eq!(strict, vec![Classification::Decided(true)]);
        assert_eq!(
            selected.data.shared.sturm_sequence.get().is_some(),
            expected.is_none()
        );
    }
}
