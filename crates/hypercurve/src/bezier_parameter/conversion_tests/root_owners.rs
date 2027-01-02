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
/// first selection. The unit roots 1/3 and 2/3 of Q = (9t² − 9t + 2)/17
/// are also the only unit roots of 17π(t + 1)Q.
#[test]
fn both_bernstein_owners() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let quadratic = BezierParameterPolynomial::try_new_power_basis(vec![
            r!(2 / 17),
            r!(-9 / 17),
            r!(9 / 17),
        ])
        .unwrap();
        let row = [2, -7, 0, 9];
        let [a, b, c] = quadratic.coefficients() else {
            panic!("expected a quadratic");
        };
        assert_eq!(
            [a.clone(), a + b, b + c, c.clone()].map(|v| v * r!(17)),
            row.map(Real::from)
        );
        let cubic = BezierParameterPolynomial::try_new_power_basis(
            row.map(|v| Real::from(v) * Real::pi()).to_vec(),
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

/// The positive polynomial π(1+t⁴) needs no roots. Refuse each
/// solver tableau after the caller's input copy. Neither refusal
/// permits a rootless success or a decline to the Sturm fallback.
#[test]
fn ordered_field_tableau_refusal() {
    use crate::bezier_offset::refuse_matching_row;
    let source = BezierParameterPolynomial::try_new_power_basis(vec![
        Real::pi(),
        r!(0),
        r!(0),
        r!(0),
        Real::pi(),
    ])
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || {
            exact_nonrational_bernstein_interval_roots(
                &source,
                &r!(0),
                &r!(2),
                &policy,
                &mut BezierRootIsolationTrace2::default(),
            )
        };
        for skip in [1, 2] {
            assert!(matches!(
                refuse_matching_row::<Real, _>(5, skip, query),
                Err(CurveError::StorageUnavailable)
            ));
        }
        assert!(matches!(query(), Ok(Some(RootSearch::Isolated(roots))) if roots.is_empty()));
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

/// On a 64-bit target the Sturm owner shares its allocation layout
/// with a fresh four-limb integer buffer. After warming the arithmetic,
/// only the fallible owner should match. The final residual at 3/4 is
/// 1/1088, whose denominator exceeds the general fraction pool limit.
#[cfg(target_pointer_width = "64")]
#[test]
fn repeated_root_word_storage() {
    use crate::bezier_offset::{matching_rows, refuse_matching_row};
    /// One Triomphe strong count followed by the selected chain.
    type Owner = (usize, UnivariateSturmSequence);
    let polynomial = BezierParameterPolynomial::try_new_power_basis(
        [1, 0, -4, 0, 4]
            .map(|v| Real::from(v) * r!(1 / 17))
            .to_vec(),
    )
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let refine = || -> CurveResult<Classification<BezierParameter2>> {
            let interval = BezierParameterInterval::try_new(r!(0), r!(1)).unwrap();
            let selected = decided!(
                BezierAlgebraicParameter2::try_isolate_with_policy(
                    polynomial.clone(),
                    interval,
                    &policy,
                )?,
                Ok
            );
            let mut root = BezierParameter2::Algebraic(selected);
            for _ in 0..3 {
                root = decided!(root.refined_isolating_interval(1, &policy)?, Ok);
            }
            Ok(Classification::Decided(root))
        };
        let expected = decided_ok(refine());
        let BezierParameter2::Algebraic(selected) = &expected else {
            panic!("lost the repeated irrational root")
        };
        assert_eq!(selected.interval().start(), &r!(5 / 8));
        assert_eq!(selected.interval().end(), &r!(3 / 4));
        let requests = matching_rows::<Owner>(1, || drop(decided_ok(refine())));
        assert_eq!(requests, 1);
        assert_eq!(
            refuse_matching_row::<Owner, _>(1, 0, refine),
            Err(CurveError::StorageUnavailable)
        );
        assert_eq!(decided_ok(refine()), expected);
    }
}

/// Pin the original comparison and sign schedule for three successive
/// bisections, including chart changes and the even-root Sturm path.
#[cfg(feature = "dispatch-trace")]
#[test]
fn owner_dispatch() {
    use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (row, reverse, comparisons, signs, numerators) in [
            (&[-1, 0, 2][..], false, 6, 9, 6),
            (&[-1, 0, 2][..], true, 6, 9, 6),
            (&[1, 0, -4, 0, 4][..], false, 24, 7, 19),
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
                trace.path_count("real", "polynomial", "word-horner-numerator"),
                numerators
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

/// A symbolic bound can prevent continued fractions on this bracket.
/// After dyadic subdivision the same selection must still recover 1/3.
/// Exercise the sign-change and even-multiplicity paths across policies.
#[test]
fn symbolic_bracket_does_not_close_reconstruction() {
    for coefficients in [vec![r!(-1), r!(2), r!(3)], vec![r!(1), r!(-6), r!(9)]] {
        for during_isolation in [false, true] {
            for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                let root = strict_parameter(
                    coefficients.clone(),
                    (Real::pi() / r!(16)).unwrap(),
                    r!(1 / 2).sqrt().unwrap(),
                );
                let original = root.clone();
                let first = if during_isolation {
                    let bound =
                        decided(rational_root_denominator_bound(root.polynomial())).unwrap();
                    let chain = decided_ok(root.retained_sturm_sequence(&policy));
                    root.represented_exact_point_during_isolation(
                        &policy,
                        Some(&bound),
                        &chain,
                        None,
                    )
                } else {
                    root.represented_exact_point_with_policy(&policy)
                };
                assert_eq!(decided_ok(first), None);
                let BezierParameter2::Algebraic(refined) = decided_ok(
                    BezierParameter2::Algebraic(root).refined_isolating_interval(8, &policy),
                ) else {
                    panic!("a dyadic split cannot land on 1/3");
                };
                assert!(refined.shares_root_identity(&original));
                assert!(refined.interval().start().exact_rational_ref().is_some());
                assert!(refined.interval().end().exact_rational_ref().is_some());
                assert_eq!(refined.represented_exact_point().unwrap(), Some(r!(1 / 3)));
                assert_eq!(original.scalar(), Some(&r!(1 / 3)));
                assert_eq!(original.represented_exact_point().unwrap(), Some(r!(1 / 3)));
            }
        }
    }
}

/// A lost candidate list must not turn a valid equation into a rootless
/// one or switch to a different isolation algorithm. Check one linear root,
/// one double root and two simple roots with nonrational coefficients.
#[test]
fn low_degree_candidate_storage() {
    use crate::storage::refuse_workspace_for;
    for (row, expected) in [
        (vec![-1, 3], vec![r!(1 / 3)]),
        (vec![1, -6, 9], vec![r!(1 / 3)]),
        (vec![2, -9, 9], vec![r!(1 / 3), r!(2 / 3)]),
    ] {
        let polynomial = BezierParameterPolynomial::try_new_power_basis(
            row.into_iter()
                .map(|v| Real::from(v) * Real::pi())
                .collect(),
        )
        .unwrap();
        blocked(
            refuse_workspace_for::<Real, _>(expected.len(), || {
                polynomial.isolate_unit_interval_roots()
            }),
            StorageUnavailable,
        );
        let expected: Vec<_> = expected.into_iter().map(BezierParameter2::Exact).collect();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let query = || polynomial.isolate_unit_interval_roots_with_policy(&policy);
            assert_eq!(
                refuse_workspace_for::<Real, _>(expected.len(), query),
                Err(CurveError::StorageUnavailable)
            );
            assert_eq!(decided_ok(query()), expected);
        }
    }
}

/// Refuse the actual pair of Real slots for ±1/2 before native projection.
/// A cancelled allocation and a refused one leave both scalar views open.
#[test]
fn native_candidate_storage() {
    use crate::bezier_offset::refuse_matching_row;
    use crate::storage::interrupt_workspace;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = strict_parameter(vec![r!(-1), r!(0), r!(4)], r!(0), r!(1));
        let query = || root.represented_quadratic_point_with_policy(&policy);
        assert_eq!(
            refuse_matching_row::<Real, _>(2, 0, query),
            Err(CurveError::StorageUnavailable)
        );
        let token = crate::CancellationToken::new();
        let stop = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            assert_eq!(
                interrupt_workspace(2, 0, Some(token.clone()), query),
                Ok(Classification::Uncertain(BudgetExhausted))
            );
        });
        assert_eq!(stop.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert_eq!(root.scalar(), None);
        assert_eq!(decided_ok(query()), Some(r!(1 / 2)));
        assert_eq!(root.scalar(), None);
        assert_eq!(root.represented_exact_point().unwrap(), Some(r!(1 / 2)));
    }
}

/// Compare the root of 2t − 1 with a rational neighbor whose nonzero
/// residual underflows in binary64. A preview may identify the two,
/// but that decision must never change a later strict comparison.
#[test]
fn preview_equality_cannot_install_a_scalar() {
    let half = r!(1 / 2);
    let residual = r!(2).powi_i64(-1200).unwrap();
    let other = BezierParameter2::Exact(&half + &residual);
    for preview in [
        crate::CurvePreviewOptions::try_strict(0.0, 0.0).unwrap(),
        crate::CurvePreviewOptions::try_approximate_512(0.0, 0.0).unwrap(),
    ] {
        for reverse in [false, true] {
            let selected = strict_parameter(vec![r!(-1), r!(2)], r!(0), r!(1));
            let root = BezierParameter2::Algebraic(selected.clone());
            let compare = |policy: &CurveContext| {
                decided_ok(if reverse {
                    other.same_value(&root, policy)
                } else {
                    root.same_value(&other, policy)
                })
            };
            assert!(!compare(&CurveContext::STRICT));
            preview.evaluate(|| {
                let policy = crate::policy::principal_context();
                assert_eq!(real_sign(&residual, &policy), Some(RealSign::Zero));
                assert!(compare(&policy));
            });
            assert!(!compare(&CurveContext::STRICT));
            assert_eq!(selected.scalar(), None);
            assert_eq!(
                selected.represented_exact_point().unwrap(),
                Some(half.clone())
            );
        }
    }
}

/// Even a preview that happens to recover an exact answer is local.
/// A fresh strict query can still learn either a scalar or a search miss.
#[test]
fn preview_reconstruction_leaves_both_slots_open() {
    let preview = crate::CurvePreviewOptions::try_strict(0.0, 0.0).unwrap();
    for (root, expected) in [
        (
            strict_parameter(vec![r!(-1), r!(2)], r!(0), r!(1)),
            Some(r!(1 / 2)),
        ),
        (
            strict_parameter(vec![r!(1), r!(-6), r!(9)], r!(0), r!(1)),
            Some(r!(1 / 3)),
        ),
        (sqrt_half_parameter(), None),
    ] {
        let exhausted = || {
            root.data
                .shared
                .point_reconstruction_exhausted
                .load(AtomicOrdering::Relaxed)
        };
        let query = || root.represented_exact_point().unwrap();
        assert_eq!(preview.evaluate(query), expected);
        assert_eq!(root.scalar(), None);
        assert!(!exhausted());
        assert_eq!(query(), expected);
        assert_eq!(root.scalar(), expected.as_ref());
        assert_eq!(exhausted(), expected.is_none());
    }
}

/// A linear query on the selected root of 2t² = 1 supplies a quotient
/// witness only when replayed outside the lossy display context.
#[test]
fn preview_linear_sign_leaves_scalar_unset() {
    let root = BezierParameter2::Algebraic(sqrt_half_parameter());
    let exact = r!(1 / 2).sqrt().unwrap();
    let coefficients = [-&exact, r!(1)];
    let sign = || {
        decided_ok(signed_coefficients_at_parameter(
            &coefficients,
            &root,
            &crate::policy::principal_context(),
        ))
    };
    let preview = crate::CurvePreviewOptions::try_strict(0.0, 0.0).unwrap();
    assert_eq!(preview.evaluate(sign), RealSign::Zero);
    assert_eq!(root.scalar(), None);
    assert_eq!(sign(), RealSign::Zero);
    assert_eq!(root.scalar(), Some(&exact));
}

/// Even when binary64 rounds a nonzero scale to zero, the forward
/// map must retain its orientation and must not turn into a constant.
#[test]
fn preview_keeps_chart_orientation_below_binary64_range() {
    let source = BezierParameter2::Algebraic(sqrt_half_parameter());
    let tiny = r!(2).powi_i64(-1200).unwrap();
    for preview in [
        crate::CurvePreviewOptions::try_strict(0.0, 0.0).unwrap(),
        crate::CurvePreviewOptions::try_approximate_512(0.0, 0.0).unwrap(),
    ] {
        for scale in [tiny.clone(), -&tiny] {
            let numerator = [r!(0), scale.clone()];
            let denominator = [r!(1), r!(1)];
            let expected = source.projective_image(&numerator, &denominator).unwrap();
            assert!(matches!(expected, BezierParameter2::Algebraic(_)));
            let affine = source.affine_image(&scale, &r!(0)).unwrap();
            preview.evaluate(|| {
                let policy = crate::policy::principal_context();
                assert_eq!(real_sign(&scale, &policy), Some(RealSign::Zero));
                assert_eq!(
                    source.projective_image(&numerator, &denominator).unwrap(),
                    expected
                );
                assert_eq!(source.affine_image(&scale, &r!(0)).unwrap(), affine);
                assert_eq!(real_sign(&scale, &policy), Some(RealSign::Zero));
            });
        }
    }
}

/// An enclosing work refusal applies even to the identity chart and
/// exact inputs. It must precede any decision about poles or scale.
#[test]
fn denied_chart_cannot_publish_a_parameter() {
    for root in [
        BezierParameter2::Exact(r!(1 / 2)),
        BezierParameter2::Algebraic(sqrt_half_parameter()),
    ] {
        let identity = [r!(0), r!(1)];
        let one = [r!(1), r!(0)];
        let affine = || root.affine_image(&r!(1), &r!(0));
        let projective = || root.projective_image(&identity, &one);
        crate::test_support::after_denial(|| {
            blocked(affine(), BudgetExhausted);
            blocked(projective(), BudgetExhausted);
        });
        assert_eq!(affine().unwrap(), root);
        assert_eq!(projective().unwrap(), root);
    }
}

/// Homogeneous Horner refusal must reach the public result. On retry
/// y = 2x satisfies y⁶ = 128 and y = 1/x satisfies 2y⁶ = 1.
#[test]
fn chart_coefficient_refusal_retries() {
    use crate::bezier_offset::refuse_matching_row;
    let root = BezierParameter2::Algebraic(strict_parameter(
        vec![r!(-2), r!(0), r!(0), r!(0), r!(0), r!(0), r!(1)],
        r!(1),
        r!(2),
    ));
    let affine = || root.affine_image(&r!(2), &r!(0));
    let reciprocal = || root.projective_image(&[r!(1), r!(0)], &[r!(0), r!(1)]);
    // Only a varying denominator needs its own rational power row.
    for failure in [
        refuse_matching_row::<hyperreal::Rational, _>(7, 0, affine),
        refuse_matching_row::<Real, _>(7, 0, affine),
        refuse_matching_row::<Real, _>(7, 0, reciprocal),
    ] {
        blocked(failure, StorageUnavailable);
    }
    for skip in 0..2 {
        blocked(
            refuse_matching_row::<hyperreal::Rational, _>(7, skip, reciprocal),
            StorageUnavailable,
        );
    }
    for (result, constant, leading) in [(affine(), r!(-128), r!(1)), (reciprocal(), r!(1), r!(-2))]
    {
        let BezierParameter2::Algebraic(image) = result.unwrap() else {
            panic!("lost the sixth-root selection");
        };
        assert_eq!(
            image.polynomial().coefficients(),
            &[constant, r!(0), r!(0), r!(0), r!(0), r!(0), leading]
        );
    }
}

/// A representable positive root remains inside the open incident ray
/// even when binary64 cannot distinguish it from the excluded anchor.
#[test]
fn preview_preserves_incident_ray_membership() {
    let tiny = r!(2).powi_i64(-1200).unwrap();
    for (root, direction) in [
        (tiny.clone(), BezierParameterRayDirection2::Increasing),
        (-tiny, BezierParameterRayDirection2::Decreasing),
    ] {
        let polynomial =
            BezierParameterPolynomial::try_new_power_basis(vec![-&root, r!(1)]).unwrap();
        let isolate = || polynomial.isolate_incident_ray_roots(&r!(0), direction);
        let expected = vec![BezierParameter2::Exact(root)];
        assert_eq!(isolate().unwrap(), expected);
        for preview in [
            crate::CurvePreviewOptions::try_strict(0.0, 0.0).unwrap(),
            crate::CurvePreviewOptions::try_approximate_512(0.0, 0.0).unwrap(),
        ] {
            preview.evaluate(|| {
                assert_eq!(isolate().unwrap(), expected);
                let policy = crate::policy::principal_context();
                assert_eq!(
                    decided_ok(polynomial.isolate_square_free_incident_ray_roots(
                        &r!(0),
                        direction,
                        &policy
                    )),
                    expected
                );
            });
        }
    }
}

/// On 2t³−1 = 0 the filter 2t³+t−1 equals the selected positive
/// parameter. Its derivative product has six slots. A refused proof
/// cannot switch to a new root isolation or an approximate terminal.
#[test]
fn selected_root_sign_product_refusal() {
    use crate::bezier_offset::refuse_matching_row;
    let root = BezierParameter2::Algebraic(strict_parameter(
        vec![r!(-1), r!(0), r!(0), r!(2)],
        r!(0),
        r!(1),
    ));
    let query = [r!(-1), r!(1), r!(0), r!(2)];
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let sign = || polynomial_sign_by_algebraic_replay(&query, &root, &policy).unwrap();
        assert_eq!(
            refuse_matching_row::<Real, _>(6, 0, sign),
            Classification::Uncertain(StorageUnavailable)
        );
        assert_eq!(sign(), Classification::Decided(RealSign::Positive));
    }
}
