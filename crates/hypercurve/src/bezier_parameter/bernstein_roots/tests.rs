//! Unit interval isolation regressions.

use super::*;
use crate::UncertaintyReason::{BudgetExhausted, StorageUnavailable};
use crate::storage::{interrupt_growth, refuse_workspace_for, with_refused_workspace};
use crate::test_support::{after_denial, decided_ok};
use hypersolve::work_budget::{WorkBudget, with_budget, with_cancellable_budget};

/// (3t − 1)(3t − 2) / 17 and π(t + 1)(3t − 1)(3t − 2) share
/// the two unit roots. Only the second needs coefficient enclosures.
fn thirds(symbolic: bool) -> BezierParameterPolynomial {
    let (row, scale): (&[i32], _) = if symbolic {
        (&[2, -7, 0, 9], Real::pi())
    } else {
        (&[2, -9, 9], r!(1 / 17))
    };
    BezierParameterPolynomial::try_new_power_basis(
        row.iter().map(|n| Real::from(*n) * &scale).collect(),
    )
    .unwrap()
}

/// Route the certified square-free quadratic to its specialized entry.
/// The cubic takes the same path as a general nonrational user input.
fn roots(
    source: &BezierParameterPolynomial,
    policy: &CurveContext,
) -> CurveResult<Classification<Vec<BezierParameter2>>> {
    if source.degree() == 2 {
        source.isolate_square_free_unit_interval_roots(policy)
    } else {
        source.isolate_unit_interval_roots_with_policy(policy)
    }
}

/// The first split separates the two roots. Two more move both
/// brackets away from the original endpoints. Each selector must
/// retain the unscaled polynomial, including any factor outside `[0, 1]`.
fn check_thirds(source: &BezierParameterPolynomial, roots: &[BezierParameter2]) {
    assert_eq!(roots.len(), 2);
    for (root, (lo, hi)) in roots
        .iter()
        .zip([(r!(1 / 4), r!(1 / 2)), (r!(1 / 2), r!(3 / 4))])
    {
        let BezierParameter2::Algebraic(selected) = root else {
            panic!("lost the selector")
        };
        assert_eq!(selected.polynomial(), source);
        assert_eq!(selected.interval().start(), &lo);
        assert_eq!(selected.interval().end(), &hi);
        assert_eq!(selected.root_count(), 1);
        assert_eq!(selected.data.shared.simple_root.get(), Some(&true));
    }
}

/// A denial in the right subtree must discard the already selected
/// left root. A retry gets both selectors without additional work.
#[test]
fn split_budget_and_retry() {
    for symbolic in [false, true] {
        let source = thirds(symbolic);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let query = || roots(&source, &policy);
            let refused = || assert_eq!(query(), Ok(Classification::Uncertain(BudgetExhausted)));
            after_denial(refused);
            for refinements in 0..3 {
                let denied = with_budget(
                    WorkBudget {
                        refinements,
                        promotions: 0,
                    },
                    refused,
                );
                assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
                assert_eq!(denied.usage.refinements, refinements);
            }
            let retry = with_budget(
                WorkBudget {
                    refinements: 3,
                    promotions: 0,
                },
                query,
            );
            assert_eq!(retry.usage.refinements, 3);
            check_thirds(&source, &decided_ok(retry.result.unwrap()));
        }
    }
}

/// Refuse each kind of row at the public construction boundary or the
/// square-free entry. Cancellation during result growth must also stop
/// publication and leave a clean retry on the same source.
#[test]
fn refuse_cells_and_selectors() {
    for symbolic in [false, true] {
        let source = thirds(symbolic);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let query = || roots(&source, &policy);
            let denied = Err(CurveError::UncertainFiniteCurveProjection {
                reason: StorageUnavailable,
            });
            if symbolic {
                assert_eq!(
                    refuse_workspace_for::<[HyperRational; 2], _>(4, query),
                    denied
                );
                assert_eq!(
                    refuse_workspace_for::<Cell<Vec<HyperRational>>, _>(1, query),
                    denied
                );
                assert_eq!(
                    interrupt_growth::<Cell<Vec<HyperRational>>, _>(0, None, query),
                    denied
                );
            } else {
                assert_eq!(refuse_workspace_for::<&HyperRational, _>(3, query), denied);
                assert_eq!(refuse_workspace_for::<Cell<Real>, _>(1, query), denied);
                assert_eq!(interrupt_growth::<Cell<Real>, _>(0, None, query), denied);
            }
            assert_eq!(
                interrupt_growth::<BezierParameter2, _>(0, None, query),
                denied
            );
            let token = crate::CancellationToken::new();
            let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                assert_eq!(
                    interrupt_growth::<BezierParameter2, _>(0, Some(token.clone()), query),
                    Err(CurveError::UncertainFiniteCurveProjection {
                        reason: BudgetExhausted
                    })
                );
            });
            assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
            check_thirds(&source, &decided_ok(query()));
        }
    }
    let source = thirds(true);
    let error = interrupt_growth::<BezierParameter2, _>(0, None, || {
        source.isolate_unit_interval_roots_with_trace()
    })
    .unwrap_err();
    assert!(matches!(error,crate::ExactCurveError::Blocked(b) if b.reason()==StorageUnavailable));
    check_thirds(
        &source,
        source
            .isolate_unit_interval_roots_with_trace()
            .unwrap()
            .roots(),
    );
}

/// Exercise the actual allocator on the first left control and on
/// every weight row, including the last copy at the shared midpoint.
#[test]
fn subdivision_storage_and_orientation() {
    use crate::bezier_offset::refuse_matching_row;
    let controls = || vec![r!(0), r!(4), r!(12)];
    let refused = CurveError::UncertainFiniteCurveProjection {
        reason: StorageUnavailable,
    };
    let scalar = controls();
    assert_eq!(
        refuse_matching_row::<Real, _>(3, 0, || subdivide_scalar_bernstein_half(scalar)),
        Err(refused.clone())
    );
    assert_eq!(
        subdivide_scalar_bernstein_half(controls()).unwrap(),
        (vec![r!(0), r!(2), r!(5)], vec![r!(5), r!(8), r!(12)])
    );
    assert_eq!(
        subdivide_scalar_bernstein_half(Vec::new()),
        Err(CurveError::InvalidBezierPolynomial)
    );
    for skip in 0..=3 {
        let rows = power_to_rational_bernstein_basis(2).unwrap();
        assert_eq!(
            with_refused_workspace(3, skip, || subdivide_rational_bernstein_half(rows)),
            Err(refused.clone())
        );
    }
    let rows = power_to_rational_bernstein_basis(2).unwrap();
    assert_eq!(
        refuse_matching_row::<HyperRational, _>(3, 0, || subdivide_rational_bernstein_half(rows)),
        Err(refused)
    );
    let (left, right) =
        subdivide_rational_bernstein_half(power_to_rational_bernstein_basis(2).unwrap()).unwrap();
    let values = |rows: RationalBernsteinBasis| {
        rows.iter()
            .map(|row| rational_bernstein_basis_value(&[r!(0), r!(8), r!(4)], row))
            .collect::<Vec<_>>()
    };
    assert_eq!(values(left), vec![r!(0), r!(2), r!(5)]);
    assert_eq!(values(right), vec![r!(5), r!(8), r!(12)]);
}

/// Distinguish the single integer scaling step from the cubic basis
/// averages. Pin the original predicate schedule under both policies.
#[cfg(feature = "dispatch-trace")]
#[test]
fn bernstein_dispatch() {
    use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
    for symbolic in [false, true] {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let source = thirds(symbolic);
            reset();
            let result = with_recording(|| roots(&source, &policy));
            let trace = take_trace();
            assert_eq!(
                trace.path_count("rational", "common-scale", "clear-denominator-slice"),
                if symbolic { 0 } else { 1 }
            );
            assert_eq!(
                trace.path_count("rational", "average_pair", "word-sized"),
                if symbolic { 49 } else { 9 }
            );
            assert_eq!(
                trace.path_count("rational", "average_pair", "equal"),
                if symbolic { 26 } else { 3 }
            );
            assert_eq!(
                trace.path_count("real", "average_pair", "same-symbolic-basis"),
                if symbolic { 3 } else { 12 }
            );
            assert_eq!(
                trace.path_count(
                    "hyperlimit",
                    "resolve_real_sign_direct",
                    "structural-real-facts"
                ),
                if symbolic { 0 } else { 12 }
            );
            check_thirds(&source, &decided_ok(result));
        }
    }
}
