//! Exercise tensor queries, Sturm proofs, scalar basis conversion and selected polynomial arithmetic with unavailable storage.

/// Selected √2 and a deferring one-root authority with a hook at the fallback boundary.
#[path = "support/represented_roots.rs"]
mod support;

#[path = "../../hyperreal/tests/support/real_order.rs"]
mod fixture_order;
use fixture_order::real_order;

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use hyperreal::{Real, RealSign};
use hypersolve::PolynomialProofError;
use hypersolve::classification::{Classification, UncertaintyReason};
use hypersolve::root_isolation::{SturmError, prove_univariate_nonnegativity};
use hypersolve::{PredicatePolicy, UnivariateSturmPoint, UnivariateSturmSequence};
use hypersolve::{dense_polynomial_tuple_sign, dense_polynomial_tuple_sign_owned};
use support::{Context, ints, on_axis, sqrt2};

thread_local! {
    /// Record the last plain allocation on this thread. Tests use it
    /// to observe a private shared payload after building its inputs.
    static OBSERVED_NODE: Cell<Option<Layout>> = const { Cell::new(None) };
    /// Reject a matching row after a fixed number of identical layouts.
    /// Unrelated scalar allocations do not advance the counter.
    static ROW: Cell<Option<(Layout,usize)>> = const { Cell::new(None) };
    /// When armed, allow the specified allocation before matching
    /// subsequent rows. Earlier scalar buffers cannot consume the
    /// refusal. Keep the independent scratch observer active throughout.
    static AFTER: Cell<Option<Layout>> = const { Cell::new(None) };
    /// Observe a scratch layout before a separate refusal. A later
    /// scalar may reuse the same layout after the observed stage.
    static WATCH: Cell<Option<Layout>> = const { Cell::new(None) };
    /// Optionally request cancellation at the watched allocation. The
    /// caller keeps another token alive until the proof has returned.
    static CANCEL_ON_WATCH: Cell<Option<hypersolve::work_budget::CancellationToken>> = const { Cell::new(None) };
    /// Turn the next ordinal refusal into cancellation and allow the request.
    /// Another handle lives in the calling test throughout the allocation.
    static CANCEL_ON_ORDINAL: Cell<Option<hypersolve::work_budget::CancellationToken>> = const { Cell::new(None) };
    /// Smallest unavailable single allocation while evaluating a previously built polynomial.
    static SIZE_LIMIT: Cell<Option<usize>> = const { Cell::new(None) };
    /// Size and ordinal to refuse on this thread. Size zero matches any allocation at that ordinal.
    static REFUSAL: Cell<Option<(usize, usize)>> = const { Cell::new(None) };
}

/// Delegate to the system except for the selected reservation or active size limit.
struct TensorAllocator;

/// The injection is private to this integration test binary and thread.
#[global_allocator]
static ALLOCATOR: TensorAllocator = TensorAllocator;

// SAFETY: Successful requests and all deallocations use System with their original layout.
// The injected failure returns null before allocating, as permitted by GlobalAlloc.
unsafe impl GlobalAlloc for TensorAllocator {
    /// Apply this thread’s ordinal and size limits before delegating the original layout.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let _ = OBSERVED_NODE.try_with(|slot| {
            if slot.get().is_some() {
                slot.set(Some(layout));
            }
        });
        let _ = WATCH.try_with(|watch| {
            if watch.get() == Some(layout) {
                watch.set(None);
                let _ = CANCEL_ON_WATCH.try_with(|request| {
                    if let Some(token) = request.take() {
                        token.cancel();
                    }
                });
            }
        });
        let refuse = REFUSAL
            .try_with(|slot| match slot.get() {
                Some((size, 0)) => {
                    slot.set(None);
                    if let Some(token) = CANCEL_ON_ORDINAL.try_with(Cell::take).ok().flatten() {
                        token.cancel();
                        false
                    } else {
                        size == 0 || layout.size() == size
                    }
                }
                Some((size, remaining)) => {
                    slot.set(Some((size, remaining - 1)));
                    false
                }
                None => false,
            })
            .unwrap_or(false);
        if refuse
            || ROW
                .try_with(|slot| {
                    let Some((target, remaining)) = slot.get() else {
                        return false;
                    };
                    if let Some(start) = AFTER.get() {
                        if layout == start {
                            AFTER.set(None);
                        }
                        return false;
                    }
                    if target != layout {
                        return false;
                    }
                    slot.set(remaining.checked_sub(1).map(|n| (target, n)));
                    remaining == 0
                })
                .unwrap_or(false)
            || SIZE_LIMIT
                .try_with(|limit| limit.get().is_some_and(|n| layout.size() >= n))
                .unwrap_or(false)
        {
            std::ptr::null_mut()
        } else {
            unsafe { System.alloc(layout) }
        }
    }

    /// Return a successful system allocation to the same allocator.
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}

/// Select each sign of √2 without allocating a pair of candidate scalars.
/// The returned quadratic equation is the only three-entry row needed here.
#[test]
fn compact_quadratic_candidates_use_no_heap_row() {
    for (source, expected) in [
        (sqrt2(), support::sqrt(2)),
        (support::negative_sqrt2(), -support::sqrt(2)),
    ] {
        let layout = Layout::array::<Real>(2).unwrap();
        WATCH.set(Some(layout));
        let compact = hypersolve::compact_algebraic_root_low_degree_witness(&source);
        assert_eq!(WATCH.take(), Some(layout));
        let compact = compact.unwrap();
        assert_eq!(
            compact.polynomial_coefficients,
            source.polynomial_coefficients
        );
        support::assert_equal(compact.exact_point_witness().unwrap(), &expected);
    }
}

/// A linear tensor is already reduced modulo x² − 2. Transfer all four
/// coefficients without duplicating the power rows or changing their order.
#[test]
fn tuple_reduction_transfers_the_four_power_rows() {
    use hypersolve::radical_expression::TwoSquareRootExpression;
    let sources = [sqrt2()];
    let parts = [1, 2, 3, 4].map(|n| on_axis(1, 0, ints(&[n, -n])));
    let addresses = parts.each_ref().map(|p| p.coefficients().as_ptr());
    let [rational, first, second, product] = parts;
    let expression = TwoSquareRootExpression {
        rational,
        first,
        second,
        product,
    };
    let layout = Layout::array::<Real>(2).unwrap();
    WATCH.set(Some(layout));
    let reduced = expression.reduced_at_source_tuple(&sources);
    assert_eq!(WATCH.take(), Some(layout));
    let reduced = reduced.unwrap();
    for ((part, address), n) in [
        reduced.rational,
        reduced.first,
        reduced.second,
        reduced.product,
    ]
    .into_iter()
    .zip(addresses)
    .zip(1..=4)
    {
        assert_eq!(part.coefficients().as_ptr(), address);
        assert_eq!(part.dimensions(), &[2]);
        assert_eq!(part.coefficients(), ints(&[n, -n]));
    }
}

/// The optional witness owns one defining row. Refusal must leave the
/// isolated source usable for a fresh strict validation.
#[test]
fn compact_output_row_is_retryable() {
    let source = sqrt2();
    let compact = || hypersolve::compact_algebraic_root_low_degree_witness(&source);
    assert!(refuse_row::<Real, _>(3, compact).is_none());
    let retry = compact().unwrap();
    assert!(retry.is_valid());
    support::assert_equal(retry.exact_point_witness().unwrap(), &support::sqrt(2));
    assert_eq!(
        retry.polynomial_coefficients,
        source.polynomial_coefficients
    );
}

/// Keep the output t free in (1+x²)t. Refusing the replacement grid
/// must not authorize replay of the unreduced tensor. A source-free
/// identity must still observe cancellation.
#[test]
fn output_relation_refusal() {
    use hypersolve::work_budget::{CancellationToken, WorkBudget, with_cancellable_budget};
    use hypersolve::{DenseTensorPolynomial, tensor_support::dense_reduce_selected_root_relations};
    let sources = [sqrt2()];
    let p = DenseTensorPolynomial::try_new(vec![3, 2], ints(&[0, 1, 0, 0, 0, 1])).unwrap();
    let owned = p.clone();
    assert_eq!(
        refuse_row::<Real, _>(4, || dense_reduce_selected_root_relations(owned, &sources)),
        Err(UncertaintyReason::StorageUnavailable)
    );
    let t = on_axis(1, 0, ints(&[0, 1]));
    let token = CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        token.cancel();
        assert_eq!(
            dense_reduce_selected_root_relations(t.clone(), &[]),
            Err(UncertaintyReason::BudgetExhausted)
        );
    });
    assert!(stopped.result.is_err());
    assert_eq!(
        dense_reduce_selected_root_relations(t.clone(), &[]).unwrap(),
        t
    );
    let reduced = dense_reduce_selected_root_relations(p, &sources).unwrap();
    assert_eq!(reduced.dimensions(), &[2, 2]);
    assert_eq!(reduced.coefficients(), ints(&[0, 3, 0, 0]));
}

/// The 13-axis extent vector is the first buffer for both dense batches.
/// Refuse it separately from a coefficient bit limit, then recompute
/// 3(1 + 2t) and (1 + 2t)² on the same final axis.
#[test]
fn dense_radical_batch_extents() {
    use hypersolve::radical_expression::ExactPolynomialRing;
    use hypersolve::work_budget::{WorkKind, with_coefficient_bit_limit};
    let p = on_axis(13, 12, ints(&[1, 2]));
    let weight = Real::from(3);
    let weighted = || ExactPolynomialRing::linear_combination(&[(&p, &weight)]);
    let square = || ExactPolynomialRing::sum_products(&[(&p, &p, false)]);
    for result in [
        refuse_row::<usize, _>(13, weighted),
        refuse_row::<usize, _>(13, square),
    ] {
        assert_eq!(result, Err(UncertaintyReason::StorageUnavailable));
    }
    let denied = with_coefficient_bit_limit(2, || {
        assert_eq!(square(), Err(UncertaintyReason::BudgetExhausted));
    });
    assert_eq!(
        denied.result.unwrap_err().kind(),
        WorkKind::CoefficientGrowth
    );
    assert_eq!(weighted().unwrap(), on_axis(13, 12, ints(&[3, 6])));
    assert_eq!(square().unwrap(), on_axis(13, 12, ints(&[1, 4, 4])));
}

/// Lift the exact horizontal coordinate −2+4t¹² and verify all 25 stored
/// coefficients of its square. A rejected coordinate, padded row or
/// convolution must be distinguishable from an empty argument list.
#[test]
fn trivariate_lift_and_product_refusal() {
    use hypersolve::{
        TrivariatePolynomial as P,
        work_budget::{CancellationToken, WorkBudget, with_cancellable_budget},
    };
    let mut x = vec![Real::zero(); 13];
    x[0] = Real::from(-2);
    x[12] = Real::from(4);
    let lift = || P::from_axis_polynomial(&x, 2);
    let denied = Err(UncertaintyReason::StorageUnavailable);
    assert_eq!(refuse_row::<Real, _>(13, lift), denied);
    let p = lift().unwrap();
    assert_eq!(p.coefficients[0][0], x);
    let row = hypersolve::BivariatePolynomial::new(vec![x.clone()]);
    let embed = || hypersolve::trivariate_arithmetic::trivariate_from_bivariate_axes(&row, [0, 2]);
    assert_eq!(refuse_row::<Real, _>(13, embed), denied);
    assert_eq!(embed().unwrap(), p);
    let unit = hypersolve::BivariatePolynomial::new(vec![vec![Real::one()]]);
    let cancel = || P::ab_ac_determinant(&unit, &row, &unit, &row);
    assert_eq!(refuse_row::<Real, _>(13, cancel), denied);
    assert_eq!(
        cancel().unwrap().coefficients,
        vec![vec![vec![Real::zero(); 13]]]
    );
    let ragged = vec![vec![], vec![x.clone()]];
    assert_eq!(
        refuse_row::<Real, _>(13, || P::from_coefficients(ragged)),
        denied
    );
    let padded = P::from_coefficients(vec![vec![], vec![x.clone()]]).unwrap();
    assert_eq!(padded.coefficients[0][0], vec![Real::zero(); 13]);
    assert_eq!(padded.coefficients[1][0], x);
    let square = || P::sum_products(&[(&p, &p, false)]);
    assert_eq!(refuse_row::<Real, _>(25, square), denied);
    let token = CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        token.cancel();
        for result in [
            lift(),
            square(),
            p.scale(&Real::one()),
            p.add(&p),
            P::linear_combination(&[(&p, &Real::one())]),
        ] {
            assert_eq!(result, Err(UncertaintyReason::BudgetExhausted));
        }
    });
    assert!(stopped.result.is_err());
    assert_eq!(lift().unwrap(), p);
    let mut expected = vec![Real::zero(); 25];
    expected[0] = Real::from(4);
    expected[12] = Real::from(-16);
    expected[24] = Real::from(16);
    assert_eq!(square().unwrap().coefficients, vec![vec![expected]]);
}

/// Refuse either coefficient list in a weighted sum before the dense
/// operations begin. The original radical components survive both attempts.
#[test]
fn radical_weight_rows_refusal() {
    use hypersolve::{DenseTensorPolynomial, radical_expression::SquareRootExpression};
    let p = SquareRootExpression {
        rational: on_axis(1, 0, ints(&[1, 2])),
        radical: on_axis(1, 0, ints(&[2, 3])),
    };
    let weight = Real::from(2);
    let run = || SquareRootExpression::linear_combination(&[(&p, &weight)]);
    for skip in 0..2 {
        assert_eq!(
            refuse_matching_row::<(&DenseTensorPolynomial, &Real), _>(1, skip, run).unwrap_err(),
            UncertaintyReason::StorageUnavailable
        );
    }
    let result = run().unwrap();
    assert_eq!(result.rational.coefficients(), ints(&[2, 4]));
    assert_eq!(result.radical.coefficients(), ints(&[4, 6]));
}

/// Reduce only the last component, x² + 1, modulo x² − 2. A refused
/// replacement row must propagate through the three unchanged terms.
#[test]
fn tuple_reduction_reports_the_failed_remainder() {
    use hypersolve::radical_expression::TwoSquareRootExpression;
    let sources = [sqrt2()];
    let terms = || TwoSquareRootExpression {
        rational: on_axis(1, 0, ints(&[1])),
        first: on_axis(1, 0, ints(&[2])),
        second: on_axis(1, 0, ints(&[3])),
        product: on_axis(1, 0, ints(&[1, 0, 1])),
    };
    let expression = terms();
    let result = refuse_row::<Real, _>(2, || expression.reduced_at_source_tuple(&sources));
    assert_eq!(result.unwrap_err(), UncertaintyReason::StorageUnavailable);
    use hypersolve::recursive_quadratic_field::{RecursiveQuadraticField, RecursiveQuadraticValue};
    let one = on_axis(1, 0, ints(&[1]));
    let field = support::decided(RecursiveQuadraticField::base(
        sources.to_vec(),
        one.clone(),
        one,
    ))
    .unwrap();
    let base = field.retained_base().clone();
    let expression = terms();
    let result = refuse_row::<Real, _>(2, || {
        RecursiveQuadraticValue::from_base(base.clone(), expression)
    });
    assert_eq!(result.unwrap_err(), UncertaintyReason::StorageUnavailable);
    RecursiveQuadraticValue::from_base(base, terms()).unwrap();
    let retry = terms().reduced_at_source_tuple(&sources).unwrap();
    assert_eq!(retry.rational.coefficients(), ints(&[1]));
    assert_eq!(retry.first.coefficients(), ints(&[2]));
    assert_eq!(retry.second.coefficients(), ints(&[3]));
    assert_eq!(retry.product.coefficients(), ints(&[3, 0]));
}

/// Embedding a single basis term needs three zero tensors. Refuse
/// each shape and coefficient buffer in turn, including the last zero.
#[test]
fn checked_radical_basis_storage() {
    use hypersolve::radical_expression::TwoSquareRootExpression as Pair;
    for embed in [
        Pair::from_rational,
        Pair::from_first_radical,
        Pair::from_second_radical,
    ] {
        let term = || on_axis(1, 0, ints(&[1, 2]));
        for skip in 0..3 {
            let value = term();
            assert_eq!(
                refuse_matching_row::<usize, _>(1, skip, || embed(value)).unwrap_err(),
                UncertaintyReason::StorageUnavailable
            );
            let value = term();
            assert_eq!(
                refuse_matching_row::<Real, _>(1, skip, || embed(value)).unwrap_err(),
                UncertaintyReason::StorageUnavailable
            );
        }
        let retry = embed(term()).unwrap();
        let parts = [retry.rational, retry.first, retry.second, retry.product];
        assert_eq!(
            parts
                .iter()
                .filter(|p| p.coefficients() == ints(&[1, 2]))
                .count(),
            1
        );
        assert_eq!(
            parts
                .iter()
                .filter(|p| p.coefficients() == ints(&[0]))
                .count(),
            3
        );
    }
}

/// One source interval suffices to enclose x at the positive root of
/// x² − 2. A refused enclosure is unavailable, and a fresh call must
/// still enclose the complete original isolator.
#[test]
fn source_interval_workspace_retries() {
    use hypersolve::{RealInterval, dense_polynomial_interval};
    let sources = [sqrt2()];
    let tensor = on_axis(1, 0, ints(&[0, 1]));
    let enclose = || dense_polynomial_interval(&tensor, &sources, Default::default());
    assert_eq!(
        refuse_row::<RealInterval, _>(1, enclose),
        Err(UncertaintyReason::StorageUnavailable)
    );
    let retry = enclose().unwrap();
    assert_eq!(retry.lower, sources[0].interval.lower);
    assert_eq!(retry.upper, sources[0].interval.upper);

    // A sign query must distinguish refusal from an inconclusive box.
    use hypersolve::recursive_quadratic_field::RecursiveQuadraticField;
    let one = on_axis(1, 0, ints(&[1]));
    let field = support::decided(RecursiveQuadraticField::base(
        sources.to_vec(),
        one.clone(),
        one,
    ))
    .unwrap();
    let value = field.constant(Real::one()).unwrap();
    let sign = || value.bounded_interval_sign(0..=16);
    assert_eq!(
        refuse_row::<RealInterval, _>(1, sign),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(sign(), Classification::Decided(Some(RealSign::Positive)));
}

/// Construct one scalar zero and copy its checked buffers to the other
/// two basis positions without repeating arithmetic or sign decisions.
#[cfg(feature = "dispatch-trace")]
#[test]
fn radical_basis_zero_dispatch() {
    use hyperreal::dispatch_trace;
    use hypersolve::radical_expression::TwoSquareRootExpression as Pair;
    for embed in [
        Pair::from_rational,
        Pair::from_first_radical,
        Pair::from_second_radical,
    ] {
        let p = on_axis(1, 0, ints(&[1, 2]));
        dispatch_trace::reset();
        dispatch_trace::with_recording(|| embed(p)).unwrap();
        assert_eq!(
            dispatch_trace::take_trace().path_count("real", "constructor", "zero"),
            1
        );
    }
}

/// Copy the original three-axis layout without rectangularizing ragged
/// planes or losing the trailing zero on the last row.
#[test]
fn checked_trivariate_copy_keeps_ragged_rows() {
    use hypersolve::{TrivariatePolynomial, radical_expression::ExactPolynomialRing};
    let polynomial = TrivariatePolynomial {
        coefficients: vec![vec![], vec![ints(&[1]), vec![], ints(&[2, 0])]],
    };
    let copy = || polynomial.checked_copy();
    assert!(refuse_row::<Vec<Vec<Real>>, _>(2, copy).is_none());
    assert!(refuse_row::<Vec<Real>, _>(3, copy).is_none());
    assert!(refuse_row::<Real, _>(1, copy).is_none());
    assert!(refuse_row::<Real, _>(2, copy).is_none());
    assert_eq!(copy().unwrap().coefficients, polynomial.coefficients);
}

/// The roots of 2x²−1 turn (1+2t)+(3+4t)x into the homogeneous
/// resultant 2(1+2t)²−(3+4t)². Refuse the scalar initializer,
/// the grid copy and a product before replaying the exact coefficients.
#[test]
fn linear_resultant_refusal() {
    use hypersolve::{BivariatePolynomial, exact_factor::bivariate_linear_root_resultant};
    let constant = BivariatePolynomial::new(vec![ints(&[1, 2])]);
    let slope = BivariatePolynomial::new(vec![ints(&[3, 4])]);
    let relation = ints(&[-1, 0, 2]);
    let run = || bivariate_linear_root_resultant(&constant, &slope, &relation);
    let refused = Err(PolynomialProofError::StorageUnavailable);
    assert_eq!(refuse_row::<Real, _>(1, run), refused);
    assert_eq!(refuse_row::<Vec<Real>, _>(1, run), refused);
    assert_eq!(refuse_row::<Real, _>(2, run), refused);
    assert_eq!(refuse_row::<Real, _>(3, run), refused);
    #[cfg(feature = "dispatch-trace")]
    assert_eq!(
        check_quotient_dispatch(run, 0, 12, 2).path_count("real", "mul", "exact-rational"),
        17
    );
    assert_eq!(
        run().unwrap().unwrap().coefficients,
        vec![ints(&[-7, -16, -8])]
    );
}

/// With P=1+t+⋯+t¹⁰ the two roots of 2x²−1 give the padded
/// resultant 4(P+1)²−2 for P+x+2x². Refuse the first copied
/// row and then the last product. Check every power after retry.
#[test]
fn quadratic_resultant_refusal() {
    use hypersolve::{BivariatePolynomial, exact_factor::bivariate_quadratic_constraint_resultant};
    let polynomial = BivariatePolynomial::new(vec![vec![Real::one(); 11], ints(&[1]), ints(&[2])]);
    let relation = ints(&[-1, 0, 2]);
    let run = || bivariate_quadratic_constraint_resultant(&polynomial, &relation);
    let refused = Err(PolynomialProofError::StorageUnavailable);
    assert_eq!(refuse_row::<Real, _>(11, run), refused);
    assert_eq!(refuse_final_row::<Real, _>(21, run), refused);
    #[cfg(feature = "dispatch-trace")]
    assert_eq!(
        check_quotient_dispatch(run, 0, 52, 0).path_count("real", "mul", "exact-rational"),
        158
    );
    assert_eq!(
        run().unwrap().unwrap(),
        ints(&[
            14, 16, 20, 24, 28, 32, 36, 40, 44, 48, 52, 40, 36, 32, 28, 24, 20, 16, 12, 8, 4
        ])
    );
}

/// Both direct resultant formulas must keep a work denial distinct
/// from an unsupported degree, even if the shape would otherwise fit.
#[test]
fn selected_resultant_work_refusal() {
    use hypersolve::{
        BivariatePolynomial,
        exact_factor::{bivariate_linear_root_resultant, bivariate_quadratic_constraint_resultant},
        work_budget::{WorkBudget, WorkKind, consume, with_budget},
    };
    let p = BivariatePolynomial::new(vec![ints(&[1, 2])]);
    let relation = ints(&[-1, 0, 2]);
    let stopped = with_budget(WorkBudget::ZERO, || {
        let receipt = consume(WorkKind::RootRefinement, 1).unwrap_err();
        assert_eq!(
            bivariate_linear_root_resultant(&p, &p, &relation),
            Err(PolynomialProofError::BudgetExceeded(receipt))
        );
        assert_eq!(
            bivariate_quadratic_constraint_resultant(&p, &relation),
            Err(PolynomialProofError::BudgetExceeded(receipt))
        );
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::RootRefinement);
}

/// At every root of x⁴ = 1, 1 + x⁶ reduces to 1 + x².
/// Deny the relation before the first division, then deny padding
/// in a ragged input. Neither may publish a partial remainder.
#[test]
fn trivariate_relation_refusal() {
    use hypersolve::{
        TrivariatePolynomial, trivariate_arithmetic::trivariate_reduce_axis_mod_defining,
    };
    let p = TrivariatePolynomial::from_axis_polynomial(&ints(&[1, 0, 0, 0, 0, 0, 1]), 0).unwrap();
    let relation = ints(&[-1, 0, 0, 0, 1]);
    let reduce = |p| trivariate_reduce_axis_mod_defining(p, 0, &relation);
    let input = p.clone();
    assert_eq!(
        refuse_row::<Real, _>(4, || reduce(input)),
        Err(UncertaintyReason::StorageUnavailable)
    );
    let mut ragged = p.clone();
    ragged.coefficients[0].push(vec![Real::one(); 11]);
    assert_eq!(
        refuse_row::<Real, _>(11, || reduce(ragged)),
        Err(UncertaintyReason::StorageUnavailable)
    );
    let unknown = [Real::one(), support::unknown_zero()];
    assert_eq!(
        trivariate_reduce_axis_mod_defining(p.clone(), 0, &unknown),
        Err(UncertaintyReason::RealSign)
    );
    let remainder = reduce(p).unwrap();
    assert_eq!(
        remainder.coefficients,
        vec![
            vec![ints(&[1])],
            vec![ints(&[0])],
            vec![ints(&[1])],
            vec![ints(&[0])]
        ]
    );
}

/// Refuse Pascal storage and both output grids in z¹². Check every
/// coefficient of (x+y)¹² and (xy)¹² on retry, including high zeros.
#[test]
fn trivariate_substitution_refusal() {
    use hypersolve::{
        TrivariatePolynomial,
        trivariate_arithmetic::{
            trivariate_substitute_product_axis, trivariate_substitute_sum_axis,
        },
    };
    let mut row = vec![Real::zero(); 13];
    row[12] = Real::one();
    let p = TrivariatePolynomial::from_axis_polynomial(&row, 2).unwrap();
    let sum = || trivariate_substitute_sum_axis(&p, 0, 1, 2);
    let product = || trivariate_substitute_product_axis(&p, 0, 1, 2);
    let refused = Err(PolynomialProofError::StorageUnavailable);
    assert_eq!(refuse_row::<Vec<Real>, _>(13, sum), refused);
    assert_eq!(refuse_row::<Real, _>(13, sum), refused);
    assert_eq!(refuse_final_row::<Real, _>(13, sum), refused);
    assert_eq!(refuse_row::<Vec<Real>, _>(13, product), refused);
    assert_eq!(refuse_final_row::<Real, _>(13, product), refused);
    let mut expected = vec![vec![Real::zero(); 13]; 13];
    expected[12][12] = Real::one();
    assert_eq!(product().unwrap().unwrap().coefficients, expected);
    expected[12][12] = Real::zero();
    for (i, c) in [1, 12, 66, 220, 495, 792, 924, 792, 495, 220, 66, 12, 1]
        .into_iter()
        .enumerate()
    {
        expected[i][12 - i] = Real::from(c);
    }
    assert_eq!(sum().unwrap().unwrap().coefficients, expected);
}

/// Each reduction must observe a stopped work scope before
/// substitution. The next scope may still reduce the same source.
#[test]
fn trivariate_reduction_cancellation() {
    use hypersolve::{
        TrivariatePolynomial,
        trivariate_arithmetic::{
            trivariate_reduce_axis_mod_defining, trivariate_substitute_product_axis,
            trivariate_substitute_sum_axis,
        },
        work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget},
    };
    let p = TrivariatePolynomial::from_axis_polynomial(&ints(&[1, 2]), 0).unwrap();
    let relation = ints(&[-3, 1]);
    let reduce = || trivariate_reduce_axis_mod_defining(p.clone(), 0, &relation);
    let token = CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        token.cancel();
        assert_eq!(reduce(), Err(UncertaintyReason::BudgetExhausted));
        for sub in [
            trivariate_substitute_sum_axis,
            trivariate_substitute_product_axis,
        ] {
            assert!(
                matches!(sub(&p,0,1,2),Err(PolynomialProofError::BudgetExceeded(receipt)) if receipt.kind()==WorkKind::Cancellation)
            );
        }
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert_eq!(reduce().unwrap().coefficients, vec![vec![ints(&[7])]]);
}

/// Pad the missing rows with zeros. Both the coefficient grid and
/// the final three extents can be refused before publishing the tensor.
#[test]
fn trivariate_tensor_reservation_retry() {
    let polynomial = hypersolve::TrivariatePolynomial {
        coefficients: vec![vec![], vec![ints(&[1]), vec![], ints(&[2, 0])]],
    };
    let dense = || polynomial.to_dense_polynomial();
    assert_eq!(
        refuse_row::<Real, _>(12, dense),
        Err(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(
        refuse_row::<usize, _>(3, dense),
        Err(UncertaintyReason::StorageUnavailable)
    );
    let missing = hypersolve::TrivariatePolynomial {
        coefficients: vec![vec![vec![]]],
    };
    assert_eq!(
        missing.to_dense_polynomial(),
        Err(UncertaintyReason::Unsupported)
    );
    // Cancelling on the shape row must also suppress the completed grid.
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let token = CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        WATCH.set(Some(Layout::array::<usize>(3).unwrap()));
        CANCEL_ON_WATCH.set(Some(token.clone()));
        let result = dense();
        assert!(WATCH.take().is_none());
        assert!(CANCEL_ON_WATCH.take().is_none());
        assert_eq!(result, Err(UncertaintyReason::BudgetExhausted));
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    let grid = dense().unwrap();
    assert_eq!(grid.dimensions(), &[2, 3, 2]);
    assert_eq!(
        grid.coefficients(),
        ints(&[0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 2, 0])
    );
}

/// A borrowed output polynomial still needs a checked copy of every
/// component even if no axis will be reduced.
#[test]
fn checked_output_reduction_keeps_original() {
    use hypersolve::radical_expression::TwoSquareRootExpression;
    let p = |n| on_axis(1, 0, ints(&[n, 2]));
    let expression = TwoSquareRootExpression {
        rational: p(1),
        first: p(2),
        second: p(3),
        product: p(4),
    };
    let reduce = || expression.reduced(&[]);
    for skip in 0..4 {
        assert_eq!(
            refuse_matching_row::<usize, _>(1, skip, reduce).unwrap_err(),
            UncertaintyReason::StorageUnavailable
        );
        assert_eq!(
            refuse_matching_row::<Real, _>(2, skip, reduce).unwrap_err(),
            UncertaintyReason::StorageUnavailable
        );
    }
    let result = reduce().unwrap();
    assert_eq!(result.rational, expression.rational);
    assert_eq!(result.first, expression.first);
    assert_eq!(result.second, expression.second);
    assert_eq!(result.product, expression.product);
}

/// Refuse each checked buffer of the borrowed tensor copy before reaching a root authority.
#[test]
fn borrowed_sign_reports_unavailable_storage_and_retries() {
    let sources = [sqrt2()];
    let tensor = on_axis(1, 0, ints(&[0, 1]));
    let coefficients = 2 * size_of::<Real>();
    let context = Context::strict();
    for (size, skip) in [(size_of::<usize>(), 0), (coefficients, 1)] {
        REFUSAL.set(Some((size, skip)));
        let sign = dense_polynomial_tuple_sign(&tensor, &sources, &context).unwrap();
        assert_eq!(
            sign,
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(context.authority_calls.get(), 0);
    }
    assert_eq!(
        dense_polynomial_tuple_sign(&tensor, &sources, &context).unwrap(),
        Classification::Decided(RealSign::Positive)
    );
}

/// Arm the allocator after the root authority defers and refuse each buffer
/// needed to lift the polynomial. A fresh query may still use the same root.
#[test]
fn output_axis_lift_reports_unavailable_storage_and_retries() {
    let sources = [sqrt2()];
    let tensor = on_axis(1, 0, ints(&[0, 1]));
    for hook in [
        (|| REFUSAL.set(Some((2 * size_of::<usize>(), 0)))) as fn(),
        || REFUSAL.set(Some((2 * size_of::<Real>(), 1))),
    ] {
        let mut context = Context::strict();
        context.on_authority_return = Some(hook);
        let sign = dense_polynomial_tuple_sign_owned(tensor.clone(), &sources, &context).unwrap();
        assert_eq!(
            sign,
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(context.authority_calls.get(), 1);
    }
    assert_eq!(
        dense_polynomial_tuple_sign(&tensor, &sources, &Context::strict()).unwrap(),
        Classification::Decided(RealSign::Positive)
    );
}

/// Evaluate an already stored 2 × 129 polynomial while a second coefficient buffer
/// is unavailable. Exercise row-major strides, coefficient rounding and both radical axes.
#[test]
fn intervals_consume_the_existing_tensor_when_a_second_copy_will_not_fit() {
    use hypersolve::{
        DenseIntervalOptions, DenseTensorPolynomial, dense_polynomial_interval,
        dense_two_positive_square_root_interval, radical_expression::TwoSquareRootExpression,
    };
    use support::{constant, sqrt3};

    // p(x,y) = 1 + 2x + 3y on the two supplied [1,2] isolators.
    let mut coefficients = vec![Real::zero(); 2 * 129];
    coefficients[0] = Real::one();
    coefficients[1] = Real::from(3);
    coefficients[129] = Real::from(2);
    let polynomial = DenseTensorPolynomial::try_new(vec![2, 129], coefficients).unwrap();
    let sources = [sqrt2(), sqrt3()];
    let expression = TwoSquareRootExpression {
        rational: polynomial,
        first: constant(2, Real::one()),
        second: constant(2, Real::one()),
        product: constant(2, Real::one()),
    };
    let four = constant(2, Real::from(4));
    let nine = constant(2, Real::from(9));
    let witnesses = [None, None];
    let bytes = size_of_val(expression.rational.coefficients());
    let exact = || dense_polynomial_interval(&expression.rational, &sources, Default::default());
    let rounded = || {
        dense_polynomial_interval(
            &expression.rational,
            &sources,
            DenseIntervalOptions {
                source_real_witnesses: None,
                coefficient_precision: Some(-32),
            },
        )
    };
    let radicals = || {
        dense_two_positive_square_root_interval(
            &expression,
            &four,
            &nine,
            &sources,
            DenseIntervalOptions {
                source_real_witnesses: Some(&witnesses),
                coefficient_precision: Some(-32),
            },
        )
    };
    SIZE_LIMIT.set(Some(bytes));
    let ranges = [exact(), rounded(), radicals()];
    SIZE_LIMIT.set(None);

    #[cfg(feature = "dispatch-trace")]
    for (query, expected) in [
        (&exact as &dyn Fn() -> _, 514),
        (&rounded, 514),
        (&radicals, 522),
    ] {
        use hyperreal::dispatch_trace;
        dispatch_trace::reset();
        drop(dispatch_trace::with_recording(query));
        let counts = dispatch_trace::snapshot();
        let products = counts.iter().find(|entry| {
            entry.layer == "real" && entry.operation == "mul" && entry.path == "exact-rational"
        });
        assert_eq!(products.map(|entry| entry.count), Some(expected));
    }
    // The radical terms add 2 + 3 + 6 to the polynomial range.
    for (range, (lower, upper)) in ranges.into_iter().zip([(6, 11), (6, 11), (17, 22)]) {
        let range = range.expect("borrowed polynomial fits the per-allocation limit");
        assert_eq!(range.lower, Real::from(lower));
        assert_eq!(range.upper, Real::from(upper));
    }
}

/// A retryable copy refusal must not replace an earlier work receipt. The
/// borrowed entry can return that receipt without reserving either buffer.
#[test]
fn exhausted_borrowed_sign_stops_before_tensor_copy() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};

    let sources = [sqrt2()];
    let query = on_axis(1, 0, ints(&[0, 1]));
    let context = Context::strict();
    let denied = with_budget(WorkBudget::ZERO, || {
        consume(WorkKind::RootRefinement, 1).unwrap_err();
        let refusal = Some((size_of::<usize>(), 0));
        REFUSAL.set(refusal);
        let sign = dense_polynomial_tuple_sign(&query, &sources, &context);
        let unused = REFUSAL.replace(None);
        assert_eq!(
            sign.unwrap(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
        assert_eq!(unused, refusal);
    });
    assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
    assert_eq!(context.authority_calls.get(), 0);
    assert_eq!(
        dense_polynomial_tuple_sign(&query, &sources, &context).unwrap(),
        Classification::Decided(RealSign::Positive)
    );
}

/// Refuse the first parent-field coefficient buffer when squaring or doubling
/// the positive cube root of two. A fresh computation must retain the selection.
#[test]
fn selected_polynomial_convolution_refusal_is_retryable() {
    use hypersolve::recursive_quadratic_field::RecursiveQuadraticField;
    use hypersolve::selected_polynomial_field::{
        SelectedPolynomialArithmeticError, SelectedPolynomialError, SelectedPolynomialField,
        SelectedPolynomialReplayError, SelectedPolynomialValue,
    };
    use support::{Authority, Mode, decided, tensor};

    let one = tensor(&[], vec![Real::one()]);
    let base = SelectedPolynomialField::from_recursive(
        support::decided(RecursiveQuadraticField::base(Vec::new(), one.clone(), one)).unwrap(),
    )
    .unwrap();
    for mode in [Mode::Strict, Mode::StrictPassOfApproximate] {
        let policy = Context::new(mode, Authority::Defer, false);
        let coefficients = ints(&[-2, 0, 0, 1])
            .into_iter()
            .map(|v| base.constant(v).unwrap())
            .collect();
        let field = decided(
            base.select(coefficients, 1.into(), 2.into(), &policy)
                .unwrap(),
        );
        let a = field.generator().unwrap();
        // Multiplication convolves [0,1] with itself. Addition first
        // multiplies that numerator by the other denominator [1].
        for (count, operation) in [
            (3, SelectedPolynomialValue::multiply as fn(&_, &_) -> _),
            (2, SelectedPolynomialValue::add),
        ] {
            REFUSAL.set(Some((count * size_of::<SelectedPolynomialValue>(), 0)));
            let refused = operation(&a, &a);
            let pending = REFUSAL.replace(None);
            assert_eq!(pending, None);
            let error = refused.unwrap_err();
            assert_eq!(
                error,
                SelectedPolynomialArithmeticError::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert!(matches!(
                SelectedPolynomialError::<()>::from(error),
                SelectedPolynomialError::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
            assert!(matches!(
                SelectedPolynomialReplayError::<()>::from(error),
                SelectedPolynomialReplayError::Field(SelectedPolynomialError::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
        }
        let square = a.multiply(&a).unwrap();
        let double = a.add(&a).unwrap();
        assert!(square.field().shares_authority(&field));
        assert!(double.field().shares_authority(&field));
        // a³ = 2 and (2a)³ = 16.
        for (cube, expected) in [
            (square.multiply(&a).unwrap(), 2),
            (
                double.multiply(&double).unwrap().multiply(&double).unwrap(),
                16,
            ),
        ] {
            let difference = cube
                .subtract(&field.constant(expected.into()).unwrap())
                .unwrap();
            assert_eq!(decided(difference.sign(&policy).unwrap()), RealSign::Zero);
        }
        assert_eq!(policy.policy.observed.get(), 0);
    }
}

/// For X = 1 + 2t + 3t² and W = 2 + 3t + 4t² the two cubic
/// leading terms of X′W − XW′ cancel. Refuse each four-slot buffer
/// before any arithmetic, then check the exact padded result on retry.
#[test]
fn rational_tangent_products_retry_after_each_refusal() {
    use hypersolve::bivariate_arithmetic::polynomial_product_difference;

    let x = ints(&[1, 2, 3]);
    let w = ints(&[2, 3, 4]);
    let dx = ints(&[2, 6]);
    let dw = ints(&[3, 8]);
    let tangent = || polynomial_product_difference(&dx, &w, &x, &dw);
    for skip in 0..2 {
        REFUSAL.set(Some((4 * size_of::<Real>(), skip)));
        let result = tangent();
        let pending = REFUSAL.replace(None);
        assert_eq!(pending, None);
        assert_eq!(result, None);
        assert_eq!(tangent().unwrap(), ints(&[1, 4, 1, 0]));
    }
    #[cfg(feature = "dispatch-trace")]
    {
        use hyperreal::dispatch_trace;
        dispatch_trace::reset();
        let result = dispatch_trace::with_recording(tangent);
        let counts = dispatch_trace::snapshot();
        assert_eq!(result.unwrap(), ints(&[1, 4, 1, 0]));
        for (operation, path, expected) in [
            ("mul", "exact-rational", 12),
            ("add", "same-symbolic-basis", 12),
            ("sub", "same-symbolic-basis", 4),
        ] {
            let row = counts
                .iter()
                .find(|row| row.layer == "real" && row.operation == operation && row.path == path);
            assert_eq!(row.map(|row| row.count), Some(expected));
        }
    }
}

/// A refused expansion must leave the previous polynomial intact.
/// Once the output fits, the difference table uses the same slots.
/// The controls i(i−1) give n(n−1)t², including zero high powers.
#[test]
fn bernstein_output_retries_without_a_second_buffer() {
    use hypersolve::curve_substitution::write_bernstein_power_basis;
    for n in [32_i32, 33, 80] {
        let values = (0..=n).map(|i| Real::from(i * (i - 1))).collect::<Vec<_>>();
        let mut output = vec![Real::one()];
        let bytes = values.len() * size_of::<Real>();
        REFUSAL.set(Some((bytes, 0)));
        let failed = write_bernstein_power_basis(&values, &mut output);
        assert!(failed.is_err());
        assert_eq!(output, [Real::one()]);

        write_bernstein_power_basis(&values, &mut output).unwrap();
        let mut expected = vec![Real::zero(); values.len()];
        expected[2] = Real::from(n * (n - 1));
        assert_eq!(output, expected);
        write_bernstein_power_basis(&[], &mut output).unwrap();
        assert!(output.is_empty());
        SIZE_LIMIT.set(Some(bytes));
        let retry = write_bernstein_power_basis(&values, &mut output);
        SIZE_LIMIT.set(None);
        retry.unwrap();
        assert_eq!(output, expected);

        // Trace outside the allocation limit. Native summation switches
        // to forward differences at degree 33 without repeated passes.
        #[cfg(feature = "dispatch-trace")]
        {
            use hyperreal::dispatch_trace;
            dispatch_trace::reset();
            dispatch_trace::with_recording(|| write_bernstein_power_basis(&values, &mut output))
                .unwrap();
            let trace = dispatch_trace::take_trace();
            let (adds, products, differences, divisions) = match n {
                32 => (561, 561, 0, 0),
                33 => (0, 67, 561, 33),
                80 => (0, 161, 3240, 80),
                _ => unreachable!(),
            };
            assert_eq!(
                trace.path_count("real", "add", "exact-rational-assign"),
                adds
            );
            assert_eq!(trace.path_count("real", "mul", "exact-rational"), products);
            assert_eq!(
                trace.path_count("real", "sub", "same-symbolic-basis"),
                differences
            );
            assert_eq!(trace.path_count("real", "div", "same-class"), divisions);
            assert_eq!(output, expected);
        }
    }
}

/// Allow the first matching request and cancel the active scope during
/// allocation. Verify both the inner classification and the outer receipt.
fn cancel_row<E>(length: usize, check: impl FnOnce()) {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let token = CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        WATCH.set(Some(Layout::array::<E>(length).unwrap()));
        CANCEL_ON_WATCH.set(Some(token.clone()));
        check();
        assert!(WATCH.take().is_none());
        assert!(CANCEL_ON_WATCH.take().is_none());
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
}

/// Withhold the first allocation with this exact layout only during the proof.
fn refuse_row<T, R>(length: usize, prove: impl FnOnce() -> R) -> R {
    refuse_matching_row::<T, _>(length, 0, prove)
}

/// Count only matching buffers so a second proof stage can be refused
/// independently of the first, including on targets with smaller pointers.
fn refuse_matching_row<T, R>(length: usize, skip: usize, prove: impl FnOnce() -> R) -> R {
    refuse_layout(Layout::array::<T>(length).unwrap(), skip, prove)
}

/// Deny one request with the measured size and alignment after skipping
/// earlier matches, including nodes whose payload has a private type.
fn refuse_layout<R>(layout: Layout, skip: usize, prove: impl FnOnce() -> R) -> R {
    ROW.set(Some((layout, skip)));
    let result = prove();
    assert_eq!(ROW.take(), None, "proof did not request the expected row");
    result
}

/// Refine (4x−1)²(4x−3)² and (4x−1)²(2x−1)² on both routes.
/// Refuse each five-entry work row in turn. A lost row must escape
/// through the selected field, even after the first split. A fresh
/// attempt must retain the original partition or request a complete count.
#[test]
fn ordered_field_isolation_storage() {
    use hypersolve::recursive_quadratic_field::RecursiveQuadraticField;
    use hypersolve::selected_polynomial_field::{
        SelectedPolynomialContext, SelectedPolynomialError, SelectedPolynomialField,
        SelectedPolynomialValue,
    };
    use hypersolve::{
        OrderedFieldRootIsolationConfig, OrderedFieldRootIsolationStatus,
        isolate_ordered_field_polynomial_roots as bernstein,
        isolate_ordered_field_polynomial_roots_complete_with_config as sturm,
    };
    use support::{Authority, Mode, decided, tensor};

    let one = tensor(&[], vec![Real::one()]);
    let base = SelectedPolynomialField::from_recursive(
        decided(RecursiveQuadraticField::base(Vec::new(), one.clone(), one)).unwrap(),
    )
    .unwrap();
    let embed = |row: [i32; 5]| row.map(|n| base.constant(Real::from(n)).unwrap());
    let row = embed([9, -96, 352, -512, 256]);
    let points = embed([1, -12, 52, -96, 64]);
    let (lower, upper) = (Real::zero(), Real::one());
    let config = OrderedFieldRootIsolationConfig {
        max_subdivision_depth: 8,
        refinement_steps: 2,
    };
    for mode in [Mode::Strict, Mode::Approximate] {
        let policy = Context::new(mode, Authority::Defer, false);
        let mut field = SelectedPolynomialContext {
            field: base.clone(),
            policy: &policy,
        };
        for (complete, requests) in [(true, 3), (false, 6)] {
            let mut isolate = |input| {
                if complete {
                    sturm(input, &lower, &upper, config, &mut field)
                } else {
                    bernstein(input, &lower, &upper, config, &mut field)
                }
            };
            for skip in 0..requests {
                let input = row.to_vec();
                let refused =
                    refuse_matching_row::<SelectedPolynomialValue, _>(5, skip, || isolate(input));
                assert!(matches!(
                    refused,
                    Err(SelectedPolynomialError::Uncertain(
                        UncertaintyReason::StorageUnavailable
                    ))
                ));
            }
            let report = isolate(row.to_vec()).unwrap();
            // After removing 1/4, the remaining 3/4 lies two thirds
            // of the way across [1/4,1]. No dyadic cut can hit it.
            if complete {
                assert_eq!(report.status, OrderedFieldRootIsolationStatus::Isolated);
                assert_eq!(report.intervals.len(), 2);
                let first = &report.intervals[0];
                assert_eq!(first.exact_root, Some(support::q(1, 4)));
                let last = &report.intervals[1];
                assert_eq!(last.lower, support::q(5, 8));
                assert_eq!(last.upper, support::q(13, 16));
                assert_eq!(last.exact_root, None);
                assert_eq!(last.distinct_root_count, 1);
            } else {
                assert_eq!(
                    report.status,
                    OrderedFieldRootIsolationStatus::CompleteFallbackRequired
                );
                assert!(report.intervals.is_empty());
            }
            // Sturm grows the output as segments finish. Bernstein
            // knows both roots after deflation and reserves exactly two.
            let mut output = Vec::<hypersolve::IsolatedRootInterval>::new();
            output.try_reserve(1).unwrap();
            let capacity = if complete { output.capacity() } else { 2 };
            let input = points.to_vec();
            assert!(matches!(
                refuse_row::<hypersolve::IsolatedRootInterval, _>(capacity, || isolate(input)),
                Err(SelectedPolynomialError::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
            let report = isolate(points.to_vec()).unwrap();
            assert_eq!(report.status, OrderedFieldRootIsolationStatus::Isolated);
            assert_eq!(report.intervals.len(), 2);
            for (root, n) in report.intervals.iter().zip([1, 2]) {
                let expected = support::q(n, 4);
                assert_eq!(root.lower, expected);
                assert_eq!(root.upper, expected);
                assert_eq!(root.exact_root.as_ref(), Some(&expected));
                assert_eq!(root.distinct_root_count, 1);
            }
        }

        // Reuse the original repeated equation to sign and count
        // the lower selection. Its root makes 4x−1 vanish and x positive.
        let interval = hypersolve::IsolatedRootInterval {
            lower: lower.clone(),
            upper: support::q(1, 2),
            exact_root: None,
            distinct_root_count: 1,
        };
        let x = [0, 1].map(|n| base.constant(Real::from(n)).unwrap());
        let factor = [-1, 4].map(|n| base.constant(Real::from(n)).unwrap());
        let mut count = || {
            hypersolve::ordered_field_count_roots(
                &row,
                &interval.lower,
                &interval.upper,
                &mut field,
            )
        };
        assert!(matches!(
            refuse_row::<SelectedPolynomialValue, _>(5, &mut count),
            Err(SelectedPolynomialError::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        assert_eq!(count().unwrap(), Some(1));
        let mut sign =
            || hypersolve::ordered_field_sign_at_selected_root(&row, &x, &interval, &mut field);
        for skip in [0, 1] {
            assert!(matches!(
                refuse_matching_row::<SelectedPolynomialValue, _>(5, skip, &mut sign),
                Err(SelectedPolynomialError::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
        }
        assert_eq!(sign().unwrap(), Some(std::cmp::Ordering::Greater));
        let mut vanishes = || {
            hypersolve::ordered_field_vanishes_at_selected_root(
                &row, &factor, &interval, &mut field,
            )
        };
        assert!(matches!(
            refuse_row::<SelectedPolynomialValue, _>(5, &mut vanishes),
            Err(SelectedPolynomialError::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        assert_eq!(vanishes().unwrap(), Some(true));
    }
}

/// (4x−1)²(4x−3)² needs a split despite its positive midpoint.
/// Refuse the original copy and then the work stack. Neither failure
/// certifies the interval or makes a later retry undecidable.
#[test]
fn sturm_storage_retry() {
    let polynomial = ints(&[9, -96, 352, -512, 256]);
    let (lower, upper) = (Real::zero(), Real::one());
    let policy = PredicatePolicy::STRICT;
    let prove = || prove_univariate_nonnegativity(&polynomial, &lower, &upper, policy);
    SIZE_LIMIT.set(Some(size_of_val(polynomial.as_slice())));
    let limited = prove();
    SIZE_LIMIT.set(None);
    assert_eq!(limited, Err(SturmError::StorageUnavailable));
    assert_eq!(
        refuse_row::<Real, _>(5, prove),
        Err(SturmError::StorageUnavailable)
    );
    let mut stack = Vec::<(Real, Real, usize)>::new();
    stack.try_reserve(1).unwrap();
    assert_eq!(
        refuse_row::<(Real, Real, usize), _>(stack.capacity(), prove),
        Err(SturmError::StorageUnavailable)
    );
    assert_eq!(prove(), Ok(true));
    assert_eq!(
        prove_univariate_nonnegativity(&ints(&[3, -16, 16]), &lower, &upper, policy),
        Ok(false)
    );
    assert_eq!(
        prove_univariate_nonnegativity(&polynomial, &upper, &lower, policy),
        Err(SturmError::ReversedInterval)
    );
    assert_eq!(
        prove_univariate_nonnegativity(&[Real::zero()], &lower, &upper, policy),
        Ok(true)
    );
}

/// The simple quadratic has two distinct interior roots. The square
/// (1−2x²)² has just one there and retains 2x²−1 as its last signed row.
/// On 64-bit num-bigint, a fresh native digit vector grows to four limbs,
/// colliding with the selected Sturm owner's layout. Observe the warmed
/// chain alone so a regression reports a test failure before a fatal OOM.
#[cfg(target_pointer_width = "64")]
#[test]
fn sturm_word_temporaries() {
    let layout = Layout::array::<u64>(4).unwrap();
    for (coefficients, terminal, count) in [
        (&[1, -8, 8][..], &[1][..], 2),
        (&[1, 0, -4, 0, 4][..], &[-1, 0, 2][..], 1),
    ] {
        let scale = (Real::one() / Real::from(17)).unwrap();
        let polynomial: Vec<_> = ints(coefficients).iter().map(|x| x * &scale).collect();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let build = || UnivariateSturmSequence::from_coefficients(&polynomial, policy).unwrap();
            let expected = build();
            WATCH.set(Some(layout));
            let sequence = build();
            let observed = WATCH.take();
            assert_eq!(sequence, expected);
            assert_eq!(sequence.terminal_polynomial(), ints(terminal));
            assert_eq!(
                sequence.root_count(&Real::zero(), &Real::one(), policy),
                Ok(count)
            );
            assert_eq!(observed, Some(layout), "{coefficients:?}");
        }
    }
}

/// A refused reference, integer, derivative or published row for x⁶−1
/// must stop integer construction. A field retry would incorrectly succeed.
#[test]
fn sturm_integer_refusal_stops_before_field_fallback() {
    let polynomial = ints(&[-1, 0, 0, 0, 0, 0, 1]);
    let policy = PredicatePolicy::STRICT;
    let build = || UnivariateSturmSequence::from_coefficients(&polynomial, policy);
    for result in [
        refuse_row::<&hyperreal::Rational, _>(7, build),
        refuse_row::<num::BigInt, _>(7, build),
        refuse_row::<num::BigInt, _>(6, build),
        refuse_row::<Real, _>(7, build),
    ] {
        assert_eq!(result, Err(SturmError::StorageUnavailable));
    }
    assert_eq!(
        build()
            .unwrap()
            .root_count(&Real::from(-1), &Real::one(), policy),
        Ok(1)
    );
    assert_eq!(
        UnivariateSturmSequence::from_coefficients(&[], policy),
        Err(SturmError::EmptyPolynomial)
    );
    assert_eq!(
        UnivariateSturmSequence::from_coefficients(&[Real::zero()], policy),
        Err(SturmError::ZeroPolynomial)
    );
}

/// √2−3x+x² decreases strictly from positive to negative on `[0,1]`.
/// A refused field row is distinct from uncertainty about the radical.
#[test]
fn sturm_field_and_taylor_rows_retry() {
    let policy = PredicatePolicy::STRICT;
    let (lower, upper) = (Real::zero(), Real::one());
    let polynomial = [Real::from(2).sqrt().unwrap(), Real::from(-3), Real::one()];
    let build = || UnivariateSturmSequence::from_coefficients(&polynomial, policy);
    assert_eq!(
        refuse_row::<Real, _>(3, build),
        Err(SturmError::StorageUnavailable)
    );
    assert_eq!(build().unwrap().root_count(&lower, &upper, policy), Ok(1));

    // x²(x−1)² has common zeros of the whole chain at both ends.
    let repeated =
        UnivariateSturmSequence::from_coefficients(&ints(&[0, 0, 1, -2, 1]), policy).unwrap();
    let point = || repeated.evaluate_at(&lower, policy);
    let count = || repeated.root_count(&lower, &upper, policy);
    assert_eq!(
        refuse_row::<Real, _>(4, point),
        Err(SturmError::StorageUnavailable)
    );
    assert_eq!(
        refuse_row::<Real, _>(4, count),
        Err(SturmError::StorageUnavailable)
    );
    assert_eq!(point(), Ok(UnivariateSturmPoint::Root));
    assert_eq!(count(), Ok(1));
}

/// Preserve both sheets of x⁵−1 after refusing the sign chain, split
/// selector or substituted equation. A negative singleton still needs
/// the same proof before the real square root can be rejected.
#[test]
fn sturm_square_root_split_retry() {
    use hypersolve::{
        AlgebraicRootSquareRootStatus as Status, square_root_algebraic_root_representation as image,
    };
    let mut source = support::root(&[-1, 0, 0, 0, 0, 1], Real::from(-1), Real::from(2));
    source.constraint_index = 7;
    source.interval_index = 3;
    source.symbol = hypersolve::SymbolId(4);
    let negative = support::root(&[1, 0, 0, 0, 0, 1], Real::from(-2), Real::one());
    for branch in [-1, 1] {
        let run = || image(&source, branch);
        for failed in [
            refuse_row::<&hyperreal::Rational, _>(6, run),
            refuse_final_row::<Real, _>(6, run),
            refuse_row::<Real, _>(11, run),
            refuse_row::<&hyperreal::Rational, _>(6, || image(&negative, branch)),
        ] {
            assert_eq!(failed.branch, branch);
            assert_eq!(failed.status, Status::StorageUnavailable);
            assert!(failed.representation.is_none());
        }
        let retry = run();
        assert_eq!(retry.status, Status::Transformed);
        let root = retry.representation.unwrap();
        assert_eq!(root.constraint_index, source.constraint_index);
        assert_eq!(root.interval_index, source.interval_index);
        assert_eq!(root.symbol, source.symbol);
        assert_eq!(
            root.polynomial_coefficients,
            ints(&[-1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1])
        );
        support::assert_selects(&root, &Real::from(branch));
        assert_eq!(image(&negative, branch).status, Status::NegativeRadicand);
        #[cfg(feature = "dispatch-trace")]
        assert_eq!(
            check_quotient_dispatch(run, 1, 16, 0).path_count(
                "hyperlimit",
                "compare_reals",
                "exact-rational"
            ),
            13
        );
    }
    // The sign is proved even if its optional diagnostic cannot be stored.
    let zero_branch = || image(&source, 0);
    let len = zero_branch().message.unwrap().len();
    let failed = refuse_row::<u8, _>(len, zero_branch);
    assert_eq!(failed.status, Status::NonzeroZeroBranch);
    assert!(failed.representation.is_none());
    assert!(failed.message.is_none());
    assert_eq!(image(&source, 0).status, Status::NonzeroZeroBranch);
}

/// The upper endpoint of (−1,1] owns the double root of (x³−1)².
/// Refuse its right-hand Taylor row and the quadratic row for √2.
/// Replay both signed results against independent defining equations.
/// Only the decreasing map refines the endpoint to a linear point.
/// Debug assertions validate that point at construction and again
/// when returning the square root, adding two strict validation passes.
#[test]
fn sturm_square_root_endpoint_and_witness_retry() {
    use hypersolve::{
        AlgebraicRootRepresentation, AlgebraicRootSquareRootStatus as Status,
        square_root_algebraic_root_representation as image,
    };
    let repeated = support::root(&[1, 0, 0, -2, 0, 0, 1], Real::from(-1), Real::one());
    let exact = AlgebraicRootRepresentation::from_exact_value(&Real::from(2)).unwrap();
    for branch in [-1, 1] {
        let endpoint = || image(&repeated, branch);
        let witness = || image(&exact, branch);
        for failed in [
            // The chain publishes its degree-five derivative before the Taylor row.
            refuse_matching_row::<Real, _>(6, 1, endpoint),
            refuse_row::<Real, _>(3, witness),
        ] {
            assert_eq!(failed.status, Status::StorageUnavailable);
            assert!(failed.representation.is_none());
        }
        let sign = Real::from(branch);
        let selected = endpoint();
        assert_eq!(selected.status, Status::Transformed);
        support::assert_selects(&selected.representation.unwrap(), &sign);
        let retry = witness();
        assert_eq!(retry.status, Status::Transformed);
        let root = retry.representation.unwrap();
        assert_eq!(root.polynomial_coefficients, ints(&[-2, 0, 1]));
        support::assert_selects_root_of(
            &root,
            &(sign * Real::from(2).sqrt().unwrap()),
            &[-2, 0, 1],
        );
        #[cfg(feature = "dispatch-trace")]
        {
            let (scales, zeros, ones, comparisons) = match (branch < 0, cfg!(debug_assertions)) {
                (true, true) => (2, 81, 9, 51),
                (true, false) => (2, 77, 9, 41),
                (false, _) => (1, 40, 4, 18),
            };
            assert_eq!(
                check_quotient_dispatch(endpoint, scales, zeros, ones).path_count(
                    "hyperlimit",
                    "compare_reals",
                    "exact-rational"
                ),
                comparisons
            );
            assert_eq!(
                check_quotient_dispatch(witness, 0, 4, 1).path_count(
                    "hyperlimit",
                    "compare_reals",
                    "exact-rational"
                ),
                7
            );
        }
    }
}

/// Clearing denominators leaves the previous signed row intact on failure
/// and preserves zero slots and sign orientation after retry and reuse.
#[test]
fn primitive_integer_output_storage_retry() {
    use hyperreal::Rational;
    use num::BigInt;
    let a = Rational::fraction(2, 3).unwrap();
    let b = Rational::fraction(-4, 3).unwrap();
    let zero = Rational::zero();
    let values = [&a, &b, &zero, &a, &b, &zero, &a];
    let mut output = vec![BigInt::from(17)];
    assert!(
        refuse_row::<BigInt, _>(values.len(), || Rational::write_primitive_bigint_ratio(
            &values,
            &mut output
        ))
        .is_err()
    );
    assert_eq!(output, [BigInt::from(17)]);
    Rational::write_primitive_bigint_ratio(&values, &mut output).unwrap();
    assert_eq!(output, [1, -2, 0, 1, -2, 0, 1].map(BigInt::from));
    let pointer = output.as_ptr();
    Rational::write_primitive_bigint_ratio(&values[1..3], &mut output).unwrap();
    assert_eq!(output, [-1, 0].map(BigInt::from));
    assert_eq!(output.as_ptr(), pointer);
    Rational::write_primitive_bigint_ratio(&[], &mut output).unwrap();
    assert!(output.is_empty());
}

/// Pin exact comparisons, integer normalization and Taylor multiplications
/// for split, field and repeated-endpoint proofs under both policies.
#[cfg(feature = "dispatch-trace")]
#[test]
fn sturm_dispatch_counts() {
    use hyperreal::dispatch_trace;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let (lower, upper) = (Real::zero(), Real::one());
        for (polynomial, split, comparisons, field, multiplications) in [
            (ints(&[9, -96, 352, -512, 256]), true, 18, 0, 0),
            (
                vec![Real::from(2).sqrt().unwrap(), Real::from(-3), Real::one()],
                false,
                8,
                6,
                6,
            ),
            (ints(&[0, 0, 1, -2, 1]), false, 14, 0, 24),
        ] {
            dispatch_trace::reset();
            let proved = dispatch_trace::with_recording(|| {
                if split {
                    prove_univariate_nonnegativity(&polynomial, &lower, &upper, policy)
                } else {
                    UnivariateSturmSequence::from_coefficients(&polynomial, policy)?
                        .root_count(&lower, &upper, policy)
                        .map(|n| n == 1)
                }
            });
            let trace = dispatch_trace::take_trace();
            assert_eq!(proved, Ok(true));
            assert_eq!(
                trace.path_count("rational", "common-scale", "primitive-bigint-ratio"),
                1
            );
            assert_eq!(
                trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                comparisons
            );
            assert_eq!(
                trace.path_count("hyperlimit", "compare_reals", "certified-real-ordering"),
                field
            );
            assert_eq!(
                trace.path_count("real", "mul", "exact-rational"),
                multiplications
            );
        }
    }
}

/// The two equations share (x¹⁰ + c). On the unit square c > 0
/// allows its removal and leaves the two independent linear rows.
fn axis_equations(c: &Real) -> [hypersolve::BivariatePolynomial; 2] {
    [1, 2].map(|a| {
        let mut rows = vec![ints(&[0, 0]); 11];
        rows[0] = vec![c * Real::from(a), c.clone()];
        rows[10] = ints(&[a, 1]);
        hypersolve::BivariatePolynomial::new(rows)
    })
}

/// Reject each prime image row of the rational GCD and then a derivative of
/// the irrational Sturm chain. Neither failure authorizes projection.
#[test]
fn refused_axis_proof() {
    use hypersolve::{BivariatePolynomial, saturate_rootless_bivariate_axis_factors};
    let (a, b) = (Real::zero(), Real::one());
    let expected = [1, 2].map(|n| BivariatePolynomial::new(vec![ints(&[n, 1])]));
    let rational = axis_equations(&b);
    let run = || saturate_rootless_bivariate_axis_factors(&rational, [[&a, &b]; 2]);
    // The first column enters gcd(0, column). The following call uses
    // two degree-ten inputs. All three reference rows precede the first
    // modular image and may share its layout on a 64-bit host.
    let skip = if Layout::new::<&hyperreal::Rational>() == Layout::new::<u64>() {
        3
    } else {
        0
    };
    for skip in skip..skip + 2 {
        assert_eq!(
            refuse_matching_row::<u64, _>(11, skip, run),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(run(), Classification::Decided(Some(expected.clone())));
    }

    let field = axis_equations(&Real::from(2).sqrt().unwrap());
    let run = || saturate_rootless_bivariate_axis_factors(&field, [[&a, &b]; 2]);
    assert_eq!(
        refuse_row::<&hyperreal::Rational, _>(11, run),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(
        refuse_row::<Real, _>(10, run),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(run(), Classification::Decided(Some(expected)));
}

/// x¹⁰ − 1 has exactly the two real roots ±1. Refuse the isolation
/// output, chain, rank flags and owned roots separately. A complete retry
/// must accept both selectors once, in the order supplied by the caller.
#[test]
fn refused_census_proof() {
    use hypersolve::{
        AlgebraicRootRepresentation, AlgebraicRootRepresentationStatus as Status,
        IsolatedRootInterval, RootIsolationStatus, isolate_univariate_polynomial_roots,
        represent_univariate_algebraic_roots_from_reports,
    };
    let p = tenth_power_problem();
    let analysis = p.analyze();
    let policy = PredicatePolicy::STRICT;
    let isolate = || isolate_univariate_polynomial_roots(&analysis, policy);
    let replay = |reports: &[_]| {
        represent_univariate_algebraic_roots_from_reports(&analysis, reports, policy)
    };
    let failed = refuse_row::<IsolatedRootInterval, _>(2, isolate);
    assert_eq!(failed[0].status, RootIsolationStatus::StorageUnavailable);
    assert!(failed[0].intervals.is_empty());
    assert_eq!(replay(&failed)[0].status, Status::StorageUnavailable);
    let mut reports = isolate();
    assert_eq!(reports[0].intervals.len(), 2);
    reports[0].intervals.reverse();
    let run = || replay(&reports);
    for refused in [
        refuse_row::<&hyperreal::Rational, _>(11, run),
        refuse_row::<bool, _>(2, run),
        // On wasm32 a nine-coefficient intermediate occupies the same
        // layout as the two retained roots. Refuse both independently.
        refuse_row::<Real, _>(9, run),
        refuse_matching_row::<AlgebraicRootRepresentation, _>(
            2,
            usize::from(
                Layout::array::<Real>(9).unwrap()
                    == Layout::array::<AlgebraicRootRepresentation>(2).unwrap(),
            ),
            run,
        ),
    ] {
        assert_eq!(refused[0].status, Status::StorageUnavailable);
        assert!(refused[0].roots.is_empty());
    }
    let valid = run();
    assert_eq!(valid[0].status, Status::Represented);
    assert_eq!(valid[0].roots.len(), 2);
    for (index, root) in valid[0].roots.iter().enumerate() {
        assert_eq!(root.interval_index, index);
        assert_eq!(root.interval, reports[0].intervals[index]);
        assert!(root.is_valid());
    }
}

/// Failure to extract axis content cannot become a primitive system, a
/// missing polynomial divisor or a work-budget receipt. A successful retry
/// of the exact factor t(2+y)+(1+y) must recover a unit cofactor.
#[test]
fn refused_axis_content_reaches_topology_and_tensor_callers() {
    use hypersolve::{
        BivariatePolynomial, BivariatePolynomialAxisFactorStatus,
        bivariate_components::extract_bivariate_axis_components,
        bivariate_topology::{BivariateTopologyError, bivariate_polynomial_gcd},
        extract_bivariate_polynomial_system_axis_factors,
        trivariate_arithmetic::{
            trivariate_from_axis_bivariate_coefficients,
            trivariate_normalize_and_divide_linear_axis_factor,
        },
    };
    let pair = axis_equations(&Real::one());
    let extract = || extract_bivariate_polynomial_system_axis_factors(&pair[0], &pair[1]);
    let declined = refuse_row::<&hyperreal::Rational, _>(11, extract);
    assert_eq!(
        declined.status,
        BivariatePolynomialAxisFactorStatus::StorageUnavailable
    );
    assert!(declined.first_parameter_factor.is_empty());
    assert!(declined.second_parameter_factor.is_empty());
    assert!(declined.reduced_equations.is_none());
    let components = || extract_bivariate_axis_components(&pair);
    assert!(matches!(
        refuse_row::<&hyperreal::Rational, _>(11, components),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    ));
    assert!(matches!(components(), Classification::Decided(Some(_))));
    let gcd = || bivariate_polynomial_gcd(&pair[0], &pair[1], Default::default());
    assert_eq!(
        refuse_row::<&hyperreal::Rational, _>(11, gcd),
        Err(BivariateTopologyError::StorageUnavailable)
    );
    let mut factor = vec![Vec::new(); 11];
    factor[0] = ints(&[1]);
    factor[10] = ints(&[1]);
    let expected = BivariatePolynomial::new(factor);
    assert_eq!(gcd().unwrap(), expected);
    assert_eq!(
        extract().first_parameter_factor,
        ints(&[1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1])
    );

    let primitive = [1, 2].map(|n| BivariatePolynomial::new(vec![ints(&[n, 1])]));
    let source = trivariate_from_axis_bivariate_coefficients(&primitive, 2, [0, 1])
        .unwrap()
        .unwrap();
    let normalize = || {
        trivariate_normalize_and_divide_linear_axis_factor(
            &source,
            2,
            pair.clone(),
            Default::default(),
        )
    };
    assert_eq!(
        refuse_row::<&hyperreal::Rational, _>(11, normalize),
        Err(PolynomialProofError::StorageUnavailable)
    );
    let (actual, quotient) = normalize().unwrap().unwrap();
    // Refuse reconstruction after the raw proposal declined and the
    // primitive quotient was proved. No normalized pair may escape.
    assert_eq!(
        refuse_final_row::<Real, _>(1, normalize),
        Err(PolynomialProofError::StorageUnavailable)
    );
    assert_eq!(
        normalize().unwrap().unwrap(),
        (actual.clone(), quotient.clone())
    );
    assert_eq!(actual, primitive);
    assert_eq!(quotient.coefficients, vec![vec![ints(&[1])]]);
}

/// Both real roots of x¹⁰ − 1 are simple. The other eight roots must
/// contribute nothing to the replay census.
fn tenth_power_problem() -> hypersolve::Problem {
    use hypersolve::{Constraint, Expr, Problem, SymbolId};
    let mut p = Problem::default();
    let x = Expr::anonymous_symbol(SymbolId::from(p.add_variable("x", Real::zero())));
    p.add_constraint(Constraint::equality(
        "tenth powers",
        x.powi(10) - Expr::int(1),
    ));
    p
}

/// Pin the successful rational and field proofs, including complete census
/// replay, to the dispatch counts measured before introducing checked rows.
#[cfg(feature = "dispatch-trace")]
#[test]
fn axis_and_census_dispatch_counts() {
    use hyperreal::dispatch_trace;
    use hypersolve::{
        isolate_univariate_polynomial_roots, represent_univariate_algebraic_roots_from_reports,
        saturate_rootless_bivariate_axis_factors,
    };

    let check = |rational, field, scales| {
        let trace = dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
            rational
        );
        assert_eq!(
            trace.path_count("hyperlimit", "compare_reals", "certified-real-ordering"),
            field
        );
        assert_eq!(
            trace.path_count("rational", "common-scale", "primitive-bigint-ratio"),
            scales
        );
    };
    let (a, b) = (Real::zero(), Real::one());
    for (c, counts) in [
        (Real::one(), (51, 0, 14)),
        (Real::from(2).sqrt().unwrap(), (99, 6, 8)),
    ] {
        let pair = axis_equations(&c);
        dispatch_trace::reset();
        let result = dispatch_trace::with_recording(|| {
            saturate_rootless_bivariate_axis_factors(&pair, [[&a, &b]; 2])
        });
        assert!(matches!(result, Classification::Decided(Some(_))));
        check(counts.0, counts.1, counts.2);
    }
    let p = tenth_power_problem();
    let analysis = p.analyze();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        dispatch_trace::reset();
        let reports = dispatch_trace::with_recording(|| {
            isolate_univariate_polynomial_roots(&analysis, policy)
        });
        assert_eq!(reports[0].intervals.len(), 2);
        check(20, 0, 3);
        dispatch_trace::reset();
        let roots = dispatch_trace::with_recording(|| {
            represent_univariate_algebraic_roots_from_reports(&analysis, &reports, policy)
        });
        assert_eq!(roots[0].roots.len(), 2);
        check(22, 0, 1);
    }
}

/// The same ninth coefficient buffer is required before degree trimming
/// by isolation, both variation bounds, and the first subdivision count.
/// Refusal cannot establish zero roots or an unsupported expression.
#[test]
fn refused_expression_coefficients() {
    use hypersolve::{
        BernsteinRootCountStatus, BernsteinSubdivisionStatus, DescartesRootCountStatus,
        RootIsolationStatus, count_bernstein_univariate_polynomial_interval_roots,
        count_descartes_univariate_polynomial_roots, isolate_univariate_polynomial_roots,
        subdivide_bernstein_univariate_polynomial_interval_roots,
    };
    let p = tenth_power_problem();
    let analysis = p.analyze();
    let policy = PredicatePolicy::STRICT;
    let isolate = || isolate_univariate_polynomial_roots(&analysis, policy);
    let descartes = || count_descartes_univariate_polynomial_roots(&analysis, policy);
    let bernstein = || {
        count_bernstein_univariate_polynomial_interval_roots(
            &analysis,
            Real::zero(),
            Real::from(2),
            policy,
        )
    };
    let subdivide = || {
        subdivide_bernstein_univariate_polynomial_interval_roots(
            &analysis,
            Real::zero(),
            Real::from(2),
            Default::default(),
        )
        .expect("subdivision report slots")
    };
    for skip in 0..2 {
        let failure = refuse_matching_row::<Real, _>(9, skip, isolate);
        assert_eq!(failure[0].status, RootIsolationStatus::StorageUnavailable);
        assert!(failure[0].intervals.is_empty());
    }
    assert_eq!(
        refuse_row::<Real, _>(9, descartes)[0].status,
        DescartesRootCountStatus::StorageUnavailable
    );
    assert_eq!(
        refuse_row::<Real, _>(9, bernstein)[0].status,
        BernsteinRootCountStatus::StorageUnavailable
    );
    let failure = refuse_row::<Real, _>(9, subdivide);
    assert_eq!(
        failure[0].status,
        BernsteinSubdivisionStatus::StorageUnavailable
    );
    assert!(failure[0].intervals.is_empty());
    // After expression extraction, refuse the shifted power row
    // and the final controls independently.
    for skip in [2, 3] {
        let reports = refuse_matching_row::<Real, _>(11, skip, bernstein);
        let row = &reports[0];
        assert_eq!(row.status, BernsteinRootCountStatus::StorageUnavailable);
        assert_eq!(
            (row.root_at_lower, row.root_at_upper),
            (Some(false), Some(false))
        );
        assert!(row.bernstein_coefficients.is_empty());
        assert_eq!((row.variation_bound, row.root_count_parity), (None, None));
        let failure = refuse_matching_row::<Real, _>(11, skip, subdivide);
        assert_eq!(
            failure[0].status,
            BernsteinSubdivisionStatus::StorageUnavailable
        );
        assert!(failure[0].intervals.is_empty());
    }
    // (2t)^10 − 1 has only its last control above zero.
    let retry = bernstein();
    assert_eq!(retry[0].bernstein_coefficients[..10], ints(&[-1; 10]));
    assert_eq!(retry[0].bernstein_coefficients[10], Real::from(1023));
    assert_eq!(
        (retry[0].variation_bound, retry[0].root_count_parity),
        (Some(1), Some(1))
    );
    assert_eq!(isolate()[0].intervals.len(), 2);
    assert_eq!(descartes()[0].status, DescartesRootCountStatus::Counted);
    assert_eq!(bernstein()[0].status, BernsteinRootCountStatus::Counted);
    assert_eq!(subdivide()[0].status, BernsteinSubdivisionStatus::Completed);
}

/// Refine (0, upper] for at most two bisections, without a width stop.
fn refine_positive(
    coefficients: &[Real],
    upper: i64,
    policy: PredicatePolicy,
) -> hypersolve::IsolatedRootRefinementReport {
    hypersolve::refine_isolated_univariate_polynomial_interval(
        coefficients,
        &hypersolve::IsolatedRootInterval {
            lower: Real::zero(),
            upper: Real::from(upper),
            exact_root: None,
            distinct_root_count: 1,
        },
        hypersolve::RootIsolationConfig {
            policy,
            max_interval_width: None,
            max_refinement_steps: 2,
        },
    )
}

/// (x²−2)² has an even root in (0,2]. Its terminal GCD is proportional
/// to x²−2. Allow the chain's three-term member, then refuse the quotient.
#[test]
fn refused_refinement_chain_and_quotient() {
    use hypersolve::IsolatedRootRefinementStatus as Status;
    let p = ints(&[4, 0, -4, 0, 1]);
    let query = || refine_positive(&p, 2, PredicatePolicy::STRICT);
    for failed in [
        refuse_row::<&hyperreal::Rational, _>(5, query),
        refuse_matching_row::<Real, _>(3, 1, query),
    ] {
        assert_eq!(failed.status, Status::StorageUnavailable);
        assert!(failed.refined_interval.is_none());
        assert_eq!(failed.original_interval.lower, Real::zero());
        assert_eq!(failed.original_interval.upper, Real::from(2));
        assert_eq!(failed.refinement_steps, 0);
    }
    // Reusing the source as the dividend leaves the second allocation unused.
    let layout = Layout::array::<Real>(5).unwrap();
    ROW.set(Some((layout, 1)));
    let retry = query();
    assert_eq!(ROW.take(), Some((layout, 0)));
    assert_eq!(retry.status, Status::Refined);
    assert_eq!(retry.refinement_steps, 2);
    let bracket = retry.refined_interval.unwrap();
    assert_eq!(bracket.lower, Real::one());
    assert_eq!(bracket.upper, support::q(3, 2));
    assert_eq!(bracket.distinct_root_count, 1);
    assert_eq!(bracket.exact_root, None);
}

/// x²(x−1)² vanishes at both ends. The four-term chain member
/// precedes the first Taylor derivative at each endpoint.
#[test]
fn refused_refinement_endpoint_signs() {
    use hypersolve::IsolatedRootRefinementStatus as Status;
    let p = ints(&[0, 0, 1, -2, 1]);
    let query = || refine_positive(&p, 1, PredicatePolicy::STRICT);
    for skip in [1, 2] {
        let failed = refuse_matching_row::<Real, _>(4, skip, query);
        assert_eq!(failed.status, Status::StorageUnavailable);
        assert!(failed.refined_interval.is_none());
        assert_eq!(failed.refinement_steps, 0);
    }
    let retry = query();
    assert_eq!(retry.status, Status::ExactRoot);
    let point = retry.refined_interval.unwrap();
    assert_eq!(point.lower, Real::one());
    assert_eq!(point.upper, Real::one());
    assert_eq!(point.exact_root, Some(Real::one()));
}

/// Reversing (0,2] must not admit the foreign zero of x⁶−2x.
/// All four transforms need a narrower bracket first. Reject both the
/// initial selector copy and the reflected equation for negation.
#[test]
fn refusal_during_ownership_reversal() {
    use hypersolve::{
        AlgebraicRootAffineTransformStatus as Affine, AlgebraicRootArithmeticOp,
        AlgebraicRootArithmeticStatus as Arithmetic, AlgebraicRootMobiusTransformStatus as Mobius,
        arithmetic_algebraic_root_representations, transform_algebraic_root_affine,
        transform_algebraic_root_mobius,
    };
    let root = support::root(&[0, -2, 0, 0, 0, 0, 1], Real::zero(), Real::from(2));
    let policy = PredicatePolicy::STRICT;
    let affine = || transform_algebraic_root_affine(&root, -Real::one(), Real::zero(), policy);
    let negate = || {
        arithmetic_algebraic_root_representations(
            &root,
            None,
            AlgebraicRootArithmeticOp::Negate,
            policy,
        )
    };
    let mobius = || {
        transform_algebraic_root_mobius(
            &root,
            -Real::one(),
            Real::zero(),
            Real::zero(),
            Real::one(),
            policy,
        )
    };
    let square_root = || hypersolve::square_root_algebraic_root_representation(&root, -1);
    for failed in [
        refuse_row::<hypersolve::AlgebraicRootRepresentation, _>(1, square_root),
        refuse_row::<Real, _>(7, square_root),
    ] {
        assert_eq!(
            failed.status,
            hypersolve::AlgebraicRootSquareRootStatus::StorageUnavailable
        );
        assert!(failed.representation.is_none());
    }
    support::assert_selects_root_of(
        &square_root().representation.unwrap(),
        &-Real::from(2).root_n(10).unwrap(),
        &[-2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1],
    );
    let failed = refuse_row::<Real, _>(7, affine);
    assert_eq!(failed.status, Affine::StorageUnavailable);
    assert!(failed.representation.is_none());
    let failed = refuse_row::<Real, _>(7, mobius);
    assert_eq!(failed.status, Mobius::StorageUnavailable);
    assert!(failed.representation.is_none());
    for failed in [
        refuse_row::<Real, _>(7, negate),
        refuse_final_row::<Real, _>(7, negate),
    ] {
        assert_eq!(failed.status, Arithmetic::StorageUnavailable);
        assert!(failed.result_representation.is_none());
    }
    let failed = refuse_row::<&hyperreal::Rational, _>(7, affine);
    assert_eq!(failed.status, Affine::StorageUnavailable);
    assert!(failed.representation.is_none());
    let failed = refuse_row::<&hyperreal::Rational, _>(7, negate);
    assert_eq!(failed.status, Arithmetic::StorageUnavailable);
    assert!(failed.result_representation.is_none());
    let failed = refuse_row::<&hyperreal::Rational, _>(7, mobius);
    assert_eq!(failed.status, Mobius::StorageUnavailable);
    assert!(failed.representation.is_none());
    for image in [
        affine().representation,
        negate().result_representation,
        mobius().representation,
    ] {
        let image = image.unwrap();
        assert!(image.is_valid());
        assert!(real_order(&image.interval.upper, &-Real::one()).is_le());
        assert!(real_order(&image.interval.lower, &Real::from(-2)).is_ge());
        support::assert_selects_root_of(
            &image,
            &-Real::from(2).root_n(5).unwrap(),
            &[2, 0, 0, 0, 0, 1],
        );
    }
}

/// A failed refinement for the first 1/(x−1) must leave a fresh attempt
/// for the next numerator on the same selected fifth root of two.
#[test]
fn refused_denominator_allows_in_batch_retry() {
    use hypersolve::{
        AlgebraicRootRationalImageStatus as Status, transform_algebraic_root_rational_image,
        transform_algebraic_root_rational_images,
    };
    let root = support::root(&[0, -2, 0, 0, 0, 0, 1], Real::zero(), Real::from(2));
    let numerator = ints(&[1]);
    let denominator = ints(&[-1, 1]);
    let policy = PredicatePolicy::STRICT;
    let run = || {
        transform_algebraic_root_rational_images(
            &root,
            [&numerator, &numerator],
            &denominator,
            policy,
        )
    };
    // The common-factor check and the subsequent refinement both copy the source.
    for skip in 0..2 {
        let [failed, retry] = refuse_matching_row::<&hyperreal::Rational, _>(7, skip, run);
        assert_eq!(failed.status, Status::StorageUnavailable);
        assert!(failed.representation.is_none());
        assert_eq!(retry.status, Status::Transformed);
        assert_eq!(
            retry,
            transform_algebraic_root_rational_image(&root, &numerator, &denominator, policy)
        );
        let image = retry.representation.unwrap();
        assert!(real_order(&image.interval.lower, &Real::zero()).is_gt());
        // For y = 1/(x−1), clearing the denominator of x⁵ = 2 gives (1+y)⁵−2y⁵ = 0.
        let expected = (Real::one() / (Real::from(2).root_n(5).unwrap() - Real::one())).unwrap();
        support::assert_selects_root_of(&image, &expected, &[1, 5, 10, 10, 5, -1]);
    }
}

/// A failed left subdivision must stop the round before the right root
/// moves. The left root is the cube or fifth root of two, both less
/// than √2. The degree-six case reaches rational integer Horner first.
/// It must leave the first matching reservation for the Sturm proof.
#[test]
fn refused_comparison_stops_before_second_root() {
    use hypersolve::{
        AlgebraicRootComparisonStatus, IsolatedRootRefinementStatus,
        compare_algebraic_root_representations_with_refinement,
    };
    for coefficients in [&[0, -2, 0, 0, 1][..], &[0, -2, 0, 0, 0, 0, 1]] {
        let left = support::root(coefficients, Real::zero(), Real::from(2));
        let right = sqrt2();
        let run = || {
            compare_algebraic_root_representations_with_refinement(
                &left,
                &right,
                Default::default(),
            )
        };
        let report = refuse_row::<&hyperreal::Rational, _>(coefficients.len(), run);
        assert_eq!(
            report.comparison.status,
            AlgebraicRootComparisonStatus::StorageUnavailable
        );
        assert_eq!(report.comparison.ordering, None);
        assert_eq!(report.refinement_rounds, 1);
        assert_eq!(report.left_refinements.len(), 1);
        assert_eq!(
            report.left_refinements[0].status,
            IsolatedRootRefinementStatus::StorageUnavailable
        );
        assert!(report.right_refinements.is_empty());
        assert_eq!(report.refined_left.as_ref(), &left);
        assert_eq!(report.refined_right.as_ref(), &right);
        assert_eq!(run().comparison.ordering, Some(std::cmp::Ordering::Less));
    }
}

/// Horner evaluation of x⁶−2x at −2/3 yields 1036/729. A long
/// zero tail must neither change the value nor require a row of
/// borrowed coefficients, even when the argument is rational.
#[test]
fn rational_horner_borrows_original_coefficients() {
    let x = support::q(-2, 3);
    let expected = support::q(1036, 729);
    let mut coefficients = ints(&[0, -2, 0, 0, 0, 0, 1]);
    for length in [7, 257] {
        coefficients.resize(length, Real::zero());
        let layout = Layout::array::<&hyperreal::Rational>(length).unwrap();
        ROW.set(Some((layout, 0)));
        let value = Real::eval_poly(&coefficients, &x);
        assert_eq!(ROW.take(), Some((layout, 0)));
        assert_eq!(value, expected);
    }
}

/// At x = −2/3 each pair 2 + 3x vanishes. Scaling the pairs by 1/4
/// leaves dyadic denominators. The residual −7/11 instead requires the
/// general LCM fold. Only nonconstant inputs need integer Horner steps.
#[cfg(feature = "dispatch-trace")]
#[test]
fn rational_horner_dispatch_counts() {
    use hyperreal::dispatch_trace;
    let x = support::q(-2, 3);
    for (residual, scale, steps, gcds) in [
        (Real::zero(), 0, 0, 0),
        (Real::one(), 1, 1, 0),
        (support::q(1, 8), 4, 1, 0),
        (support::q(-7, 11), 1, 1, 28),
    ] {
        let mut coefficients = vec![Real::zero(); 29];
        coefficients[0] = residual.clone();
        if scale != 0 {
            let (pairs, tail) = coefficients[1..].as_chunks_mut::<2>();
            assert!(tail.is_empty());
            for pair in pairs {
                pair[0] = support::q(2, scale);
                pair[1] = support::q(3, scale);
            }
        }
        dispatch_trace::reset();
        let value = dispatch_trace::with_recording(|| Real::eval_poly(&coefficients, &x));
        let trace = dispatch_trace::take_trace();
        assert_eq!(value, residual);
        assert_eq!(
            trace.path_count("real", "polynomial", "eval-poly-exact-rational"),
            1
        );
        assert_eq!(
            trace.path_count("rational", "polynomial", "homogeneous-integer-horner"),
            steps
        );
        assert_eq!(
            trace.path_count("rational_algorithm", "gcd", "binary-word"),
            gcds
        );
    }
}

/// For x⁷ = 2, z = x⁵ and z = 1/x⁵ require twelve slots
/// in the padded difference and the product, respectively.
/// The unique real solutions satisfy z⁷ = 32 and 32z⁷ = 1.
#[test]
fn ratio_relation_storage_stops_before_elimination() {
    let sources = [support::root(
        &[-2, 0, 0, 0, 0, 0, 0, 1],
        Real::one(),
        Real::from(2),
    )];
    let fifth = on_axis(2, 0, ints(&[0, 0, 0, 0, 0, 1]));
    let one = on_axis(2, 0, ints(&[1]));
    for (n, d, constant, leading) in [(&fifth, &one, 32, 1), (&one, &fifth, 1, 32)] {
        let run = || hypersolve::represented_tensor_ratio(n, d, &sources);
        assert_eq!(
            refuse_row::<Real, _>(12, run),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        let Classification::Decided(image) = run() else {
            panic!("a fresh attempt must select the real seventh root")
        };
        support::assert_selects_root_of(
            &image,
            &support::q(constant, leading).root_n(7).unwrap(),
            &[-constant, 0, 0, 0, 0, 0, 0, leading as i64],
        );
    }
}

/// For x = ∛2, the relation (256z − x²) has a ten-bit
/// denominator multiplier. The coefficient guard precedes elimination.
#[test]
fn ratio_relation_coefficient_limit_is_explicit() {
    use hypersolve::work_budget::{WorkKind, with_coefficient_bit_limit};
    let sources = [support::cbrt2()];
    let n = on_axis(2, 0, ints(&[0, 0, 1]));
    let d = on_axis(2, 0, ints(&[256]));
    let run = || hypersolve::represented_tensor_ratio(&n, &d, &sources);
    let denied = with_coefficient_bit_limit(9, || {
        assert_eq!(
            run(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    assert_eq!(
        denied.result.unwrap_err().kind(),
        WorkKind::CoefficientGrowth
    );
    let Classification::Decided(image) = run() else {
        panic!("the unrestricted image must exist")
    };
    support::assert_selects_root_of(
        &image,
        &support::q(1, 4_194_304).root_n(3).unwrap(),
        &[-1, 0, 0, 4_194_304],
    );
}

/// A cancelled scope cannot certify 1/1 by scalar cancellation.
/// With six source axes the same ratio needs a seventh axis for z.
#[test]
fn ratio_relation_constant_guards() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let token = CancellationToken::new();
    let sources = [sqrt2()];
    let one = on_axis(2, 0, ints(&[1]));
    let run = || hypersolve::represented_tensor_ratio(&one, &one, &sources);
    token.cancel();
    let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        assert_eq!(
            run(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
    let expected = Classification::Decided(support::exact(&Real::one()));
    assert_eq!(run(), expected);
    let sources = vec![sqrt2(); 6];
    let one = on_axis(7, 0, ints(&[1]));
    let run = || hypersolve::represented_tensor_ratio(&one, &one, &sources);
    assert_eq!(
        refuse_row::<usize, _>(7, run),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    let Classification::Decided(value) = run() else {
        panic!("missing constant image")
    };
    assert_eq!(value.exact_point_witness(), Some(&Real::one()));
}

/// Cancelling x + 1 at positive √2 requires a nonzero proof.
/// A refusal while lifting the common factor leaves the pole guard intact.
#[test]
fn ratio_relation_common_factor_needs_storage() {
    let sources = [sqrt2()];
    let factor = on_axis(2, 0, ints(&[1, 1]));
    let run = || hypersolve::represented_tensor_ratio(&factor, &factor, &sources);
    assert_eq!(
        refuse_row::<usize, _>(2, run),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    for skip in 0..2 {
        assert_eq!(
            refuse_matching_row::<Real, _>(2, skip, run),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
    }
    assert_eq!(run(), Classification::Decided(support::exact(&Real::one())));
    let vanishing = on_axis(2, 0, ints(&[-2, 0, 1]));
    assert_eq!(
        hypersolve::represented_tensor_ratio(&vanishing, &vanishing, &sources),
        Classification::Uncertain(UncertaintyReason::Boundary)
    );
}

/// Refuse the input copies for GCD and division, then the five-entry
/// quotient of (x⁵ + x⁴)/(x + 1). At x = √2 a retry must recover 4.
#[test]
fn ratio_relation_exact_division_rows() {
    let left = ints(&[0, 0, 0, 0, 1, 1]);
    let right = ints(&[1, 1]);
    let gcd = || hypersolve::greatest_common_divisor_univariate_polynomials_exact(&left, &right);
    let divide = || hypersolve::divide_univariate_polynomial_exact(&left, &right);
    assert_eq!(
        refuse_row::<Real, _>(6, gcd),
        Err(PolynomialProofError::StorageUnavailable)
    );
    assert_eq!(
        refuse_row::<Real, _>(2, gcd),
        Err(PolynomialProofError::StorageUnavailable)
    );
    assert_eq!(
        refuse_row::<Real, _>(6, divide),
        Err(PolynomialProofError::StorageUnavailable)
    );
    assert_eq!(
        refuse_row::<Real, _>(5, divide),
        Err(PolynomialProofError::StorageUnavailable)
    );
    assert_eq!(gcd().unwrap(), Some(right.clone()));
    assert_eq!(divide().unwrap(), Some(ints(&[0, 0, 0, 0, 1])));
    let sources = [sqrt2()];
    let numerator = on_axis(2, 0, left);
    let denominator = on_axis(2, 0, right);
    let ratio = || hypersolve::represented_tensor_ratio(&numerator, &denominator, &sources);
    assert_eq!(
        refuse_row::<Real, _>(5, ratio),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    let Classification::Decided(value) = ratio() else {
        panic!("missing fourth power")
    };
    support::assert_selects_root_of(&value, &Real::from(4), &[-4, 1]);
}

/// For x⁶−1 and x⁵−1 the only common root in (0,2) is 1.
/// The degree-five local polynomial is specialized and then
/// imported again as the first rational subresultant.
#[test]
fn ratio_relation_subresultant_import() {
    use hypersolve::{
        AlgebraicFiberRootCountStatus, BivariatePolynomial, CurveResultantParameter,
        count_bivariate_common_fiber_roots_at_algebraic_parameter,
    };
    let first = BivariatePolynomial::new(vec![ints(&[-1, 0, 0, 0, 0, 0, 1])]);
    let second = BivariatePolynomial::new(vec![ints(&[-1, 0, 0, 0, 0, 1])]);
    let root = sqrt2();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let count = || {
            count_bivariate_common_fiber_roots_at_algebraic_parameter(
                &first,
                &second,
                CurveResultantParameter::First,
                &root,
                &Real::zero(),
                &Real::from(2),
                policy,
            )
        };
        for skip in 0..2 {
            let refused = refuse_matching_row::<Vec<Real>, _>(12, skip, count);
            assert_eq!(
                refused.status,
                AlgebraicFiberRootCountStatus::StorageUnavailable
            );
            assert_eq!(refused.distinct_root_count, None);
        }
        let retry = count();
        assert_eq!(retry.status, AlgebraicFiberRootCountStatus::Counted);
        assert_eq!(retry.distinct_root_count, Some(1));
        assert_eq!(retry.certainty, hyperlimit::Certainty::Exact);
    }
}

/// The derivative of x⁶−1 needs six local coefficients before
/// Sturm replay can count the two distinct roots in (−2,2).
#[test]
fn ratio_relation_sturm_derivative() {
    use hypersolve::{
        AlgebraicFiberRootCountStatus, BivariatePolynomial, CurveResultantParameter,
        count_bivariate_fiber_roots_at_algebraic_parameter,
    };
    let first = BivariatePolynomial::new(vec![ints(&[-1, 0, 0, 0, 0, 0, 1])]);
    let root = sqrt2();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let count = || {
            count_bivariate_fiber_roots_at_algebraic_parameter(
                &first,
                CurveResultantParameter::First,
                &root,
                &Real::from(-2),
                &Real::from(2),
                policy,
            )
        };
        let refused = refuse_row::<Vec<Real>, _>(12, count);
        assert_eq!(
            refused.status,
            AlgebraicFiberRootCountStatus::StorageUnavailable
        );
        assert_eq!(refused.distinct_root_count, None);
        // The final Sturm row is constant. Refuse its numerator
        // at the upper endpoint after evaluating the lower endpoint.
        let stopped = refuse_final_row::<Real, _>(1, count);
        assert_eq!(
            stopped.status,
            AlgebraicFiberRootCountStatus::StorageUnavailable
        );
        assert_eq!(stopped.distinct_root_count, None);
        let retry = count();
        assert_eq!(retry.status, AlgebraicFiberRootCountStatus::Counted);
        assert_eq!(retry.distinct_root_count, Some(2));
        assert_eq!(retry.certainty, hyperlimit::Certainty::Exact);
        #[cfg(feature = "dispatch-trace")]
        check_quotient_dispatch(count, 2, 54, 3);
    }
}

/// A ragged 1 + t⁶u grid forces a seven-row result even for a
/// constant multiplier. No operation may truncate the last term.
#[test]
fn checked_bivariate_rows() {
    use hypersolve::{BivariatePolynomial, CurveResultantParameter};
    let mut rows = vec![vec![]; 7];
    rows[0] = ints(&[1]);
    rows[6] = ints(&[0, 1]);
    let p = BivariatePolynomial::new(rows);
    let one = BivariatePolynomial::new(vec![ints(&[1])]);
    let derivative = || p.partial_derivative(CurveResultantParameter::Second);
    assert!(refuse_row::<Vec<Real>, _>(7, || p.sum(&one)).is_err());
    assert!(refuse_row::<Vec<Real>, _>(7, || p.difference(&one)).is_err());
    assert!(refuse_row::<Vec<Real>, _>(7, || p.product(&one)).is_err());
    assert!(refuse_row::<Vec<Real>, _>(7, derivative).is_err());
    for (grid, constant) in [
        (p.sum(&one).unwrap(), 2),
        (p.difference(&one).unwrap(), 0),
        (p.product(&one).unwrap(), 1),
    ] {
        let mut expected = vec![ints(&[0, 0]); 7];
        expected[0][0] = constant.into();
        expected[6][1] = Real::one();
        assert_eq!(grid.coefficients, expected);
    }
    let mut expected = vec![vec![]; 7];
    expected[6] = ints(&[1]);
    assert_eq!(derivative().unwrap().coefficients, expected);
    assert!(
        p.product(&BivariatePolynomial::new(vec![vec![]]))
            .unwrap()
            .coefficients
            .is_empty()
    );
}

/// The factor t + u³ divides t² − u⁶ with quotient t − u³.
/// Reject the divisor and dividend copies independently. A perturbed
/// constant or a zero divisor cannot certify incidence.
#[test]
fn ratio_relation_multiple_proof() {
    use hypersolve::BivariatePolynomial;
    let factor = BivariatePolynomial::new(vec![ints(&[0, 0, 0, 1]), ints(&[1])]);
    let mut product =
        BivariatePolynomial::new(vec![ints(&[0, 0, 0, 0, 0, 0, -1]), vec![], ints(&[1])]);
    let proof = || product.certify_multiple_of(&factor);
    let token = hypersolve::work_budget::CancellationToken::new();
    token.cancel();
    let cancelled = hypersolve::work_budget::with_cancellable_budget(
        hypersolve::work_budget::WorkBudget::UNLIMITED,
        &token,
        || {
            assert_eq!(
                product.exact_quotient(&factor),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
            assert_eq!(
                proof(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        },
    );
    assert_eq!(
        cancelled.result.unwrap_err().kind(),
        hypersolve::work_budget::WorkKind::Cancellation
    );
    for slots in [4, 7] {
        assert_eq!(
            refuse_row::<Real, _>(slots, || product.exact_quotient(&factor)),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(
            refuse_row::<Real, _>(slots, proof),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(
            refuse_final_row::<Real, _>(slots, || product.exact_quotient(&factor)),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
    }
    assert_eq!(proof(), Classification::Decided(()));
    let quotient = BivariatePolynomial::new(vec![ints(&[0, 0, 0, -1]), ints(&[1])]);
    assert_eq!(
        product.exact_quotient(&factor),
        Classification::Decided(quotient.clone())
    );
    assert_eq!(
        factor.product(&quotient).unwrap().coefficients,
        vec![
            ints(&[0, 0, 0, 0, 0, 0, -1]),
            ints(&[0, 0, 0, 0, 0, 0, 0]),
            ints(&[1, 0, 0, 0, 0, 0, 0]),
        ]
    );
    let zero = BivariatePolynomial::new(vec![]);
    assert_eq!(
        refuse_final_row::<Real, _>(1, || zero.exact_quotient(&factor)),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(
        zero.exact_quotient(&factor),
        Classification::Decided(BivariatePolynomial::new(vec![ints(&[0])]))
    );
    assert_eq!(
        product.exact_quotient(&zero),
        Classification::Uncertain(UncertaintyReason::Predicate)
    );
    let zero_quotient = || zero.exact_quotient(&factor);
    assert_eq!(
        refuse_row::<Real, _>(1, zero_quotient),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(
        zero_quotient(),
        Classification::Decided(BivariatePolynomial::new(vec![ints(&[0])]))
    );
    assert_eq!(
        zero.certify_multiple_of(&factor),
        Classification::Decided(())
    );
    assert_eq!(
        product.certify_multiple_of(&zero),
        Classification::Uncertain(UncertaintyReason::Predicate)
    );
    product.coefficients[0][0] = Real::one();
    assert_eq!(
        product.exact_quotient(&factor),
        Classification::Uncertain(UncertaintyReason::Predicate)
    );
    assert_eq!(
        product.certify_multiple_of(&factor),
        Classification::Uncertain(UncertaintyReason::Predicate)
    );
}

/// For −x/1, reversing the interval excludes the zero at the old
/// lower bound. A refused proof must stop the tensor fallback.
#[test]
fn refused_ratio_ownership_stops_elimination() {
    let sources = [support::root(
        &[0, -2, 0, 0, 0, 0, 1],
        Real::zero(),
        Real::from(2),
    )];
    let numerator = on_axis(2, 0, ints(&[0, -1]));
    let denominator = on_axis(2, 0, ints(&[1]));
    let run = || hypersolve::represented_tensor_ratio(&numerator, &denominator, &sources);
    assert_eq!(
        refuse_row::<&hyperreal::Rational, _>(7, run),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    let Classification::Decided(image) = run() else {
        panic!("lost the negative fifth root on retry")
    };
    support::assert_selects_root_of(
        &image,
        &-Real::from(2).root_n(5).unwrap(),
        &[2, 0, 0, 0, 0, 1],
    );
}

/// The active source list is required even for y(y−√2) = 0.
/// Only zero lies within a quarter of the origin.
#[test]
fn refused_tensor_image_source_list() {
    use hypersolve::{
        AlgebraicRootRepresentation, AlgebraicTensorImageStatus, IsolatedRootInterval,
        represent_algebraic_tensor_image,
    };
    let sources = [sqrt2()];
    let x = on_axis(2, 0, ints(&[0, 1]));
    let y = on_axis(2, 1, ints(&[0, 1]));
    let relation = y.multiply(&y.subtract(&x).unwrap()).unwrap();
    let quarter = (Real::one() / Real::from(4)).unwrap();
    let interval = IsolatedRootInterval {
        lower: -quarter.clone(),
        upper: quarter,
        exact_root: None,
        distinct_root_count: 1,
    };
    let run = || represent_algebraic_tensor_image(&relation, &sources, &interval);
    let report = refuse_row::<&AlgebraicRootRepresentation, _>(1, run);
    assert_eq!(
        report.status,
        AlgebraicTensorImageStatus::StorageUnavailable
    );
    assert!(report.representation.is_none());
    let retry = run();
    assert_eq!(retry.status, AlgebraicTensorImageStatus::Transformed);
    let selected = retry.representation.unwrap();
    assert_eq!(selected.interval.exact_root, Some(Real::zero()));
    assert_eq!(selected.polynomial_coefficients, ints(&[0, 1]));
}

/// Compare the successful rational Sturm, common endpoint and direct
/// quadratic proofs against the parent revision's predicate paths.
#[cfg(feature = "dispatch-trace")]
#[test]
fn refinement_dispatch_counts() {
    use hyperreal::dispatch_trace;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (p, upper, comparisons, scales) in [
            (ints(&[4, 0, -4, 0, 1]), 2, 15, 1),
            (ints(&[0, 0, 1, -2, 1]), 1, 15, 1),
            (ints(&[-2, 0, 0, 0, 0, 0, 1]), 2, 9, 1),
            (ints(&[-2, 0, 1]), 2, 5, 0),
        ] {
            dispatch_trace::reset();
            let refined = dispatch_trace::with_recording(|| refine_positive(&p, upper, policy));
            let trace = dispatch_trace::take_trace();
            assert!(refined.refined_interval.is_some());
            assert_eq!(
                trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                comparisons
            );
            assert_eq!(
                trace.path_count("rational", "common-scale", "primitive-bigint-ratio"),
                scales
            );
        }
    }
}

/// At the selected fifth root of two the denominator x−1 is positive.
/// A refused common-root proof cannot cache a pole in the field.
#[test]
fn refused_field_denominator_retries_in_same_field() {
    use hypersolve::algebraic_fiber::{AlgebraicField, AlgebraicFieldError};
    let root = support::root(&[0, -2, 0, 0, 0, 0, 1], Real::zero(), Real::from(2));
    let mut field = AlgebraicField::new(&root).unwrap();
    let mut inverse = || field.rational_function(&root, ints(&[1]), ints(&[-1, 1]));
    assert_eq!(
        refuse_row::<&hyperreal::Rational, _>(7, &mut inverse).err(),
        Some(AlgebraicFieldError::StorageUnavailable)
    );
    let value = inverse().unwrap();
    assert_eq!(field.sign(&value), Ok(std::cmp::Ordering::Greater));
    let factor = field
        .rational_function(&root, ints(&[-1, 1]), ints(&[1]))
        .unwrap();
    let product = field.multiply(&value, &factor).unwrap();
    let residual = field
        .subtract(&product, &field.constant(Real::one()).unwrap())
        .unwrap();
    assert_eq!(field.sign(&residual), Ok(std::cmp::Ordering::Equal));
}

/// The only common root of x(x⁵−2) and x⁵−2 in (1,2] is the positive
/// fifth root of two. A rejected proof must not start a refinement.
#[test]
fn refused_shared_root_comparison() {
    use hypersolve::{
        AlgebraicRootComparisonStatus as Status, AlgebraicRootRefinementComparisonConfig,
        compare_algebraic_root_representations_by_difference,
    };
    let left = support::root(&[0, -2, 0, 0, 0, 0, 1], Real::zero(), Real::from(2));
    let right = support::root(&[-2, 0, 0, 0, 0, 1], Real::one(), Real::from(2));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || {
            compare_algebraic_root_representations_by_difference(
                &left,
                &right,
                AlgebraicRootRefinementComparisonConfig {
                    policy,
                    ..Default::default()
                },
            )
        };
        let report = refuse_row::<&hyperreal::Rational, _>(7, run);
        assert_eq!(report.comparison.status, Status::StorageUnavailable);
        assert_eq!(report.comparison.ordering, None);
        assert_eq!(report.refinement.comparison, report.comparison);
        assert_eq!(report.refinement.refinement_rounds, 0);
        assert!(report.refinement.left_refinements.is_empty());
        assert!(report.refinement.right_refinements.is_empty());
        assert_eq!(report.refinement.refined_left.as_ref(), &left);
        assert_eq!(report.refinement.refined_right.as_ref(), &right);
        assert!(report.difference.is_none());
        let retry = run();
        assert_eq!(retry.comparison.status, Status::Compared);
        assert_eq!(retry.comparison.ordering, Some(std::cmp::Ordering::Equal));
        assert_eq!(retry.refinement.refinement_rounds, 0);
        assert!(retry.difference.is_none());
    }
}

/// A stopped scope cannot publish even known equality or separated
/// bounds. The shifted pair needs the translation proof after overlap.
/// All three orders cost zero bisections on an unexhausted retry.
#[test]
fn root_comparison_stops_before_direct_order() {
    use hypersolve::{
        AlgebraicRootComparisonStatus as Status, AlgebraicRootRefinementComparisonConfig as Config,
        compare_algebraic_root_representations as direct,
        compare_algebraic_root_representations_by_difference as difference,
        compare_algebraic_root_representations_with_refinement as refine,
        work_budget::{
            CancellationToken, WorkBudget, WorkKind, consume, with_budget, with_cancellable_budget,
        },
    };
    use std::cmp::Ordering::{Equal, Less};
    use support::{int, root};
    let left = root(&[-2, 0, 0, 0, 0, 0, 1], int(1), int(2));
    let shift = root(&[-127, -12, 60, -160, 240, -192, 64], int(1), int(2));
    let twice = root(&[-128, 0, 0, 0, 0, 0, 1], int(2), int(3));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let config = Config {
            policy,
            max_refinement_rounds: 0,
            ..Default::default()
        };
        for (right, expected, order) in [
            (&left, Status::SameRepresentation, Equal),
            (&shift, Status::OverlappingIntervals, Less),
            (&twice, Status::Compared, Less),
        ] {
            let check = || {
                let initial = direct(&left, right, policy);
                let refined = refine(&left, right, config.clone());
                let report = difference(&left, right, config.clone());
                for comparison in [
                    &initial,
                    &refined.comparison,
                    &report.refinement.comparison,
                    &report.comparison,
                ] {
                    assert_eq!(comparison.status, Status::BudgetExhausted);
                    assert_eq!(comparison.ordering, None);
                }
                for history in [&refined, &report.refinement] {
                    assert_eq!(history.refinement_rounds, 0);
                    assert!(
                        history.left_refinements.is_empty() && history.right_refinements.is_empty()
                    );
                    assert!(std::ptr::eq(history.refined_left.as_ref(), &left));
                    assert!(std::ptr::eq(history.refined_right.as_ref(), right));
                }
                assert!(report.difference.is_none());
            };
            let denied = with_budget(WorkBudget::ZERO, || {
                consume(WorkKind::RootRefinement, 1).unwrap_err();
                check();
            });
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
            let token = CancellationToken::new();
            let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                token.cancel();
                check();
            });
            assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
            with_budget(WorkBudget::ZERO, || {
                let initial = direct(&left, right, policy);
                assert_eq!(initial.status, expected);
                assert_eq!(
                    initial.ordering,
                    (expected != Status::OverlappingIntervals).then_some(order)
                );
                assert_eq!(refine(&left, right, config.clone()).comparison, initial);
                assert_eq!(
                    difference(&left, right, config.clone()).comparison.ordering,
                    Some(order)
                );
            })
            .result
            .unwrap();
        }
    }
}

/// One bisection of each bracket at 3/2 separates the sixth root of
/// two from its translate by 1/2. A denied left step must leave the
/// right history empty. A denied right step preserves the left bracket.
#[test]
fn root_comparison_stops_at_the_first_denied_step() {
    use hypersolve::{
        AlgebraicRootComparisonStatus as Status, AlgebraicRootRefinementComparisonConfig,
        compare_algebraic_root_representations_by_difference,
        work_budget::{WorkBudget, WorkKind, with_budget},
    };
    use support::{int, q, root};
    let left = root(&[-2, 0, 0, 0, 0, 0, 1], int(1), int(2));
    let right = root(&[-127, -12, 60, -160, 240, -192, 64], int(1), int(2));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || {
            compare_algebraic_root_representations_by_difference(
                &left,
                &right,
                AlgebraicRootRefinementComparisonConfig {
                    policy,
                    steps_per_round: 1,
                    max_refinement_rounds: 1,
                },
            )
        };
        for refinements in [0, 1] {
            let stopped = with_budget(
                WorkBudget {
                    refinements,
                    promotions: 0,
                },
                || {
                    let report = run();
                    let history = report.refinement;
                    assert_eq!(report.comparison.status, Status::BudgetExhausted);
                    assert_eq!(history.comparison, report.comparison);
                    assert!(report.comparison.ordering.is_none() && report.difference.is_none());
                    assert_eq!(history.refinement_rounds, 1);
                    assert_eq!(history.left_refinements.len(), 1);
                    assert_eq!(history.right_refinements.len(), refinements);
                    assert_eq!(history.refined_right.as_ref(), &right);
                    let last = if refinements == 0 {
                        assert_eq!(history.refined_left.as_ref(), &left);
                        &history.left_refinements[0]
                    } else {
                        assert_eq!(history.refined_left.interval.upper, q(3, 2));
                        assert_eq!(history.left_refinements[0].refinement_steps, 1);
                        &history.right_refinements[0]
                    };
                    assert_eq!(
                        last.status,
                        hypersolve::IsolatedRootRefinementStatus::BudgetExhausted
                    );
                    assert_eq!(last.refinement_steps, 0);
                    assert!(last.refined_interval.is_none());
                },
            );
            assert_eq!(stopped.usage.refinements, refinements);
            assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::RootRefinement);
        }
        let retry = with_budget(
            WorkBudget {
                refinements: 2,
                promotions: 0,
            },
            run,
        );
        assert_eq!(retry.usage.refinements, 2);
        let report = retry.result.unwrap();
        assert_eq!(report.comparison.ordering, Some(std::cmp::Ordering::Less));
        assert_eq!(report.refinement.refined_left.interval.upper, q(3, 2));
        assert_eq!(report.refinement.refined_right.interval.lower, q(3, 2));
        assert!(report.difference.is_none());
    }
}

/// With no bisection rounds the order of ∛2 and √2 requires an
/// arithmetic image. A denied promotion must preserve the earlier
/// overlap and the stopped subtraction without publishing an order.
#[test]
fn root_comparison_reports_denied_difference() {
    use hypersolve::{
        AlgebraicRootArithmeticStatus as Arithmetic, AlgebraicRootComparisonStatus as Status,
        AlgebraicRootRefinementComparisonConfig,
        compare_algebraic_root_representations_by_difference,
        work_budget::{WorkBudget, WorkKind, with_budget},
    };
    let left = support::cbrt2();
    let right = sqrt2();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || {
            compare_algebraic_root_representations_by_difference(
                &left,
                &right,
                AlgebraicRootRefinementComparisonConfig {
                    policy,
                    max_refinement_rounds: 0,
                    ..Default::default()
                },
            )
        };
        let denied = with_budget(WorkBudget::ZERO, || {
            let report = run();
            assert_eq!(
                report.refinement.comparison.status,
                Status::OverlappingIntervals
            );
            assert_eq!(report.comparison.status, Status::BudgetExhausted);
            assert!(report.comparison.ordering.is_none());
            let difference = report.difference.unwrap();
            assert_eq!(difference.status, Arithmetic::BudgetExhausted);
            assert!(
                difference.exact_result.is_none() && difference.result_representation.is_none()
            );
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        let retry = with_budget(
            WorkBudget {
                refinements: 2,
                promotions: 1,
            },
            run,
        )
        .result
        .unwrap();
        assert_eq!(retry.comparison.ordering, Some(std::cmp::Ordering::Less));
        assert_eq!(
            retry.difference.unwrap().status,
            Arithmetic::ComputedRepresentation
        );
    }
}

/// Neither the field's own generator nor a cold or cached copy of
/// √2 selected from a cubic may bypass a prior scope refusal.
#[test]
fn root_comparison_stops_cached_transport() {
    use hypersolve::{
        algebraic_fiber::{AlgebraicField, AlgebraicFieldError},
        work_budget::{WorkBudget, WorkKind, consume, with_budget},
    };
    let source = sqrt2();
    let other = support::sqrt2_from_cubic();
    let mut field = AlgebraicField::new(&source).unwrap();
    for root in [&source, &other] {
        for _ in 0..2 {
            let mut query = || field.rational_function(root, ints(&[0, 1]), ints(&[1]));
            let denied = with_budget(WorkBudget::ZERO, || {
                consume(WorkKind::RootRefinement, 1).unwrap_err();
                assert!(matches!(query(), Err(AlgebraicFieldError::BudgetExhausted)));
            });
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
            let value = query().unwrap();
            assert_eq!(value.coefficients(), (ints(&[0, 1]).as_slice(), None));
            assert_eq!(value.selected_root(), &source);
        }
    }
}

/// Refuse the transformed polynomial and the first common-root copy.
/// Translating by 1/2 gives a difference of −1/2. Doubling needs the
/// centered coefficient proof because translation alone cannot certify it.
#[test]
fn affine_proof_storage_and_retry() {
    use hypersolve::{algebraic_root_affine_relation, translated_algebraic_root_difference};
    use support::{int, q, root};
    let left = root(&[-2, 0, 0, 0, 0, 0, 1], int(1), int(2));
    let shifted = root(&[-127, -12, 60, -160, 240, -192, 64], int(1), int(2));
    let twice = root(&[-128, 0, 0, 0, 0, 0, 1], int(2), int(3));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let translate = || translated_algebraic_root_difference(&left, &shifted, policy);
        for skip in [0, 1] {
            assert_eq!(
                refuse_matching_row::<Real, _>(7, skip, translate),
                Err(UncertaintyReason::StorageUnavailable)
            );
        }
        assert_eq!(translate(), Ok(Some(q(-1, 2))));
        assert_eq!(
            translated_algebraic_root_difference(&left, &twice, policy),
            Ok(None)
        );
    }
    let scale = || algebraic_root_affine_relation(&left, &twice);
    for skip in [0, 1] {
        assert_eq!(
            refuse_matching_row::<Real, _>(7, skip, scale),
            Err(UncertaintyReason::StorageUnavailable)
        );
    }
    let relation = scale().unwrap().unwrap();
    assert_eq!((relation.scale, relation.offset), (int(2), int(0)));
}

/// A prior denial or cancellation stops even a degree mismatch before
/// reporting a missing certificate. Zero available units alone still
/// permit a direct, uncharged identity proof on the same source.
#[test]
fn affine_proof_work_stops_before_candidate_selection() {
    use hypersolve::{
        algebraic_root_affine_relation, translated_algebraic_root_difference,
        work_budget::{
            CancellationToken, WorkBudget, WorkKind, consume, with_budget, with_cancellable_budget,
        },
    };
    use support::{int, root};
    let left = root(&[-2, 0, 1], int(1), int(2));
    let cubic = root(&[-2, 0, 0, 1], int(1), int(2));
    let translate =
        |other| translated_algebraic_root_difference(&left, other, PredicatePolicy::STRICT);
    let affine = |other| algebraic_root_affine_relation(&left, other);
    let check = || {
        for other in [&left, &cubic] {
            assert_eq!(translate(other), Err(UncertaintyReason::BudgetExhausted));
            assert_eq!(affine(other), Err(UncertaintyReason::BudgetExhausted));
        }
    };
    let denied = with_budget(WorkBudget::ZERO, || {
        assert!(consume(WorkKind::RootRefinement, 1).is_err());
        check();
    });
    assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
    let token = CancellationToken::new();
    let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        token.cancel();
        check();
    });
    assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
    with_budget(WorkBudget::ZERO, || {
        assert_eq!(translate(&cubic), Ok(None));
        assert_eq!(affine(&cubic), Ok(None));
        assert_eq!(translate(&left), Ok(Some(int(0))));
        let identity = affine(&left).unwrap().unwrap();
        assert_eq!((identity.scale, identity.offset), (int(1), int(0)));
    })
    .result
    .unwrap();
}

/// The second polynomial is 64((x−1/2)⁶−2). After checking the two
/// independent rows, the translated selection needs a fresh proof.
#[test]
fn refused_translation_proof() {
    use hypersolve::{
        AlgebraicRootComparisonStatus as Status, AlgebraicRootRefinementComparisonConfig,
        compare_algebraic_root_representations_by_difference,
    };
    let left = support::root(&[-2, 0, 0, 0, 0, 0, 1], Real::one(), Real::from(2));
    let right = support::root(
        &[-127, -12, 60, -160, 240, -192, 64],
        Real::one(),
        Real::from(2),
    );
    let run = || {
        compare_algebraic_root_representations_by_difference(
            &left,
            &right,
            AlgebraicRootRefinementComparisonConfig {
                max_refinement_rounds: 0,
                ..Default::default()
            },
        )
    };
    // Two input copies for the first GCD and two retained isolators
    // precede the affine result row and the common-root proof copy.
    for skip in [4, 5] {
        let report = refuse_matching_row::<Real, _>(7, skip, run);
        assert_eq!(report.comparison.status, Status::StorageUnavailable);
        assert_eq!(report.comparison.ordering, None);
        assert!(report.difference.is_none());
        assert_eq!(
            report.refinement.comparison.status,
            Status::OverlappingIntervals
        );
        assert_eq!(report.refinement.refined_left.as_ref(), &left);
        assert_eq!(report.refinement.refined_right.as_ref(), &right);
    }
    let retry = run();
    assert_eq!(retry.comparison.ordering, Some(std::cmp::Ordering::Less));
    assert_eq!(
        retry.difference.unwrap().exact_result,
        Some(support::q(-1, 2))
    );
}

/// Repeating failed transport must still attempt the same proof. Once
/// admitted, the foreign generator is either the original or twice it.
#[test]
fn refused_parameter_transport() {
    use hypersolve::algebraic_fiber::{AlgebraicField, AlgebraicFieldError};
    let source = support::root(&[-2, 0, 0, 0, 0, 0, 1], Real::one(), Real::from(2));
    for (n, leading, scale) in [(4, 2, 1), (128, 1, 2)] {
        let target = support::root(
            &[-n, 0, 0, 0, 0, 0, leading],
            Real::from(scale),
            Real::from(scale + 1),
        );
        let mut field = AlgebraicField::new(&source).unwrap();
        let mut run = || field.rational_function(&target, ints(&[0, 1]), ints(&[1]));
        for _ in 0..2 {
            assert_eq!(
                refuse_row::<&hyperreal::Rational, _>(7, &mut run).err(),
                Some(AlgebraicFieldError::StorageUnavailable)
            );
        }
        let value = run().unwrap();
        let expected = field
            .rational_function(&source, ints(&[0, scale]), ints(&[1]))
            .unwrap();
        let residual = field.subtract(&value, &expected).unwrap();
        assert_eq!(field.sign(&residual), Ok(std::cmp::Ordering::Equal));
    }
}

/// Non-nested intervals for x⁶−2 select the same positive root. Neither
/// contains the other, so even equal polynomials require a root count.
#[test]
fn refused_shared_sturm_chain() {
    use hypersolve::{
        AlgebraicRootComparisonStatus as Status,
        compare_algebraic_root_representations_by_difference,
    };
    let p = [-2, 0, 0, 0, 0, 0, 1];
    let left = support::root(&p, Real::zero(), Real::from(2));
    let right = support::root(&p, Real::one(), Real::from(3));
    let run =
        || compare_algebraic_root_representations_by_difference(&left, &right, Default::default());
    // Refuse the common carrier and the primitive rows for normalization,
    // the derivative GCD and the Sturm chain in turn.
    for report in [
        refuse_row::<Real, _>(7, run),
        refuse_row::<num::BigInt, _>(7, run),
        refuse_matching_row::<num::BigInt, _>(7, 1, run),
        refuse_matching_row::<num::BigInt, _>(7, 2, run),
    ] {
        assert_eq!(report.comparison.status, Status::StorageUnavailable);
        assert_eq!(report.comparison.ordering, None);
        assert_eq!(report.refinement.refinement_rounds, 0);
        assert!(report.difference.is_none());
    }
    let retry = run();
    assert_eq!(retry.comparison.ordering, Some(std::cmp::Ordering::Equal));
    assert_eq!(retry.refinement.refinement_rounds, 0);
}

/// For a⁶ = 2 and b⁶ = 128 with both selections positive, b = 2a.
/// Refused affine evidence must not leave two independent generators.
#[test]
fn refused_affine_axis_identification() {
    use hypersolve::{
        AlgebraicTensorImageStatus as Status, IsolatedRootInterval,
        dense_substitute_affinely_related_sources, represent_algebraic_tensor_image,
        represented_affine_coordinate, represented_tensor_coordinates,
    };
    let a = support::root(&[-2, 0, 0, 0, 0, 0, 1], Real::one(), Real::from(2));
    let b = support::root(&[-128, 0, 0, 0, 0, 0, 1], Real::from(2), Real::from(3));
    let sources = [a, b];
    let coordinate = || {
        represented_affine_coordinate(
            &[(&sources[0], &Real::from(-2)), (&sources[1], &Real::one())],
            &Real::zero(),
        )
    };
    assert_eq!(
        refuse_row::<hyperreal::Rational, _>(7, coordinate),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    let Classification::Decided(point) = coordinate() else {
        panic!("expected the exact affine cancellation")
    };
    assert_eq!(point.interval.exact_root, Some(Real::zero()));
    let relation = || hypersolve::represented_affine_relation(&sources[0], &sources[1]);
    assert_eq!(
        refuse_row::<hyperreal::Rational, _>(7, relation),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(
        relation(),
        Classification::Decided(Some(hypersolve::AlgebraicRootAffineRelation {
            scale: Real::from(2),
            offset: Real::zero()
        }))
    );
    let typed = || represented_tensor_coordinates(&sources);
    assert_eq!(
        refuse_row::<hyperreal::Rational, _>(7, typed),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(support::decided(typed()).0, sources[..1]);
    assert_eq!(
        refuse_row::<hyperreal::Rational, _>(7, typed),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(
        typed(),
        Classification::Decided((
            vec![sources[0].clone()],
            vec![on_axis(2, 0, ints(&[0, 1])), on_axis(2, 0, ints(&[0, 2]))]
        ))
    );
    let residual = on_axis(2, 1, ints(&[0, 1]))
        .subtract(&on_axis(2, 0, ints(&[0, 2])))
        .unwrap();
    let collapse = || dense_substitute_affinely_related_sources(residual.clone(), &sources);
    assert_eq!(
        refuse_row::<hyperreal::Rational, _>(7, collapse),
        Err(UncertaintyReason::StorageUnavailable)
    );
    let (zero, retained) = collapse().unwrap();
    assert_eq!(retained, sources[..1]);
    assert_eq!(zero, on_axis(1, 0, ints(&[0, 0, 0])));
    let z = on_axis(3, 2, ints(&[0, 1]));
    let relation = z
        .add(&on_axis(3, 0, ints(&[0, 2])))
        .unwrap()
        .subtract(&on_axis(3, 1, ints(&[0, 1])))
        .unwrap();
    let interval = IsolatedRootInterval {
        lower: Real::from(-1),
        upper: Real::one(),
        distinct_root_count: 1,
        exact_root: None,
    };
    let image = || represent_algebraic_tensor_image(&relation, &sources, &interval);
    let report = refuse_row::<hyperreal::Rational, _>(7, image);
    assert_eq!(report.status, Status::StorageUnavailable);
    assert_eq!(report.elimination_count, 0);
    assert!(report.failed_elimination.is_none());
    assert!(report.representation.is_none());
    let retry = image();
    assert_eq!(retry.status, Status::Transformed);
    assert_eq!(retry.elimination_count, 2);
    assert_eq!(
        retry.representation.unwrap().interval.exact_root,
        Some(Real::zero())
    );
}

/// Substitution y = 2x maps the positive sixth root of two to the
/// positive sixth root of 128. A nonrational offset uses the real row.
#[test]
fn refused_affine_horner_rows() {
    use hypersolve::{
        AlgebraicRootAffineTransformStatus as Status, transform_algebraic_root_affine,
    };
    let source = support::root(&[-2, 0, 0, 0, 0, 0, 1], Real::one(), Real::from(2));
    let run = || {
        transform_algebraic_root_affine(
            &source,
            Real::from(2),
            Real::zero(),
            PredicatePolicy::STRICT,
        )
    };
    let radical = Real::from(2).sqrt().unwrap();
    let shift = || {
        transform_algebraic_root_affine(
            &source,
            Real::one(),
            radical.clone(),
            PredicatePolicy::STRICT,
        )
    };
    for report in [
        refuse_row::<hyperreal::Rational, _>(7, run),
        refuse_row::<Real, _>(7, run),
        refuse_row::<Real, _>(7, shift),
    ] {
        assert_eq!(report.status, Status::StorageUnavailable);
        assert!(report.representation.is_none());
    }
    let retry = run().representation.unwrap();
    assert_eq!(
        retry.polynomial_coefficients,
        ints(&[-128, 0, 0, 0, 0, 0, 1])
    );
    assert_eq!(retry.interval.lower, Real::from(2));
    assert_eq!(retry.interval.upper, Real::from(4));
    let translated = shift().representation.unwrap();
    assert_eq!(translated.polynomial_coefficients[6], Real::one());
    assert_eq!(
        translated.polynomial_coefficients[5],
        Real::from(-6) * radical
    );
}

/// Pin the exact comparison and primitive-row counts for overlapping
/// selections, a translated difference, both affine scale branches
/// and a shared basis consumed by a pair of vector products.
/// Both caller policies must stay on their certified stages.
#[cfg(feature = "dispatch-trace")]
#[test]
fn shared_root_dispatch_counts() {
    use hyperreal::dispatch_trace;
    use hypersolve::{
        AlgebraicRootRefinementComparisonConfig, algebraic_root_affine_relation,
        compare_algebraic_root_representations_by_difference,
    };
    use std::cmp::Ordering::{Equal, Less};
    use support::{int, root};
    let p = [-2, 0, 0, 0, 0, 0, 1];
    let base = root(&p, int(1), int(2));
    let other = root(&[0, -2, 0, 0, 0, 0, 1], int(0), int(2));
    let fifth = root(&[-2, 0, 0, 0, 0, 1], int(1), int(2));
    let shift = root(&[-127, -12, 60, -160, 240, -192, 64], int(1), int(2));
    let twice = root(&[-128, 0, 0, 0, 0, 0, 1], int(2), int(3));
    let negative = root(&p, int(-2), int(-1));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        dispatch_trace::reset();
        let translation = dispatch_trace::with_recording(|| {
            hypersolve::translated_algebraic_root_difference(&base, &shift, policy)
        });
        let trace = dispatch_trace::take_trace();
        assert_eq!(translation, Ok(Some(support::q(-1, 2))));
        assert_eq!(
            trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
            15
        );
        assert_eq!(
            trace.path_count("rational", "common-scale", "primitive-bigint-ratio"),
            6
        );
        for (left, right, rounds, expected, comparisons, rows) in [
            (&other, &fifth, 16, Equal, 11, 6),
            (&base, &base, 0, Equal, 0, 0),
            (&base, &twice, 0, Less, 0, 0),
            (&base, &shift, 0, Less, 19, 8),
            (&base, &shift, 1, Less, 14, 2),
            (&base, &fifth, 16, Less, 34, 2),
        ] {
            dispatch_trace::reset();
            let result = dispatch_trace::with_recording(|| {
                compare_algebraic_root_representations_by_difference(
                    left,
                    right,
                    AlgebraicRootRefinementComparisonConfig {
                        policy,
                        max_refinement_rounds: rounds,
                        steps_per_round: 1,
                    },
                )
            });
            let trace = dispatch_trace::take_trace();
            assert_eq!(result.comparison.ordering, Some(expected));
            assert_eq!(
                trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                comparisons
            );
            assert_eq!(
                trace.path_count("rational", "common-scale", "primitive-bigint-ratio"),
                rows
            );
        }
    }
    for (right, scale, comparisons) in [(&twice, 2, 13), (&negative, -1, 18)] {
        dispatch_trace::reset();
        let relation =
            dispatch_trace::with_recording(|| algebraic_root_affine_relation(&base, right))
                .unwrap()
                .unwrap();
        let trace = dispatch_trace::take_trace();
        assert_eq!(relation.scale, int(scale));
        assert_eq!(relation.offset, Real::zero());
        assert_eq!(
            trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
            comparisons
        );
        assert_eq!(
            trace.path_count("rational", "common-scale", "primitive-bigint-ratio"),
            4
        );
    }
    let sources = [base, twice];
    dispatch_trace::reset();
    let basis =
        dispatch_trace::with_recording(|| hypersolve::represented_tensor_coordinates(&sources));
    let trace = dispatch_trace::take_trace();
    assert!(basis.is_decided());
    assert_eq!(
        trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
        13
    );
    assert_eq!(
        trace.path_count("rational", "common-scale", "primitive-bigint-ratio"),
        4
    );

    let [a, b] = sources;
    let zero = support::exact(&Real::zero());
    let first = [a, zero.clone()];
    let second = [zero, b];
    dispatch_trace::reset();
    let products = dispatch_trace::with_recording(|| {
        hypersolve::represented_vector_dot_cross(&first, &second)
    });
    let trace = dispatch_trace::take_trace();
    assert!(products.is_decided());
    assert_eq!(
        trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
        52
    );
    assert_eq!(
        trace.path_count("rational", "common-scale", "primitive-bigint-ratio"),
        28
    );
}

/// Changing only the source identifier proves identity directly. Deny
/// the first transport table allocation on two consecutive attempts,
/// then consume the exact generator in the same field.
#[test]
fn refused_transport_cache_retries() {
    use hypersolve::algebraic_fiber::{AlgebraicField, AlgebraicFieldError};
    use hypersolve::{AlgebraicRootAffineRelation, AlgebraicRootRepresentation};
    use triomphe::Arc;
    let base = sqrt2();
    let mut other = base.clone();
    other.constraint_index += 1;
    let mut field = AlgebraicField::new(&base).unwrap();
    let mut run = || field.rational_function(&other, ints(&[0, 1]), ints(&[1]));
    /// Match the shared source and optional affine proof stored by a field.
    type Entry = (
        Arc<AlgebraicRootRepresentation>,
        Option<AlgebraicRootAffineRelation>,
    );
    // Derive Vec's first capacity on this target.
    let mut entries = Vec::<Entry>::new();
    entries.try_reserve(1).unwrap();
    for _ in 0..2 {
        let failed = refuse_row::<Entry, _>(entries.capacity(), &mut run);
        assert_eq!(failed.err(), Some(AlgebraicFieldError::StorageUnavailable));
    }
    let value = run().unwrap();
    let square = field.multiply(&value, &value).unwrap();
    let residual = field
        .subtract(&square, &field.constant(Real::from(2)).unwrap())
        .unwrap();
    assert_eq!(field.sign(&residual), Ok(std::cmp::Ordering::Equal));
    assert_eq!(field.sign(&value), Ok(std::cmp::Ordering::Greater));
}

/// (x³−2)² has a single distinct root in (−1,2], the positive
/// cube root of two. A failed refinement cannot authorize another exact sign query.
#[test]
fn refused_strict_sign() {
    let value = support::root(&[4, 0, 0, -4, 0, 0, 1], Real::from(-1), Real::from(2));
    let sign = || hypersolve::represented_strict_sign(&value);
    assert_eq!(
        refuse_row::<&hyperreal::Rational, _>(7, sign),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(sign(), Classification::Decided(RealSign::Positive));
}

/// A refused proof is independent of terminal permission. The sign remains
/// unavailable and no approximation is consumed before a fresh exact retry.
#[test]
fn refused_policy_sign() {
    use support::{Mode, Policy};
    let value = support::root(&[4, 0, 0, -4, 0, 0, 1], Real::from(-1), Real::from(2));
    for mode in [
        Mode::Strict,
        Mode::StrictPassOfApproximate,
        Mode::Approximate,
    ] {
        let policy = Policy::new(mode);
        let sign = || hypersolve::represented_policy_sign(&value, &policy);
        assert_eq!(
            refuse_row::<&hyperreal::Rational, _>(7, sign),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(sign(), Classification::Decided(RealSign::Positive));
        assert_eq!(policy.observed.get(), 0);
    }
}

/// The repeated cube root of two exceeds one. A failed refinement may not be replaced
/// by constructing and signing a translated copy.
#[test]
fn refused_scalar_order() {
    use support::{Mode, Policy};
    let value = support::root(&[4, 0, 0, -4, 0, 0, 1], Real::zero(), Real::from(2));
    let one = support::exact(&Real::one());
    let compare = || hypersolve::represented_order(&value, &one);
    let identify = || hypersolve::represented_affine_relation(&value, &one);
    assert_eq!(
        refuse_row::<&hyperreal::Rational, _>(7, compare),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(
        refuse_row::<&hyperreal::Rational, _>(7, identify),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(
        compare(),
        Classification::Decided(std::cmp::Ordering::Greater)
    );
    assert_eq!(identify(), Classification::Decided(None));
    for mode in [
        Mode::Strict,
        Mode::StrictPassOfApproximate,
        Mode::Approximate,
    ] {
        let policy = Policy::new(mode);
        let order = || hypersolve::represented_order_to_real(&value, &Real::one(), &policy);
        assert_eq!(
            refuse_row::<&hyperreal::Rational, _>(7, order),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(
            order(),
            Classification::Decided(std::cmp::Ordering::Greater)
        );
        assert_eq!(policy.observed.get(), 0);
    }
}

/// Non-nested isolators force a common-root proof. Refusing the proof
/// must not certify identity by trying another affine presentation.
#[test]
fn refused_unit_scale_identity() {
    let p = [-2, 0, 0, 0, 0, 0, 1];
    let left = support::root(&p, Real::zero(), Real::from(2));
    let right = support::root(&p, Real::one(), Real::from(3));
    let scales = || hypersolve::represented_zero_offset_unit_scales(&left, &right);
    assert_eq!(
        refuse_row::<num::BigInt, _>(7, scales),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(
        scales(),
        Classification::Decided(hypersolve::POSITIVE_UNIT_SCALE)
    );
}

/// Disjoint isolators exclude identity. Refusing the reflected row
/// must not permit affine inference to retry within the same query.
#[test]
fn refused_unit_scale_reflection() {
    let p = [-2, 0, 0, 0, 0, 0, 1];
    let left = support::root(&p, Real::one(), Real::from(2));
    let right = support::root(&p, Real::from(-3), Real::from(-1));
    let scales = || hypersolve::represented_zero_offset_unit_scales(&left, &right);
    assert_eq!(
        refuse_row::<hyperreal::Rational, _>(7, scales),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(
        scales(),
        Classification::Decided(hypersolve::NEGATIVE_UNIT_SCALE)
    );
}

/// Both an initial refusal and a later failure after a successful equality
/// proof must reach the radial consumer without publishing a partial mask.
#[test]
fn refused_quarter_turns() {
    use hypersolve::{QuarterTurns, represented_quarter_turns};
    use support::{exact, int, root};
    let p = [-2, 0, 0, 0, 0, 0, 1];
    let zero = exact(&int(0));
    let a = root(&p, int(0), int(2));
    let b = root(&p, int(1), int(3));
    for (first, second) in [
        ([a.clone(), zero.clone()], [b.clone(), zero.clone()]),
        ([zero.clone(), a.clone()], [zero.clone(), b.clone()]),
    ] {
        let run = || represented_quarter_turns(&first, &second);
        assert_eq!(
            refuse_row::<num::BigInt, _>(7, run),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(run(), Classification::Decided(Some(QuarterTurns::Zero)));
    }
    // The narrower interval selects the very same root. Direct equality
    // succeeds before the reflected polynomial requests its work row.
    let c = root(&p, int(1), int(2));
    let pair = [a, zero.clone()];
    let other = [c.clone(), zero.clone()];
    let run = || represented_quarter_turns(&pair, &other);
    assert_eq!(
        refuse_row::<hyperreal::Rational, _>(7, run),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(run(), Classification::Decided(Some(QuarterTurns::Zero)));
    let mask = || hypersolve::represented_zero_offset_unit_scales(&pair[0], &other[0]);
    assert_eq!(
        refuse_row::<hyperreal::Rational, _>(7, mask),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(
        mask(),
        Classification::Decided(hypersolve::POSITIVE_UNIT_SCALE)
    );
}

/// A cancelled operation must stop before certifying a sign or rotation
/// even on the structural paths. Its evidence remains valid on retry.
#[test]
fn cancelled_sign_and_rotation() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    use hypersolve::{QuarterTurns, represented_policy_sign, represented_quarter_turns};
    let token = CancellationToken::new();
    let vector = [sqrt2(), support::exact(&Real::zero())];
    let policy = support::Policy::new(support::Mode::Approximate);
    let run = || represented_quarter_turns(&vector, &vector);
    token.cancel();
    let result = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        assert_eq!(
            hypersolve::represented_strict_sign(&vector[0]),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
        assert_eq!(
            hypersolve::represented_zero_offset_unit_scales(&vector[0], &vector[0]),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
        assert_eq!(
            run(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
        assert_eq!(
            represented_policy_sign(&vector[0], &policy),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    assert_eq!(result.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert_eq!(policy.observed.get(), 0);
    assert_eq!(run(), Classification::Decided(Some(QuarterTurns::Zero)));
    assert_eq!(
        represented_policy_sign(&vector[0], &policy),
        Classification::Decided(RealSign::Positive)
    );
}

/// Ordinary sixth-root and repeated cubic proofs retain the original
/// exact comparisons and primitive integer normalizations.
#[test]
#[cfg(feature = "dispatch-trace")]
fn selected_sign_and_rotation_dispatch() {
    use hyperreal::dispatch_trace;
    use hypersolve::{QuarterTurns, represented_zero_offset_unit_scales as scales};
    use support::{Mode, Policy, int, root};
    let value = root(&[4, 0, 0, -4, 0, 0, 1], int(-1), int(2));
    let check = |comparisons, rows| {
        let trace = dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
            comparisons
        );
        assert_eq!(
            trace.path_count("rational", "common-scale", "primitive-bigint-ratio"),
            rows
        );
    };
    for mode in [
        Mode::Strict,
        Mode::StrictPassOfApproximate,
        Mode::Approximate,
    ] {
        let policy = Policy::new(mode);
        dispatch_trace::reset();
        let sign =
            dispatch_trace::with_recording(|| hypersolve::represented_policy_sign(&value, &policy));
        assert_eq!(sign, Classification::Decided(RealSign::Positive));
        check(20, 1);
        dispatch_trace::reset();
        let order = dispatch_trace::with_recording(|| {
            hypersolve::represented_order_to_real(&value, &int(1), &policy)
        });
        assert_eq!(order, Classification::Decided(std::cmp::Ordering::Greater));
        check(40, 2);
        assert_eq!(policy.observed.get(), 0);
    }
    let p = [-2, 0, 0, 0, 0, 0, 1];
    let left = root(&p, int(0), int(2));
    let right = root(&p, int(1), int(3));
    dispatch_trace::reset();
    assert_eq!(
        dispatch_trace::with_recording(|| scales(&left, &right)),
        Classification::Decided(hypersolve::POSITIVE_UNIT_SCALE)
    );
    check(13, 4);
    let left = root(&p, int(1), int(2));
    let negative = root(&p, int(-3), int(-1));
    dispatch_trace::reset();
    assert_eq!(
        dispatch_trace::with_recording(|| scales(&left, &negative)),
        Classification::Decided(hypersolve::NEGATIVE_UNIT_SCALE)
    );
    check(4, 0);
    let one = root(&[0, -1, 1], int(0), int(1));
    let zero = root(&[0, 1, 1], int(-1), int(0));
    let a = [one.clone(), zero.clone()];
    let b = [zero, one];
    dispatch_trace::reset();
    let rotation = dispatch_trace::with_recording(|| hypersolve::represented_quarter_turns(&a, &b));
    assert_eq!(rotation, Classification::Decided(Some(QuarterTurns::One)));
    // The parent performs ten more comparisons with debug assertions.
    check(if cfg!(debug_assertions) { 84 } else { 74 }, 10);
}

/// With a⁶ = 2 and b = 2a, (a,0) and (0,b) have zero dot product
/// and positive determinant with cube 16. A failed axis proof must
/// reach the vector query without turning into missing support.
#[test]
fn vector_basis_refusal_stops_both_products() {
    use hypersolve::{represented_order, represented_vector_dot_cross};
    let a = support::root(&[-2, 0, 0, 0, 0, 0, 1], Real::one(), Real::from(2));
    let b = support::root(&[-128, 0, 0, 0, 0, 0, 1], Real::from(2), Real::from(3));
    let zero = support::exact(&Real::zero());
    let first = [a, zero.clone()];
    let second = [zero.clone(), b];
    let products = || represented_vector_dot_cross(&first, &second);
    let refusal = refuse_row::<hyperreal::Rational, _>(7, products);
    let Classification::Decided([dot, cross]) = products() else {
        panic!("the same axes must support an unrestricted retry")
    };
    let expected = support::root(&[-16, 0, 0, 1], Real::from(2), Real::from(3));
    assert_eq!(
        represented_order(&dot, &zero),
        Classification::Decided(std::cmp::Ordering::Equal)
    );
    assert_eq!(
        represented_order(&cross, &expected),
        Classification::Decided(std::cmp::Ordering::Equal)
    );
    assert_eq!(
        refusal,
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
}

/// Refuse the description list, output list and each tensor buffer
/// separately. No completed prefix may escape a failed constant tuple.
#[test]
fn tensor_coordinate_rows_require_storage() {
    use hypersolve::{DenseTensorPolynomial, represented_tensor_coordinates};
    let constants = vec![support::exact(&Real::one()); 11];
    let query = || represented_tensor_coordinates(&constants);
    let stopped = Classification::Uncertain(UncertaintyReason::StorageUnavailable);
    assert_eq!(
        refuse_row::<(Option<usize>, Real, Real), _>(constants.len(), query),
        stopped
    );
    assert_eq!(
        refuse_row::<DenseTensorPolynomial, _>(constants.len(), query),
        stopped
    );
    assert_eq!(refuse_row::<usize, _>(1, query), stopped);
    assert_eq!(refuse_row::<Real, _>(1, query), stopped);
    let Classification::Decided((sources, values)) = query() else {
        panic!("constant tuple must replay")
    };
    assert!(sources.is_empty());
    assert_eq!(values, vec![on_axis(1, 0, ints(&[1])); constants.len()]);
}

/// Only a retained source needs its equation and validation message.
/// Both buffers must survive a failed copy and a fresh retry unchanged.
#[test]
fn tensor_coordinate_source_retains_provenance() {
    use hypersolve::represented_tensor_coordinates;
    let mut source = support::root(&[-2, 0, 0, 0, 0, 0, 1], Real::one(), Real::from(2));
    source.validation.message = Some("p".repeat(113));
    source.constraint_index = 13;
    source.interval_index = 5;
    let query = || represented_tensor_coordinates(std::slice::from_ref(&source));
    let stopped = Classification::Uncertain(UncertaintyReason::StorageUnavailable);
    assert_eq!(refuse_row::<u8, _>(113, query), stopped);
    assert_eq!(refuse_row::<Real, _>(7, query), stopped);
    assert_eq!(
        query(),
        Classification::Decided((vec![source.clone()], vec![on_axis(2, 0, ints(&[0, 1]))]))
    );
}

/// A rank-seven circle frame needs a fresh shape and coefficient row
/// even when scaling by zero or one. A retry retains the nominal x degree.
#[test]
fn tensor_scale_refused_shape_and_coefficients() {
    let x = on_axis(7, 0, ints(&[0, 1]));
    for factor in [1, 0, -2] {
        let scalar = Real::from(factor);
        let scale = || x.scale(&scalar);
        assert!(refuse_row::<usize, _>(7, scale).is_none());
        assert!(refuse_row::<Real, _>(2, scale).is_none());
        let result = scale().unwrap();
        assert_eq!(result.dimensions(), x.dimensions());
        assert_eq!(result.coefficients(), &[Real::zero(), scalar]);
    }
}

/// Padding the x and y axes requires a new shape, a stride row and four
/// ascending coefficients. Equal shapes omit the strides. Refuse each
/// reservation separately and recover the exact sum and difference.
#[test]
fn tensor_sum_refused_shape_and_coefficients() {
    let x = on_axis(7, 0, ints(&[0, 1]));
    let y = on_axis(7, 1, ints(&[0, 1]));
    for (rhs, slots, sum, difference) in [
        (&x, 2, ints(&[0, 2]), ints(&[0, 0])),
        (&y, 4, ints(&[0, 1, 1, 0]), ints(&[0, -1, 1, 0])),
    ] {
        for subtract in [false, true] {
            let combine = || {
                if subtract {
                    x.subtract(rhs)
                } else {
                    x.add(rhs)
                }
            };
            assert!(refuse_row::<usize, _>(7, combine).is_none());
            if slots == 4 {
                assert!(refuse_matching_row::<usize, _>(7, 1, combine).is_none());
            }
            assert!(refuse_row::<Real, _>(slots, combine).is_none());
            let result = combine().unwrap();
            assert_eq!(result.dimensions(), &[2, slots / 2, 1, 1, 1, 1, 1]);
            assert_eq!(
                result.coefficients(),
                if subtract { &difference } else { &sum }
            );
        }
    }
}

/// A constant in x has norm (1 + y⁶)² modulo x² − 2. Both the
/// constant and the zero linear fiber need seven slots. Refusing
/// either must leave no tensor and permit an exact retry.
#[test]
fn quadratic_norm_refused_fibers() {
    use hypersolve::{
        TensorConstraintResultantStatus, resultant_tensor_polynomial_univariate_constraint,
    };
    let polynomial = on_axis(2, 1, ints(&[1, 0, 0, 0, 0, 0, 1]));
    let constraint = ints(&[-2, 0, 1]);
    let solve =
        || resultant_tensor_polynomial_univariate_constraint(&polynomial, &constraint, 0, -64);
    let failed = [0, 1].map(|skip| refuse_matching_row::<Real, _>(7, skip, solve));
    for report in &failed {
        assert!(report.resultant.is_none());
        assert!(report.resultant_error.is_none());
        let retry = solve();
        assert_eq!(retry.status, TensorConstraintResultantStatus::Constructed);
        assert_eq!(retry.degree_bounds, [12]);
        let norm = retry.resultant.unwrap();
        assert_eq!(norm.dimensions(), &[13]);
        assert_eq!(
            norm.coefficients(),
            ints(&[1, 0, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0, 1])
        );
    }
    assert_eq!(
        failed.map(|report| report.status),
        [
            TensorConstraintResultantStatus::AllocationFailed,
            TensorConstraintResultantStatus::AllocationFailed
        ]
    );
}

/// A + Bx = 1 + y⁶ + x has norm (1 + y⁶)² − 2. Withhold
/// normalization, the first product and the final sum. No partial polynomial may escape.
#[test]
fn quadratic_norm_refused_products() {
    use hypersolve::{
        DenseTensorPolynomial, TensorConstraintResultantStatus,
        resultant_tensor_polynomial_univariate_constraint,
    };
    let relation = DenseTensorPolynomial::try_new(
        vec![2, 7],
        ints(&[1, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0]),
    )
    .unwrap();
    let constraint = ints(&[-2, 0, 1]);
    let solve =
        || resultant_tensor_polynomial_univariate_constraint(&relation, &constraint, 0, -64);
    for failed in [
        refuse_row::<Real, _>(3, solve),
        refuse_row::<Real, _>(13, solve),
        refuse_matching_row::<Real, _>(13, 3, solve),
    ] {
        assert_eq!(
            failed.status,
            TensorConstraintResultantStatus::AllocationFailed
        );
        assert!(failed.resultant.is_none());
        assert!(failed.resultant_error.is_none());
        let result = solve();
        assert_eq!(result.status, TensorConstraintResultantStatus::Constructed);
        assert_eq!(
            result.resultant.unwrap().coefficients(),
            ints(&[-1, 0, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0, 1])
        );
    }
}

/// Select the positive twelfth root of two as y⁶ = √2. The first
/// thirteen-entry product belongs to the constrained resultant.
/// Retry must give the original polynomial with one positive selection.
#[test]
fn tensor_image_reports_refused_norm() {
    use hypersolve::{
        AlgebraicTensorImageStatus, DenseTensorPolynomial, IsolatedRootInterval,
        TensorConstraintResultantStatus, represent_algebraic_tensor_image,
    };
    let sources = [sqrt2()];
    let relation = DenseTensorPolynomial::try_new(
        vec![2, 7],
        ints(&[0, 0, 0, 0, 0, 0, 1, -1, 0, 0, 0, 0, 0, 0]),
    )
    .unwrap();
    let interval = IsolatedRootInterval {
        lower: Real::one(),
        upper: Real::from(2),
        exact_root: None,
        distinct_root_count: 1,
    };
    let solve = || represent_algebraic_tensor_image(&relation, &sources, &interval);
    let failed = refuse_row::<Real, _>(13, solve);
    assert_eq!(
        failed.status,
        AlgebraicTensorImageStatus::StorageUnavailable
    );
    assert_eq!(failed.elimination_count, 0);
    assert!(failed.representation.is_none());
    let report = failed.failed_elimination.unwrap();
    assert_eq!(
        report.status,
        TensorConstraintResultantStatus::AllocationFailed
    );
    assert_eq!(report.eliminated_axis, 0);
    assert!(report.resultant.is_none());
    let retry = solve();
    assert_eq!(retry.status, AlgebraicTensorImageStatus::Transformed);
    assert_eq!(retry.elimination_count, 1);
    let root = retry.representation.unwrap();
    assert!(root.has_valid_local_evidence());
    assert_eq!(
        root.polynomial_coefficients,
        ints(&[-2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1])
    );
    // Refinement may narrow the input isolator. Verify both endpoint
    // signs independently on the positive, strictly increasing branch.
    let bracket = root.interval;
    assert_eq!(bracket.distinct_root_count, 1);
    assert!(bracket.exact_root.is_none());
    assert!(
        real_order(&interval.lower, &bracket.lower).is_le()
            && real_order(&bracket.upper, &interval.upper).is_le()
    );
    assert!(
        real_order(
            &Real::eval_poly(&root.polynomial_coefficients, &bracket.lower),
            &Real::zero()
        )
        .is_lt()
    );
    assert!(
        real_order(
            &Real::eval_poly(&root.polynomial_coefficients, &bracket.upper),
            &Real::zero()
        )
        .is_gt()
    );
}

/// At x² = 2, (z − x)² and (y − x)² each need nine entries. Their sum
/// needs 27 and the norm needs 25. Refuse each grid, the fiber table and
/// the primitive transpose. Retry must retain the selected y = √2.
#[test]
fn tagged_norm_reports_refused_rows() {
    use hypersolve::{
        AlgebraicFiberProjectionStatus, DenseTensorPolynomial,
        project_selected_tensor_fiber_via_tagged_norm,
    };
    let sources = [sqrt2()];
    let relation = DenseTensorPolynomial::try_new(vec![2, 2], ints(&[0, 1, -1, 0])).unwrap();
    let solve = || project_selected_tensor_fiber_via_tagged_norm(&relation, &sources);
    for failed in [
        refuse_row::<Real, _>(9, solve),
        refuse_matching_row::<Real, _>(9, 1, solve),
        refuse_row::<Real, _>(27, solve),
        refuse_row::<Real, _>(25, solve),
        refuse_row::<Vec<Real>, _>(5, solve),
        refuse_matching_row::<Vec<Real>, _>(5, 1, solve),
    ] {
        assert_eq!(
            failed.status,
            AlgebraicFiberProjectionStatus::StorageUnavailable
        );
        assert!(failed.coefficients.is_empty());
        let retry = solve();
        assert_eq!(retry.status, AlgebraicFiberProjectionStatus::Constructed);
        assert!(retry.coefficients.iter().any(|c| !c.definitely_zero()));
        assert_eq!(
            Real::eval_poly(&retry.coefficients, &Real::from(2).sqrt().unwrap()),
            Real::zero()
        );
    }
}

/// Six independent axes before y distinguish the seven-word shape,
/// stride and final degree rows. Refuse each in turn, including the
/// bounds allocated after the complete coefficient grid.
#[test]
fn quadratic_norm_refused_shape_and_degree_rows() {
    use hypersolve::{
        TensorConstraintResultantStatus, resultant_tensor_polynomial_univariate_constraint,
    };
    let polynomial = on_axis(8, 7, ints(&[1, 0, 0, 0, 0, 0, 1]));
    let constraint = ints(&[-2, 0, 1]);
    let solve =
        || resultant_tensor_polynomial_univariate_constraint(&polynomial, &constraint, 0, -64);
    for skip in 0..14 {
        let failed = refuse_matching_row::<usize, _>(7, skip, solve);
        assert_eq!(
            failed.status,
            TensorConstraintResultantStatus::AllocationFailed,
            "row {skip}"
        );
        assert!(failed.resultant.is_none());
        assert!(failed.resultant_error.is_none());
        let retry = solve();
        assert_eq!(retry.status, TensorConstraintResultantStatus::Constructed);
        assert_eq!(retry.degree_bounds, [0, 0, 0, 0, 0, 0, 12]);
        let norm = retry.resultant.unwrap();
        assert_eq!(norm.dimensions(), &[1, 1, 1, 1, 1, 1, 13]);
        assert_eq!(
            norm.coefficients(),
            ints(&[1, 0, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0, 1])
        );
    }
}

/// Even an absent grid needs a real constant slot. Losing it must
/// suppress the whole report payload and leave both axes retryable.
#[test]
fn bivariate_projection_zero_row_refusal() {
    use hypersolve::{
        AlgebraicFiberProjectionStatus as Status, BivariatePolynomial, CurveResultantParameter,
        project_bivariate_fiber_at_algebraic_parameter,
    };
    let root = support::cbrt2();
    for equation in [
        BivariatePolynomial::new(vec![]),
        BivariatePolynomial::new(vec![vec![], vec![]]),
    ] {
        for axis in [
            CurveResultantParameter::First,
            CurveResultantParameter::Second,
        ] {
            let project =
                || project_bivariate_fiber_at_algebraic_parameter(&equation, axis, &root, 3);
            let refused = refuse_final_row::<Real, _>(1, project);
            assert_eq!(refused.status, Status::StorageUnavailable);
            assert!(refused.coefficients.is_empty());
            cancel_row::<Real>(1, || {
                let cancelled = project();
                assert_eq!(cancelled.status, Status::BudgetExhausted);
                assert!(cancelled.coefficients.is_empty());
            });
            let retry = project();
            assert_eq!(retry.status, Status::Constructed);
            assert_eq!(retry.coefficients, ints(&[0]));
            #[cfg(feature = "dispatch-trace")]
            check_quotient_dispatch(project, 0, 4, 0);
        }
    }
}

/// The diagonal y = x at (x³ − 2)² = 0 needs a uniqueness proof even
/// after structural validation. Refuse Bernstein and square-free rows and verify
/// the full degree-six norm, including the repeated factor, on retry.
#[test]
fn bivariate_projection_refused_replay() {
    use hypersolve::algebraic_fiber::{
        AlgebraicFiberProjectionStatus, project_bivariate_fiber_at_algebraic_parameter,
    };
    use hypersolve::{BivariatePolynomial, CurveResultantParameter};
    let p = [4, 0, 0, -4, 0, 0, 1];
    let value = support::root(&p, Real::from(-1), Real::from(2));
    let relation = BivariatePolynomial::new(vec![ints(&[0, -1]), ints(&[1])]);
    let project = || {
        project_bivariate_fiber_at_algebraic_parameter(
            &relation,
            CurveResultantParameter::First,
            &value,
            6,
        )
    };
    for failed in [
        refuse_row::<&hyperreal::Rational, _>(7, project),
        refuse_row::<num::BigInt, _>(7, project),
        refuse_row::<num::BigInt, _>(3, project),
        refuse_matching_row::<num::BigInt, _>(7, 1, project),
        refuse_row::<Real, _>(7, project),
    ] {
        assert_eq!(
            failed.status,
            AlgebraicFiberProjectionStatus::StorageUnavailable
        );
        assert!(failed.coefficients.is_empty());
    }
    let retry = project();
    assert_eq!(retry.status, AlgebraicFiberProjectionStatus::Constructed);
    assert_eq!(retry.coefficients.len(), 7);
    let leading = &retry.coefficients[6];
    assert_ne!(leading, &Real::zero());
    for (actual, expected) in retry.coefficients.iter().zip(ints(&p)) {
        assert_eq!(actual, &(leading * expected));
    }
}

/// Removing an independent axis must leave the tensor reusable on storage
/// refusal. The rank-seven scratch row is unnecessary even on success.
#[test]
fn independent_axis_refused_rank_row() {
    let original = on_axis(7, 6, ints(&[1, 0, 0, 0, 0, 0, 1]));
    let mut polynomial = original.clone();
    let denied = Classification::Uncertain(UncertaintyReason::StorageUnavailable);
    assert_eq!(
        refuse_row::<usize, _>(6, || polynomial.remove_independent_axis(0, -64)),
        denied
    );
    assert_eq!(polynomial, original);
    assert_eq!(
        refuse_row::<Real, _>(7, || polynomial.remove_independent_axis(0, -64)),
        denied
    );
    assert_eq!(polynomial, original);
    let scratch = Some((Layout::array::<usize>(7).unwrap(), 0));
    ROW.set(scratch);
    let projected = polynomial.remove_independent_axis(0, -64);
    assert_eq!(ROW.take(), scratch);
    assert_eq!(projected, Classification::Decided(true));
    assert_eq!(polynomial, on_axis(6, 5, ints(&[1, 0, 0, 0, 0, 0, 1])));
}

/// Each unit extent needs a compact shape and a constant row. Check
/// both refusals down to a scalar, where the empty shape needs no storage.
#[test]
fn independent_axis_compacts_unit_extents() {
    let mut polynomial = on_axis(7, 6, ints(&[17]));
    for rank in (1..=7).rev() {
        let original = polynomial.clone();
        let denied = Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        if rank > 1 {
            assert_eq!(
                refuse_row::<usize, _>(rank - 1, || polynomial
                    .remove_independent_axis(rank - 1, -64)),
                denied
            );
            assert_eq!(polynomial, original);
        }
        // On some targets the shape and coefficient layouts can coincide.
        let skip = usize::from(Layout::array::<usize>(rank - 1).unwrap() == Layout::new::<Real>());
        assert_eq!(
            refuse_matching_row::<Real, _>(1, skip, || polynomial
                .remove_independent_axis(rank - 1, -64)),
            denied
        );
        assert_eq!(polynomial, original);
        assert_eq!(
            polynomial.remove_independent_axis(rank - 1, -64),
            Classification::Decided(true)
        );
        assert_eq!(polynomial.dimensions(), vec![1; rank - 1]);
        assert_eq!(polynomial.coefficients(), ints(&[17]));
    }
    let original = polynomial.clone();
    assert_eq!(
        polynomial.remove_independent_axis(0, -64),
        Classification::Uncertain(UncertaintyReason::Unsupported)
    );
    assert_eq!(polynomial, original);
}

/// Remove the middle variable from 3 − 2z + 5x + 7xz. The two
/// constant blocks must stay in x,z order. Refusal or cancellation
/// must preserve the complete original grid for a later exact retry.
#[test]
fn independent_axis_preserves_blocks_on_refusal_and_cancellation() {
    use hypersolve::{
        DenseTensorPolynomial,
        work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget},
    };
    let mut polynomial =
        DenseTensorPolynomial::try_new(vec![2, 3, 2], ints(&[3, -2, 0, 0, 0, 0, 5, 7, 0, 0, 0, 0]))
            .unwrap();
    let original = polynomial.clone();
    let refused = refuse_row::<Real, _>(4, || polynomial.remove_independent_axis(1, -64));
    assert_eq!(
        refused,
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(polynomial, original);
    let token = CancellationToken::new();
    let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        token.cancel();
        assert_eq!(
            polynomial.remove_independent_axis(1, -64),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert_eq!(polynomial, original);
    #[cfg(feature = "dispatch-trace")]
    let removed = {
        use hyperreal::dispatch_trace;
        dispatch_trace::reset();
        let result = dispatch_trace::with_recording(|| polynomial.remove_independent_axis(1, -64));
        let trace = dispatch_trace::take_trace();
        // Only the eight positive-power slots require sign decisions.
        assert_eq!(
            trace.path_count("real", "certified_sign_until", "structural-facts"),
            8
        );
        assert_eq!(
            trace.path_count("real", "structural_facts", "exact-rational"),
            8
        );
        assert_eq!(trace.path_count("real", "constructor", "zero"), 1);
        result
    };
    #[cfg(not(feature = "dispatch-trace"))]
    let removed = polynomial.remove_independent_axis(1, -64);
    assert_eq!(removed, Classification::Decided(true));
    assert_eq!(polynomial.dimensions(), &[2, 2]);
    assert_eq!(polynomial.coefficients(), ints(&[3, -2, 5, 7]));
}

/// At x = √2 the image relation y⁶ − 2 already ignores x. Refusing
/// the independent projection leaves the completed count at zero,
/// with no failed resultant. Retry needs only the image promotion.
#[test]
fn independent_axis_image_stops_before_norm() {
    use hypersolve::{
        AlgebraicTensorImageStatus, DenseTensorPolynomial, IsolatedRootInterval,
        represent_algebraic_tensor_image,
        work_budget::{WorkBudget, with_budget},
    };
    let sources = [sqrt2()];
    let relation = DenseTensorPolynomial::try_new(
        vec![2, 7],
        ints(&[-2, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0]),
    )
    .unwrap();
    let interval = IsolatedRootInterval {
        lower: Real::one(),
        upper: Real::from(2),
        exact_root: None,
        distinct_root_count: 1,
    };
    let project = || represent_algebraic_tensor_image(&relation, &sources, &interval);
    let budget = WorkBudget {
        promotions: 1,
        refinements: 4096,
    };
    let denied = with_budget(budget, || refuse_row::<Real, _>(7, project));
    let failed = denied.result.unwrap();
    assert_eq!(
        failed.status,
        AlgebraicTensorImageStatus::StorageUnavailable
    );
    assert_eq!(failed.elimination_count, 0);
    assert!(failed.failed_elimination.is_none());
    assert!(failed.representation.is_none());
    assert_eq!(denied.usage.promotions, 1);
    let retry = with_budget(budget, project);
    let image = retry.result.unwrap();
    assert_eq!(image.status, AlgebraicTensorImageStatus::Transformed);
    assert_eq!(image.elimination_count, 1);
    assert_eq!(retry.usage.promotions, 1);
    let root = image.representation.unwrap();
    assert!(root.has_valid_local_evidence());
    assert_eq!(root.polynomial_coefficients, ints(&[-2, 0, 0, 0, 0, 0, 1]));
    assert!(
        real_order(&root.interval.lower, &interval.lower).is_ge()
            && real_order(&root.interval.upper, &interval.upper).is_le()
    );
}

/// Refuse both rows of each last-axis operation on 2 + 3t + 5t².
/// A power beyond the extent still needs a complete zero grid.
#[test]
fn tensor_layout_last_axis_refusals() {
    use hypersolve::tensor_support::{
        dense_last_axis_coefficient, dense_last_axis_derivative, dense_specialize_last_axis,
    };
    let tensor = on_axis(7, 6, ints(&[2, 3, 5]));
    let at = Real::from(2);
    let extract = || dense_last_axis_coefficient(&tensor, 1);
    let absent = || dense_last_axis_coefficient(&tensor, usize::MAX);
    let specialize = || dense_specialize_last_axis(&tensor, &at);
    let derivative = || dense_last_axis_derivative(&tensor);
    for (operation, expected) in [
        (
            &extract as &dyn Fn() -> Option<hypersolve::DenseTensorPolynomial>,
            &[3_i64][..],
        ),
        (&absent, &[0]),
        (&specialize, &[28]),
        (&derivative, &[3, 10]),
    ] {
        assert!(refuse_row::<usize, _>(7, operation).is_none());
        assert!(refuse_row::<Real, _>(expected.len(), operation).is_none());
        assert_eq!(operation().unwrap(), on_axis(7, 6, ints(expected)));
    }
}

/// Pack coefficients with different extents and read the source fibers
/// back with padding. The old per-monomial rank row is unnecessary.
/// A refused output shape, stride row or value row discards the whole grid.
#[test]
fn tensor_layout_pack_and_lift_refusals() {
    use hypersolve::tensor_support::{
        bivariate_dense_tensor, dense_last_axis_coefficient,
        dense_tensor_from_polynomial_coefficients,
    };
    let grid = hypersolve::BivariatePolynomial::new(vec![ints(&[3, 2])]);
    let padded = || bivariate_dense_tensor(&grid);
    assert!(refuse_row::<usize, _>(2, padded).is_none());
    assert!(refuse_row::<Real, _>(2, padded).is_none());
    assert_eq!(padded().unwrap(), on_axis(2, 1, ints(&[3, 2])));
    let a = on_axis(7, 6, ints(&[2, 3, 5]));
    let b = on_axis(7, 6, ints(&[7, 11]));
    let single = || dense_tensor_from_polynomial_coefficients(&[&a]);
    let old = Some((Layout::array::<usize>(7).unwrap(), 0));
    ROW.set(old);
    let lifted = single();
    assert_eq!(ROW.take(), old);
    assert_eq!(lifted, a.insert_independent_axis(7));
    let pack = || dense_tensor_from_polynomial_coefficients(&[&a, &b]);
    for skip in [0, 1] {
        assert!(refuse_matching_row::<usize, _>(8, skip, pack).is_none());
    }
    assert!(refuse_row::<Real, _>(6, pack).is_none());
    let packed = pack().unwrap();
    assert_eq!(packed.dimensions(), &[1, 1, 1, 1, 1, 1, 3, 2]);
    assert_eq!(packed.coefficients(), ints(&[2, 7, 3, 11, 5, 0]));
    assert_eq!(
        dense_last_axis_coefficient(&packed, 0).unwrap(),
        lifted.unwrap()
    );
    let mut second = dense_last_axis_coefficient(&packed, 1).unwrap();
    assert_eq!(
        second.remove_independent_axis(7, -64),
        Classification::Decided(true)
    );
    assert_eq!(second, on_axis(7, 6, ints(&[7, 11, 0])));
}

/// Zero shifts still copy both rows. A positive shift pads each
/// prefix, including when the selected variable was absent.
#[test]
fn tensor_layout_shift_refusals() {
    let tensor = on_axis(7, 6, ints(&[2, 3, 5]));
    for power in [0, 2] {
        let shift = || tensor.shift_axis(4, power);
        assert!(refuse_row::<usize, _>(7, shift).is_none());
        assert!(refuse_row::<Real, _>(3 * (power + 1), shift).is_none());
        let result = shift().unwrap();
        assert_eq!(result.dimensions(), &[1, 1, 1, 1, power + 1, 1, 3]);
        assert!(
            result.coefficients()[..3 * power]
                .iter()
                .all(Real::definitely_zero)
        );
        assert_eq!(&result.coefficients()[3 * power..], tensor.coefficients());
    }
    assert!(tensor.shift_axis(7, 0).is_none());
    assert!(tensor.shift_axis(6, usize::MAX).is_none());
    assert!(tensor.shift_axis(0, usize::MAX / 2).is_none());
}

/// Preserve both rank-seven failures, then exercise each grid and
/// the Pascal triangle on x + 2y + xy at y = x and y = 2x + 3.
#[test]
fn tensor_layout_substitution_refusals() {
    let tensor = on_axis(7, 6, ints(&[2, 3, 5]));
    let one = Real::one();
    assert!(refuse_row::<usize, _>(7, || tensor.substitute_equal_axes(1, 3)).is_none());
    assert!(
        refuse_row::<usize, _>(7, || tensor.substitute_affine_axis(1, 3, &one, &one)).is_none()
    );
    assert_eq!(
        tensor.substitute_equal_axes(1, 3).unwrap(),
        on_axis(6, 5, ints(&[2, 3, 5]))
    );
    assert_eq!(
        tensor.substitute_affine_axis(1, 3, &one, &one).unwrap(),
        on_axis(6, 5, ints(&[2, 3, 5]))
    );
    let p = hypersolve::DenseTensorPolynomial::try_new(vec![2, 2], ints(&[0, 2, 1, 1])).unwrap();
    let scale = Real::from(2);
    let offset = Real::from(3);
    let diagonal = || p.substitute_equal_axes(0, 1);
    let affine = || p.substitute_affine_axis(0, 1, &scale, &offset);
    for operation in [&diagonal as &dyn Fn() -> _, &affine] {
        assert!(refuse_row::<usize, _>(1, operation).is_none());
        assert!(refuse_row::<usize, _>(2, operation).is_none());
        assert!(refuse_row::<Real, _>(3, operation).is_none());
    }
    for skip in 0..3 {
        assert!(refuse_matching_row::<Real, _>(2, skip, affine).is_none());
    }
    assert!(refuse_row::<Vec<Real>, _>(2, affine).is_none());
    // Two Vec headers can share the constant row's allocation layout.
    let headers = usize::from(Layout::array::<Vec<Real>>(2).unwrap() == Layout::new::<Real>());
    assert!(refuse_matching_row::<Real, _>(1, headers, affine).is_none());
    assert_eq!(diagonal().unwrap().coefficients(), ints(&[0, 3, 1]));
    assert_eq!(affine().unwrap().coefficients(), ints(&[6, 8, 2]));
}

/// Pin scalar dispatch on the same rectangular grid before and after
/// switching from per-term exponent vectors to strides and block copies.
#[cfg(feature = "dispatch-trace")]
#[test]
fn tensor_layout_dispatch_counts() {
    use hyperreal::dispatch_trace;
    use hypersolve::tensor_support::{
        bivariate_tensor_with_output_axis, dense_last_axis_coefficient, dense_last_axis_derivative,
        dense_specialize_last_axis, dense_tensor_from_polynomial_coefficients,
        dense_tensor_with_output_axis,
    };
    use hypersolve::{BivariatePolynomial, DenseTensorPolynomial as Tensor};

    let p = Tensor::try_new(
        vec![3, 4, 5],
        (0..60).map(|i| Real::from(i % 9 - 4)).collect(),
    )
    .unwrap();
    let q = Tensor::try_new(vec![1, 4, 2], (0..8).map(Real::from).collect()).unwrap();
    let two = Real::from(2);
    let neg = Real::from(-1);
    let bivariate = BivariatePolynomial::new(vec![ints(&[2, -1]), ints(&[-1]), ints(&[2; 5])]);
    let check = |query: &dyn Fn() -> Option<Tensor>, zeros, sums, products, evaluations| {
        dispatch_trace::reset();
        dispatch_trace::with_recording(query).unwrap();
        let trace = dispatch_trace::take_trace();
        let count = |op, path| trace.path_count("real", op, path);
        assert_eq!(count("constructor", "zero"), zeros);
        assert_eq!(count("add", "exact-rational-assign"), sums);
        assert_eq!(count("mul", "exact-rational"), products);
        assert_eq!(count("polynomial", "eval-poly-exact-rational"), evaluations);
    };
    check(&|| p.shift_axis(1, 0), 0, 0, 0, 0);
    check(&|| p.shift_axis(1, 3), 1, 0, 0, 0);
    check(&|| p.substitute_equal_axes(0, 2), 8, 60, 0, 0);
    check(
        &|| p.substitute_affine_axis(2, 0, &two, &neg),
        9,
        120,
        364,
        0,
    );
    check(&|| dense_last_axis_coefficient(&p, 3), 0, 0, 0, 0);
    check(&|| dense_last_axis_coefficient(&p, 5), 1, 0, 0, 0);
    check(&|| dense_last_axis_derivative(&p), 0, 0, 48, 0);
    check(&|| dense_specialize_last_axis(&p, &two), 0, 0, 0, 12);
    check(&|| dense_tensor_with_output_axis(&p), 0, 0, 0, 0);
    check(
        &|| bivariate_tensor_with_output_axis(&bivariate),
        15,
        0,
        0,
        0,
    );
    check(
        &|| dense_tensor_from_polynomial_coefficients(&[&p, &q]),
        120,
        0,
        0,
        0,
    );
}

/// Both an exact point 2 and two equal selected roots √2 reduce
/// y⁶ − 2 to the same image. Refusal of the substituted coefficient
/// row does not invalidate the source or count a completed elimination.
/// A leading factor fixed at 1 leaves the value unchanged but commits
/// one elimination before the later row can be refused.
#[test]
fn tensor_layout_image_substitution_refusals() {
    use hypersolve::{
        AlgebraicTensorImageStatus, DenseTensorPolynomial, IsolatedRootInterval,
        represent_algebraic_tensor_image,
    };
    let interval = IsolatedRootInterval {
        lower: Real::one(),
        upper: Real::from(2),
        exact_root: None,
        distinct_root_count: 1,
    };
    let exact = |value| support::exact(&Real::from(value));
    for (sources, shape, count, completed) in [
        (vec![exact(2)], vec![2, 7], 7, 0),
        (vec![sqrt2(), sqrt2()], vec![2, 2, 7], 21, 0),
        (vec![exact(1), exact(2)], vec![2, 2, 7], 7, 1),
        (vec![exact(1), sqrt2(), sqrt2()], vec![2, 2, 2, 7], 21, 1),
    ] {
        let mut terms = vec![Real::zero(); shape.iter().product()];
        terms[6] = Real::one();
        let last = terms.len() - 7;
        terms[last] = -Real::one();
        let relation = DenseTensorPolynomial::try_new(shape, terms).unwrap();
        let image = || represent_algebraic_tensor_image(&relation, &sources, &interval);
        for (row, prior) in [(relation.coefficients().len(), 0), (count, completed)] {
            let denied = refuse_row::<Real, _>(row, image);
            assert_eq!(
                denied.status,
                AlgebraicTensorImageStatus::StorageUnavailable
            );
            assert_eq!(denied.elimination_count, prior);
            assert!(denied.representation.is_none());
            assert!(denied.failed_elimination.is_none());
        }
        let retry = image();
        assert_eq!(retry.status, AlgebraicTensorImageStatus::Transformed);
        assert_eq!(retry.elimination_count, sources.len());
        let root = retry.representation.unwrap();
        assert!(root.has_valid_local_evidence());
        assert_eq!(root.polynomial_coefficients, ints(&[-2, 0, 0, 0, 0, 0, 1]));
    }
}

/// Degree ten with small positive coefficients keeps the integer
/// dividend distinct from a seven-axis shape and a quadratic modulus.
fn reduction_fixture() -> hypersolve::DenseTensorPolynomial {
    on_axis(7, 2, ints(&[3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13]))
}

/// The first axis reduces x² to two. Deny the second division row
/// and verify the complete retry at x² = y² = 2. Cancellation must
/// also stop the constant remainder when both divisions are skipped.
#[test]
fn tuple_reduction_refusal_and_retry() {
    use hypersolve::tensor_support::dense_reduce_selected_tuple_relations;
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let sources = [sqrt2(), sqrt2()];
    let mut terms = vec![Real::zero(); 33];
    terms[32] = Real::one();
    let input = hypersolve::DenseTensorPolynomial::try_new(vec![3, 11], terms).unwrap();
    let reduce = || dense_reduce_selected_tuple_relations(input.clone(), &sources);
    assert_eq!(
        refuse_row::<Real, _>(11, reduce),
        Err(UncertaintyReason::StorageUnavailable)
    );
    let result = reduce().unwrap();
    assert_eq!(result.dimensions(), &[2, 2]);
    assert_eq!(result.coefficients(), ints(&[64, 0, 0, 0]));
    let token = CancellationToken::new();
    let retry = || dense_reduce_selected_tuple_relations(result.clone(), &sources);
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        token.cancel();
        assert_eq!(retry(), Err(UncertaintyReason::BudgetExhausted));
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert_eq!(retry().unwrap(), result);
}

/// Refusing the divisor, shape, fiber, integer scratch, modulus references
/// or output stops the entire reduction. At x² = 2 the independent sums
/// of even and odd powers give 705 + 320x.
#[test]
fn axis_reduction_refused_rows() {
    use hyperreal::Rational;
    let original = reduction_fixture();
    let modulus = ints(&[-2, 0, 1]);
    let wide = ints(&[-2, 0, 0, 0, 0, 0, 1]);
    let refused = Classification::Uncertain(UncertaintyReason::StorageUnavailable);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut p = original.clone();
        assert_eq!(
            refuse_row::<Real, _>(7, || p.reduce_axis_in_place(2, &wide, policy)),
            refused
        );
        assert_eq!(p, original);
        let mut solve = || p.reduce_axis_in_place(2, &modulus, policy);
        assert_eq!(refuse_row::<usize, _>(7, &mut solve), refused);
        assert_eq!(refuse_row::<Real, _>(2, &mut solve), refused);
        assert_eq!(refuse_row::<Real, _>(11, &mut solve), refused);
        // The old dividend grew a reference table from four entries.
        // Stop at the integer row, before unrelated GCD scratch can
        // reuse that same layout.
        let old = Some(Layout::array::<&Rational>(4).unwrap());
        WATCH.set(old);
        let result = refuse_row::<num::BigInt, _>(11, &mut solve);
        assert_eq!(WATCH.take(), old);
        assert_eq!(result, refused);
        assert_eq!(refuse_row::<&Rational, _>(3, &mut solve), refused);
        assert_eq!(refuse_row::<num::BigInt, _>(3, &mut solve), refused);
        assert_eq!(p, original);
        let copy = || original.reduce_axis_modulo(2, &modulus, policy);
        assert!(refuse_row::<usize, _>(7, copy).is_none());
        assert_eq!(
            p.reduce_axis_in_place(2, &modulus, policy),
            Classification::Decided(())
        );
        assert_eq!(p, on_axis(7, 2, ints(&[705, 320])));
        assert_eq!(copy(), Some(p));
    }
}

/// Matching extent permits reuse only after certifying the true degree.
/// The borrowed path still has to copy both rows. High zero padding
/// cannot hide a smaller modulus that changes the result.
#[test]
fn axis_reduction_certified_noop() {
    let mut p = on_axis(7, 2, ints(&[3, 4]));
    let original = p.clone();
    let modulus = ints(&[-2, 0, 1]);
    let policy = PredicatePolicy::STRICT;
    let copy = || p.reduce_axis_modulo(2, &modulus, policy);
    assert!(refuse_row::<usize, _>(7, copy).is_none());
    assert!(refuse_row::<Real, _>(2, copy).is_none());
    assert_eq!(copy(), Some(original.clone()));
    for layout in [
        Layout::array::<usize>(7).unwrap(),
        Layout::array::<Real>(2).unwrap(),
    ] {
        ROW.set(Some((layout, 0)));
        let outcome = p.reduce_axis_in_place(2, &modulus, policy);
        assert_eq!(ROW.take(), Some((layout, 0)));
        assert_eq!(outcome, Classification::Decided(()));
        assert_eq!(p, original);
    }
    for (axis, m) in [
        (7, &modulus[..]),
        (2, &[Real::zero()][..]),
        (2, &ints(&[2, 0, 0])[..]),
    ] {
        assert_eq!(
            p.reduce_axis_in_place(axis, m, policy),
            Classification::Uncertain(UncertaintyReason::Unsupported)
        );
        assert_eq!(p, original);
    }
    let unresolved = [Real::one(), Real::zero(), support::unknown_zero()];
    for requested in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        assert_eq!(
            p.reduce_axis_in_place(2, &unresolved, requested),
            Classification::Uncertain(UncertaintyReason::RealSign)
        );
        assert_eq!(p, original);
    }
    assert_eq!(
        p.reduce_axis_in_place(2, &ints(&[-2, 1, 0]), policy),
        Classification::Decided(())
    );
    assert_eq!(p, on_axis(7, 2, ints(&[11, 0])));
}

/// Refuse the second integer dividend after one completed fiber,
/// then cancel a fresh attempt. Neither failure publishes the prefix.
#[test]
fn axis_reduction_late_failure_and_cancellation() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let values = reduction_fixture();
    let mut p = hypersolve::DenseTensorPolynomial::try_new(
        vec![2, 11],
        values
            .coefficients()
            .iter()
            .cycle()
            .take(22)
            .cloned()
            .collect(),
    )
    .unwrap();
    let original = p.clone();
    let modulus = ints(&[-2, 0, 1]);
    let policy = PredicatePolicy::STRICT;
    assert_eq!(
        refuse_matching_row::<num::BigInt, _>(11, 1, || p
            .reduce_axis_in_place(1, &modulus, policy)),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(p, original);
    let token = CancellationToken::new();
    let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        token.cancel();
        assert_eq!(
            p.reduce_axis_in_place(1, &modulus, policy),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert_eq!(p, original);
    assert_eq!(
        p.reduce_axis_in_place(1, &modulus, policy),
        Classification::Decided(())
    );
    assert_eq!(p.dimensions(), &[2, 2]);
    assert_eq!(p.coefficients(), ints(&[705, 320, 705, 320]));
}

/// A rational scalar can be signed without copying its row. The
/// selected proof must retain a refused source or modular reduction
/// before reaching the one-root sign authority.
#[test]
fn axis_reduction_tuple_sign_refusals() {
    use hypersolve::{AlgebraicRootRepresentation, DenseTensorPolynomial, sign_at_selected_tuple};
    let scalar = DenseTensorPolynomial::try_new(vec![], ints(&[7])).unwrap();
    let scalar_sign = || sign_at_selected_tuple(&scalar, &[]);
    let old = Some((Layout::new::<Real>(), 0));
    ROW.set(old);
    let direct = scalar_sign();
    assert_eq!(ROW.take(), old);
    assert_eq!(direct, Ok(Some(std::cmp::Ordering::Greater)));
    assert_eq!(scalar_sign(), Ok(Some(std::cmp::Ordering::Greater)));
    let symbolic =
        DenseTensorPolynomial::try_new(vec![], vec![Real::from(2).sqrt().unwrap()]).unwrap();
    let symbolic_sign = || sign_at_selected_tuple(&symbolic, &[]);
    assert_eq!(
        refuse_row::<Real, _>(1, symbolic_sign),
        Err(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(symbolic_sign(), Ok(Some(std::cmp::Ordering::Greater)));
    let sources = [sqrt2()];
    let p = on_axis(1, 0, reduction_fixture().coefficients().to_vec());
    let ctx = Context::strict();
    let sign = || dense_polynomial_tuple_sign(&p, &sources, &ctx).unwrap();
    assert_eq!(
        refuse_row::<AlgebraicRootRepresentation, _>(1, sign),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(
        refuse_row::<num::BigInt, _>(11, sign),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(ctx.authority_calls.get(), 0);
    assert_eq!(sign(), Classification::Decided(RealSign::Positive));
}

/// A padded source axis of t⁶ − x forces reduction before eliminating
/// x² = 2. Refusing the quotient grid must leave both reports empty.
#[test]
fn axis_reduction_image_refusals() {
    use hypersolve::{
        AlgebraicFiberProjectionStatus, AlgebraicTensorImageStatus, DenseTensorPolynomial,
        project_selected_tensor_fiber_via_tagged_norm, represent_algebraic_tensor_image,
    };
    let sources = [sqrt2()];
    let mut terms = vec![Real::zero(); 77];
    terms[6] = Real::one();
    terms[7] = -Real::one();
    let p = DenseTensorPolynomial::try_new(vec![11, 7], terms).unwrap();
    let image = || represent_algebraic_tensor_image(&p, &sources, &sources[0].interval);
    let denied = refuse_row::<Real, _>(14, image);
    assert_eq!(
        denied.status,
        AlgebraicTensorImageStatus::StorageUnavailable
    );
    assert_eq!(denied.elimination_count, 0);
    assert!(denied.failed_elimination.is_none());
    assert!(denied.representation.is_none());
    let tagged = || project_selected_tensor_fiber_via_tagged_norm(&p, &sources);
    let denied = refuse_row::<Real, _>(78, tagged);
    assert_eq!(
        denied.status,
        AlgebraicFiberProjectionStatus::StorageUnavailable
    );
    assert!(denied.coefficients.is_empty());
    let retry = image();
    assert_eq!(retry.status, AlgebraicTensorImageStatus::Transformed);
    let root = retry.representation.unwrap();
    assert!(root.has_valid_local_evidence());
    assert_eq!(
        root.polynomial_coefficients,
        ints(&[-2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1])
    );
    let projection = tagged();
    assert_eq!(
        projection.status,
        AlgebraicFiberProjectionStatus::Constructed
    );
    assert!(projection.coefficients.iter().any(|c| !c.definitely_zero()));
    // The projected equation must vanish modulo t¹² − 2. Evaluate
    // each residue class separately with t¹² replaced by 2.
    for residue in 0..12 {
        let value = projection
            .coefficients
            .iter()
            .skip(residue)
            .step_by(12)
            .rev()
            .fold(Real::zero(), |acc, c| acc * Real::from(2) + c);
        assert_eq!(value, Real::zero());
    }
}

/// The same rational reducer serves field imports. Refuse both
/// integer scratch and the materialized output independently.
#[test]
fn axis_reduction_field_import_retries() {
    use hypersolve::algebraic_fiber::{AlgebraicField, AlgebraicFieldError};
    let root = sqrt2();
    let mut field = AlgebraicField::new(&root).unwrap();
    let input = reduction_fixture();
    let mut import =
        || field.rational_function(&root, input.coefficients().to_vec(), vec![Real::one()]);
    assert_eq!(
        refuse_row::<num::BigInt, _>(11, &mut import).err(),
        Some(AlgebraicFieldError::StorageUnavailable)
    );
    assert_eq!(
        refuse_row::<Real, _>(2, &mut import).err(),
        Some(AlgebraicFieldError::StorageUnavailable)
    );
    let result = import().unwrap();
    assert_eq!(result.coefficients(), (ints(&[705, 320]).as_slice(), None));
}

/// Match the parent’s certified divisor, individual fiber reductions,
/// scalar constructors and strict comparisons on the same fixtures.
#[cfg(feature = "dispatch-trace")]
#[test]
fn axis_reduction_dispatch_counts() {
    use hyperreal::dispatch_trace;
    use hypersolve::{DenseTensorPolynomial, sign_at_selected_tuple};
    let p = DenseTensorPolynomial::try_new(
        vec![3, 5, 2],
        (0..30).map(|i| Real::from(i % 9 - 4)).collect(),
    )
    .unwrap();
    let m = ints(&[-2, 0, 1]);
    let padded = ints(&[3, -1, 0, 0]);
    let same = on_axis(7, 2, ints(&[3, 4]));
    let short = DenseTensorPolynomial::try_new(vec![2, 2], ints(&[-2, 1, 0, 1])).unwrap();
    let exact = support::exact(&Real::from(2));
    let roots = [sqrt2(), exact.clone()];
    let points = [exact.clone(), exact];
    let check = |comparisons, scales, zeros| {
        let trace = dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
            comparisons
        );
        assert_eq!(
            trace.path_count("rational", "common-scale", "primitive-bigint-ratio"),
            scales
        );
        assert_eq!(trace.path_count("real", "constructor", "zero"), zeros);
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (input, axis, divisor, counts) in [
            (&same, 2, &m, (1, 0, 1)),
            (&p, 0, &m, (1, 10, 12)),
            (&p, 1, &m, (1, 6, 8)),
            (&p, 2, &padded, (3, 15, 19)),
            (&p, 0, &padded, (3, 10, 14)),
        ] {
            let mut owned = input.clone();
            dispatch_trace::reset();
            let expected =
                dispatch_trace::with_recording(|| input.reduce_axis_modulo(axis, divisor, policy))
                    .unwrap();
            check(counts.0, counts.1, counts.2);
            dispatch_trace::reset();
            let reduced = dispatch_trace::with_recording(|| {
                owned.reduce_axis_in_place(axis, divisor, policy)
            });
            check(counts.0, counts.1, counts.2);
            assert_eq!(reduced, Classification::Decided(()));
            assert_eq!(owned, expected);
        }
    }
    for (sources, counts) in [(&roots, (9, 2, 20)), (&points, (1, 0, 2))] {
        dispatch_trace::reset();
        let sign = dispatch_trace::with_recording(|| sign_at_selected_tuple(&short, sources));
        check(counts.0, counts.1, counts.2);
        assert_eq!(sign, Ok(Some(std::cmp::Ordering::Greater)));
    }
}

/// Refusal while forming r² − 2 cannot establish that the selected
/// positive root is unrelated. Retry the same constant quotient r/1.
#[test]
fn axis_reduction_radical_residual() {
    use hypersolve::{DenseTensorPolynomial, represented_tensor_nested_ratio};
    let scalar = |n| DenseTensorPolynomial::try_new(vec![1, 1], ints(&[n])).unwrap();
    let (zero, one) = (scalar(0), scalar(1));
    let two = on_axis(2, 0, ints(&[2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]));
    let sources =
        [hypersolve::AlgebraicRootRepresentation::from_exact_value(&Real::one()).unwrap()];
    let root = sqrt2();
    let query = || represented_tensor_nested_ratio(&zero, &one, &one, &zero, &two, &sources, &root);
    assert_eq!(
        refuse_row::<Real, _>(39, query),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    let Classification::Decided(retry) = query() else {
        panic!("valid square root")
    };
    assert!(retry.has_valid_local_evidence());
    assert_eq!(retry.polynomial_coefficients, ints(&[-2, 0, 1]));
}

/// √2 x⁶ − 1 increases strictly on (0, 2) but its derivative vanishes
/// at zero. Both affine conversion rows must be available for variation.
#[test]
fn owned_root_conversion_retry() {
    use hypersolve::root_isolation::prove_one_owned_root;
    let mut p = ints(&[-1, 0, 0, 0, 0, 0, 1]);
    p[6] = Real::from(2).sqrt().unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let query =
            || prove_one_owned_root(&p, &Real::zero(), &Real::from(2), policy, false, false);
        for failure in [
            refuse_row::<Real, _>(6, query),
            refuse_row::<Real, _>(7, query),
            refuse_matching_row::<Real, _>(7, 1, query),
        ] {
            assert_eq!(failure, Err(SturmError::StorageUnavailable));
            assert_eq!(query(), Ok(true));
        }
        assert_eq!(
            refuse_row::<Real, _>(6, || {
                hypersolve::polynomial_has_one_distinct_root_in_open_interval(
                    &p,
                    &Real::zero(),
                    &Real::from(2),
                    policy,
                )
            }),
            None
        );
    }
}

/// A repeated endpoint counts once if owned. Removing repeated factors
/// preserves both conjugates of (x² − 1)³ and never certifies a zero row.
#[test]
fn owned_root_endpoints_and_square_free_retry() {
    use hypersolve::root_isolation::{prove_one_owned_root, square_free_part};
    let p = ints(&[0, 1, -2, 1]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for lower in [false, true] {
            for upper in [false, true] {
                let count = |row: &[Real]| {
                    prove_one_owned_root(row, &Real::zero(), &Real::one(), policy, lower, upper)
                };
                assert_eq!(count(&p), Ok(lower != upper));
                assert_eq!(count(&[Real::zero()]), Ok(false));
            }
        }
        let repeated = || ints(&[-1, 0, 3, 0, -3, 0, 1]);
        let row = repeated();
        assert_eq!(
            refuse_row::<&hyperreal::Rational, _>(7, || square_free_part(row, policy)),
            Err(SturmError::StorageUnavailable)
        );
        assert_eq!(square_free_part(repeated(), policy), Ok(ints(&[-1, 0, 1])));
        assert_eq!(square_free_part(Vec::new(), policy), Ok(ints(&[0])));
        assert_eq!(
            square_free_part(vec![Real::one(), support::unknown_zero()], policy),
            Err(SturmError::Undecided)
        );
    }
}

/// A copied selector must keep its full defining row even at zero
/// steps. Retry the same source and enclose √2 between 5/4 and 3/2.
#[test]
fn owned_root_copy_and_refine() {
    use hypersolve::represented_root::refine_source_bounds;
    let source = sqrt2();
    for steps in [0, 2] {
        assert!(matches!(
            refuse_row::<Real, _>(3, || refine_source_bounds(&source, steps)),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        ));
    }
    assert_eq!(
        refine_source_bounds(&source, 0),
        Classification::Decided(source.clone())
    );
    let Classification::Decided(refined) = refine_source_bounds(&source, 2) else {
        panic!("strict refinement failed")
    };
    assert_eq!(refined.interval.lower, support::q(5, 4));
    assert_eq!(refined.interval.upper, support::q(3, 2));
    assert_eq!(
        refined.polynomial_coefficients,
        source.polynomial_coefficients
    );
    assert!(refined.is_valid());
}

/// Pin strict sign dispatch for the irrational fallback and rational
/// control construction independently of the ambient policy.
#[cfg(feature = "dispatch-trace")]
#[test]
fn owned_root_dispatch_counts() {
    use hyperreal::dispatch_trace;
    use hypersolve::root_isolation::prove_one_owned_root;
    let problem = tenth_power_problem();
    let analysis = problem.analyze();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut p = ints(&[-1, 0, 0, 0, 0, 0, 1]);
        p[6] = Real::from(2).sqrt().unwrap();
        dispatch_trace::reset();
        let singleton = dispatch_trace::with_recording(|| {
            prove_one_owned_root(&p, &Real::zero(), &Real::from(2), policy, false, false)
        });
        let trace = dispatch_trace::take_trace();
        assert_eq!(singleton, Ok(true));
        assert_eq!(
            trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
            26
        );
        assert_eq!(
            trace.path_count("hyperlimit", "compare_reals", "certified-real-ordering"),
            16
        );
        dispatch_trace::reset();
        let reports = dispatch_trace::with_recording(|| {
            hypersolve::count_bernstein_univariate_polynomial_interval_roots(
                &analysis,
                Real::zero(),
                Real::from(2),
                policy,
            )
        });
        let trace = dispatch_trace::take_trace();
        assert_eq!(reports[0].variation_bound, Some(1));
        assert_eq!(
            trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
            15
        );
        assert_eq!(trace.path_count("rational", "div", "word-sized"), 45);
    }
}

/// For x⁶ = 2 and 1 < x < 2, squaring gives the unique positive
/// cube root of two. Its eliminant (y³ − 2)² needs multiplicity
/// handling. A refused count cannot be retried on a narrower bracket.
#[test]
fn selected_image_count_failure_stops_refinement_and_arithmetic() {
    use hypersolve::{
        AlgebraicRootArithmeticOp, AlgebraicRootArithmeticStatus as Arithmetic,
        AlgebraicRootPolynomialImageStatus as Image, arithmetic_algebraic_root_representations,
        transform_algebraic_root_polynomial_image,
        work_budget::{WorkBudget, with_budget},
    };
    let source = support::root(&[-2, 0, 0, 0, 0, 0, 1], Real::one(), Real::from(2));
    let square = ints(&[0, 0, 1]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let project = || transform_algebraic_root_polynomial_image(&source, &square, policy);
        let multiply = || {
            arithmetic_algebraic_root_representations(
                &source,
                Some(&source),
                AlgebraicRootArithmeticOp::Multiply,
                policy,
            )
        };
        // The first owned x² row must be fallible even when arithmetic
        // supplies the map rather than taking caller-owned coefficients.
        let trial = with_budget(WorkBudget::UNLIMITED, || refuse_row::<Real, _>(3, multiply));
        assert_eq!(trial.usage.promotions, 0);
        let failed = trial.result.unwrap();
        assert_eq!(failed.status, Arithmetic::StorageUnavailable);
        assert!(failed.result_representation.is_none() && failed.exact_result.is_none());
        // Source normalization, Bernstein variation and primitive reduction.
        for skip in [0, 1, 2, 3] {
            let trial = with_budget(WorkBudget::UNLIMITED, || {
                refuse_matching_row::<&hyperreal::Rational, _>(7, skip, project)
            });
            assert_eq!(trial.usage.refinements, 0);
            assert_eq!(trial.usage.promotions, 1);
            let failed = trial.result.unwrap();
            assert_eq!(failed.status, Image::StorageUnavailable);
            assert_eq!(failed.image_coefficients, square);
            assert!(failed.representation.is_none());
            let failed = refuse_matching_row::<&hyperreal::Rational, _>(7, skip, multiply);
            assert_eq!(failed.status, Arithmetic::StorageUnavailable);
            assert!(failed.result_representation.is_none() && failed.exact_result.is_none());
        }
        let retry = project();
        assert_eq!(retry.status, Image::Transformed);
        let result = multiply();
        assert_eq!(result.status, Arithmetic::ComputedRepresentation);
        for root in [
            retry.representation.unwrap(),
            result.result_representation.unwrap(),
        ] {
            assert_eq!(root.constraint_index, source.constraint_index);
            assert_eq!(root.symbol, source.symbol);
            assert_eq!(root.interval_index, source.interval_index);
            support::assert_selects_root_of(&root, &support::cbrt(2), &[-2, 0, 0, 1]);
        }
    }
}

/// The cached square map shares its eliminant across both signs of
/// the sixth root. Each call still needs a fresh count and a checked
/// point-promotion attempt. Refusal never authorizes quotient fallback.
#[test]
fn selected_image_reuses_eliminant_after_refusal() {
    use hypersolve::{
        AlgebraicRootRationalImageStatus as Image, AlgebraicRootRationalMap,
        transform_algebraic_root_rational_image, transform_algebraic_root_rational_images,
        work_budget::{WorkBudget, with_budget},
    };
    let source = support::root(&[-2, 0, 0, 0, 0, 0, 1], Real::one(), Real::from(2));
    let negative = support::root(&[-2, 0, 0, 0, 0, 0, 1], Real::from(-2), Real::from(-1));
    let square = ints(&[0, 0, 1]);
    let one = ints(&[1]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let map = AlgebraicRootRationalMap::new(
            source.polynomial_coefficients.clone(),
            square.to_vec(),
            one.to_vec(),
            policy,
        );
        let query = || map.transform(&source);
        let direct = || transform_algebraic_root_rational_image(&source, &square, &one, policy);
        // Four modular GCD rows share the reference layout on 64-bit targets.
        let promotion =
            3 + 4 * usize::from(Layout::new::<u64>() == Layout::new::<&hyperreal::Rational>());
        for skip in [0, 1, promotion] {
            for failed in [
                refuse_matching_row::<&hyperreal::Rational, _>(7, skip, direct),
                refuse_matching_row::<&hyperreal::Rational, _>(7, skip, query),
            ] {
                assert_eq!(failed.status, Image::StorageUnavailable);
                assert!(failed.representation.is_none());
                assert!(
                    failed.numerator_image.is_none()
                        && failed.denominator_image.is_none()
                        && failed.quotient.is_none()
                );
                assert_eq!(failed.numerator_coefficients, square);
                assert_eq!(failed.denominator_coefficients, one);
            }
        }
        for skip in [0, 1] {
            let failed = refuse_matching_row::<Real, _>(7, skip, query);
            assert_eq!(failed.status, Image::StorageUnavailable);
            assert!(failed.representation.is_none());
        }
        for root in [&source, &negative] {
            let trial = with_budget(WorkBudget::ZERO, || map.transform(root));
            let retry = trial.result.unwrap();
            assert_eq!(retry.status, Image::Transformed);
            support::assert_selects_root_of(
                &retry.representation.unwrap(),
                &support::cbrt(2),
                &[-2, 0, 0, 1],
            );
        }
        let [failed, retry] = refuse_row::<&hyperreal::Rational, _>(7, || {
            transform_algebraic_root_rational_images(&source, [&square, &square], &one, policy)
        });
        assert_eq!(failed.status, Image::StorageUnavailable);
        assert!(failed.representation.is_none());
        assert_eq!(retry.status, Image::Transformed);
        support::assert_selects_root_of(
            &retry.representation.unwrap(),
            &support::cbrt(2),
            &[-2, 0, 0, 1],
        );
    }
}

/// For x⁶ = 2 the images x² + x of both real conjugates lie in
/// (0,6]. Refuse the Sturm chain needed to refine the original (0,2]
/// source. The retry must keep the larger value, above two.
#[test]
fn selected_image_source_refinement_refusal() {
    use hypersolve::{
        AlgebraicRootPolynomialImageStatus as Polynomial,
        AlgebraicRootRationalImageStatus as RationalImage,
        transform_algebraic_root_polynomial_image, transform_algebraic_root_rational_image,
    };
    let source = support::root(&[-2, 0, 0, 0, 0, 0, 1], Real::zero(), Real::from(2));
    let map = ints(&[0, 1, 1]);
    let one = ints(&[1]);
    let x = Real::from(2).root_n(6).unwrap();
    let expected = &x * &x + &x;
    // Four reference tables precede source refinement. The polynomial
    // path also normalizes its source. One modular row can match too.
    let skip = 4 + usize::from(Layout::new::<u64>() == Layout::new::<&hyperreal::Rational>());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let polynomial = || transform_algebraic_root_polynomial_image(&source, &map, policy);
        let rational = || transform_algebraic_root_rational_image(&source, &map, &one, policy);
        let failed = refuse_matching_row::<&hyperreal::Rational, _>(7, skip + 1, polynomial);
        assert_eq!(failed.status, Polynomial::StorageUnavailable);
        assert!(failed.representation.is_none());
        let failed = refuse_matching_row::<&hyperreal::Rational, _>(7, skip, rational);
        assert_eq!(failed.status, RationalImage::StorageUnavailable);
        assert!(failed.representation.is_none() && failed.numerator_image.is_none());
        let p = polynomial();
        let q = rational();
        assert_eq!(p.status, Polynomial::Transformed);
        assert_eq!(q.status, RationalImage::Transformed);
        // Eliminate z = x² between z³ = 2 and (y − z)² = z.
        for image in [p.representation.unwrap(), q.representation.unwrap()] {
            assert!(real_order(&image.interval.lower, &Real::from(2)).is_ge());
            support::assert_selects_root_of(&image, &expected, &[2, -12, -18, -4, 0, 0, 1]);
        }
    }
}

/// A missing report row cannot publish half a rational map or a
/// supposedly complete image. At x = 1, the geometric sum is seven.
#[test]
fn selected_image_report_copy_and_retry() {
    use hypersolve::{
        AlgebraicRootPolynomialImageStatus as Polynomial,
        AlgebraicRootRationalImageStatus as RationalImage,
        transform_algebraic_root_polynomial_image, transform_algebraic_root_rational_image,
    };
    let source = support::exact(&Real::one());
    let p = ints(&[1; 7]);
    let q = ints(&[1; 11]);
    let policy = PredicatePolicy::STRICT;
    let project = || transform_algebraic_root_polynomial_image(&source, &p, policy);
    let failed = refuse_row::<Real, _>(7, project);
    assert_eq!(failed.status, Polynomial::StorageUnavailable);
    assert!(failed.image_coefficients.is_empty() && failed.representation.is_none());
    let failed = refuse_row::<Real, _>(2, project);
    assert_eq!(failed.status, Polynomial::StorageUnavailable);
    assert_eq!(failed.image_coefficients, p);
    assert!(failed.representation.is_none());
    let retry = project();
    assert_eq!(retry.status, Polynomial::Transformed);
    assert_eq!(
        retry.representation.unwrap().exact_point_witness(),
        Some(&Real::from(7))
    );
    let ratio = || transform_algebraic_root_rational_image(&source, &p, &q, policy);
    for len in [7, 11] {
        let failed = refuse_row::<Real, _>(len, ratio);
        assert_eq!(failed.status, RationalImage::StorageUnavailable);
        assert!(failed.representation.is_none());
        assert!(
            failed.numerator_coefficients.is_empty() && failed.denominator_coefficients.is_empty()
        );
    }
    let retry = ratio();
    assert_eq!(retry.status, RationalImage::Transformed);
    assert_eq!(retry.numerator_coefficients, p);
    assert_eq!(retry.denominator_coefficients, q);
    assert_eq!(
        retry.representation.unwrap().exact_point_witness(),
        Some(&support::q(7, 11))
    );
}

/// Pin certified comparisons and integer normalization through simple
/// and repeated roots, a cached quotient and the shared-root square.
#[cfg(feature = "dispatch-trace")]
#[test]
fn selected_image_dispatch_counts() {
    use hyperreal::dispatch_trace;
    use hypersolve::{
        AlgebraicRootArithmeticOp, AlgebraicRootRationalMap,
        arithmetic_algebraic_root_representations as arithmetic,
        transform_algebraic_root_polynomial_image as polynomial,
        transform_algebraic_root_rational_image as rational,
    };
    let source = support::root(&[-2, 0, 0, 0, 0, 0, 1], Real::one(), Real::from(2));
    let square = ints(&[0, 0, 1]);
    let one = ints(&[1]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let prepared = AlgebraicRootRationalMap::new(
            source.polynomial_coefficients.clone(),
            square.to_vec(),
            one.to_vec(),
            policy,
        );
        let check = |comparisons, scales| {
            let trace = dispatch_trace::take_trace();
            assert_eq!(
                trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                comparisons
            );
            assert_eq!(
                trace.path_count("rational", "common-scale", "primitive-bigint-ratio"),
                scales
            );
        };
        for (row, comparisons, scales) in [
            (&square, 12, 11),
            (&ints(&[3, -1]), 8, 1),
            // Debug builds also validate the canonical linear witness.
            (
                &ints(&[1, 0, 0, 0, 0, 0, 1]),
                if cfg!(debug_assertions) { 7 } else { 2 },
                0,
            ),
            (&ints(&[1, -2, 1]), 10, 4),
        ] {
            dispatch_trace::reset();
            assert!(
                dispatch_trace::with_recording(|| polynomial(&source, row, policy))
                    .representation
                    .is_some()
            );
            check(comparisons, scales);
        }
        for (denominator, comparisons, scales) in [(&one, 18, 17), (&ints(&[1, 1]), 16, 8)] {
            dispatch_trace::reset();
            assert!(
                dispatch_trace::with_recording(|| rational(&source, &square, denominator, policy))
                    .representation
                    .is_some()
            );
            check(comparisons, scales);
        }
        assert!(prepared.transform(&source).representation.is_some());
        dispatch_trace::reset();
        assert!(
            dispatch_trace::with_recording(|| prepared.transform(&source))
                .representation
                .is_some()
        );
        check(18, 14);
        dispatch_trace::reset();
        assert!(
            dispatch_trace::with_recording(|| arithmetic(
                &source,
                Some(&source),
                AlgebraicRootArithmeticOp::Multiply,
                policy
            ))
            .result_representation
            .is_some()
        );
        check(12, 11);
    }
}

/// Reject each identified row in a new map, then use the same map twice.
/// Compare the selected value independently of cache state or equation scale.
fn check_map_retry(
    source: &hypersolve::AlgebraicRootRepresentation,
    numerator: &[Real],
    denominator: &[Real],
    rows: &[(usize, usize)],
    expected: &Real,
    equation: &[i64],
) {
    use hypersolve::{
        AlgebraicRootRationalImageStatus as Status, AlgebraicRootRationalMap,
        transform_algebraic_root_rational_image,
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let direct =
            || transform_algebraic_root_rational_image(source, numerator, denominator, policy);
        let reference = direct();
        // Domain refinement may itself be the refused operation. Keep the original evaluation.
        let initial = hypersolve::evaluate_rational_expression_at_algebraic_root(
            source,
            numerator,
            denominator,
            policy,
        );
        assert_eq!(reference.status, Status::Transformed);
        support::assert_selects_root_of(
            reference.representation.as_ref().unwrap(),
            expected,
            equation,
        );
        for &(len, skip) in rows {
            let map = AlgebraicRootRationalMap::new(
                source.polynomial_coefficients.clone(),
                numerator.to_vec(),
                denominator.to_vec(),
                policy,
            );
            let query = || map.transform(source);
            let refused = refuse_matching_row::<Real, _>(len, skip, query);
            assert_eq!(
                refused.status,
                Status::StorageUnavailable,
                "row {len}, skip {skip}"
            );
            assert!(refused.representation.is_none());
            assert!(
                refused.numerator_image.is_none()
                    && refused.denominator_image.is_none()
                    && refused.quotient.is_none()
            );
            assert_eq!(refused.evaluation, initial);
            assert_eq!(refused.numerator_coefficients, numerator);
            assert_eq!(refused.denominator_coefficients, denominator);
            assert_eq!(query(), reference);
            assert_eq!(query(), reference);
        }
    }
}

/// Cancel x⁴+1 after checking its sign. The two real roots of x⁶−2
/// map to 1+∛2. A rejected primitive GCD cannot disable this map.
#[test]
fn map_storage_common_factor() {
    use hypersolve::{
        AlgebraicRootRationalImageStatus as Status, AlgebraicRootRationalMap,
        transform_algebraic_root_rational_image,
        work_budget::{WorkBudget, with_budget},
    };
    let source = support::root(&[-2, 0, 0, 0, 0, 0, 1], Real::one(), Real::from(2));
    let other = support::root(&[-2, 0, 0, 0, 0, 0, 1], Real::from(-2), Real::from(-1));
    let n = ints(&[1, 0, 1, 0, 1, 0, 1]);
    let d = ints(&[1, 0, 0, 0, 1]);
    let expected = Real::one() + support::cbrt(2);
    let equation = [-3, 3, -3, 1];
    // Numerator, primitive source, norm, primitive image, retained
    // image copy, denominator, GCD and both division steps.
    check_map_retry(
        &source,
        &n,
        &d,
        &[
            (7, 0),
            (7, 1),
            (7, 2),
            (7, 3),
            (7, 4),
            (5, 0),
            (5, 1),
            (5, 2),
            (5, 3),
        ],
        &expected,
        &equation,
    );
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let map = AlgebraicRootRationalMap::new(
            source.polynomial_coefficients.clone(),
            n.to_vec(),
            d.to_vec(),
            policy,
        );
        for failed in [
            refuse_row::<&hyperreal::Rational, _>(7, || map.transform(&source)),
            refuse_row::<&hyperreal::Rational, _>(7, || {
                transform_algebraic_root_rational_image(&source, &n, &d, policy)
            }),
        ] {
            assert_eq!(failed.status, Status::StorageUnavailable);
            assert!(failed.representation.is_none() && failed.numerator_image.is_none());
        }
        let mut retry = map.transform(&other).representation.unwrap();
        support::assert_selects_root_of(&retry, &expected, &equation);
        retry.polynomial_coefficients.clear();
        let warm = with_budget(WorkBudget::ZERO, || map.transform(&source))
            .result
            .unwrap();
        assert_eq!(warm.status, Status::Transformed);
        support::assert_selects_root_of(&warm.representation.unwrap(), &expected, &equation);
    }
}

/// Modulo x⁶−2 the degree-twelve numerator x¹²−3 is one. The
/// polynomial-image fallback cannot represent the unreduced degree.
#[test]
fn map_storage_source_reduction() {
    let source = support::root(&[-2, 0, 0, 0, 0, 0, 1], Real::one(), Real::from(2));
    check_map_retry(
        &source,
        &ints(&[-3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1]),
        &[Real::one()],
        &[(13, 0), (13, 1), (7, 0), (7, 1), (7, 2)],
        &Real::one(),
        &[-1, 1],
    );
    check_map_retry(
        &source,
        &[Real::from(2)],
        &[Real::one()],
        &[(2, 0)],
        &Real::from(2),
        &[-2, 1],
    );
}

/// Both derivative products and their difference have nine coefficients.
/// The defining equation comes from multiplying (1+x⁴)y−1−x⁵ over
/// the six conjugates of x. The denominator has no real zeros.
#[test]
fn map_storage_products_and_clearing() {
    let source = support::root(&[-2, 0, 0, 0, 0, 0, 1], Real::one(), Real::from(2));
    let x = Real::from(2).root_n(6).unwrap();
    let x2 = &x * &x;
    let x4 = &x2 * &x2;
    let value = ((Real::one() + &x4 * x) / (Real::one() + x4)).unwrap();
    let n = ints(&[1, 0, 0, 0, 0, 1]);
    let d = ints(&[1, 0, 0, 0, 1]);
    let equation = [-31, -102, 39, 116, -33, -30, 25];
    check_map_retry(
        &source,
        &n,
        &d,
        &[(9, 0), (9, 1), (9, 2)],
        &value,
        &equation,
    );
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let map = hypersolve::AlgebraicRootRationalMap::new(
            source.polynomial_coefficients.clone(),
            n.to_vec(),
            d.to_vec(),
            policy,
        );
        let failed = refuse_row::<&hyperreal::Rational, _>(11, || map.transform(&source));
        assert_eq!(
            failed.status,
            hypersolve::AlgebraicRootRationalImageStatus::StorageUnavailable
        );
        assert!(failed.representation.is_none() && failed.quotient.is_none());
        support::assert_selects_root_of(
            &map.transform(&source).representation.unwrap(),
            &value,
            &equation,
        );
    }
}

/// Refinement needs a separate copy of the selected source. For the
/// second input, x³ reduces to 20x−25 with a pole at 5/4. The original
/// branch still encloses the smaller root of 125y²+125y−11.
#[test]
fn map_storage_domain_and_original_branch() {
    let source = support::root(&[-2, 0, 0, 0, 0, 0, 1], Real::one(), Real::from(2));
    let x = Real::from(2).root_n(6).unwrap();
    let t = x - Real::one();
    let value = (Real::one() / (&t * &t + Real::one())).unwrap();
    check_map_retry(
        &source,
        &[Real::one()],
        &ints(&[2, -2, 1]),
        &[(7, 1)],
        &value,
        &[1, -12, 60, -164, 192, -144, 68],
    );
    let source = support::root(&[25, -20, 0, 1], Real::one(), Real::from(2));
    let value = ((Real::from(-125) - support::sqrt(21125)) / Real::from(250)).unwrap();
    check_map_retry(
        &source,
        &ints(&[-2, -2, 1]),
        &ints(&[0, 0, 0, 1]),
        &[(5, 0), (5, 1), (5, 2)],
        &value,
        &[-11, 125, 125],
    );
}

/// The singleton x=4 requires one two-term output row for each map.
/// Refusing it must retain the failure classification across point APIs.
#[test]
fn map_storage_point_images() {
    use hypersolve::{
        AlgebraicRootAffineTransformStatus as Affine, AlgebraicRootMobiusTransformStatus as Mobius,
        AlgebraicRootRationalImageStatus as Ratio, AlgebraicRootSquareRootStatus as Square,
        square_root_algebraic_root_representation as sqrt,
        transform_algebraic_root_affine as affine, transform_algebraic_root_mobius as mobius,
        transform_algebraic_root_rational_image as ratio,
    };
    let mut source = support::exact(&Real::from(4));
    source.constraint_index = 3;
    source.interval_index = 7;
    let check = |image: hypersolve::AlgebraicRootRepresentation, expected: Real| {
        assert_eq!(image.constraint_index, source.constraint_index);
        assert_eq!(image.interval_index, source.interval_index);
        assert_eq!(image.symbol, source.symbol);
        assert!(image.is_valid());
        assert_eq!(image.exact_point_witness(), Some(&expected));
        assert_eq!(image.polynomial_coefficients, [-expected, Real::one()]);
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for offset in [Real::one(), support::sqrt(2)] {
            let run = || affine(&source, Real::one(), offset.clone(), policy);
            let failed = refuse_row::<Real, _>(2, run);
            assert_eq!(failed.status, Affine::StorageUnavailable);
            assert!(failed.representation.is_none());
            let retry = run();
            assert_eq!(retry.status, Affine::Transformed);
            check(retry.representation.unwrap(), Real::from(4) + offset);
        }
        let run = || {
            mobius(
                &source,
                Real::one(),
                Real::one(),
                Real::one(),
                Real::zero(),
                policy,
            )
        };
        let failed = refuse_row::<Real, _>(2, run);
        assert_eq!(failed.status, Mobius::StorageUnavailable);
        assert!(failed.representation.is_none());
        let retry = run();
        assert_eq!(retry.status, Mobius::Transformed);
        check(retry.representation.unwrap(), support::q(5, 4));
        let run = || ratio(&source, &[Real::from(2)], &[Real::from(3)], policy);
        let failed = refuse_row::<Real, _>(2, run);
        assert_eq!(failed.status, Ratio::StorageUnavailable);
        assert!(failed.representation.is_none());
        let retry = run();
        assert_eq!(retry.status, Ratio::Transformed);
        check(retry.representation.unwrap(), support::q(2, 3));
    }
    let run = || sqrt(&source, 1);
    let failed = refuse_row::<Real, _>(2, run);
    assert_eq!(failed.status, Square::StorageUnavailable);
    assert!(failed.representation.is_none());
    let retry = run();
    assert_eq!(retry.status, Square::Transformed);
    check(retry.representation.unwrap(), Real::from(2));
}

/// Count rational comparisons and primitive scalings before and after
/// cancellation, source division, and a fully warmed direct elimination.
#[cfg(feature = "dispatch-trace")]
#[test]
fn map_storage_dispatch() {
    use hyperreal::dispatch_trace;
    use hypersolve::{AlgebraicRootRationalMap, transform_algebraic_root_rational_image};
    let source = support::root(&[-2, 0, 0, 0, 0, 0, 1], Real::one(), Real::from(2));
    let factor = ints(&[1, 0, 0, 0, 1]);
    let common = ints(&[1, 0, 1, 0, 1, 0, 1]);
    let check = |comparisons, scales| {
        let trace = dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
            comparisons
        );
        assert_eq!(
            trace.path_count("rational", "common-scale", "primitive-bigint-ratio"),
            scales
        );
    };
    use hypersolve::{
        square_root_algebraic_root_representation, transform_algebraic_root_affine,
        transform_algebraic_root_mobius,
    };
    let point = support::exact(&Real::from(4));
    // Debug builds replay the linear carrier. The square-root consumer
    // also validates the point on return from the shared constructor.
    let point_count = |debug| if cfg!(debug_assertions) { debug } else { 5 };
    dispatch_trace::reset();
    assert!(
        dispatch_trace::with_recording(|| square_root_algebraic_root_representation(&point, 1))
            .representation
            .is_some()
    );
    check(point_count(15), 0);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (offset, comparisons) in [(Real::one(), 10), (support::sqrt(2), 7)] {
            dispatch_trace::reset();
            assert!(
                dispatch_trace::with_recording(|| transform_algebraic_root_affine(
                    &point,
                    Real::one(),
                    offset,
                    policy
                ))
                .representation
                .is_some()
            );
            check(point_count(comparisons), 0);
        }
        dispatch_trace::reset();
        assert!(
            dispatch_trace::with_recording(|| transform_algebraic_root_mobius(
                &point,
                Real::one(),
                Real::one(),
                Real::one(),
                Real::zero(),
                policy
            ))
            .representation
            .is_some()
        );
        check(point_count(10), 0);
        dispatch_trace::reset();
        assert!(
            dispatch_trace::with_recording(|| transform_algebraic_root_rational_image(
                &point,
                &[Real::from(2)],
                &[Real::from(3)],
                policy
            ))
            .representation
            .is_some()
        );
        check(5, 0);
        for (n, d, comparisons, scales) in [
            (&common, &factor, 30, 19),
            (&ints(&[1, 0, 0, 0, 0, 1]), &factor, 16, 8),
            (
                &ints(&[-3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1]),
                &ints(&[1]),
                if cfg!(debug_assertions) { 22 } else { 17 },
                1,
            ),
        ] {
            dispatch_trace::reset();
            assert!(
                dispatch_trace::with_recording(|| transform_algebraic_root_rational_image(
                    &source, n, d, policy
                ))
                .representation
                .is_some()
            );
            check(comparisons, scales);
        }
        let map = AlgebraicRootRationalMap::new(
            source.polynomial_coefficients.clone(),
            common.to_vec(),
            factor.to_vec(),
            policy,
        );
        assert!(map.transform(&source).representation.is_some());
        dispatch_trace::reset();
        assert!(
            dispatch_trace::with_recording(|| map.transform(&source))
                .representation
                .is_some()
        );
        check(18, 14);
    }
    // The negative sheet must clear the excluded root at zero before
    // reversing the interval. Measure the successful split and image.
    let boundary = support::root(&[0, -2, 0, 0, 0, 0, 1], Real::zero(), Real::from(2));
    dispatch_trace::reset();
    let signed =
        dispatch_trace::with_recording(|| square_root_algebraic_root_representation(&boundary, -1));
    assert_eq!(
        signed.status,
        hypersolve::AlgebraicRootSquareRootStatus::Transformed
    );
    check(30, 1);
}

/// Refuse the analysis tables in construction order. The two columns
/// sharing z must both survive, including on an inactive source row.
/// Checking the original model again must recover every coefficient form.
#[test]
fn analysis_storage_retry() {
    use hypersolve::{
        AffineResidual, Constraint, ConstraintFacts, Expr, Problem, ProblemAnalysis,
        QuadraticResidual, UnivariateQuadraticResidual,
    };
    let mut problem = Problem::default();
    let id = problem.add_variable("z", Real::one());
    problem.add_variable("alias", Real::one());
    problem.variables[1].symbol = id.into();
    let z = Expr::symbol(id.into(), "z");
    for power in 1..=3 {
        problem.add_constraint(Constraint::equality(
            "z".repeat(157),
            z.clone().powi(power) - Expr::int(2),
        ));
    }
    problem.constraints[2].active = false;
    let run = || ProblemAnalysis::try_from(&problem);
    let reference = problem.analyze();
    for failed in [
        refuse_row::<ConstraintFacts, _>(3, run),
        refuse_row::<Vec<bool>, _>(3, run),
        refuse_row::<Option<AffineResidual>, _>(3, run),
        refuse_row::<Option<UnivariateQuadraticResidual>, _>(3, run),
        refuse_row::<Option<QuadraticResidual>, _>(3, run),
        refuse_row::<u8, _>(157, run),
    ] {
        assert!(failed.is_err());
        let retry = run().unwrap();
        assert_eq!(retry.facts(), reference.facts());
        assert_eq!(retry.facts().active_constraint_count, 2);
        assert_eq!(retry.constraints(), reference.constraints());
        assert_eq!(retry.constraints()[2].dependent_columns, [0, 1]);
        assert_eq!(
            retry.jacobian_sparsity(),
            [vec![true, true], vec![true, true], vec![true, true]]
        );
        assert_eq!(retry.affine_residuals(), reference.affine_residuals());
        assert_eq!(retry.quadratic_residuals(), reference.quadratic_residuals());
        assert_eq!(
            retry.univariate_quadratic_residuals(),
            reference.univariate_quadratic_residuals()
        );
    }
}

/// Squaring ∛2 gives the positive root of y³−4. Refuse both
/// multiplication matrices, the determinant table and the last
/// four-slot quotient before sampling or publishing a different root.
#[test]
fn quotient_storage_map() {
    use hypersolve::{
        AlgebraicRootPolynomialImageStatus as Status, transform_algebraic_root_polynomial_image,
    };
    let root = support::cbrt2();
    let map = ints(&[0, 0, 1]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || transform_algebraic_root_polynomial_image(&root, &map, policy);
        for failed in [
            refuse_row::<num::BigInt, _>(9, run),
            refuse_matching_row::<num::BigInt, _>(9, 1, run),
            refuse_row::<Vec<num::BigInt>, _>(9, run),
            refuse_final_row::<num::BigInt, _>(4, run),
        ] {
            assert_eq!(failed.status, Status::StorageUnavailable);
            assert!(failed.representation.is_none());
            assert_eq!(failed.image_coefficients, map);
            let retry = run();
            assert_eq!(retry.status, Status::Transformed);
            support::assert_selects_root_of(
                retry.representation.as_ref().unwrap(),
                &support::cbrt(4),
                &[-4, 0, 0, 1],
            );
        }
        #[cfg(feature = "dispatch-trace")]
        check_quotient_dispatch(run, 2, 6, 0);
    }
}

/// Eliminate x³−2 from y−ax. The signed monic norm is y³−2a³.
/// Both the integral and exact radical paths must return a storage
/// failure before tensor grid interpolation, and retain scale on retry.
#[test]
fn quotient_storage_tensor() {
    use hypersolve::{
        DenseTensorPolynomial, TensorConstraintResultantStatus as Status,
        resultant_tensor_polynomial_univariate_constraint,
    };
    let constraint = ints(&[-2, 0, 0, 1]);
    for (scale, constant) in [
        (Real::one(), Real::from(-2)),
        (support::sqrt(2), Real::from(-4) * support::sqrt(2)),
    ] {
        let relation = DenseTensorPolynomial::try_new(
            vec![2, 2],
            vec![Real::zero(), Real::one(), -scale.clone(), Real::zero()],
        )
        .unwrap();
        let run =
            || resultant_tensor_polynomial_univariate_constraint(&relation, &constraint, 0, -64);
        let failures = if scale == Real::one() {
            [
                refuse_row::<num::BigInt, _>(9, run),
                refuse_row::<Vec<num::BigInt>, _>(9, run),
            ]
        } else {
            [
                refuse_row::<Real, _>(9, run),
                // Refuse normalization independently of the matrix.
                refuse_row::<Real, _>(4, run),
            ]
        };
        for failed in failures {
            assert_eq!(failed.status, Status::AllocationFailed);
            assert!(failed.resultant.is_none());
            assert!(failed.resultant_error.is_none());
            let retry = run();
            assert_eq!(retry.status, Status::Constructed);
            assert_eq!(
                retry.resultant.unwrap().coefficients(),
                [constant.clone(), Real::zero(), Real::zero(), Real::one()]
            );
        }
        #[cfg(feature = "dispatch-trace")]
        if scale == Real::one() {
            check_quotient_dispatch(run, 1, 0, 0);
        } else {
            check_quotient_dispatch(run, 0, 66, 7);
        }
    }
}

/// The radical norm of y−√2x over x⁵ = 2 has 32 subset states.
/// Use degree five because the cubic subset table can share a layout
/// with the four normalized constraint coefficients. Check the full
/// signed norm on retry, including the factor (√2)⁵ = 4√2.
#[test]
fn quotient_storage_subsets() {
    use hypersolve::{
        DenseTensorPolynomial, TensorConstraintResultantStatus as Status,
        resultant_tensor_polynomial_univariate_constraint,
    };
    let constraint = ints(&[-2, 0, 0, 0, 0, 1]);
    let relation = DenseTensorPolynomial::try_new(
        vec![2, 2],
        vec![Real::zero(), Real::one(), -support::sqrt(2), Real::zero()],
    )
    .unwrap();
    let run = || resultant_tensor_polynomial_univariate_constraint(&relation, &constraint, 0, -64);
    let failed = refuse_row::<Option<Vec<Real>>, _>(32, run);
    assert_eq!(failed.status, Status::AllocationFailed);
    assert!(failed.resultant.is_none());
    assert!(failed.resultant_error.is_none());
    let retry = run();
    assert_eq!(retry.status, Status::Constructed);
    let mut expected = ints(&[0, 0, 0, 0, 0, 1]);
    expected[0] = Real::from(-8) * support::sqrt(2);
    assert_eq!(retry.resultant.unwrap().coefficients(), expected);
}

/// A missing quotient matrix must not leave the caller with a
/// projected polynomial. Retry y−x at x³ = 2 with the original root.
#[test]
fn quotient_storage_fiber() {
    use hypersolve::{
        AlgebraicFiberProjectionStatus as Status, BivariatePolynomial, CurveResultantParameter,
        project_bivariate_fiber_at_algebraic_parameter,
    };
    let root = support::cbrt2();
    let relation = BivariatePolynomial::new(vec![ints(&[0, -1]), ints(&[1])]);
    let run = || {
        project_bivariate_fiber_at_algebraic_parameter(
            &relation,
            CurveResultantParameter::Second,
            &root,
            3,
        )
    };
    for failed in [
        refuse_row::<num::BigInt, _>(9, run),
        refuse_row::<Vec<num::BigInt>, _>(9, run),
    ] {
        assert_eq!(failed.status, Status::StorageUnavailable);
        assert!(failed.coefficients.is_empty());
        let retry = run();
        assert_eq!(retry.status, Status::Constructed);
        assert_eq!(retry.coefficients, ints(&[-2, 0, 0, 1]));
    }
    #[cfg(feature = "dispatch-trace")]
    check_quotient_dispatch(run, 2, 3, 0);
}

/// Independently selected roots x = y = ∛2 make y−x exactly zero.
/// A refused norm in the strict local proof must stop before the
/// global image or any terminal sign. Retry the same isolators.
#[test]
fn quotient_storage_two_roots() {
    use hypersolve::{DenseTensorPolynomial, represented_root::dense_tuple_sign_by_refinement};
    let roots = [support::cbrt2(), support::cbrt2()];
    let coefficients = ints(&[0, 1, -1, 0]);
    let polynomial = DenseTensorPolynomial::try_new(vec![2, 2], coefficients.clone()).unwrap();
    let lifted = DenseTensorPolynomial::try_new(vec![2, 2, 1], coefficients).unwrap();
    let context = Context::strict();
    let run = || dense_tuple_sign_by_refinement(&polynomial, &lifted, &roots, &context);
    for failed in [
        refuse_row::<num::BigInt, _>(9, run),
        refuse_row::<Vec<num::BigInt>, _>(9, run),
    ] {
        assert_eq!(
            failed,
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(run(), Classification::Decided(RealSign::Zero));
    }
}

/// With u = x and z = u at x³ = 2 the first norm gives z−x.
/// Refusing the global norm must preserve that local relation and
/// leave the global coefficients empty until a successful retry.
#[test]
fn quotient_storage_retained_image() {
    use hypersolve::{
        AlgebraicFiberPolynomialImageProjectionConfig as Config,
        AlgebraicFiberPolynomialImageProjectionStatus as Status, BivariatePolynomial,
        CurveResultantParameter::{First, Second},
        project_algebraic_fiber_polynomial_image,
    };
    let root = support::cbrt2();
    let relation = BivariatePolynomial::new(vec![ints(&[0, 1]), ints(&[-1])]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || {
            project_algebraic_fiber_polynomial_image(
                &relation,
                First,
                &relation,
                Second,
                &root,
                Config {
                    max_fiber_degree: 1,
                    max_retained_degree: 3,
                    max_image_degree_bound: 1,
                },
                policy,
            )
        };
        let failed = refuse_row::<num::BigInt, _>(9, run);
        assert_eq!(failed.status, Status::StorageUnavailable);
        assert!(failed.coefficients.is_empty());
        assert_eq!(failed.retained_relation.as_ref(), Some(&relation));
        let retry = run();
        assert_eq!(retry.status, Status::Constructed);
        assert_eq!(retry.retained_relation, failed.retained_relation);
        assert_eq!(retry.coefficients, ints(&[-2, 0, 0, 1]));
    }
}

/// The checked analysis must retain the three coefficient scans and
/// the same scalar constructions as ordinary analysis of zᵏ−2.
#[cfg(feature = "dispatch-trace")]
#[test]
fn analysis_storage_dispatch() {
    use hyperreal::dispatch_trace;
    use hypersolve::{Constraint, Expr, Problem, ProblemAnalysis};
    let mut problem = Problem::default();
    let id = problem.add_variable("z", Real::zero());
    let z = Expr::symbol(id.into(), "z");
    for k in 1..=3 {
        problem.add_constraint(Constraint::equality(
            "row",
            z.clone().powi(k) - Expr::int(2),
        ));
    }
    for checked in [false, true] {
        dispatch_trace::reset();
        let analysis = dispatch_trace::with_recording(|| {
            if checked {
                ProblemAnalysis::try_from(&problem).unwrap()
            } else {
                problem.analyze()
            }
        });
        let trace = dispatch_trace::take_trace();
        assert_eq!(analysis.facts().polynomial_active_rows, 3);
        assert_eq!(trace.path_count("real", "exact_set_facts", "scan"), 3);
        assert_eq!(trace.path_count("real", "constructor", "zero"), 10);
        assert_eq!(trace.path_count("real", "constructor", "one"), 5);
    }
}

/// Count primitive rational scaling and scalar construction after a
/// retry. Return the trace for path-specific assertions. The division-free
/// radical determinant uses a different route.
#[cfg(feature = "dispatch-trace")]
fn check_quotient_dispatch<T>(
    run: impl FnOnce() -> T,
    scales: u64,
    zeros: u64,
    ones: u64,
) -> hyperreal::dispatch_trace::TraceSnapshot {
    use hyperreal::dispatch_trace;
    dispatch_trace::reset();
    let _report = dispatch_trace::with_recording(run);
    let trace = dispatch_trace::take_trace();
    assert_eq!(
        trace.path_count("rational", "common-scale", "primitive-bigint-ratio"),
        scales
    );
    assert_eq!(trace.path_count("real", "constructor", "zero"), zeros);
    assert_eq!(trace.path_count("real", "constructor", "one"), ones);
    assert_eq!(trace.correlation_summary().approximation_events, 0);
    trace
}

/// Count successful requests of this layout so earlier coefficient
/// scratch cannot intercept a refusal meant for the final export.
fn refuse_final_row<T, R>(length: usize, run: impl Fn() -> R) -> R {
    refuse_row_from_end::<T, _>(length, 0, run)
}

/// Count matching requests on a successful run, then refuse a row with
/// exactly `later` further requests of this layout in that baseline.
fn refuse_row_from_end<T, R>(length: usize, later: usize, run: impl Fn() -> R) -> R {
    refuse_layout_from_end(Layout::array::<T>(length).unwrap(), later, run)
}

/// Locate a private allocation by layout and distance from the last match.
/// Count a successful attempt first so unrelated startup work cannot shift
/// the measured request. A mutable closure may restore its own inputs.
fn refuse_layout_from_end<R>(layout: Layout, later: usize, mut run: impl FnMut() -> R) -> R {
    ROW.set(Some((layout, usize::MAX)));
    let baseline = run();
    let (_, remaining) = ROW.take().unwrap();
    drop(baseline);
    let count = usize::MAX - remaining;
    assert!(count > later);
    refuse_layout(layout, count - 1 - later, run)
}

/// Reject the retained fiber grid for u⁵=x at x³=2. Neither the
/// input transpose, the local multiplication matrix nor its four-row
/// principal minor may be silently skipped. Reproject the retry's
/// retained equation z⁵=x to check z¹⁵=2 independently of the local norm.
#[test]
fn fiber_storage_quotient() {
    use hypersolve::{
        AlgebraicFiberPolynomialImageProjectionConfig as Config,
        AlgebraicFiberPolynomialImageProjectionStatus as Status, AlgebraicFiberProjectionStatus,
        BivariatePolynomial,
        CurveResultantParameter::{First, Second},
        project_algebraic_fiber_polynomial_image,
        project_algebraic_fiber_polynomial_image_relation,
        project_bivariate_fiber_at_algebraic_parameter,
    };
    let root = support::cbrt2();
    let fiber = BivariatePolynomial::new(vec![ints(&[0, 0, 0, 0, 0, 1]), ints(&[-1])]);
    let image = BivariatePolynomial::new(vec![ints(&[0, 1]), ints(&[-1])]);
    let config = Config {
        max_fiber_degree: 5,
        max_retained_degree: 3,
        max_image_degree_bound: 5,
    };
    let mut expected = vec![Real::zero(); 16];
    expected[0] = Real::from(-2);
    expected[15] = Real::one();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let local = || {
            project_algebraic_fiber_polynomial_image_relation(
                &fiber, First, &image, Second, &root, config, policy,
            )
        };
        for failed in [
            refuse_row::<Vec<Real>, _>(6, local),
            refuse_matching_row::<Vec<Real>, _>(6, 1, local),
            refuse_row::<Vec<Real>, _>(25, local),
            refuse_row::<Vec<Real>, _>(16, local),
        ] {
            assert_eq!(failed.status, Status::StorageUnavailable);
            assert!(failed.coefficients.is_empty());
            assert!(failed.retained_relation.is_none());
            assert!(failed.identically_zero_fiber_factor.is_none());
        }
        let retry = local();
        assert_eq!(retry.status, Status::Constructed);
        assert_eq!(retry.certainty, hyperlimit::Certainty::Exact);
        assert!(retry.coefficients.is_empty());
        let relation = retry.retained_relation.unwrap();
        assert_eq!(relation, fiber);
        let project = || project_bivariate_fiber_at_algebraic_parameter(&relation, First, &root, 3);
        let refused = refuse_row::<Vec<Real>, _>(6, project);
        assert_eq!(
            refused.status,
            AlgebraicFiberProjectionStatus::StorageUnavailable
        );
        assert!(refused.coefficients.is_empty());
        let norm = project();
        assert_eq!(norm.status, AlgebraicFiberProjectionStatus::Constructed);
        assert_eq!(norm.coefficients, expected);
        let global = || {
            project_algebraic_fiber_polynomial_image(
                &fiber, First, &image, Second, &root, config, policy,
            )
        };
        let result = global();
        assert_eq!(result.status, Status::Constructed);
        assert_eq!(result.coefficients, expected);
        assert_eq!(result.retained_relation.as_ref(), Some(&fiber));
        #[cfg(feature = "dispatch-trace")]
        {
            check_quotient_dispatch(local, 2, 358, 8);
            check_quotient_dispatch(global, 4, 358, 9);
            check_quotient_dispatch(project, 2, 8, 0);
        }
    }
}

/// Refuse the final table and the last fourteen-term output row of
/// z¹³−u² at u=x. The missing x term must retain its exact zero
/// slot between the constant and quadratic rows of the retry.
#[test]
fn fiber_storage_export() {
    use hypersolve::{
        AlgebraicFiberPolynomialImageProjectionConfig as Config,
        AlgebraicFiberPolynomialImageProjectionStatus as Status, BivariatePolynomial,
        CurveResultantParameter::{First, Second},
        project_algebraic_fiber_polynomial_image_relation,
    };
    let root = support::cbrt2();
    let fiber = BivariatePolynomial::new(vec![ints(&[0, 1]), ints(&[-1])]);
    let mut leading = vec![Real::zero(); 14];
    leading[13] = Real::one();
    let image = BivariatePolynomial::new(vec![leading, ints(&[0]), ints(&[-1])]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || {
            project_algebraic_fiber_polynomial_image_relation(
                &fiber,
                First,
                &image,
                Second,
                &root,
                Config {
                    max_fiber_degree: 1,
                    max_retained_degree: 3,
                    max_image_degree_bound: 13,
                },
                policy,
            )
        };
        for failed in [
            refuse_final_row::<Real, _>(14, run),
            refuse_final_row::<Vec<Real>, _>(3, run),
        ] {
            assert_eq!(failed.status, Status::StorageUnavailable);
            assert_eq!((failed.fiber_degree, failed.image_degree_bound), (1, 13));
            assert!(failed.retained_relation.is_none());
            assert!(failed.coefficients.is_empty());
            let retry = run();
            assert_eq!(retry.status, Status::Constructed);
            assert_eq!(retry.retained_relation.as_ref(), Some(&image));
            assert!(retry.coefficients.is_empty());
        }
        #[cfg(feature = "dispatch-trace")]
        check_quotient_dispatch(run, 2, 139, 3);
    }
}

/// Refuse the Sylvester matrix and the first
/// unit pivot minor for z²−1 and z³−2. A denied pivot must stop before
/// Berkowitz fallback. The resultant on retry is (1−2)(−1−2) = 3.
#[test]
fn fiber_storage_subresultant() {
    use hypersolve::{
        AlgebraicFiberSubresultantError as Error, BivariatePolynomial,
        subresultant_in_algebraic_fiber,
    };
    let root = support::cbrt2();
    let fiber = BivariatePolynomial::new(vec![ints(&[0, 0, 0, 0, 0, 1]), ints(&[-1])]);
    let constant = |n| BivariatePolynomial::new(vec![ints(&[n])]);
    let first = [-1, 0, 1].map(constant);
    let second = [-2, 0, 0, 1].map(constant);
    let run = || subresultant_in_algebraic_fiber(&first, &second, 0, &fiber, &root);
    for failed in [
        refuse_row::<Vec<Real>, _>(25, run),
        refuse_row::<Vec<Real>, _>(16, run),
    ] {
        assert_eq!(failed, Err(Error::StorageUnavailable));
        assert_eq!(run().unwrap(), [constant(3)]);
    }
    // A second 5×5 table would duplicate the whole order-zero matrix.
    let layout = Layout::array::<Vec<Real>>(25).unwrap();
    ROW.set(Some((layout, 1)));
    let result = run();
    assert_eq!(ROW.take(), Some((layout, 0)));
    assert_eq!(result.unwrap(), [constant(3)]);
    #[cfg(feature = "dispatch-trace")]
    check_quotient_dispatch(run, 0, 77, 3);

    // Order one for z³−2 and z⁴−3 uses a 5×6 rectangle and a 5×5
    // minor. Eliminating the first three monic columns leaves
    // [[2, −3, 0], [0, 2, −3]], giving −6 and 4 in ascending order.
    let third = [-3, 0, 0, 0, 1].map(constant);
    let linear = || subresultant_in_algebraic_fiber(&second, &third, 1, &fiber, &root);
    for failed in [
        refuse_row::<Vec<Real>, _>(30, linear),
        refuse_row::<Vec<Real>, _>(25, linear),
    ] {
        assert_eq!(failed, Err(Error::StorageUnavailable));
        assert_eq!(linear().unwrap(), [constant(-6), constant(4)]);
    }
}

/// At x³ = 2 the equations (u−x)(u−1)² and (u−1)(z−u)
/// leave the double foreign component u=1. Retry must distinguish
/// that factor from z=x and recover the same residual by deflation.
#[test]
fn fiber_storage_saturation() {
    use hypersolve::{
        AlgebraicFiberDiagonalDeflationStatus as Deflation,
        AlgebraicFiberPolynomialImageProjectionConfig as Config,
        AlgebraicFiberPolynomialImageProjectionStatus as Status, BivariatePolynomial,
        CurveResultantParameter::{First, Second},
        deflate_bivariate_fiber_diagonal_root_at_algebraic_parameter,
        project_algebraic_fiber_polynomial_image,
    };
    let root = support::cbrt2();
    let fiber = BivariatePolynomial::new(vec![ints(&[0, 1, -2, 1]), ints(&[-1, 2, -1])]);
    let image = BivariatePolynomial::new(vec![ints(&[0, -1]), ints(&[1, 1]), ints(&[-1])]);
    let residual = BivariatePolynomial::new(vec![ints(&[1, -2, 1])]);
    let retained = BivariatePolynomial::new(vec![ints(&[0, 1]), ints(&[-1])]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || {
            project_algebraic_fiber_polynomial_image(
                &fiber,
                First,
                &image,
                Second,
                &root,
                Config {
                    max_fiber_degree: 3,
                    max_retained_degree: 3,
                    max_image_degree_bound: 3,
                },
                policy,
            )
        };
        let failed = refuse_final_row::<Vec<Real>, _>(2, run);
        assert_eq!(failed.status, Status::StorageUnavailable);
        assert!(failed.coefficients.is_empty());
        assert!(failed.retained_relation.is_none());
        assert!(failed.identically_zero_fiber_factor.is_none());
        let retry = run();
        assert_eq!(retry.status, Status::Constructed);
        assert_eq!(retry.certainty, hyperlimit::Certainty::Exact);
        assert_eq!(retry.coefficients, ints(&[-2, 0, 0, 1]));
        assert_eq!(retry.retained_relation.as_ref(), Some(&retained));
        assert_eq!(
            retry.identically_zero_fiber_factor.as_ref(),
            Some(&residual)
        );

        let deflate = || {
            deflate_bivariate_fiber_diagonal_root_at_algebraic_parameter(
                &fiber, First, &root, policy,
            )
        };
        let denied = refuse_final_row::<Real, _>(3, deflate);
        assert_eq!(denied.status, Deflation::StorageUnavailable);
        assert_eq!(denied.multiplicity, 0);
        assert!(denied.reduced_polynomial.is_none());
        let reduced = deflate();
        assert_eq!(reduced.status, Deflation::Deflated);
        assert_eq!(reduced.multiplicity, 1);
        assert_eq!(reduced.reduced_polynomial.as_ref(), Some(&residual));
        #[cfg(feature = "dispatch-trace")]
        {
            check_quotient_dispatch(run, 39, 510, 22);
            check_quotient_dispatch(deflate, 2, 31, 2);
        }
    }
}

/// Specialize u²/(1+u) at u=x=∛2. A refused relation cannot
/// discard the denominator or authorize a projected root. Retry
/// must preserve (1+x)z−x², with the retained axis first.
#[test]
fn fiber_storage_rational_relation() {
    use hypersolve::{
        AlgebraicFiberPolynomialImageProjectionConfig as Config,
        AlgebraicFiberPolynomialImageProjectionStatus as Status, BivariatePolynomial,
        CurveResultantParameter::First, project_algebraic_fiber_rational_image_relation,
    };
    let root = support::cbrt2();
    let fiber = BivariatePolynomial::new(vec![ints(&[0, 1]), ints(&[-1])]);
    let numerator = BivariatePolynomial::new(vec![ints(&[0, 0, 1])]);
    let denominator = BivariatePolynomial::new(vec![ints(&[1, 1])]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || {
            project_algebraic_fiber_rational_image_relation(
                &fiber,
                First,
                &numerator,
                &denominator,
                &root,
                Config {
                    max_fiber_degree: 1,
                    max_retained_degree: 3,
                    max_image_degree_bound: 1,
                },
                policy,
            )
        };
        let failed = refuse_final_row::<Vec<Real>, _>(3, run);
        assert_eq!(failed.status, Status::StorageUnavailable);
        assert!(failed.retained_relation.is_none());
        assert!(failed.coefficients.is_empty());
        let retry = run();
        assert_eq!(retry.status, Status::Constructed);
        assert_eq!(retry.certainty, hyperlimit::Certainty::Exact);
        assert!(retry.coefficients.is_empty());
        assert!(retry.identically_zero_fiber_factor.is_none());
        assert_eq!(
            retry.retained_relation.unwrap().coefficients,
            [ints(&[0, 1]), ints(&[0, 1]), ints(&[-1])]
        );
        #[cfg(feature = "dispatch-trace")]
        check_quotient_dispatch(run, 2, 45, 3);
    }
}

/// The positive common root of x¹⁰ − 1 and x⁷ − 1 is 1. Pseudo-division
/// first leaves x³ − 1, then x − 1. No partial sequence proves the count.
#[test]
fn integer_fiber_storage() {
    use hypersolve::{
        AlgebraicFiberRootCountStatus as Status, BivariatePolynomial, CurveResultantParameter,
        count_bivariate_common_fiber_roots_at_algebraic_parameter,
    };
    let first = BivariatePolynomial::new(vec![ints(&[-1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1])]);
    let second = BivariatePolynomial::new(vec![ints(&[-1, 0, 0, 0, 0, 0, 0, 1])]);
    let root = sqrt2();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let count = || {
            count_bivariate_common_fiber_roots_at_algebraic_parameter(
                &first,
                &second,
                CurveResultantParameter::First,
                &root,
                &Real::zero(),
                &Real::from(2),
                policy,
            )
        };
        for failed in [
            refuse_row::<num::BigInt, _>(11, count),
            refuse_row::<num::BigInt, _>(8, count),
        ] {
            assert_eq!(failed.status, Status::StorageUnavailable);
            assert_eq!(failed.distinct_root_count, None);
            assert_eq!(failed.sturm_sequence_length, 0);
            assert_eq!(
                failed.message,
                Some("could not reserve storage for fiber root counting")
            );
        }
        let retry = count();
        assert_eq!(retry.status, Status::Counted);
        assert_eq!(retry.distinct_root_count, Some(1));
        #[cfg(feature = "dispatch-trace")]
        {
            use hyperreal::dispatch_trace;
            dispatch_trace::reset();
            let replay = dispatch_trace::with_recording(count);
            let paths = dispatch_trace::take_trace();
            assert_eq!(retry, replay);
            assert_eq!(
                paths.path_count("rational", "common-scale", "primitive-bigint-ratio"),
                4
            );
            assert_eq!(
                paths.path_count("hyperlimit", "compare_reals", "exact-rational"),
                13
            );
            assert_eq!(paths.correlation_summary().approximation_events, 0);
        }
        assert_eq!(retry.certainty, hyperlimit::Certainty::Exact);
    }
}

/// For degree-ten x¹⁰ − 1, refusing a coefficient view or a residue
/// vector must stop the proof. Against x − 2 the retry is coprime.
#[test]
fn integer_fiber_modular_filter_storage() {
    use hypersolve::{ModularCoprimality, univariate_polynomials_modular_coprimality};
    let first = ints(&[-1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1]);
    let second = ints(&[-2, 1]);
    let run = || univariate_polynomials_modular_coprimality(&first, &second);
    for denied in [
        refuse_row::<&hyperreal::Rational, _>(11, run),
        refuse_row::<&hyperreal::Rational, _>(2, run),
        refuse_final_row::<u64, _>(11, run),
        refuse_final_row::<u64, _>(2, run),
    ] {
        assert_eq!(denied, ModularCoprimality::StorageUnavailable);
    }
    assert_eq!(run(), ModularCoprimality::Coprime);
    // A later refusal overrides earlier modular evidence of a shared root.
    let linear = ints(&[-1, 1]);
    let shared = || univariate_polynomials_modular_coprimality(&first, &linear);
    assert_eq!(
        refuse_final_row::<u64, _>(11, shared),
        ModularCoprimality::StorageUnavailable
    );
    assert_eq!(shared(), ModularCoprimality::CommonFactorLikely);
}

/// The leading y⁷ terms in y⁷ ± α survive every sample. With
/// α² = 2 their resultant has degree bound 14 in the generator.
/// Refusing the fifteen interpolation points must leave the count open.
#[test]
fn integer_fiber_modular_extension_storage() {
    use hypersolve::{
        AlgebraicFiberRootCountStatus as Status, BivariatePolynomial, CurveResultantParameter,
        count_bivariate_common_fiber_roots_at_algebraic_parameter,
    };
    let power = ints(&[0, 0, 0, 0, 0, 0, 0, 1]);
    let first = BivariatePolynomial::new(vec![power.clone(), ints(&[-1])]);
    let second = BivariatePolynomial::new(vec![power, ints(&[1])]);
    let root = sqrt2();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let count = || {
            count_bivariate_common_fiber_roots_at_algebraic_parameter(
                &first,
                &second,
                CurveResultantParameter::First,
                &root,
                &Real::zero(),
                &Real::from(2),
                policy,
            )
        };
        for failed in [
            refuse_row::<(u64, u64), _>(15, count),
            refuse_row::<u64, _>(15, count),
        ] {
            assert_eq!(failed.status, Status::StorageUnavailable);
            assert_eq!(failed.distinct_root_count, None);
            assert_eq!(failed.sturm_sequence_length, 0);
            assert_eq!(
                failed.message,
                Some("could not reserve storage for fiber root counting")
            );
        }
        let retry = count();
        assert_eq!(retry.status, Status::Counted);
        assert_eq!(retry.distinct_root_count, Some(0));
        #[cfg(feature = "dispatch-trace")]
        {
            use hyperreal::dispatch_trace;
            dispatch_trace::reset();
            let replay = dispatch_trace::with_recording(count);
            let paths = dispatch_trace::take_trace();
            assert_eq!(retry, replay);
            assert_eq!(
                paths.path_count("rational", "common-scale", "primitive-bigint-ratio"),
                0
            );
            assert_eq!(
                paths.path_count("hyperlimit", "compare_reals", "exact-rational"),
                5
            );
            assert_eq!(paths.correlation_summary().approximation_events, 0);
        }
        assert_eq!(retry.certainty, hyperlimit::Certainty::Exact);
    }
}

/// (x⁵ − 1)² has primitive square-free representative x⁵ − 1.
/// Refuse the modular lift, its reconstruction and exact quotient
/// separately. No failed reservation permits a fresh division path.
#[test]
fn integer_fiber_square_free_storage() {
    use hypersolve::root_isolation::square_free_part;
    use num::BigInt;
    let polynomial = ints(&[1, 0, 0, 0, 0, -2, 0, 0, 0, 0, 1]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || square_free_part(polynomial.clone(), policy);
        for failed in [
            refuse_row::<BigInt, _>(6, run),
            refuse_row::<(BigInt, BigInt), _>(6, run),
            refuse_matching_row::<BigInt, _>(6, 1, run),
            refuse_final_row::<BigInt, _>(11, run),
            refuse_final_row::<BigInt, _>(6, run),
            refuse_final_row::<Real, _>(6, run),
        ] {
            assert_eq!(failed, Err(SturmError::StorageUnavailable));
        }
        assert_eq!(run(), Ok(ints(&[-1, 0, 0, 0, 0, 1])));
    }
}

/// Select the positive eleventh root of two. Its defining equation gives
/// (x − 1)(1 + x + … + x¹⁰) = 1 without using field division.
fn inverse_root() -> hypersolve::AlgebraicRootRepresentation {
    support::root(
        &[-2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1],
        Real::one(),
        Real::from(2),
    )
}

/// Refuse the rational reconstruction pairs after four good images.
/// The local field must preserve the refusal and allow a fresh proof.
#[test]
fn inverse_row_local() {
    use hypersolve::algebraic_fiber::{AlgebraicField, AlgebraicFieldError};
    let root = inverse_root();
    let mut field = AlgebraicField::new(&root).unwrap();
    let divisor = field
        .rational_function(&root, ints(&[-1, 1]), ints(&[1]))
        .unwrap();
    let one = field.constant(Real::one()).unwrap();
    assert_eq!(field.sign(&divisor), Ok(std::cmp::Ordering::Greater));
    let mut divide = || field.divide(&one, &divisor);
    // Refuse each Bézout coefficient row and then the first lift.
    for skip in [0, 1] {
        assert_eq!(
            refuse_matching_row::<u64, _>(11, skip, &mut divide).err(),
            Some(AlgebraicFieldError::StorageUnavailable)
        );
    }
    assert_eq!(
        refuse_row::<num::BigInt, _>(11, &mut divide).err(),
        Some(AlgebraicFieldError::StorageUnavailable)
    );
    // Deny the saved inverse before publication. The next attempt
    // must still reach the reconstruction table.
    assert_eq!(
        refuse_matching_row::<Real, _>(11, 1, &mut divide).err(),
        Some(AlgebraicFieldError::StorageUnavailable)
    );
    assert_eq!(
        refuse_row::<(num::BigInt, num::BigInt), _>(11, &mut divide).err(),
        Some(AlgebraicFieldError::StorageUnavailable)
    );
    assert_eq!(
        divide().unwrap().coefficients(),
        (ints(&[1; 11]).as_slice(), None)
    );
    // A cache hit still needs an owned copy.
    assert_eq!(
        refuse_row::<Real, _>(11, &mut divide).err(),
        Some(AlgebraicFieldError::StorageUnavailable)
    );
    assert_eq!(
        divide().unwrap().coefficients(),
        (ints(&[1; 11]).as_slice(), None)
    );
}

/// The native recursive base uses the same rational inverse inside
/// selected polynomial division. Propagate refusals under both policies.
#[test]
fn inverse_row_recursive() {
    use hypersolve::recursive_quadratic_field::RecursiveQuadraticField;
    use hypersolve::selected_polynomial_field::SelectedPolynomialField;
    let root = inverse_root();
    let unit = support::constant(1, Real::one());
    let native = support::decided(RecursiveQuadraticField::base(
        vec![root.clone()],
        unit.clone(),
        unit,
    ))
    .unwrap();
    let x = support::decided(native.retained_root_value(&root)).unwrap();
    let field = SelectedPolynomialField::from_recursive(native).unwrap();
    let one = field.constant(Real::one()).unwrap();
    let divisor = field.import_recursive(&x).unwrap().subtract(&one).unwrap();
    for mode in [support::Mode::Strict, support::Mode::Approximate] {
        let policy = Context::new(mode, support::Authority::Defer, false);
        let divide = || one.divide(&divisor, &policy).unwrap();
        assert_eq!(
            support::uncertain(refuse_row::<(num::BigInt, num::BigInt), _>(11, divide)),
            UncertaintyReason::StorageUnavailable
        );
        let inverse = support::decided(divide());
        let residual = inverse.multiply(&divisor).unwrap().subtract(&one).unwrap();
        assert_eq!(
            residual.sign(&policy).unwrap(),
            Classification::Decided(RealSign::Zero)
        );
        assert_eq!(policy.policy.observed.get(), 0);
    }
}

/// x(x¹¹ − 2) selects the same positive root. Refusing the inverse
/// before publication must preserve the factor x on the original field.
/// On retry the strict nonvanishing proof licenses its removal. The
/// inverse of x−1 cached before removal must then be reduced again.
#[test]
fn inverse_row_foreign_factor() {
    use hypersolve::algebraic_fiber::{AlgebraicField, AlgebraicFieldError};
    let root = support::root(
        &[0, -2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1],
        Real::one(),
        Real::from(2),
    );
    let mut field = AlgebraicField::new(&root).unwrap();
    let one = field.constant(Real::one()).unwrap();
    let x = field
        .rational_function(&root, ints(&[0, 1]), ints(&[1]))
        .unwrap();
    let shifted = field.subtract(&x, &one).unwrap();
    let prior = field.divide(&one, &shifted).unwrap();
    assert_eq!(prior.coefficients().0.len(), 12);
    assert_eq!(field.sign(&x), Ok(std::cmp::Ordering::Greater));
    assert_eq!(
        refuse_row::<(num::BigInt, num::BigInt), _>(11, || field.divide(&one, &x)).err(),
        Some(AlgebraicFieldError::StorageUnavailable)
    );
    assert_eq!(
        field.selected_root().polynomial_coefficients,
        root.polynomial_coefficients
    );
    let inverse = field.divide(&one, &x).unwrap();
    assert_eq!(
        field.selected_root().polynomial_coefficients,
        inverse_root().polynomial_coefficients
    );
    let mut expected = ints(&[0; 11]);
    expected[10] = support::q(1, 2);
    assert_eq!(inverse.coefficients(), (expected.as_slice(), None));
    // Record the sign separately so its GCD cannot intercept a
    // refusal intended for the old twelve-term inverse.
    assert_eq!(field.sign(&shifted), Ok(std::cmp::Ordering::Greater));
    assert_eq!(
        refuse_row::<num::BigInt, _>(12, || field.divide(&one, &shifted)).err(),
        Some(AlgebraicFieldError::StorageUnavailable)
    );
    let reduced = field.divide(&one, &shifted).unwrap();
    assert_eq!(reduced.coefficients(), (ints(&[1; 11]).as_slice(), None));
    assert_eq!(
        field.multiply(&prior, &shifted).unwrap().coefficients(),
        (ints(&[1]).as_slice(), None)
    );
}

/// The wide product x¹⁰ · x⁹ = 2x⁸ needs twenty integer slots
/// before reduction. A refused convolution cannot select a fallback.
#[test]
fn inverse_row_wide_product() {
    use hypersolve::algebraic_fiber::{AlgebraicField, AlgebraicFieldError};
    let root = inverse_root();
    let mut field = AlgebraicField::new(&root).unwrap();
    let mut power = |degree| {
        let mut row = vec![Real::zero(); degree];
        row.push(Real::one());
        field.rational_function(&root, row, ints(&[1])).unwrap()
    };
    let left = power(10);
    let right = power(9);
    let multiply = || field.multiply(&left, &right);
    assert_eq!(
        refuse_row::<num::BigInt, _>(20, multiply).err(),
        Some(AlgebraicFieldError::StorageUnavailable)
    );
    assert_eq!(
        multiply().unwrap().coefficients(),
        (ints(&[0, 0, 0, 0, 0, 0, 0, 0, 2]).as_slice(), None)
    );
}

/// Check primitive scaling and certified comparisons for a new
/// inverse, a cache hit and reduction of a wide product.
#[cfg(feature = "dispatch-trace")]
#[test]
fn inverse_row_dispatch() {
    use hypersolve::algebraic_fiber::AlgebraicField;
    let root = inverse_root();
    let mut field = AlgebraicField::new(&root).unwrap();
    let divisor = field
        .rational_function(&root, ints(&[-1, 1]), ints(&[1]))
        .unwrap();
    let one = field.constant(Real::one()).unwrap();
    assert_eq!(field.sign(&divisor), Ok(std::cmp::Ordering::Greater));
    let mut divide = || field.divide(&one, &divisor).unwrap();
    check_quotient_dispatch(&mut divide, 2, 2, 0);
    check_quotient_dispatch(&mut divide, 0, 1, 0);
    let value = divide();
    let square = || field.multiply(&value, &value).unwrap();
    check_quotient_dispatch(square, 3, 0, 0);
    // Convolve eleven ones and replace each x¹¹ by two.
    assert_eq!(
        square().coefficients(),
        (
            ints(&[21, 20, 19, 18, 17, 16, 15, 14, 13, 12, 11]).as_slice(),
            None
        )
    );
}

/// At x¹¹ = 2³¹ the first reconstruction prime divides 2³¹ − 1.
/// Its image makes x − 1 a nonunit, although over Q the geometric
/// sum divided by 2³¹ − 1 is the inverse. Permit this exact fallback.
#[test]
fn inverse_row_unlucky_prime() {
    use hypersolve::algebraic_fiber::AlgebraicField;
    let root = support::root(
        &[-2_147_483_648, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1],
        Real::one(),
        Real::from(8),
    );
    let mut field = AlgebraicField::new(&root).unwrap();
    let value = field
        .rational_function(&root, ints(&[1]), ints(&[-1, 1]))
        .unwrap();
    let expected = vec![support::q(1, 2_147_483_647); 11];
    assert_eq!(value.coefficients(), (expected.as_slice(), None));
    assert_eq!(
        field.selected_root().polynomial_coefficients,
        root.polynomial_coefficients
    );
}

/// Eliminate u from u² − t⁵ and u² − 1. Their two common-root
/// conditions give (t⁵ − 1)² including the interior zero slots.
#[test]
fn determinant_row_bezout() {
    use hypersolve::{
        BivariatePolynomial, CurveIntersectionResultantConfig as Config,
        CurveIntersectionResultantStatus as Status,
        CurveResultantParameter::First,
        curve_resultant::resultant_bivariate_polynomial_system_complete,
        resultant_bivariate_polynomial_system,
        work_budget::{WorkKind, with_coefficient_bit_limit},
    };
    let a = BivariatePolynomial::new(vec![
        ints(&[0, 0, 1]),
        vec![],
        vec![],
        vec![],
        vec![],
        ints(&[-1]),
    ]);
    let b = BivariatePolynomial::new(vec![ints(&[-1, 0, 1])]);
    let run = || resultant_bivariate_polynomial_system(&a, &b, First, Config::default());
    let expected = ints(&[1, 0, 0, 0, 0, -2, 0, 0, 0, 0, 1]);
    for failed in [
        refuse_row::<Vec<Real>, _>(4, run),
        refuse_matching_row::<Vec<num::BigInt>, _>(4, 1, run),
        refuse_row::<num::BigInt, _>(11, run),
        refuse_matching_row::<num::BigInt, _>(11, 1, run),
        refuse_row::<Real, _>(11, run),
        refuse_row::<num::BigInt, _>(11, || {
            resultant_bivariate_polynomial_system_complete(
                &a,
                &b,
                First,
                Config {
                    max_resultant_degree: 1,
                    ..Config::default()
                },
            )
        }),
    ] {
        assert_eq!(failed.status, Status::StorageUnavailable);
        assert!(failed.resultant_coefficients.is_empty());
        let retry = run();
        assert_eq!(retry.status, Status::Constructed);
        assert_eq!(retry.resultant_coefficients, expected);
    }
    // The report inside the caller's scope must already be terminal.
    let denied = with_coefficient_bit_limit(1, || {
        let failed = run();
        assert_eq!(failed.status, Status::BudgetExhausted);
        assert!(failed.resultant_coefficients.is_empty());
    });
    assert_eq!(
        denied.result.unwrap_err().kind(),
        WorkKind::CoefficientGrowth
    );
    let retry = with_coefficient_bit_limit(64, run).result.unwrap();
    assert_eq!(retry.status, Status::Constructed);
    assert_eq!(retry.resultant_coefficients, expected);
    #[cfg(feature = "dispatch-trace")]
    check_quotient_dispatch(run, 2, 75, 0);
}

/// The odd Sylvester dimension changes the sign when both equations
/// are negated. Substituting u = 2t − 1 gives (2t − 1)² − t⁵.
#[test]
fn determinant_row_sylvester() {
    use hypersolve::{
        BivariatePolynomial as Poly, CurveIntersectionResultantConfig as Config,
        CurveIntersectionResultantStatus as Status,
        CurveResultantParameter::{First, Second},
        resultant_bivariate_polynomial_system,
    };
    for (axis, a, b, sign) in [
        (
            First,
            Poly::new(vec![
                ints(&[0, 0, 1]),
                vec![],
                vec![],
                vec![],
                vec![],
                ints(&[-1]),
            ]),
            Poly::new(vec![ints(&[1, 1]), ints(&[-2])]),
            1,
        ),
        (
            Second,
            Poly::new(vec![ints(&[0, 0, 0, 0, 0, -1]), vec![], ints(&[1])]),
            Poly::new(vec![ints(&[1, -2]), ints(&[1])]),
            -1,
        ),
    ] {
        let run = || resultant_bivariate_polynomial_system(&a, &b, axis, Config::default());
        let failed = refuse_row::<Vec<Real>, _>(9, run);
        assert_eq!(failed.status, Status::StorageUnavailable);
        assert!(failed.resultant_coefficients.is_empty());
        let retry = run();
        assert_eq!(retry.status, Status::Constructed);
        assert_eq!(
            retry.resultant_coefficients,
            ints(&[sign, -4 * sign, 4 * sign, 0, 0, -sign])
        );
        #[cfg(feature = "dispatch-trace")]
        if axis == First {
            check_quotient_dispatch(run, 3, 15, 0);
        }
    }
}

/// The square of 1 + t + … + t³¹ reaches the packed product
/// threshold. Each output counts pairs of exponents with that sum.
#[test]
fn determinant_row_packed() {
    use hypersolve::{
        BivariatePolynomial, CurveIntersectionResultantConfig as Config,
        CurveIntersectionResultantStatus as Status, CurveResultantParameter::First,
        resultant_bivariate_polynomial_system,
    };
    let mut rows = vec![ints(&[1]); 32];
    rows[0] = ints(&[0, 0, 1]);
    let a = BivariatePolynomial::new(rows);
    let b = BivariatePolynomial::new(vec![ints(&[-1, 0, 1])]);
    let run = || {
        resultant_bivariate_polynomial_system(
            &a,
            &b,
            First,
            Config {
                max_resultant_degree: 62,
                ..Config::default()
            },
        )
    };
    let failed = refuse_row::<num::BigInt, _>(63, run);
    assert_eq!(failed.status, Status::StorageUnavailable);
    assert!(failed.resultant_coefficients.is_empty());
    let retry = run();
    assert_eq!(retry.status, Status::Constructed);
    let counts: Vec<_> = (1..=32).chain((1..32).rev()).collect();
    assert_eq!(retry.resultant_coefficients, ints(&counts));
}

/// Include x² − 2 in the relation to exercise the quotient matrix.
/// The norm of y⁵ − x over x² = 2 is y¹⁰ − 2. Refuse the product,
/// growth of the cross difference and its exact quotient separately.
#[test]
fn determinant_row_tensor() {
    use hypersolve::{
        DenseTensorPolynomial, TensorConstraintResultantStatus as Status,
        resultant_tensor_polynomial_univariate_constraint,
    };
    let relation = DenseTensorPolynomial::try_new(
        vec![3, 6],
        ints(&[-2, 0, 0, 0, 0, 1, -1, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0]),
    )
    .unwrap();
    let constraint = ints(&[-2, 0, 1]);
    let run = || resultant_tensor_polynomial_univariate_constraint(&relation, &constraint, 0, -64);
    for skip in 0..3 {
        let failed = refuse_matching_row::<num::BigInt, _>(11, skip, run);
        assert_eq!(failed.status, Status::AllocationFailed);
        assert!(failed.resultant.is_none());
        assert!(failed.resultant_error.is_none());
        let retry = run();
        assert_eq!(retry.status, Status::Constructed);
        assert_eq!(
            retry.resultant.unwrap().coefficients(),
            ints(&[-2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1])
        );
    }
}

/// In (u − t)(1 + u⁵) the second equation has seven fiber
/// coefficients. Failure to regroup them cannot disprove the common
/// factor u − t, even after its division into the first equation.
#[test]
fn determinant_row_component() {
    use hypersolve::curve_resultant::{
        BivariatePolynomial as Poly, BivariatePolynomialComponentStatus as Status,
        CurveIntersectionResultantConfig as Config, CurveResultantParameter::First,
        parameter_component_bivariate_polynomial_system,
    };
    let a = Poly::new(vec![ints(&[0, 1]), ints(&[-1])]);
    let b = Poly::new(vec![
        ints(&[0, 1, 0, 0, 0, 0, 1]),
        ints(&[-1, 0, 0, 0, 0, -1]),
    ]);
    let run = || parameter_component_bivariate_polynomial_system(&a, &b, First, Config::default());
    let failed = refuse_row::<Vec<Real>, _>(7, run);
    assert_eq!(failed.status, Status::StorageUnavailable);
    assert!(failed.reduced_equations.is_none());
    let retry = run();
    assert_eq!(retry.status, Status::Rational);
    assert_eq!(retry.numerator_coefficients, ints(&[0, 1]));
    assert_eq!(retry.denominator_coefficients, ints(&[1, 0]));
    let [first, second] = retry.reduced_equations.unwrap();
    assert_eq!(first.coefficients, [ints(&[1])]);
    assert_eq!(second.coefficients, [ints(&[1, 0, 0, 0, 0, 1])]);
}

/// Refuse exact component, topology and interpolation rows and check fresh retries.
#[path = "tensor_sign_storage/components.rs"]
mod components;

/// For P = s + t, refusal of the outer table, a late grid or a
/// coefficient row leaves no prefix. Check every coefficient of the
/// fourth power and distinguish the unit from an empty positive power.
#[test]
fn bivariate_power_table_storage() {
    use hypersolve::BivariatePolynomial;
    let p = BivariatePolynomial::new(vec![ints(&[0, 1]), ints(&[1])]);
    let run = || p.powers(4);
    assert!(refuse_row::<BivariatePolynomial, _>(5, run).is_err());
    assert!(refuse_final_row::<Vec<Real>, _>(5, run).is_err());
    assert!(refuse_final_row::<Real, _>(5, run).is_err());
    assert!(p.powers(usize::MAX).is_err());
    let powers = run().unwrap();
    let unit = BivariatePolynomial::new(vec![ints(&[1])]);
    assert_eq!(powers.len(), 5);
    assert_eq!(powers[0], unit);
    let mut expected = vec![vec![Real::zero(); 5]; 5];
    for (i, c) in [1, 4, 6, 4, 1].into_iter().enumerate() {
        expected[i][4 - i] = c.into();
    }
    assert_eq!(powers[4].coefficients, expected);
    let empty = BivariatePolynomial::new(vec![vec![]]);
    assert_eq!(empty.powers(0).unwrap(), std::slice::from_ref(&unit));
    assert_eq!(
        empty.powers(1).unwrap(),
        [unit, BivariatePolynomial::new(vec![])]
    );
}

/// The six-degree substitution needs three seven-entry power tables,
/// x⁶ and three further seven-row grids for the final term and sum.
/// Each refusal must discard the constant already accumulated.
#[test]
fn homogeneous_storage() {
    use hypersolve::BivariatePolynomial;
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let mut rows = vec![vec![]; 7];
    rows[0] = ints(&[1]);
    rows[6] = ints(&[1]);
    let f = BivariatePolynomial::new(rows);
    let x = BivariatePolynomial::new(vec![ints(&[0]), ints(&[1])]);
    let one = BivariatePolynomial::new(vec![ints(&[1])]);
    let image = || f.compose_homogeneous(&x, &one, &one, 6);
    let refused = Classification::Uncertain(UncertaintyReason::StorageUnavailable);
    for skip in 0..7 {
        assert_eq!(refuse_matching_row::<Vec<Real>, _>(7, skip, image), refused);
    }
    for degree in [usize::MAX - 1, usize::MAX] {
        assert_eq!(f.compose_homogeneous(&x, &one, &one, degree), refused);
    }
    let token = CancellationToken::new();
    token.cancel();
    let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        assert_eq!(
            image(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
    let mut expected = vec![ints(&[0]); 7];
    expected[0] = ints(&[1]);
    expected[6] = ints(&[1]);
    assert_eq!(
        image(),
        Classification::Decided(BivariatePolynomial::new(expected))
    );
}

/// Refuse coefficient tables at the substitutions that exchange or eliminate an axis.
mod chart_storage {
    use super::*;
    use hypersolve::bivariate_arithmetic::*;
    use hypersolve::curve_resultant::CurveIntersectionParameterLiftMap;
    use hypersolve::trivariate_arithmetic::trivariate_substitute_affine_axis;
    use hypersolve::{
        BivariatePolynomial,
        CurveResultantParameter::{First, Second},
        TrivariatePolynomial,
    };

    /// Ragged 1 + 3t⁶ − s¹⁰. The distinct axis lengths isolate grid and
    /// power reservations from each other and from narrow scalar storage.
    fn surface() -> BivariatePolynomial {
        let mut rows = vec![vec![]; 11];
        rows[0] = ints(&[1, 0, 0, 0, 0, 0, 3]);
        rows[10] = ints(&[-1]);
        BivariatePolynomial::new(rows)
    }

    /// Lose the table, then each column including the last. Missing slots
    /// become zeros. A second exchange retains the full rectangular padding.
    #[test]
    fn exchange() {
        let p = surface();
        let exchange = || bivariate_swap_parameters(&p);
        assert!(refuse_row::<Vec<Real>, _>(7, exchange).is_err());
        for k in 0..7 {
            assert!(refuse_matching_row::<Real, _>(11, k, exchange).is_err());
        }
        let transposed = exchange().unwrap();
        let mut expected = vec![vec![Real::zero(); 11]; 7];
        expected[0][0] = 1.into();
        expected[0][10] = (-1).into();
        expected[6][0] = 3.into();
        assert_eq!(transposed.coefficients, expected);
        let mut original = p.coefficients;
        for row in &mut original {
            row.resize(7, Real::zero());
        }
        assert_eq!(
            bivariate_swap_parameters(&transposed).unwrap().coefficients,
            original
        );
        for empty in [vec![], vec![vec![], vec![]]] {
            assert!(
                bivariate_swap_parameters(&BivariatePolynomial::new(empty))
                    .unwrap()
                    .coefficients
                    .is_empty()
            );
        }
    }

    /// A single square needs the unit, the three source coefficients
    /// and the five result slots in succession. Refuse each allocation
    /// independently and require the exact square on retry.
    #[test]
    fn single_power_storage() {
        let q = ints(&[1, 0, 1]);
        let square = || polynomial_power(&q, 2);
        for len in [1, 3, 5] {
            assert!(refuse_row::<Real, _>(len, square).is_err());
            assert_eq!(square().unwrap(), ints(&[1, 0, 2, 0, 1]));
        }
        #[cfg(feature = "dispatch-trace")]
        {
            use hyperreal::dispatch_trace as trace;
            trace::reset();
            let actual = trace::with_recording(square).unwrap();
            let recorded = trace::take_trace();
            assert_eq!(actual, ints(&[1, 0, 2, 0, 1]));
            assert_eq!(recorded.path_count("real", "mul", "exact-rational"), 3 + 9);
            assert_eq!(recorded.correlation_summary().approximation_events, 0);
        }
        assert_eq!(polynomial_power(&[], 0).unwrap(), ints(&[1]));
        assert!(polynomial_power(&[], usize::MAX).unwrap().is_empty());
        assert!(polynomial_power(&q, usize::MAX).is_err());
        assert_eq!(
            polynomial_power(&ints(&[2, 0]), 3).unwrap(),
            ints(&[8, 0, 0, 0])
        );
    }

    /// A missing final row or an impossible table width cannot return the prefix.
    /// The retry retains the binomial coefficients of (1+x)⁶.
    #[test]
    fn powers() {
        let linear = ints(&[1, 1]);
        let powers = || polynomial_powers(&linear, 6);
        assert!(refuse_row::<Vec<Real>, _>(7, powers).is_err());
        assert!(refuse_row::<Real, _>(7, powers).is_err());
        assert!(polynomial_powers(&linear, usize::MAX).is_err());
        assert_eq!(powers().unwrap()[6], ints(&[1, 6, 15, 20, 15, 6, 1]));
        assert_eq!(
            polynomial_powers(&[], 2).unwrap(),
            [ints(&[1]), vec![], vec![]]
        );
    }

    /// A refused substitution cannot masquerade as an identically zero
    /// restriction. Retain both the full power and the value of the cleared
    /// polynomial at x=1, which is still excluded from the original lift.
    #[test]
    fn lift() {
        let p = surface();
        let map = CurveIntersectionParameterLiftMap {
            cofactor_row: 0,
            numerator_coefficients: ints(&[1, 1]),
            denominator_coefficients: ints(&[1, -1]),
        };
        for (axis, degree) in [(First, 6), (Second, 10)] {
            let lift = || bivariate_on_parameter_lift_cleared(&p, axis, &map);
            assert!(refuse_row::<Real, _>(17, lift).is_err());
            for k in 0..2 {
                assert!(refuse_matching_row::<Vec<Real>, _>(degree + 1, k, lift).is_err());
            }
            let (coefficients, d) = lift().unwrap();
            assert_eq!(d, degree);
            assert_eq!(coefficients.len(), 17);
            for x in [-2_i64, 0, 1, 2] {
                let (n, w) = (1 + x, 1 - x);
                let expected = match axis {
                    First => (1 - x.pow(10)) * w.pow(6) + 3 * n.pow(6),
                    Second => (1 + 3 * x.pow(6)) * w.pow(10) - n.pow(10),
                };
                assert_eq!(
                    Real::eval_poly(&coefficients, &x.into()),
                    Real::from(expected)
                );
            }
        }
    }

    /// The rational substitution keeps the first-axis denominator exponent
    /// ten. Its cleared values at (1,0) and (0,1) are −1024 and 3.
    #[test]
    fn rational_and_affine() {
        let p = surface();
        let n = ints(&[1, 1]);
        let w = ints(&[1, -1]);
        let pull = || bivariate_substitute_first_rational(&p, &n, &w);
        assert!(refuse_row::<Vec<Real>, _>(11, pull).is_err());
        assert!(refuse_final_row::<Real, _>(7, pull).is_err());
        let result = pull().unwrap();
        for (x, y, value) in [(1, 0, -1024), (0, 1, 3)] {
            assert_eq!(
                Real::eval_poly(
                    &bivariate_specialize_first(&result, &Real::from(x)).unwrap(),
                    &Real::from(y)
                ),
                Real::from(value)
            );
        }
        let affine =
            || bivariate_substitute_second_equal_affine_first(&p, &Real::one(), &Real::zero());
        assert!(refuse_row::<Real, _>(17, affine).is_err());
        let mut expected = vec![Real::zero(); 17];
        expected[0] = 1.into();
        expected[6] = 3.into();
        expected[10] = (-1).into();
        assert_eq!(affine().unwrap(), expected);
    }

    /// Apply (1+x)/(1−x) on either axis. A refused last factor blocks
    /// publication. At x=2 the image is −3 and the even weight power is one.
    #[test]
    fn projective() {
        let p = surface();
        for (axis, width) in [(First, 11), (Second, 7)] {
            let compose = || {
                p.substitute_projective_axis(axis, &[1.into(), 1.into()], &[1.into(), (-1).into()])
            };
            assert!(refuse_row::<Vec<Real>, _>(width, compose).is_err());
            assert!(refuse_final_row::<Real, _>(width, compose).is_err());
            let q = compose().unwrap();
            let (s, t, value) = match axis {
                First => (2, 1, 4 - 3_i32.pow(10)),
                Second => (1, 2, 3_i32.pow(7)),
            };
            assert_eq!(
                Real::eval_poly(
                    &bivariate_specialize_first(&q, &s.into()).unwrap(),
                    &t.into()
                ),
                Real::from(value)
            );
        }
    }

    /// The affine reduction of 1 + 3t⁶ − s¹⁰ + z with t=s is
    /// applicable even if its seventeen rows cannot be allocated.
    #[test]
    fn tensor_axis() {
        let mut p = TrivariatePolynomial {
            coefficients: surface()
                .coefficients
                .into_iter()
                .map(|row| row.into_iter().map(|c| vec![c]).collect())
                .collect(),
        };
        p.coefficients[0][0].push(1.into());
        let substitute =
            || trivariate_substitute_affine_axis(&p, 0, 1, &Real::one(), &Real::zero());
        assert_eq!(
            refuse_row::<Vec<Real>, _>(7, substitute),
            Err(PolynomialProofError::StorageUnavailable)
        );
        assert_eq!(
            refuse_row::<Vec<Real>, _>(17, substitute),
            Err(PolynomialProofError::StorageUnavailable)
        );
        let q = substitute().unwrap().unwrap();
        assert_eq!(
            bivariate_specialize_first(&q, &Real::one()).unwrap(),
            ints(&[3, 1])
        );
    }

    /// The degree-ten diagonal of 1 + 3t⁶ − s¹⁰ is shorter than its
    /// rectangular affine bound. The reflected line has the binomial
    /// coefficients of 3(1−s)⁶, with six extra high zeros.
    #[test]
    fn diagonal_rows() {
        let p = surface();
        let diagonal = || bivariate_substitute_second_equal_first(&p);
        let reflected = || bivariate_substitute_second_equal_one_minus_first(&p);
        assert!(refuse_row::<Real, _>(11, diagonal).is_err());
        assert!(refuse_row::<Vec<Real>, _>(7, reflected).is_err());
        assert!(refuse_row::<Real, _>(7, reflected).is_err());
        assert!(refuse_row::<Real, _>(17, reflected).is_err());
        assert_eq!(
            diagonal().unwrap(),
            ints(&[1, 0, 0, 0, 0, 0, 3, 0, 0, 0, -1])
        );
        let mut expected = ints(&[4, -18, 45, -60, 45, -18, 3, 0, 0, 0, -1]);
        expected.resize(17, Real::zero());
        assert_eq!(reflected().unwrap(), expected);
        let zero = BivariatePolynomial::new(vec![]);
        assert_eq!(
            bivariate_substitute_second_equal_first(&zero).unwrap(),
            ints(&[0])
        );
        assert_eq!(
            bivariate_substitute_second_equal_one_minus_first(&zero).unwrap(),
            ints(&[0])
        );
        let difference = BivariatePolynomial::new(vec![ints(&[0, 1]), ints(&[-1])]);
        assert_eq!(
            bivariate_substitute_second_equal_first(&difference).unwrap(),
            ints(&[0, 0])
        );
    }

    /// Refuse the source and destination tables, a high row and the
    /// final column of P(2x+1,1−y). Check an independent determining grid,
    /// then repeat the refusal on the identity and collapsed maps.
    #[test]
    fn affine_tables() {
        let p = surface();
        let [a, b, c, d] = [2, 1, -1, 1].map(Real::from);
        let image = || p.substitute_affine(&a, &b, &c, &d);
        for skip in 0..2 {
            assert!(refuse_matching_row::<Vec<Real>, _>(11, skip, image).is_err());
        }
        assert!(refuse_final_row::<Real, _>(7, image).is_err());
        assert!(refuse_row::<Real, _>(11, image).is_err());
        assert!(refuse_final_row::<Real, _>(11, image).is_err());
        let result = image().unwrap();
        for x in -5_i64..=5 {
            let row = bivariate_specialize_first(&result, &x.into()).unwrap();
            for y in -3_i64..=3 {
                let expected = 1 + 3 * (1 - y).pow(6) - (2 * x + 1).pow(10);
                assert_eq!(Real::eval_poly(&row, &y.into()), Real::from(expected));
            }
        }
        let reverse = || bivariate_complement_second_parameter(&p);
        assert!(refuse_final_row::<Real, _>(11, reverse).is_err());
        assert_eq!(
            bivariate_complement_second_parameter(&reverse().unwrap()).unwrap(),
            p
        );
        let zero = Real::zero();
        let constant = || p.substitute_affine(&zero, &b, &zero, &d);
        assert!(refuse_row::<Real, _>(1, constant).is_err());
        assert_eq!(constant().unwrap().coefficients, [ints(&[3])]);
    }

    /// No policy decision occurs during the two line restrictions,
    /// general affine restriction and two independent axis substitutions.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn restriction_dispatch() {
        let p = surface();
        let [a, b, c, d] = [2, 1, -1, 1].map(Real::from);
        let work = || {
            (
                bivariate_substitute_second_equal_first(&p).unwrap(),
                bivariate_substitute_second_equal_one_minus_first(&p).unwrap(),
                bivariate_substitute_second_equal_affine_first(&p, &a, &b).unwrap(),
                p.substitute_affine(&a, &b, &c, &d).unwrap(),
                bivariate_complement_second_parameter(&p).unwrap(),
            )
        };
        drop(work());
        check_quotient_dispatch(work, 0, 191, 10);
    }

    /// Pin scalar construction for a ragged exchange, powers, both lift
    /// directions, affine and rational restrictions, a projective chart
    /// and a tensor substitution. None consumes an approximate terminal.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn chart_dispatch() {
        let p = surface();
        let n = [Real::one(), Real::one()];
        let w = [Real::one(), -Real::one()];
        let map = CurveIntersectionParameterLiftMap {
            cofactor_row: 0,
            numerator_coefficients: n.to_vec(),
            denominator_coefficients: w.to_vec(),
        };
        let tri = TrivariatePolynomial {
            coefficients: p
                .coefficients
                .iter()
                .map(|row| row.iter().map(|v| vec![v.clone()]).collect())
                .collect(),
        };
        let run = || {
            let q = bivariate_swap_parameters(&p).unwrap();
            let powers = polynomial_powers(&n, 6).unwrap();
            let lifted = [First, Second]
                .map(|axis| bivariate_on_parameter_lift_cleared(&p, axis, &map).unwrap());
            let affine = bivariate_substitute_second_equal_affine_first(&p, &n[0], &n[1]).unwrap();
            let rational = bivariate_substitute_first_rational(&p, &n, &w).unwrap();
            let projective = p.substitute_projective_axis(Second, &n, &w).unwrap();
            let tensor = trivariate_substitute_affine_axis(&tri, 0, 1, &n[0], &n[1])
                .unwrap()
                .unwrap();
            (q, powers, lifted, affine, rational, projective, tensor)
        };
        drop(run());
        check_quotient_dispatch(run, 0, 1398, 11);
    }
}

/// The quartic span on `[2,3]` has first and last basis functions
/// (3−u)⁴ and (u−2)⁴. Each of the four left terms uses a product
/// and a scale. The four right terms also need a sum. None of the
/// twenty degree-four rows may disappear on allocation failure.
#[test]
fn spline_basis_storage() {
    use hypersolve::BsplineKnotSpanSubstitutionStatus as Status;
    use hypersolve::curve_substitution::bspline_span_basis_power_basis;
    let knots = ints(&[2, 2, 2, 2, 2, 3, 3, 3, 3, 3]);
    let run = || bspline_span_basis_power_basis(&knots, 4, 4, -512);
    assert_eq!(
        refuse_row::<Vec<Real>, _>(5, run),
        Err(Status::StorageUnavailable)
    );
    for skip in 0..20 {
        assert_eq!(
            refuse_matching_row::<Real, _>(5, skip, run),
            Err(Status::StorageUnavailable)
        );
    }
    let rows = run().unwrap();
    assert_eq!(rows.len(), 5);
    assert_eq!(rows[0], ints(&[81, -108, 54, -12, 1]));
    assert_eq!(rows[4], ints(&[16, -32, 24, -8, 1]));
    for power in 0..5 {
        assert_eq!(
            rows.iter().fold(Real::zero(), |s, row| s + &row[power]),
            Real::from(i32::from(power == 0))
        );
    }
    assert_eq!(
        bspline_span_basis_power_basis(&knots, usize::MAX, 4, -512),
        Err(Status::InvalidDegree)
    );
}

/// The two separable constructors retain the full rectangle, including
/// trailing zeros. A refused final row must also prevent the publication
/// of a cleared difference, even when both separable products cancel.
#[test]
fn separable_product_storage() {
    use hypersolve::bivariate_arithmetic::{
        bivariate_outer_product, bivariate_parameter_difference, bivariate_tensor_product,
        polynomial_add_scaled,
    };
    let a = ints(&[2, -1, 0, 1, 0]);
    let b = ints(&[3, 0, -2, 1, 0, 4, 0]);
    for product in [bivariate_outer_product, bivariate_tensor_product] {
        let run = || product(&a, &b);
        assert!(refuse_row::<Vec<Real>, _>(5, run).is_err());
        for skip in 0..5 {
            assert!(refuse_matching_row::<Real, _>(7, skip, run).is_err());
        }
        let rows = run().unwrap().coefficients;
        assert_eq!(rows.len(), 5);
        for (r, i) in rows.iter().zip([2, -1, 0, 1, 0]) {
            assert_eq!(
                r.as_slice(),
                [3, 0, -2, 1, 0, 4, 0].map(|j| Real::from(i * j))
            );
        }
        assert_eq!(
            product(&a, &[]).unwrap().coefficients,
            vec![Vec::<Real>::new(); 5]
        );
        assert!(product(&[], &b).unwrap().coefficients.is_empty());
    }
    let difference = || bivariate_parameter_difference(&a, &b, &a, &b);
    for table in 0..3 {
        assert!(refuse_matching_row::<Vec<Real>, _>(5, table, difference).is_err());
        assert!(refuse_matching_row::<Real, _>(7, 5 * table + 4, difference).is_err());
    }
    assert_eq!(
        difference().unwrap().coefficients,
        vec![vec![Real::zero(); 7]; 5]
    );
    let add = || polynomial_add_scaled(&a, &b, &Real::from(-2));
    for skip in 0..2 {
        assert!(refuse_matching_row::<Real, _>(7, skip, add).is_err());
    }
    assert_eq!(add().unwrap(), ints(&[-4, -1, 4, -1, 0, -8, 0]));
    assert_eq!(polynomial_add_scaled(&b, &a, &Real::zero()).unwrap(), b);
}

/// Products used in angle projection write their coefficients directly.
/// A difference uses three grid seeds. Equal terms produce additional
/// zeros at both diagonal entries for swapped axes, or at all six
/// entries for matching products.
#[cfg(feature = "dispatch-trace")]
#[test]
fn separable_product_dispatch() {
    use hypersolve::bivariate_arithmetic::{
        bivariate_outer_product, bivariate_parameter_difference, bivariate_tensor_product,
    };
    let a = ints(&[2, 3, 5]);
    let b = ints(&[7, 11]);
    check_quotient_dispatch(|| bivariate_tensor_product(&a, &b).unwrap(), 0, 0, 0);
    check_quotient_dispatch(|| bivariate_outer_product(&a, &b).unwrap(), 0, 1, 0);
    let c = ints(&[17, 19]);
    for (left, right, zeros) in [(&c, &a, 3), (&b, &a, 5), (&a, &b, 9)] {
        check_quotient_dispatch(
            || bivariate_parameter_difference(&a, &b, left, right).unwrap(),
            0,
            zeros,
            0,
        );
    }
}

/// The same double diagonal in both equations. Padding only the divisor
/// isolates its copies from the shorter dividend and quotient rows.
fn double_diagonal() -> (
    [hypersolve::BivariatePolynomial; 2],
    hypersolve::BivariatePolynomial,
) {
    use hypersolve::BivariatePolynomial as P;
    let square = P::new(vec![ints(&[0, 0, 1]), ints(&[0, -2]), ints(&[1])]);
    let factor = P::new(vec![
        ints(&[0, -1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]),
        ints(&[1]),
    ]);
    ([square.clone(), square], factor)
}

/// Withhold either quotient before, between or after the two removals.
/// The first two divisions prove the unit residuals. An ordinary
/// decline on the third attempt leaves those proofs intact.
/// No partial pair can substitute for the retry, even if one equation
/// already declined a factor or the work scope was cancelled.
#[test]
fn component_deflation_storage() {
    use hypersolve::{
        BivariatePolynomial as P,
        bivariate_arithmetic::{
            deflate_bivariate_parameter_diagonal_exact as diagonal,
            divide_bivariate_system_component as strip,
        },
        work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget},
    };
    let (pair, factor) = double_diagonal();
    let run = || strip(&pair, &factor);
    for skip in 0..6 {
        assert_eq!(
            refuse_matching_row::<Real, _>(13, skip, run),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
    }
    let unit = P::new(vec![ints(&[1])]);
    let units = [unit.clone(), unit.clone()];
    let mismatch = [unit.clone(), pair[1].clone()];
    assert_eq!(
        refuse_matching_row::<Real, _>(13, 1, || strip(&mismatch, &factor)),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(strip(&mismatch, &factor), Classification::Decided(None));
    assert_eq!(strip(&units, &unit), Classification::Decided(None));
    let single = || diagonal(&pair[0]);
    for result in [
        refuse_row::<Real, _>(2, single),
        refuse_final_row::<Real, _>(2, single),
    ] {
        assert_eq!(
            result,
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
    }
    let cancel = CancellationToken::new();
    cancel.cancel();
    let denied = with_cancellable_budget(WorkBudget::UNLIMITED, &cancel, || {
        assert_eq!(
            run(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
        assert_eq!(
            single(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    assert_eq!(denied.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert_eq!(run(), Classification::Decided(Some(units.clone())));
    assert_eq!(strip(&units, &factor), Classification::Decided(None));
    assert_eq!(single(), Classification::Decided(Some(unit.clone())));
    assert_eq!(diagonal(&unit), Classification::Decided(None));
}

/// A failed rational lift cannot erase a denominator or a missing power.
/// Check both orientations of (2−t)u−(1+t²) with unequal row lengths.
#[test]
fn rational_component_storage() {
    use hypersolve::{
        CurveResultantParameter::*,
        bivariate_components::rational_parameter_component_support as lift,
    };
    let numerator = ints(&[1, 0, 1]);
    let denominator = ints(&[2, -1]);
    for axis in [First, Second] {
        assert_eq!(lift(axis, &[], &denominator).unwrap(), None);
        assert_eq!(lift(axis, &numerator, &[]).unwrap(), None);
    }
    let first = || lift(First, &numerator, &denominator);
    let second = || lift(Second, &numerator, &denominator);
    assert!(refuse_row::<Vec<Real>, _>(3, first).is_err());
    assert!(refuse_matching_row::<Real, _>(2, 2, first).is_err());
    assert!(refuse_row::<Real, _>(3, second).is_err());
    assert!(refuse_final_row::<Real, _>(2, second).is_err());
    let long = ints(&[1; 17]);
    assert!(refuse_row::<Real, _>(17, || lift(Second, &numerator, &long)).is_err());
    assert_eq!(
        first().unwrap().unwrap().coefficients,
        [ints(&[-1, 2]), ints(&[0, -1]), ints(&[-1, 0])]
    );
    assert_eq!(
        second().unwrap().unwrap().coefficients,
        [ints(&[-1, 0, -1]), denominator]
    );
}

/// The support product must retain all four copies of s−t. Refuse
/// both ends of the convolution and the single-support ownership copy.
#[test]
fn component_union_storage() {
    use hypersolve::{
        BivariatePolynomial as P, bivariate_arithmetic::parameter_component_union_support as union,
        bivariate_components::merge_parameter_component_support as merge,
    };
    let (pair, factor) = double_diagonal();
    assert_eq!(union(&[]).unwrap(), None);
    assert_eq!(merge(None, None).unwrap(), None);
    let lone = || union(std::slice::from_ref(&factor));
    assert!(refuse_row::<Real, _>(13, lone).is_err());
    assert_eq!(lone().unwrap(), Some(factor.clone()));
    assert_eq!(merge(None, Some(factor.clone())).unwrap(), Some(factor));
    let product = || union(&pair);
    for skip in [0, 4] {
        assert!(refuse_matching_row::<Real, _>(5, skip, product).is_err());
        let [a, b] = pair.clone();
        assert!(refuse_matching_row::<Real, _>(5, skip, || merge(Some(a), Some(b))).is_err());
    }
    let fourth = P::new(vec![
        ints(&[0, 0, 0, 0, 1]),
        ints(&[0, 0, 0, -4, 0]),
        ints(&[0, 0, 6, 0, 0]),
        ints(&[0, -4, 0, 0, 0]),
        ints(&[1, 0, 0, 0, 0]),
    ]);
    assert_eq!(product().unwrap(), Some(fourth.clone()));
    let [a, b] = pair;
    assert_eq!(merge(Some(a), Some(b)).unwrap(), Some(fourth));
}

/// A denied square-free row or late quotient cannot turn x¹⁰+1 into
/// missing axis content. Retry both extraction layers on the same data.
#[test]
fn axis_component_storage() {
    use hypersolve::bivariate_components::{
        extract_bivariate_axis_components as axes, extract_bivariate_system_components as extract,
    };
    let pair = axis_equations(&Real::one());
    let run = || axes(&pair);
    for denied in [
        refuse_final_row::<&hyperreal::Rational, _>(11, run),
        refuse_final_row::<Vec<Real>, _>(11, run),
    ] {
        assert!(matches!(
            denied,
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        ));
    }
    let Classification::Decided(Some(axis)) = run() else {
        panic!("common x content")
    };
    let expected = [1, 2].map(|n| hypersolve::BivariatePolynomial::new(vec![ints(&[n, 1])]));
    assert_eq!(axis.residual_equations, expected);
    assert_eq!(axis.supports.len(), 1);
    let support = &axis.supports[0];
    assert_eq!(support.coefficients.len(), 11);
    for (i, row) in support.coefficients.iter().enumerate() {
        assert_eq!(row, &ints(&[i64::from(i == 0 || i == 10)]));
    }
    let Classification::Decided(result) = extract(pair, Default::default()) else {
        panic!("exact extraction")
    };
    assert_eq!(result.support.as_ref(), Some(support));
    assert_eq!(result.residual_equations, expected);
}

/// Preserve the constructor counts of repeated division, support
/// products and both orientations of the denominator-cleared lift.
#[cfg(feature = "dispatch-trace")]
#[test]
fn component_deflation_dispatch() {
    use hypersolve::{
        CurveResultantParameter::*,
        bivariate_arithmetic::{
            deflate_bivariate_parameter_diagonal_exact as diagonal,
            divide_bivariate_system_component as strip, parameter_component_union_support as union,
        },
        bivariate_components::rational_parameter_component_support as lift,
    };
    let (pair, factor) = double_diagonal();
    let n = ints(&[1; 13]);
    let d = ints(&[1; 17]);
    check_quotient_dispatch(|| strip(&pair, &factor), 0, 18, 0);
    check_quotient_dispatch(|| diagonal(&pair[0]), 0, 10, 1);
    check_quotient_dispatch(|| union(&pair).unwrap(), 0, 28, 0);
    check_quotient_dispatch(|| lift(First, &n, &d).unwrap(), 0, 4, 0);
    check_quotient_dispatch(|| lift(Second, &n, &d).unwrap(), 0, 0, 0);
}

/// The repeated diagonal has one root per slice and one multiplicity
/// group of exponent two. Refuse the original normalized coefficient
/// row and both levels of the retained membership table independently.
#[test]
fn repeated_component_storage() {
    use hypersolve::bivariate_topology::{
        BivariateCurveDomain, BivariateTopologyError, decompose_bivariate_curve,
    };
    let ([square, _], _) = double_diagonal();
    let domain = BivariateCurveDomain {
        first: [(-1).into(), 1.into()],
        second: [(-2).into(), 2.into()],
    };
    let build = || decompose_bivariate_curve(&square, &domain, Default::default());
    assert_eq!(
        refuse_row::<Real, _>(3, build),
        Err(BivariateTopologyError::StorageUnavailable)
    );
    let topology = build().unwrap();
    let evidence = topology.repeated_factorization().unwrap();
    assert_eq!(evidence.factors().len(), 1);
    assert_eq!(evidence.factors()[0].exponent(), 2);
    let slice = || topology.rational_fiber(&Real::zero(), Default::default());
    #[cfg(feature = "dispatch-trace")]
    check_quotient_dispatch(|| (build().unwrap(), slice().unwrap()), 19, 210, 65);
    // Warm the scalar caches before counting allocations of one machine word.
    for _ in 0..8 {
        drop(slice().unwrap());
    }
    for failed in [
        refuse_final_row::<usize, _>(1, slice),
        refuse_final_row::<Vec<usize>, _>(1, slice),
    ] {
        assert_eq!(failed, Err(BivariateTopologyError::StorageUnavailable));
    }
    let fiber = slice().unwrap();
    assert_eq!(fiber.roots().len(), 1);
    assert_eq!(fiber.roots()[0].exact_root, Some(Real::zero()));
    assert_eq!(fiber.repeated_factor_indices().unwrap(), &[vec![0]]);
}

/// For (1+y)(1+z)² the raw divisor owns 1+y. A failed slope copy
/// must never return the primitive divisor with 1+y in its quotient.
#[test]
fn axis_division_storage_preserves_raw_content() {
    use hypersolve::{BivariatePolynomial as P, TrivariatePolynomial, trivariate_arithmetic::*};
    let source = TrivariatePolynomial {
        coefficients: vec![vec![ints(&[1, 2, 1]), ints(&[1, 2, 1])]],
    };
    let raw = [
        P::new(vec![ints(&[1, 1])]),
        P::new(vec![ints(&[1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0])]),
    ];
    let normalize = |pair| {
        trivariate_normalize_and_divide_linear_axis_factor(&source, 2, pair, Default::default())
    };
    let pair = raw.clone();
    assert_eq!(
        refuse_row::<P, _>(3, || normalize(pair)),
        Err(PolynomialProofError::StorageUnavailable)
    );
    for skip in 0..2 {
        let pair = raw.clone();
        assert_eq!(
            refuse_matching_row::<Real, _>(13, skip, || normalize(pair)),
            Err(PolynomialProofError::StorageUnavailable)
        );
    }
    let divide = || trivariate_divide_linear_axis_factor(&source, 2, &raw);
    assert_eq!(
        refuse_final_row::<Real, _>(2, divide),
        Err(PolynomialProofError::StorageUnavailable)
    );
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let cancel = CancellationToken::new();
    cancel.cancel();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &cancel, || {
        assert!(
            matches!(divide(), Err(PolynomialProofError::BudgetExceeded(receipt)) if receipt.kind() == WorkKind::Cancellation)
        );
        assert!(
            matches!(normalize(raw.clone()), Err(PolynomialProofError::BudgetExceeded(receipt)) if receipt.kind() == WorkKind::Cancellation)
        );
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    let (factor, quotient) = normalize(raw.clone()).unwrap().unwrap();
    assert_eq!(factor, raw);
    assert_eq!(quotient.coefficients, vec![vec![ints(&[1, 1])]]);
    assert_eq!(divide().unwrap().unwrap(), quotient);
    let rebuilt = trivariate_from_axis_bivariate_coefficients(&factor, 2, [0, 1])
        .unwrap()
        .unwrap();
    assert_eq!(rebuilt.multiply(&quotient).unwrap(), source);
    #[cfg(feature = "dispatch-trace")]
    check_quotient_dispatch(|| normalize(raw.clone()), 0, 23, 0);
}

/// The discriminant of z²+2(1+y¹²)z is 4(1+y¹²)². Refuse both
/// products, subtraction and square cancellation. A complete retry
/// must split the tensor and certify each product independently.
#[test]
fn axis_division_storage_discriminant_and_slices() {
    use hypersolve::{
        BivariatePolynomial as P, exact_factor::bivariate_exact_square_root,
        trivariate_arithmetic::*,
    };
    let linear = ints(&[2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2]);
    let slices = [
        P::new(vec![ints(&[0])]),
        P::new(vec![linear.clone()]),
        P::new(vec![ints(&[1])]),
    ];
    let build = || trivariate_from_axis_bivariate_coefficients(&slices, 2, [0, 1]);
    assert_eq!(
        refuse_row::<Vec<Real>, _>(13, build),
        Err(PolynomialProofError::StorageUnavailable)
    );
    let source = build().unwrap().unwrap();
    let split = || trivariate_quadratic_axis_factorizations(&source, 2, Default::default());
    for skip in 0..4 {
        assert_eq!(
            refuse_matching_row::<Real, _>(25, skip, split),
            Err(PolynomialProofError::StorageUnavailable)
        );
    }
    let square = slices[1].product(&slices[1]).unwrap();
    let root = || bivariate_exact_square_root(&square);
    assert!(refuse_row::<Real, _>(13, root).is_err());
    assert_eq!(root().unwrap().unwrap().coefficients, vec![linear]);
    let specialize = || trivariate_specialize_axis_bivariate(&source, 2, &Real::one());
    assert_eq!(
        refuse_final_row::<Real, _>(13, specialize),
        Err(PolynomialProofError::StorageUnavailable)
    );
    assert_eq!(
        specialize().unwrap().unwrap().0.coefficients,
        vec![ints(&[3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2])]
    );
    let pairs = split().unwrap().unwrap();
    assert!(!pairs.is_empty());
    for (factor, quotient) in pairs {
        assert_eq!(factor.multiply(&quotient).unwrap(), source);
    }
}

/// One root triple for (x−1)(x+3)(y−2) yields the attached divisor
/// (x−1)(y−2) before x−1. Refuse the first proof, its attachment,
/// then a later proof after both pairs would already be available.
#[test]
fn bilinear_storage_discards_partial_proposals() {
    use hypersolve::{
        BivariatePolynomial as P,
        exact_factor::bivariate_bilinear_factorizations_bounded,
        work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget},
    };
    let padded = P::new(vec![
        ints(&[6, -3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]),
        ints(&[-4, 2]),
        ints(&[-2, 1]),
    ]);
    let search =
        |limit, triples| bivariate_bilinear_factorizations_bounded(&padded, limit, triples);
    let first = || search(8, 1);
    for skip in [0, 1] {
        assert_eq!(
            refuse_matching_row::<Real, _>(13, skip, first),
            Err(PolynomialProofError::StorageUnavailable)
        );
    }
    assert_eq!(
        refuse_matching_row::<Real, _>(13, 2, || search(8, 256)),
        Err(PolynomialProofError::StorageUnavailable)
    );
    let cancel = CancellationToken::new();
    cancel.cancel();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &cancel, || {
        assert!(
            matches!(first(), Err(PolynomialProofError::BudgetExceeded(denied)) if denied.kind() == WorkKind::Cancellation)
        );
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    let a = P::new(vec![ints(&[2, -1]), ints(&[-2, 1])]);
    let b = P::new(vec![ints(&[3]), ints(&[1])]);
    let c = P::new(vec![ints(&[-1]), ints(&[1])]);
    let d = P::new(vec![ints(&[-6, 3]), ints(&[-2, 1])]);
    let expected = [
        (a.clone(), b.clone()),
        (c.clone(), d.clone()),
        (d, c),
        (b, a),
    ];
    assert_eq!(search(1, 1).unwrap(), expected[..1]);
    assert_eq!(first().unwrap(), expected[..2]);
    assert_eq!(search(8, 256).unwrap(), expected);
    let compact = P::new(vec![ints(&[6, -3]), ints(&[-4, 2]), ints(&[-2, 1])]);
    for (factor, quotient) in expected {
        assert_eq!(factor.product(&quotient).unwrap(), compact);
    }
    #[cfg(feature = "dispatch-trace")]
    check_quotient_dispatch(first, 2, 77, 14);
}

/// Check x¹²−1 by substitution. Denial of the coefficient or
/// integer table must stop before a missing root could be inferred.
#[test]
fn bilinear_storage_rational_root_tables() {
    use hypersolve::exact_factor::exact_rational_polynomial_root;
    let coefficients = ints(&[-1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1]);
    let solve = || exact_rational_polynomial_root(&coefficients);
    assert!(refuse_row::<hyperreal::Rational, _>(13, solve).is_err());
    assert!(refuse_row::<num::BigInt, _>(13, solve).is_err());
    let root = solve().unwrap().unwrap();
    assert_eq!(root, Real::one());
    assert_eq!(Real::eval_poly(&coefficients, &root), Real::zero());
}

/// Slice y¹² at fixed powers and translate it about one. Its first
/// Taylor coefficient is 12. A failed grid cannot certify degree zero
/// or skip a retained coordinate while proposing the lift scale.
#[test]
fn bilinear_storage_lift_rows() {
    use hypersolve::{BivariatePolynomial as P, exact_factor::*};
    let top = P::new(vec![ints(&[0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1])]);
    let coefficients = std::slice::from_ref(&top);
    let one = Real::one();
    let power = || trivariate_axis_lift_power_slice(coefficients, 0, 0);
    let degree = || trivariate_axis_lift_degree(coefficients, 0);
    let taylor = || trivariate_axis_lift_taylor_slice(coefficients, 1, &one, true);
    assert!(refuse_row::<Real, _>(13, power).is_err());
    assert!(refuse_row::<Real, _>(13, degree).is_err());
    assert!(refuse_row::<Real, _>(13, taylor).is_err());
    assert_eq!(degree().unwrap(), Some(0));
    assert_eq!(
        trivariate_axis_lift_degree(coefficients, 1).unwrap(),
        Some(12)
    );
    assert_eq!(power().unwrap().unwrap(), top);
    let derivative = taylor().unwrap().unwrap();
    assert_eq!(derivative.coefficients, vec![ints(&[12])]);
    let linear = P::new(vec![ints(&[-1]), ints(&[1])]);
    let unit = P::new(vec![ints(&[1])]);
    let scale = || rational_multi_affine_lift_scale(&derivative, &linear, &top, &unit);
    assert_eq!(
        refuse_row::<Real, _>(13, scale),
        Err(PolynomialProofError::StorageUnavailable)
    );
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let cancel = CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &cancel, || {
        cancel.cancel();
        let Err(PolynomialProofError::BudgetExceeded(denied)) = scale() else {
            panic!("a cancelled lift must preserve its denial");
        };
        assert_eq!(denied.kind(), WorkKind::Cancellation);
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert_eq!(scale().unwrap(), Some(Real::from(12)));
    let propose =
        || rational_multi_affine_lift_factor_coefficients(&linear, &unit, &Real::from(12), &one, 0);
    assert!(refuse_final_row::<Real, _>(2, propose).is_err());
    let [constant, slope] = propose().unwrap().unwrap();
    assert_eq!(constant.coefficients, vec![ints(&[-13, 0]), ints(&[12, 0])]);
    assert_eq!(slope.coefficients, vec![ints(&[1, 0]), ints(&[0, 0])]);
}

/// Divide z¹²−1 and z−1 by their common content. Every missing
/// input or output row must stop both the scalar and tensor paths.
/// Recover the geometric sum and unit fiber on retry.
#[test]
fn quotient_storage_axis_content() {
    use hypersolve::{
        TrivariatePolynomial, divide_univariate_polynomial_exact,
        greatest_common_divisor_univariate_polynomials_exact,
        trivariate_arithmetic::{trivariate_axis_content, trivariate_divide_axis_content},
        work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget},
    };
    let input = ints(&[-1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1]);
    let factor = ints(&[-1, 1]);
    let source = TrivariatePolynomial {
        coefficients: vec![vec![input.clone(), factor.clone()]],
    };
    let divide = || divide_univariate_polynomial_exact(&input, &factor);
    let common = || greatest_common_divisor_univariate_polynomials_exact(&input, &factor);
    let content = || trivariate_axis_content(&source, 2);
    let strip = || trivariate_divide_axis_content(&source, 2, &factor);
    let storage = PolynomialProofError::StorageUnavailable;
    assert_eq!(refuse_row::<Real, _>(13, divide), Err(storage));
    assert_eq!(refuse_row::<Real, _>(12, divide), Err(storage));
    assert_eq!(refuse_row::<Real, _>(13, common), Err(storage));
    assert_eq!(refuse_row::<Real, _>(13, content), Err(storage));
    assert_eq!(refuse_matching_row::<Real, _>(13, 1, content), Err(storage));
    assert_eq!(refuse_row::<Real, _>(12, strip), Err(storage));
    assert_eq!(refuse_matching_row::<Real, _>(13, 1, strip), Err(storage));
    assert_eq!(refuse_final_row::<Real, _>(12, strip), Err(storage));
    let cancel = CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &cancel, || {
        cancel.cancel();
        let denied = divide().unwrap_err();
        assert!(
            matches!(denied,PolynomialProofError::BudgetExceeded(receipt) if receipt.kind()==WorkKind::Cancellation)
        );
        assert_eq!(common(), Err(denied));
        assert_eq!(content(), Err(denied));
        assert_eq!(strip(), Err(denied));
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    let sum = vec![Real::one(); 12];
    assert_eq!(divide().unwrap(), Some(sum.clone()));
    assert_eq!(common().unwrap(), Some(factor.clone()));
    assert_eq!(content().unwrap(), Some(factor.clone()));
    let mut unit = vec![Real::zero(); 12];
    unit[0] = Real::one();
    assert_eq!(
        strip().unwrap().unwrap().coefficients,
        vec![vec![sum, unit]]
    );
    #[cfg(feature = "dispatch-trace")]
    check_quotient_dispatch(|| (divide(), common(), content(), strip()), 4, 81, 2);
}

/// Empty input represents zero. Refuse the canonical constant
/// slot, then distinguish zero divided by one from a zero divisor.
#[test]
fn quotient_storage_empty_rows() {
    use hypersolve::{
        divide_univariate_polynomial_exact, greatest_common_divisor_univariate_polynomials_exact,
    };
    let unit = ints(&[1]);
    let gcd = || greatest_common_divisor_univariate_polynomials_exact(&[], &[]);
    let divide = || divide_univariate_polynomial_exact(&[], &unit);
    for skip in 0..2 {
        assert_eq!(
            refuse_matching_row::<Real, _>(1, skip, divide),
            Err(PolynomialProofError::StorageUnavailable)
        );
    }
    assert_eq!(
        refuse_row::<Real, _>(1, gcd),
        Err(PolynomialProofError::StorageUnavailable)
    );
    assert_eq!(gcd().unwrap(), Some(ints(&[0])));
    assert_eq!(divide().unwrap(), Some(ints(&[0])));
    assert_eq!(
        divide_univariate_polynomial_exact(&unit, &[]).unwrap(),
        None
    );
    assert_eq!(
        divide_univariate_polynomial_exact(&unit, &ints(&[1, 1])).unwrap(),
        None
    );
}

/// First remove x−1 from both equations. A refused transpose or
/// division by the subsequent y−1 must discard the first proof too.
#[test]
fn quotient_storage_bivariate_axes() {
    use hypersolve::{
        BivariatePolynomial as P, BivariatePolynomialAxisFactorStatus as Status,
        extract_bivariate_polynomial_system_axis_factors,
    };
    let first = P::new(vec![
        ints(&[1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, -1]),
        ints(&[-1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1]),
    ]);
    let second = P::new(vec![ints(&[1, -1]), ints(&[-1, 1])]);
    let extract = || extract_bivariate_polynomial_system_axis_factors(&first, &second);
    for denied in [
        refuse_row::<Vec<Real>, _>(13, extract),
        refuse_final_row::<Real, _>(12, extract),
    ] {
        assert_eq!(denied.status, Status::StorageUnavailable);
        assert!(denied.first_parameter_factor.is_empty());
        assert!(denied.second_parameter_factor.is_empty());
        assert!(denied.reduced_equations.is_none());
    }
    let report = extract();
    assert_eq!(report.status, Status::Reduced);
    assert_eq!(report.first_parameter_factor, ints(&[-1, 1]));
    assert_eq!(report.second_parameter_factor, ints(&[-1, 1]));
    assert_eq!(
        report.reduced_equations.unwrap(),
        [
            P::new(vec![vec![Real::one(); 12]]),
            P::new(vec![ints(&[1])])
        ]
    );
}

/// Refusing the derivative of x¹²−1 must not turn a square-free
/// equation into an inconclusive proof. A repeated linear factor
/// still gives a single root, independently of the requested policy.
#[test]
fn reduction_storage_square_free() {
    use hypersolve::square_free_part;
    let f = ints(&[-1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let row = f.clone();
        assert_eq!(
            refuse_row::<Real, _>(12, || square_free_part(row, policy)),
            Err(SturmError::StorageUnavailable)
        );
        assert_eq!(square_free_part(f.clone(), policy).unwrap(), f);
        assert_eq!(
            square_free_part(ints(&[1, -2, 1]), policy).unwrap(),
            ints(&[-1, 1])
        );
    }
}

/// Remove z−1 from z¹²−1 + y(z−1) in each storage orientation.
/// At z=1 the original whole fiber disappears, leaving y+12.
/// Refuse regrouping and a late quotient row before the retry.
#[test]
fn reduction_storage_primitive_fiber() {
    use hypersolve::{
        BivariatePolynomial as P, CurveResultantParameter as Axis,
        primitive_bivariate_fiber_component_exact,
    };
    let f = ints(&[-1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1]);
    let g = ints(&[-1, 1]);
    let mut columns = vec![ints(&[0]); 13];
    columns[0] = ints(&[-1, -1]);
    columns[1] = ints(&[0, 1]);
    columns[12] = ints(&[1]);
    let mut sum = vec![ints(&[1]); 12];
    sum[0] = ints(&[1, 1]);
    for (axis, source, expected) in [
        (Axis::First, P::new(columns), P::new(sum)),
        (
            Axis::Second,
            P::new(vec![f, g]),
            P::new(vec![vec![Real::one(); 12], ints(&[1])]),
        ),
    ] {
        let project = || primitive_bivariate_fiber_component_exact(&source, axis);
        assert_eq!(
            refuse_row::<Real, _>(13, project),
            Err(SturmError::StorageUnavailable)
        );
        assert_eq!(
            refuse_final_row::<Real, _>(12, project),
            Err(SturmError::StorageUnavailable)
        );
        assert_eq!(project().unwrap(), expected);
        assert_eq!(
            primitive_bivariate_fiber_component_exact(&P::new(vec![]), axis),
            Err(SturmError::Undecided)
        );
    }
}

/// Add selected roots of (x−1)¹² to themselves and to the root of
/// (x−2)⁵. Refuse the copy and derivative on each distinct carrier.
/// Retry must recover the exact linear eliminant and point witness.
#[test]
fn reduction_storage_binary_sources() {
    use hypersolve::{
        AlgebraicRootArithmeticOp, AlgebraicRootBinaryTransformStatus as Status,
        transform_algebraic_roots_binary,
    };
    let f = support::point_isolator(
        &[
            1, -12, 66, -220, 495, -792, 924, -792, 495, -220, 66, -12, 1,
        ],
        Real::one(),
    );
    let g = support::point_isolator(&[-32, 80, -80, 40, -10, 1], Real::from(2));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (right, sum, lengths) in [(&f, 2, &[13, 12][..]), (&g, 3, &[13, 12, 6, 5][..])] {
            let run = || {
                transform_algebraic_roots_binary(&f, right, AlgebraicRootArithmeticOp::Add, policy)
            };
            for &len in lengths {
                let denied = refuse_row::<Real, _>(len, run);
                assert_eq!(denied.status, Status::StorageUnavailable);
                assert!(denied.representation.is_none());
            }
            let report = run();
            assert_eq!(report.status, Status::Transformed);
            let result = report.representation.unwrap();
            assert_eq!(result.polynomial_coefficients, ints(&[-sum, 1]));
            assert_eq!(result.exact_point_witness(), Some(&Real::from(sum)));
            #[cfg(feature = "dispatch-trace")]
            if sum == 2 {
                check_quotient_dispatch(run, 10, 13, 6);
            } else {
                check_quotient_dispatch(run, 16, 12, 7);
            }
        }
    }
}

/// Keep the dense row length even when leading powers vanish. A failed
/// derivative must leave the input reusable for repeated differentiation.
#[test]
fn derivative_storage_dense_rows() {
    use hypersolve::bivariate_arithmetic::polynomial_derivative as derivative;
    let p = ints(&[0, -2, 0, 0, 0, 0, 1]);
    assert!(refuse_row::<Real, _>(6, || derivative(&p)).is_err());
    let first = derivative(&p).unwrap();
    assert_eq!(first, ints(&[-2, 0, 0, 0, 0, 6]));
    assert_eq!(derivative(&first).unwrap(), ints(&[0, 0, 0, 0, 30]));
    for row in [ints(&[]), ints(&[9])] {
        assert!(derivative(&row).unwrap().is_empty());
    }
    assert_eq!(derivative(&ints(&[9, 1, 0, 0])).unwrap(), ints(&[1, 0, 0]));
}

/// Reject each derivative and convolution, then the extension for a
/// constant numerator. A cancelled pole still appears in the unsimplified row.
#[test]
fn derivative_storage_quotient() {
    use hypersolve::bivariate_arithmetic::polynomial_quotient_derivative_numerator as tangent;
    let n = ints(&[1, 0, 1]);
    let w = ints(&[1, 1]);
    let run = || tangent(&n, &w);
    for (len, skip) in [(2, 0), (1, 0), (3, 0), (3, 1)] {
        assert!(refuse_matching_row::<Real, _>(len, skip, run).is_err());
        assert_eq!(run().unwrap(), ints(&[-1, 2, 1]));
    }
    let constant = ints(&[2]);
    let reverse = || tangent(&constant, &n);
    assert!(refuse_final_row::<Real, _>(2, reverse).is_err());
    assert_eq!(reverse().unwrap(), ints(&[0, -4]));
    // (t²−1)/(t+1) has derivative numerator (t+1)² before cancellation.
    assert_eq!(tangent(&ints(&[-1, 0, 1]), &w).unwrap(), ints(&[1, 2, 1]));
    assert_eq!(tangent(&n, &n).unwrap(), ints(&[0, 0, 0, 0]));
}

/// Independently accumulate (i−j) nᵢ wⱼ at power i+j−1, including
/// empty and zero rows for which the formal numerator defines no quotient.
#[test]
fn derivative_quotient_coefficients() {
    use hypersolve::bivariate_arithmetic::polynomial_quotient_derivative_numerator as tangent;
    let n = [2, -3, 0, 7, 0, -5];
    let w = [0, 1, 2, -4, 0, 1, 0];
    for a in 0..=n.len() {
        for b in 0..=w.len() {
            let len = if a == 0 || b == 0 { 0 } else { a + b - 2 };
            let mut expected = vec![0; len];
            for (i, x) in n[..a].iter().enumerate() {
                for (j, y) in w[..b].iter().enumerate() {
                    if i != j {
                        expected[i + j - 1] += (i as i64 - j as i64) * x * y;
                    }
                }
            }
            assert_eq!(
                tangent(&ints(&n[..a]), &ints(&w[..b])).unwrap(),
                ints(&expected)
            );
        }
    }
}

/// The same equation selects zero at a point and the positive fifth root
/// of two on a monotone interval. Refuse the monotonicity proof or either
/// retained equation and verify the original selections on retry.
#[test]
fn derivative_storage_coordinate() {
    use hypersolve::{AlgebraicRootRepresentation, represented_univariate_coordinate as select};
    let p = ints(&[0, -2, 0, 0, 0, 0, 1]);
    let [zero, one, two] = [Real::zero(), Real::one(), Real::from(2)];
    let mut source = AlgebraicRootRepresentation::from_exact_value(&two).unwrap();
    source.constraint_index = 5;
    source.interval_index = 3;
    let monotone = || select(&p, &one, &two, &source);
    let point = || select(&p, &zero, &zero, &source);
    for refusal in [
        refuse_row::<Real, _>(6, monotone),
        refuse_final_row::<Real, _>(7, monotone),
        refuse_row::<Real, _>(2, point),
    ] {
        assert!(matches!(
            refusal,
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        ));
    }
    let Classification::Decided(wide) = monotone() else {
        panic!("missing monotone root")
    };
    let Classification::Decided(single) = point() else {
        panic!("missing point root")
    };
    for root in [&wide, &single] {
        assert_eq!(root.constraint_index, source.constraint_index);
        assert_eq!(root.symbol, source.symbol);
        assert_eq!(root.interval_index, source.interval_index);
    }
    assert_eq!(wide.polynomial_coefficients, p);
    support::assert_selects_root_of(&wide, &two.root_n(5).unwrap(), &[-2, 0, 0, 0, 0, 1]);
    support::assert_selects(&single, &zero);
}

/// Refuse the derivative of x⁶, its specialization and the final owner.
/// No failed stage may turn a sixfold column into a simple one.
#[test]
fn derivative_storage_vertical_multiplicity() {
    use hypersolve::{
        BivariatePolynomial,
        bivariate_topology::{
            BivariateCurveDomain, BivariateTopologyError, decompose_bivariate_curve,
        },
    };
    let p = BivariatePolynomial::new(
        ints(&[0, 0, 0, 0, 0, 0, 1])
            .into_iter()
            .map(|x| vec![x])
            .collect(),
    );
    let domain = BivariateCurveDomain {
        first: [(-2).into(), 2.into()],
        second: [(-2).into(), 2.into()],
    };
    let run = || decompose_bivariate_curve(&p, &domain, Default::default());
    use hypersolve::bivariate_topology::BivariateVerticalContent;
    for refused in [
        refuse_row_from_end::<Real, _>(6, 1, run),
        refuse_final_row::<Real, _>(6, run),
        refuse_final_row::<BivariateVerticalContent, _>(1, run),
    ] {
        assert!(matches!(
            refused,
            Err(BivariateTopologyError::StorageUnavailable)
        ));
    }
    let topology = run().unwrap();
    assert_eq!(topology.equation(), &p);
    assert_eq!(topology.vertical_components().len(), 1);
    assert_eq!(topology.vertical_components()[0].defining_exponent(), 6);
}

/// Keep the scalar multiplier and constructor paths for a sparse sextic.
#[test]
#[cfg(feature = "dispatch-trace")]
fn derivative_dispatch_counts() {
    let p = ints(&[0, -2, 0, 0, 0, 0, 1]);
    let trace = check_quotient_dispatch(
        || hypersolve::bivariate_arithmetic::polynomial_derivative(&p).unwrap(),
        0,
        0,
        1,
    );
    assert_eq!(trace.path_count("real", "constructor", "rational"), 11);
    assert_eq!(trace.path_count("real", "mul", "exact-rational"), 6);
}

/// Specialize 3+2y+y⁵+x²(4−y) with two empty rows and explicit
/// trailing zero powers. A refused row on either axis or a column
/// extraction must leave the original grid available for reuse.
#[test]
fn specialization_storage_axes() {
    use hypersolve::{
        BivariatePolynomial,
        bivariate_arithmetic::{
            bivariate_second_parameter_coefficient as column, bivariate_specialize_first as first,
            bivariate_specialize_second as second,
        },
    };
    let p = BivariatePolynomial::new(vec![
        ints(&[3, 2, 0, 0, 0, 1]),
        vec![],
        ints(&[4, -1]),
        ints(&[0]),
        ints(&[0]),
        vec![],
        ints(&[0]),
    ]);
    let two = Real::from(2);
    assert!(refuse_row::<Real, _>(6, || first(&p, &two)).is_err());
    assert!(refuse_row::<Real, _>(7, || second(&p, &two)).is_err());
    assert!(refuse_row::<Real, _>(7, || column(&p, 1)).is_err());
    let y = first(&p, &two).unwrap();
    let x = second(&p, &two).unwrap();
    assert_eq!(y, ints(&[19, -2, 0, 0, 0, 1]));
    assert_eq!(x, ints(&[39, 0, 2, 0, 0, 0, 0]));
    assert_eq!(column(&p, 1).unwrap(), ints(&[2, 0, -1, 0, 0, 0, 0]));
    assert_eq!(column(&p, usize::MAX).unwrap(), ints(&[0; 7]));
    assert_eq!(Real::eval_poly(&x, &two), Real::from(47));
    assert_eq!(Real::eval_poly(&y, &two), Real::from(47));
    for n in 0..=4 {
        let empty = BivariatePolynomial::new(vec![vec![]; n]);
        assert!(first(&empty, &two).unwrap().is_empty());
        assert_eq!(second(&empty, &two).unwrap(), vec![Real::zero(); n]);
        assert_eq!(column(&empty, 0).unwrap(), vec![Real::zero(); n]);
    }
    #[cfg(feature = "dispatch-trace")]
    {
        let a = check_quotient_dispatch(|| first(&p, &two).unwrap(), 0, 72, 0);
        assert_eq!(a.path_count("real", "add", "same-symbolic-basis"), 42);
        let b = check_quotient_dispatch(|| second(&p, &two).unwrap(), 0, 2, 0);
        assert_eq!(b.path_count("real", "polynomial", "eval-poly-empty"), 2);
    }
}

/// The columns 1+√2 x+x² and x−√2 vanish or simplify at √2.
/// Exercise the three-row scalar evaluator and a ragged last row.
#[test]
fn specialization_radical_columns() {
    use hypersolve::{
        BivariatePolynomial,
        bivariate_arithmetic::{
            bivariate_specialize_first as first, bivariate_specialize_second as second,
        },
    };
    let root = Real::from(2).sqrt().unwrap();
    let p = BivariatePolynomial::new(vec![
        vec![Real::one(), -root.clone()],
        vec![root.clone(), Real::one()],
        ints(&[1]),
    ]);
    let row = first(&p, &root).unwrap();
    assert_eq!(row, ints(&[5, 0]));
    let row = second(&p, &root).unwrap();
    assert_eq!(row, vec![Real::from(-1), &root + &root, Real::one()]);
    assert_eq!(Real::eval_poly(&row, &root), Real::from(5));
}

/// For y²−1, refuse the last separator specialization and each
/// retained topology table independently. Retry must place the two
/// horizontal arcs in order, with one root in each separator band.
#[test]
fn specialization_storage_strips() {
    use hypersolve::{
        BivariatePolynomial,
        bivariate_topology::{
            BivariateCurveArc, BivariateCurveDomain, BivariateCurveFiber, BivariateCurveSlab,
            BivariateTopologyError, decompose_bivariate_curve,
        },
    };
    let mut rows = vec![ints(&[-1, 0, 1])];
    rows.resize(7, ints(&[0]));
    let p = BivariatePolynomial::new(rows);
    let domain = BivariateCurveDomain {
        first: [(-2).into(), 2.into()],
        second: [(-2).into(), 2.into()],
    };
    let run = || decompose_bivariate_curve(&p, &domain, Default::default());
    for refusal in [
        refuse_final_row::<Real, _>(7, run),
        refuse_final_row::<BivariateCurveFiber, _>(2, run),
        refuse_final_row::<BivariateCurveSlab, _>(1, run),
        refuse_final_row::<BivariateCurveArc, _>(2, run),
    ] {
        assert!(
            matches!(refusal, Err(BivariateTopologyError::StorageUnavailable)),
            "{refusal:?}"
        );
    }
    let graph = run().unwrap();
    assert_eq!(graph.equation(), &p);
    assert_eq!(graph.events().len(), 2);
    for (event, bound) in graph.events().iter().zip(&domain.first) {
        support::assert_selects(event.parameter(), bound);
        assert_eq!(event.roots().len(), 2);
    }
    let [slab] = graph.slabs() else {
        panic!("one slab")
    };
    assert_eq!(slab.arcs().len(), 2);
    for (i, arc) in slab.arcs().iter().enumerate() {
        assert_eq!((arc.left_root(), arc.right_root()), (i, i));
    }
    for strip in slab.connections() {
        let strip = strip.as_ref().unwrap();
        assert_eq!(strip.root_counts(), [1, 1]);
        assert_eq!(strip.separators().len(), 3);
    }
}

/// Refuse both monic equations and the general linear fallback. Retrying
/// the same scalar must select the original singleton, including the
/// negative conjugate of √2. No rational approximation is permitted.
#[test]
fn point_equation_storage() {
    use hypersolve::{
        AlgebraicRootRepresentation as Root, AlgebraicRootValidationStatus,
        validate_algebraic_root_representation,
    };
    let root = Real::from(2).sqrt().unwrap();
    let pi = Real::pi();
    for (value, coefficients) in [
        (Real::from(2), ints(&[-2, 1])),
        (root.clone(), ints(&[-2, 0, 1])),
        (-root, ints(&[-2, 0, 1])),
        (pi.clone(), vec![-pi, Real::one()]),
    ] {
        let run = || Root::from_exact_value(&value);
        assert!(refuse_row::<Real, _>(coefficients.len(), run).is_err());
        #[cfg(feature = "dispatch-trace")]
        {
            let trace = check_quotient_dispatch(run, 0, 0, 1);
            let rationals = if coefficients.len() == 3 {
                5
            } else if value == Real::pi() {
                0
            } else {
                1
            };
            assert_eq!(
                trace.path_count("real", "constructor", "rational"),
                rationals
            );
        }
        let selected = run().unwrap();
        assert_eq!(selected.polynomial_coefficients, coefficients);
        assert_eq!(selected.interval.lower, value);
        assert_eq!(selected.interval.upper, value);
        assert_eq!(selected.interval.distinct_root_count, 1);
        assert_eq!(selected.exact_point_witness(), Some(&value));
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            assert_eq!(
                validate_algebraic_root_representation(&selected, policy).status,
                AlgebraicRootValidationStatus::Valid
            );
        }
    }
}

/// For u=(2,1) and v=(3,4), dot=10 and det=5. Refuse each output
/// equation separately and then the target used to compare det with 6.
/// Neither an incomplete pair nor a fallback comparison can escape.
#[test]
fn point_equation_products() {
    use hypersolve::{
        AlgebraicRootRepresentation as Root, represented_order_to_real,
        represented_vector_dot_cross,
    };
    let point = |n: i32| Root::from_exact_value(&Real::from(n)).unwrap();
    let u = [point(2), point(1)];
    let v = [point(3), point(4)];
    let run = || represented_vector_dot_cross(&u, &v);
    for skip in 0..2 {
        assert_eq!(
            refuse_matching_row::<Real, _>(2, skip, run),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
    }
    #[cfg(feature = "dispatch-trace")]
    {
        let trace = check_quotient_dispatch(run, 0, 0, 2);
        assert_eq!(trace.path_count("real", "mul", "exact-rational"), 4);
        assert_eq!(trace.path_count("real", "constructor", "rational"), 8);
    }
    let Classification::Decided([dot, cross]) = run() else {
        panic!("exact product pair")
    };
    support::assert_selects(&dot, &Real::from(10));
    support::assert_selects(&cross, &Real::from(5));
    let target = Real::from(6);
    for mode in [
        support::Mode::Strict,
        support::Mode::Approximate,
        support::Mode::StrictPassOfApproximate,
    ] {
        let policy = support::Policy::new(mode);
        let order = || represented_order_to_real(&cross, &target, &policy);
        assert_eq!(
            refuse_row::<Real, _>(2, order),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(order(), Classification::Decided(std::cmp::Ordering::Less));
        assert_eq!(policy.observed.get(), 0);
    }
}

/// Both boxes select the positive fifth root of two. A failed common-root
/// proof must stop supplied-box replay even for a constant covered by a
/// nonzero certificate. Retrying that certificate must recover positive one.
#[test]
fn root_order_supplied_box_refusal() {
    use hypersolve::recursive_quadratic_field::RecursiveQuadraticField;
    let retained = support::root(&[0, -2, 0, 0, 0, 0, 1], Real::zero(), Real::from(2));
    let supplied = [support::root(
        &[-2, 0, 0, 0, 0, 1],
        Real::one(),
        Real::from(2),
    )];
    let unit = support::constant(1, Real::one());
    let field = support::decided(RecursiveQuadraticField::base(
        vec![retained],
        unit.clone(),
        unit,
    ))
    .unwrap();
    let one = field.constant(Real::one()).unwrap();
    let nonzero = || {
        one.sign_with_nonzero_certificate_over_source_box(&supplied)
            .unwrap()
    };
    assert_eq!(
        refuse_row::<&hyperreal::Rational, _>(7, nonzero),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    let unavailable = UncertaintyReason::StorageUnavailable;
    let zero = field.constant(Real::zero()).unwrap();
    let policy = Context::new(support::Mode::Strict, support::Authority::Defer, false);
    let projected = || {
        zero.sign_at_projected_zero(&supplied, &policy, &mut |_| {
            panic!("constant needs no extension")
        })
        .unwrap()
    };
    assert_eq!(
        refuse_row::<&hyperreal::Rational, _>(7, projected),
        Classification::Uncertain(unavailable)
    );
    let sign = || one.sign_over_source_box(&supplied);
    assert_eq!(
        refuse_row::<&hyperreal::Rational, _>(7, sign),
        Classification::Uncertain(unavailable)
    );
    for witnesses in [true, false] {
        let interval = || one.interval_over_source_box(&supplied, Some(-64), witnesses);
        let schedule =
            || one.sign_over_progressively_refined_source_box(&supplied, 0..=64, witnesses);
        assert_eq!(
            refuse_row::<&hyperreal::Rational, _>(7, interval).unwrap_err(),
            unavailable
        );
        assert_eq!(
            refuse_row::<&hyperreal::Rational, _>(7, schedule),
            Classification::Uncertain(unavailable)
        );
        assert_eq!(
            refuse_row::<hypersolve::RepresentedRootRefinement, _>(1, schedule),
            Classification::Uncertain(unavailable)
        );
        assert_eq!(
            refuse_row::<hypersolve::AlgebraicRootRepresentation, _>(1, schedule),
            Classification::Uncertain(unavailable)
        );
        #[cfg(feature = "dispatch-trace")]
        {
            use hyperreal::dispatch_trace as trace;
            trace::reset();
            let _ = trace::with_recording(|| {
                (
                    interval().unwrap(),
                    sign(),
                    schedule(),
                    nonzero(),
                    projected(),
                )
            });
            let snapshot = trace::take_trace();
            assert_eq!(
                snapshot.path_count("hyperlimit", "compare_reals", "exact-rational"),
                55
            );
            assert_eq!(
                snapshot.path_count("rational", "common-scale", "primitive-bigint-ratio"),
                30
            );
            assert_eq!(snapshot.correlation_summary().approximation_events, 0);
        }
        support::assert_encloses(&interval().unwrap(), &Real::one());
        assert_eq!(
            schedule(),
            Classification::Decided(Some(RealSign::Positive))
        );
    }
    assert_eq!(sign(), Classification::Decided(Some(RealSign::Positive)));
    assert_eq!(projected(), Classification::Decided(RealSign::Zero));
    assert_eq!(nonzero(), Classification::Decided(RealSign::Positive));
}

/// The even root of (8x³−1)² cannot use opposite endpoint signs.
/// A refused equation must stop both owner construction and Sturm
/// fallback. A retry still finds the exact half with its provenance.
#[test]
fn refinement_owner_refusal() {
    use hypersolve::RepresentedRootRefinement;
    let mut source = support::root(&[1, 0, 0, -16, 0, 0, 64], (-1).into(), 1.into());
    source.constraint_index = 7;
    source.interval_index = 3;
    let new = || RepresentedRootRefinement::new(&source);
    assert_eq!(
        support::uncertain(refuse_row::<Real, _>(7, new)),
        UncertaintyReason::StorageUnavailable
    );
    let mut owner = support::decided(new());
    assert_eq!(
        support::uncertain(refuse_row::<Real, _>(7, || owner.refine_to(8))),
        UncertaintyReason::StorageUnavailable
    );
    assert_eq!(support::decided(owner.refine_to(0)), &source);
    let root = support::decided(owner.refine_to(8));
    assert_eq!(root.polynomial_coefficients, source.polynomial_coefficients);
    assert_eq!(root.constraint_index, 7);
    assert_eq!(root.interval_index, 3);
    assert_eq!(root.exact_point_witness(), Some(&support::q(1, 2)));
    support::assert_selects(root, &support::q(1, 2));
}

/// On a cubic without a retained witness, refusal of a tuple, cache,
/// private equation or result copy must stop even a constant sign.
/// Check both shared and caller-supplied axes before a fresh retry.
#[test]
fn refinement_field_refusal() {
    use hypersolve::{
        AlgebraicRootRepresentation, RepresentedRootRefinement,
        recursive_quadratic_field::RecursiveQuadraticField,
    };
    let sources = [support::cbrt2()];
    let unit = support::constant(1, Real::one());
    let field = support::decided(RecursiveQuadraticField::base(
        sources.to_vec(),
        unit.clone(),
        unit,
    ))
    .unwrap();
    let base = field.retained_base();
    assert!(base.source_real_witnesses()[0].is_none());
    let one = field.constant(Real::one()).unwrap();
    let unavailable = UncertaintyReason::StorageUnavailable;
    let sign = || one.bounded_interval_sign(8..=8);
    assert_eq!(
        refuse_row::<AlgebraicRootRepresentation, _>(1, sign),
        Classification::Uncertain(unavailable)
    );
    assert_eq!(
        refuse_row::<Option<RepresentedRootRefinement>, _>(1, sign),
        Classification::Uncertain(unavailable)
    );
    assert_eq!(
        refuse_matching_row::<Real, _>(4, 1, sign),
        Classification::Uncertain(unavailable)
    );
    assert_eq!(base.source_box(0).unwrap(), sources);
    assert_eq!(
        refuse_row::<Real, _>(4, || one.interval(8, None)).unwrap_err(),
        unavailable
    );
    assert_eq!(
        refuse_row::<Real, _>(4, || one.bounded_or_exact_real_witness_sign()),
        Classification::Uncertain(unavailable)
    );
    assert_eq!(
        refuse_row::<Real, _>(4, || one.sign_with_nonzero_certificate().unwrap()),
        Classification::Uncertain(unavailable)
    );
    for witnesses in [false, true] {
        let supplied =
            || one.sign_over_progressively_refined_source_box(&sources, 8..=8, witnesses);
        for skip in [0, 1] {
            assert_eq!(
                refuse_matching_row::<Real, _>(4, skip, supplied),
                Classification::Uncertain(unavailable)
            );
        }
        assert_eq!(
            supplied(),
            Classification::Decided(Some(RealSign::Positive))
        );
    }
    let nonzero = || {
        one.sign_with_nonzero_certificate_over_source_box(&sources)
            .unwrap()
    };
    for skip in [0, 1] {
        assert_eq!(
            refuse_matching_row::<Real, _>(4, skip, nonzero),
            Classification::Uncertain(unavailable)
        );
    }
    assert_eq!(nonzero(), Classification::Decided(RealSign::Positive));
    assert_eq!(sign(), Classification::Decided(Some(RealSign::Positive)));
    let refined = base.source_box(0).unwrap();
    assert_ne!(refined, sources);
    support::assert_selects_root_of(&refined[0], &support::cbrt(2), &[-2, 0, 0, 1]);
    assert_eq!(base.source_box(8).unwrap(), refined);
}

/// Ordering identical cubics borrows both rows. For overlapping
/// ∛2 and √2, refuse either the first history or the first retained
/// equation. Neither refusal can decide the order or start the right side.
#[test]
fn refinement_report_refusal() {
    use hypersolve::{
        AlgebraicRootComparisonStatus as Status, IsolatedRootRefinementReport,
        compare_algebraic_root_representations_by_difference,
        compare_algebraic_root_representations_with_refinement,
    };
    use std::borrow::Cow;
    let left = support::cbrt2();
    let right = sqrt2();
    let identical =
        compare_algebraic_root_representations_by_difference(&left, &left, Default::default());
    assert_eq!(
        identical.comparison.ordering,
        Some(std::cmp::Ordering::Equal)
    );
    assert!(
        matches!(identical.refinement.refined_left, Cow::Borrowed(root) if std::ptr::eq(root,&left))
    );
    assert!(
        matches!(identical.refinement.refined_right, Cow::Borrowed(root) if std::ptr::eq(root,&left))
    );
    let run = || {
        compare_algebraic_root_representations_with_refinement(&left, &right, Default::default())
    };
    let history = refuse_row::<IsolatedRootRefinementReport, _>(4, run);
    assert!(history.left_refinements.is_empty());
    let copy = refuse_row_from_end::<Real, _>(4, 0, run);
    assert_eq!(copy.left_refinements.len(), 1);
    for stopped in [history, copy] {
        assert_eq!(stopped.comparison.status, Status::StorageUnavailable);
        assert_eq!(stopped.comparison.ordering, None);
        assert!(stopped.right_refinements.is_empty());
        assert_eq!(stopped.refined_left.as_ref(), &left);
        assert_eq!(stopped.refined_right.as_ref(), &right);
    }
    let complete = run();
    assert_eq!(complete.comparison.ordering, Some(std::cmp::Ordering::Less));
    assert!(matches!(complete.refined_left, Cow::Owned(_)));
    support::assert_selects_root_of(&complete.refined_left, &support::cbrt(2), &[-2, 0, 0, 1]);
}

/// A selected positive square root over a cubic base uses the base
/// quotient to enclose its numerator. Refusing that tuple must stop
/// before a remainder proof or a policy retry can replace the sign.
#[test]
fn refinement_selected_refusal() {
    use hypersolve::{
        AlgebraicRootRepresentation,
        recursive_quadratic_field::{RecursiveQuadraticField, RecursiveQuadraticProjectiveScalar},
        selected_polynomial_field::SelectedPolynomialField,
    };
    let unit = support::constant(1, Real::one());
    let field = support::decided(RecursiveQuadraticField::base(
        vec![support::cbrt2()],
        unit.clone(),
        unit,
    ))
    .unwrap();
    let one = field.constant(Real::one()).unwrap();
    let scalar = RecursiveQuadraticProjectiveScalar {
        numerator: one.clone(),
        denominator: one,
    };
    for skip in [0, 1] {
        assert_eq!(
            refuse_matching_row::<AlgebraicRootRepresentation, _>(1, skip, || scalar.interval(8))
                .unwrap_err(),
            UncertaintyReason::StorageUnavailable
        );
    }
    support::assert_encloses(&scalar.interval(8).unwrap(), &Real::one());
    let base = SelectedPolynomialField::from_recursive(field).unwrap();
    for mode in [support::Mode::Strict, support::Mode::Approximate] {
        let policy = Context::new(mode, support::Authority::Defer, false);
        let row = ints(&[-2, 0, 1])
            .into_iter()
            .map(|n| base.constant(n).unwrap())
            .collect();
        let extension = support::decided(base.select(row, 1.into(), 2.into(), &policy).unwrap());
        let root = extension.generator().unwrap();
        let sign = || root.sign(&policy).unwrap();
        assert_eq!(
            refuse_row::<AlgebraicRootRepresentation, _>(1, sign),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(sign(), Classification::Decided(RealSign::Positive));
        assert_eq!(policy.policy.observed.get(), 0);
    }
}

/// Reject tuple, index and coefficient buffers during source joins and verify exact retries.
#[path = "tensor_sign_storage/source_union.rs"]
mod source_union;

/// Exercise the checked rows of selected polynomial arithmetic and replay.
#[path = "tensor_sign_storage/selected_rows.rs"]
mod selected_rows;

/// Exercise graph traversal, retained native coordinates and replay under refusal.
#[path = "tensor_sign_storage/definitions.rs"]
mod definitions;

/// Exercise native witness admission through construction, joins and replay.
#[path = "tensor_sign_storage/native_base.rs"]
mod native_base;

#[path = "tensor_sign_storage/selected_owners.rs"]
mod selected_owners;

#[path = "tensor_sign_storage/field_owners.rs"]
mod field_owners;

#[path = "tensor_sign_storage/tower_paths.rs"]
mod tower_paths;

/// Zero optional steps validate √2 in (1,2] for free. After a denial
/// even this replay must stop. With one of two bisections available
/// retain the count, never the provisional bracket. A fresh retry
/// selects (5/4,3/2] by the signs of x² − 2 at both midpoints.
#[test]
fn root_isolation_refinement_receipts_and_retry() {
    use hypersolve::{
        IsolatedRootRefinementStatus as Status, RootIsolationConfig,
        refine_isolated_univariate_polynomial_interval,
        work_budget::{
            CancellationToken, WorkBudget, WorkKind, with_budget, with_cancellable_budget,
        },
    };
    let src = sqrt2();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let refine = |steps| {
            refine_isolated_univariate_polynomial_interval(
                &src.polynomial_coefficients,
                &src.interval,
                RootIsolationConfig {
                    policy,
                    max_interval_width: None,
                    max_refinement_steps: steps,
                },
            )
        };
        let denied = |steps, accepted| {
            let r = refine(steps);
            assert_eq!(r.status, Status::BudgetExhausted);
            assert_eq!(r.original_interval, src.interval);
            assert_eq!(r.refinement_steps, accepted);
            assert!(r.refined_interval.is_none());
            assert!(r.message.is_some());
        };
        for refinements in 0..2 {
            let short = with_budget(
                WorkBudget {
                    refinements,
                    promotions: 0,
                },
                || {
                    let valid = refine(0);
                    assert_eq!(valid.status, Status::Refined);
                    assert_eq!(valid.refined_interval.as_ref(), Some(&src.interval));
                    denied(2, refinements);
                    denied(0, 0);
                },
            );
            assert_eq!(short.usage.refinements, refinements);
            assert_eq!(short.result.unwrap_err().kind(), WorkKind::RootRefinement);
        }
        let token = CancellationToken::new();
        let stop = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            token.cancel();
            denied(0, 0);
        });
        assert_eq!(stop.result.unwrap_err().kind(), WorkKind::Cancellation);
        let retry = with_budget(
            WorkBudget {
                refinements: 2,
                promotions: 0,
            },
            || refine(2),
        );
        assert_eq!(retry.usage.refinements, 2);
        let r = retry.result.unwrap();
        assert_eq!(r.status, Status::Refined);
        assert_eq!(r.refinement_steps, 2);
        let bounds = r.refined_interval.unwrap();
        assert_eq!(bounds.lower, support::q(5, 4));
        assert_eq!(bounds.upper, support::q(3, 2));
    }
}

/// Separating ±√2 needs one split. A later linear equation would
/// otherwise publish a root without charging work. Check both batch
/// stages and keep the denial when replaying saved rows outside the scope.
#[test]
fn root_isolation_stops_rows_and_retained_census() {
    use hypersolve::{
        AlgebraicRootRepresentationStatus as Image, Constraint, Expr, Problem, RootIsolationConfig,
        RootIsolationStatus as Status, isolate_univariate_polynomial_roots,
        represent_univariate_algebraic_roots, represent_univariate_algebraic_roots_from_reports,
        work_budget::{
            CancellationToken, WorkBudget, WorkKind, with_budget, with_cancellable_budget,
        },
    };
    let mut problem = Problem::default();
    let x = Expr::anonymous_symbol(problem.add_variable("x", Real::zero()).into());
    problem.add_constraint(Constraint::equality(
        "two roots",
        x.clone().powi(2) - Expr::int(2),
    ));
    problem.add_constraint(Constraint::equality("one root", x - Expr::int(1)));
    let analysis = problem.analyze();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let isolate = || isolate_univariate_polynomial_roots(&analysis, policy);
        let replay =
            |rows: &[_]| represent_univariate_algebraic_roots_from_reports(&analysis, rows, policy);
        let baseline = isolate();
        assert_eq!(baseline.len(), 2);
        let mut saved = None;
        let short = with_budget(WorkBudget::ZERO, || {
            let rows = isolate();
            assert_eq!(rows.len(), 2);
            for (i, row) in rows.iter().enumerate() {
                assert_eq!(row.constraint_index, i);
                assert_eq!(row.status, Status::BudgetExhausted);
                assert!(row.intervals.is_empty());
            }
            assert_eq!(rows[0].degree, Some(2));
            assert_eq!(rows[1].degree, None);
            saved = Some(rows);
            for row in replay(&baseline) {
                assert_eq!(row.status, Image::BudgetExhausted);
                assert!(row.roots.is_empty());
            }
        });
        assert_eq!(short.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let saved = saved.unwrap();
        let retained = replay(&saved);
        assert_eq!(retained.len(), 2);
        for (i, r) in retained.iter().enumerate() {
            assert_eq!(r.status, Image::BudgetExhausted);
            assert_eq!(r.message, saved[i].message);
            assert!(r.roots.is_empty());
        }
        let token = CancellationToken::new();
        let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            token.cancel();
            let rows = represent_univariate_algebraic_roots(
                &analysis,
                RootIsolationConfig {
                    policy,
                    ..Default::default()
                },
            );
            assert_eq!(rows.len(), 2);
            assert!(
                rows.iter()
                    .all(|r| r.status == Image::BudgetExhausted && r.roots.is_empty())
            );
        });
        assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
        let retry = with_budget(
            WorkBudget {
                refinements: 1,
                promotions: 0,
            },
            isolate,
        );
        assert_eq!(retry.usage.refinements, 1);
        assert_eq!(retry.result.unwrap(), baseline);
        let represented = replay(&baseline);
        assert_eq!(represented.len(), 2);
        assert!(represented.iter().all(|r| r.status == Image::Represented));
        let roots = &represented[0].roots;
        assert_eq!(roots.len(), 2);
        let sqrt = Real::from(2).sqrt().unwrap();
        support::assert_selects_root_of(&roots[0], &-sqrt.clone(), &[-2, 0, 1]);
        support::assert_selects_root_of(&roots[1], &sqrt, &[-2, 0, 1]);
        assert_eq!(represented[1].roots.len(), 1);
        support::assert_selects_root_of(&represented[1].roots[0], &Real::one(), &[-1, 1]);
    }
}

/// The negative sheet over x⁶ − 2x on (0,2] must first exclude the
/// foreign root zero. Once that split fails, neither the positive
/// sheet nor a point image may escape. Both signed tenth roots retry.
#[test]
fn root_isolation_stops_signed_images() {
    use hypersolve::{
        AlgebraicRootSquareRootStatus as Status,
        square_root_algebraic_root_representation as radical,
        work_budget::{WorkBudget, WorkKind, with_budget},
    };
    let source = support::root(&[0, -2, 0, 0, 0, 0, 1], Real::zero(), Real::from(2));
    let point = support::exact(&Real::zero());
    let short = with_budget(WorkBudget::ZERO, || {
        for r in [
            radical(&source, -1),
            radical(&source, 1),
            radical(&point, 0),
        ] {
            assert_eq!(r.status, Status::BudgetExhausted);
            assert!(r.representation.is_none());
        }
    });
    assert_eq!(short.result.unwrap_err().kind(), WorkKind::RootRefinement);
    for branch in [-1, 1] {
        let r = radical(&source, branch);
        assert_eq!(r.status, Status::Transformed);
        let value = Real::from(i32::from(branch)) * Real::from(2).root_n(10).unwrap();
        support::assert_selects_root_of(
            &r.representation.unwrap(),
            &value,
            &[-2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1],
        );
    }
    let retry = with_budget(WorkBudget::ZERO, || radical(&point, 0));
    assert_eq!(
        retry
            .result
            .unwrap()
            .representation
            .unwrap()
            .exact_point_witness(),
        Some(&Real::zero())
    );
}

/// The first split isolates −1 on the left. The right child still
/// owns 1 and 2. Do not publish that partial census or discard the
/// earlier linear equation when the next split is refused.
#[test]
fn root_isolation_discards_partial_row_only() {
    use hypersolve::{
        Constraint, Expr, Problem, RootIsolationStatus as Status,
        isolate_univariate_polynomial_roots, represent_univariate_algebraic_roots_from_reports,
        work_budget::{WorkBudget, WorkKind, with_budget},
    };
    let mut problem = Problem::default();
    let x = Expr::anonymous_symbol(problem.add_variable("x", Real::zero()).into());
    problem.add_constraint(Constraint::equality("linear", x.clone()));
    problem.add_constraint(Constraint::equality(
        "three roots",
        (x.clone().powi(2) - Expr::int(1)) * (x - Expr::int(2)),
    ));
    let analysis = problem.analyze();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let isolate = || isolate_univariate_polynomial_roots(&analysis, policy);
        let stop = with_budget(
            WorkBudget {
                refinements: 1,
                promotions: 0,
            },
            || {
                let rows = isolate();
                assert_eq!(rows.len(), 2);
                assert_eq!(rows[0].status, Status::Isolated);
                assert_eq!(rows[0].intervals.len(), 1);
                assert_eq!(rows[1].status, Status::BudgetExhausted);
                assert_eq!(rows[1].degree, Some(3));
                assert!(rows[1].intervals.is_empty());
            },
        );
        assert_eq!(stop.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(stop.usage.refinements, 1);
        let retry =
            represent_univariate_algebraic_roots_from_reports(&analysis, &isolate(), policy);
        assert_eq!(retry.len(), 2);
        assert_eq!(retry[0].roots.len(), 1);
        support::assert_selects(&retry[0].roots[0], &Real::zero());
        assert_eq!(retry[1].roots.len(), 3);
        for (root, value) in retry[1].roots.iter().zip([-1, 1, 2]) {
            support::assert_selects(root, &Real::from(value));
        }
    }
}

/// Refuse the active-row table, both real children, the integer tableau,
/// and output growth after the cubic has already emitted point witnesses.
/// Each retry must recover the same three roots in first-visit order.
#[test]
fn bernstein_storage_partition_retry() {
    use hypersolve::{
        BernsteinSubdivisionConfig as Config, BernsteinSubdivisionInterval as Interval,
        BernsteinSubdivisionReport as Report, BernsteinSubdivisionStatus as Status, Constraint,
        Expr, Problem, subdivide_bernstein_univariate_polynomial_interval_expr as split,
        subdivide_bernstein_univariate_polynomial_interval_roots as batch,
    };
    let mut problem = Problem::default();
    let x = Expr::anonymous_symbol(problem.add_variable("x", Real::zero()).into());
    let quadratic = x.clone().powi(2) - Expr::int(2);
    let sixth = x.clone().powi(6) - Expr::int(1);
    let cubic = (x.clone() - Expr::int(1)) * (x.clone() - Expr::int(2)) * (x - Expr::int(3));
    problem.add_constraint(Constraint::equality("two roots", quadratic.clone()));
    problem.add_constraint(Constraint::equality("three roots", cubic.clone()));
    let analysis = problem.analyze();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let config = Config {
            policy,
            max_depth: 2,
        };
        let rows = || batch(&analysis, Real::zero(), Real::from(4), config);
        assert!(refuse_row::<Report, _>(2, rows).is_err());
        let quad = || {
            split(
                0,
                &quadratic,
                &problem,
                Real::from(-2),
                Real::from(2),
                config,
            )
        };
        let three = || split(1, &cubic, &problem, Real::zero(), Real::from(4), config);
        let refused = |row: Report, degree| {
            assert_eq!(row.status, Status::StorageUnavailable);
            assert_eq!(row.degree, Some(degree));
            assert!(row.intervals.is_empty());
        };
        for later in 0..2 {
            refused(refuse_row_from_end::<Real, _>(3, later, quad), 2);
        }
        refused(refuse_row::<Interval, _>(4, quad), 2);
        refused(refuse_row::<Interval, _>(4, three), 3);
        // The first deferred right sibling precedes both the tableau
        // and the output. It needs more than three terminal slots.
        let denied = hypersolve::work_budget::with_budget(
            hypersolve::work_budget::WorkBudget::UNLIMITED,
            || {
                SIZE_LIMIT.set(Some(3 * size_of::<Interval>()));
                let result = three();
                SIZE_LIMIT.set(None);
                result
            },
        );
        assert_eq!(denied.usage.refinements, 1);
        refused(denied.result.unwrap(), 3);
        // The seven-reference layout for x⁶−1 distinguishes conversion
        // from scratch allocations for individual small integers.
        refused(
            refuse_final_row::<&hyperreal::Rational, _>(7, || {
                split(2, &sixth, &problem, Real::from(-2), Real::from(2), config)
            }),
            6,
        );
        // One denominator-cleared parent and two children for each of three splits.
        for later in 0..7 {
            refused(refuse_row_from_end::<num::BigInt, _>(4, later, three), 3);
        }
        let failed = refuse_row::<Interval, _>(8, rows).unwrap();
        assert_eq!(failed[0].status, Status::Completed);
        assert_eq!(failed[0].intervals.len(), 1);
        refused(failed.into_iter().nth(1).unwrap(), 3);
        let retry = rows().unwrap();
        assert_eq!(retry.len(), 2);
        assert_eq!(retry[1].status, Status::Completed);
        assert_eq!(retry[1].intervals.len(), 7);
        assert!(
            retry[1]
                .intervals
                .iter()
                .filter_map(|cell| cell.exact_root.as_ref())
                .eq(ints(&[2, 1, 3]).iter())
        );
        let retry = quad();
        assert_eq!(retry.status, Status::Completed);
        assert_eq!(retry.intervals.len(), 2);
    }
}

/// The controls [1, −1/2, 1] give 3(t−1/2)²+1/4. Both bound rows
/// require one split. Losing either row cannot certify or decline the sign.
#[test]
fn bernstein_storage_interval_sign_retry() {
    use hyperreal::Rational;
    use hypersolve::real_interval::rational_interval_bernstein_strict_sign as sign;
    let controls = || {
        let a = Rational::one();
        let b = Rational::fraction(-1, 2).unwrap();
        vec![[a.clone(), a.clone()], [b.clone(), b], [a.clone(), a]]
    };
    let refused = Err(PolynomialProofError::StorageUnavailable);
    let bounds = controls();
    assert_eq!(refuse_row::<&Rational, _>(3, || sign(bounds)), refused);
    for skip in 0..6 {
        let bounds = controls();
        assert_eq!(
            refuse_matching_row::<num::BigInt, _>(3, skip, || sign(bounds)),
            refused
        );
    }
    let bounds = controls();
    assert_eq!(
        refuse_row::<([Vec<num::BigInt>; 2], u8), _>(4, || sign(bounds)),
        refused
    );
    assert_eq!(sign(controls()).unwrap(), Some(RealSign::Positive));
    #[cfg(feature = "dispatch-trace")]
    {
        use hyperreal::dispatch_trace;
        dispatch_trace::reset();
        let result = dispatch_trace::with_recording(|| sign(controls()));
        let trace = dispatch_trace::take_trace();
        assert_eq!(result.unwrap(), Some(RealSign::Positive));
        assert_eq!(
            trace.path_count("rational", "common-scale", "primitive-bigint-ratio"),
            2
        );
    }
}

/// The midpoint of the first two controls of (2t−1)² is exactly
/// zero. Keep its slot, preserve ragged high powers and require only
/// one allocation for the sum and subsequent scaling.
#[test]
fn bernstein_scaled_sum_storage() {
    use hypersolve::bivariate_arithmetic::scale_polynomial_sum;
    let half = (Real::one() / Real::from(2)).unwrap();
    let first = ints(&[1]);
    let second = ints(&[-1]);
    let midpoint = || scale_polynomial_sum(&first, &second, &half);
    assert!(refuse_row::<Real, _>(1, midpoint).is_err());
    ROW.set(Some((Layout::array::<Real>(1).unwrap(), 1)));
    let value = midpoint().unwrap();
    assert_eq!(ROW.take(), Some((Layout::array::<Real>(1).unwrap(), 0)));
    assert_eq!(value, ints(&[0]));
    let a = ints(&[1, -6, 8, -4, 0, 2, 0]);
    let b = ints(&[3, 4, -8]);
    for (first, second) in [(&a, &b), (&b, &a)] {
        let run = || scale_polynomial_sum(first, second, &half);
        assert!(refuse_row::<Real, _>(7, run).is_err());
        assert_eq!(run().unwrap(), ints(&[2, -1, 0, -2, 0, 1, 0]));
    }
    assert!(scale_polynomial_sum(&[], &[], &half).unwrap().is_empty());
}

/// Check the seven-coefficient row and three-plane table under
/// refusal. Also deny a padded row, its plane and the shared column.
/// The collapsed y axis leaves 1 + (2 − 3u)²(1 + 2w)⁶.
#[test]
fn affine_restriction_storage_and_retry() {
    use hypersolve::{
        TrivariatePolynomial, exact_factor::polynomial_restrict_to_interval,
        trivariate_arithmetic::trivariate_restrict_to_box_bounds,
    };
    let p = ints(&[0, 0, 0, 0, 0, 0, 1]);
    let [a, b, c] = [Real::one(), Real::from(3), Real::from(2)];
    let run = || polynomial_restrict_to_interval(&p, &a, &b);
    assert!(refuse_row::<Real, _>(7, run).is_err());
    let powers = ints(&[1, 12, 60, 160, 240, 192, 64]);
    assert_eq!(run().unwrap(), powers);
    let tensor = TrivariatePolynomial::new(vec![vec![ints(&[1])], vec![], vec![vec![], p]]);
    let end = -&a;
    let pull = || trivariate_restrict_to_box_bounds(&tensor, [(&c, &end), (&a, &a), (&a, &b)]);
    assert_eq!(
        refuse_row::<Vec<Vec<Real>>, _>(3, pull),
        Err(PolynomialProofError::StorageUnavailable)
    );
    assert_eq!(
        refuse_row::<Vec<Real>, _>(2, pull),
        Err(PolynomialProofError::StorageUnavailable)
    );
    for skip in 0..6 {
        assert_eq!(
            refuse_matching_row::<Real, _>(7, skip, pull),
            Err(PolynomialProofError::StorageUnavailable)
        );
    }
    assert_eq!(
        refuse_row::<Real, _>(3, pull),
        Err(PolynomialProofError::StorageUnavailable)
    );
    // The single column is the last table needed before substitution.
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let token = CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        WATCH.set(Some(Layout::array::<Real>(3).unwrap()));
        CANCEL_ON_WATCH.set(Some(token.clone()));
        let result = pull();
        assert!(WATCH.take().is_none());
        assert!(CANCEL_ON_WATCH.take().is_none());
        assert!(
            matches!(result, Err(PolynomialProofError::BudgetExceeded(receipt)) if receipt.kind()==WorkKind::Cancellation)
        );
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    let result = pull().unwrap();
    assert_eq!(result.dimensions(), (3, 2, 7));
    for (index, multiplier) in [4, -12, 9].into_iter().enumerate() {
        let mut expected: Vec<_> = powers.iter().map(|v| v * Real::from(multiplier)).collect();
        if index == 0 {
            expected[0] = &expected[0] + Real::one();
        }
        assert_eq!(result.coefficients[index], [expected, ints(&[0; 7])]);
    }
}

/// Homogeneous composition and reciprocal root selection under row refusal.
#[path = "tensor_sign_storage/mobius.rs"]
mod mobius;

/// At the positive root of t²−2 the query t³−2t+1 equals one.
/// Refuse the five coefficients of the derivative product before
/// either exact remainder chain can consume a partial numerator.
#[test]
fn selected_root_product_refusal() {
    let defining = ints(&[-2, 0, 1]);
    let query = ints(&[1, -2, 0, 1]);
    let root = sqrt2();
    let run = || hypersolve::sign_at_selected_root(&defining, &query, &root.interval);
    assert_eq!(run(), Ok(Some(std::cmp::Ordering::Greater)));
    assert_eq!(
        refuse_row::<Real, _>(5, run),
        Err(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(run(), Ok(Some(std::cmp::Ordering::Greater)));
}

/// Integer conversion, table growth and the one-axis tensor route
/// must preserve refusal even though a field chain could sign the
/// same query. Cancellation also stops an empty query before zero.
#[test]
fn selected_root_chain_retry() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    use hypersolve::{sign_at_selected_root, sign_at_selected_tuple};
    let root = sqrt2();
    let defining = &root.polynomial_coefficients;
    let query = on_axis(1, 0, ints(&[1, -2, 0, 1]));
    let direct = || sign_at_selected_root(defining, query.coefficients(), &root.interval);
    let tuple = || sign_at_selected_tuple(&query, std::slice::from_ref(&root));
    let expected = Ok(Some(std::cmp::Ordering::Greater));
    let denied = Err(UncertaintyReason::StorageUnavailable);
    let mut table = Vec::<Vec<Real>>::new();
    table.try_reserve(1).unwrap();
    assert_eq!(refuse_row::<num::BigInt, _>(5, direct), denied);
    assert_eq!(refuse_row::<Vec<Real>, _>(table.capacity(), direct), denied);
    assert_eq!(refuse_row::<Real, _>(5, tuple), denied);
    assert_eq!(refuse_row::<num::BigInt, _>(5, tuple), denied);
    let token = CancellationToken::new();
    token.cancel();
    let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        for result in [
            direct(),
            tuple(),
            sign_at_selected_root(defining, &[], &root.interval),
        ] {
            assert_eq!(result, Err(UncertaintyReason::BudgetExhausted));
        }
    });
    assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert_eq!(direct(), expected);
    assert_eq!(tuple(), expected);
    assert_eq!(
        sign_at_selected_root(defining, &[], &root.interval),
        Ok(Some(std::cmp::Ordering::Equal))
    );
}

/// The positive root of (t²−2)² is also a zero of √5(t²−2).
/// Newton cannot separate it. Refuse the query, defining and
/// derivative boxes and the subsequent nonrational field chain.
#[test]
fn selected_root_newton_and_field_rows() {
    use hyperreal::Rational;
    let root = sqrt2();
    let defining = ints(&[4, 0, -4, 0, 1]);
    let unit = Real::from(5).sqrt().unwrap();
    let query = [-2, 0, 1].map(|n| &unit * Real::from(n));
    let run = || hypersolve::sign_at_selected_root(&defining, &query, &root.interval);
    let expected = Ok(Some(std::cmp::Ordering::Equal));
    assert_eq!(run(), expected);
    for width in [3, 5, 4] {
        assert_eq!(
            refuse_row::<[Rational; 2], _>(width, run),
            Err(UncertaintyReason::StorageUnavailable)
        );
    }
    // Isolate the field table independently of any earlier allocation
    // with the same layout. The grid test also denies the first match.
    AFTER.set(Some(Layout::array::<Real>(defining.len()).unwrap()));
    let refused = refuse_row::<Vec<Real>, _>(1, run);
    assert_eq!(AFTER.take(), None);
    assert_eq!(refused, Err(UncertaintyReason::StorageUnavailable));
    assert_eq!(run(), expected);
}

/// At 64 fractional bits the denominator shift on native and the
/// √5 sample clone on WASI once allocated three machine words. A finer
/// cache also used a shifted copy or a cloned numerator. Refuse the
/// first matching allocation before warming the square root and after
/// both cache requests. Only the field table should need this layout.
#[test]
fn selected_root_grid_temporaries() {
    let root = sqrt2();
    let defining = ints(&[4, 0, -4, 0, 1]);
    let unit = Real::from(5).sqrt().unwrap();
    let query = [-2, 0, 1].map(|n| &unit * Real::from(n));
    let run = || hypersolve::sign_at_selected_root(&defining, &query, &root.interval);
    let expected = Ok(Some(std::cmp::Ordering::Equal));
    assert_eq!(
        refuse_row::<Vec<Real>, _>(1, run),
        Err(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(run(), expected);
    for precision in [-64, -256] {
        query[2].certified_rational_interval(precision).unwrap();
        let layout = Layout::array::<usize>(3).unwrap();
        ROW.set(Some((layout, usize::MAX)));
        let order = run();
        let remaining = ROW.take();
        assert_eq!(order, expected);
        assert_eq!(remaining, Some((layout, usize::MAX - 1)));
        assert_eq!(
            refuse_row::<Vec<Real>, _>(1, run),
            Err(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(run(), expected);
    }
}

/// The strict Tarski query for t³−2t+1 uses two positive integer
/// scales. Keep its exact comparisons and product dispatch stable.
#[cfg(feature = "dispatch-trace")]
#[test]
fn selected_root_product_dispatch() {
    use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
    let root = sqrt2();
    let query = ints(&[1, -2, 0, 1]);
    reset();
    let result = with_recording(|| {
        hypersolve::sign_at_selected_root(&root.polynomial_coefficients, &query, &root.interval)
    });
    let trace = take_trace();
    assert_eq!(result, Ok(Some(std::cmp::Ordering::Greater)));
    assert_eq!(
        trace.path_count("rational", "common-scale", "primitive-bigint-ratio"),
        2
    );
    assert_eq!(
        trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
        13
    );
    assert_eq!(trace.operation_count("real", "mul"), 10);
    assert_eq!(trace.operation_count("real", "add"), 25);
}

/// N disjoint intervals require 2N distinct Sturm evaluations. The
/// positive root of y²−2 occurs only in (1,2), the first interval.
/// Refuse report storage, then the initial and enlarged boundary cache.
#[test]
fn fiber_batch_storage() {
    use hypersolve::{
        AlgebraicFiberRootCountReport, AlgebraicFiberRootCountStatus, BivariatePolynomial,
        CurveResultantParameter, count_bivariate_fiber_roots_at_algebraic_parameter_intervals,
    };
    /// Disjoint cells force a cache miss after ten pairs of distinct endpoints.
    const N: usize = 19;
    let equation = BivariatePolynomial::new(vec![ints(&[-2, 0, 1])]);
    let base = sqrt2();
    let endpoints: [(Real, Real); N] = std::array::from_fn(|i| {
        let lower = 2 * i as i64 + 1;
        (Real::from(lower), Real::from(lower + 1))
    });
    let intervals = endpoints.each_ref().map(|(lower, upper)| (lower, upper));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let count = || {
            count_bivariate_fiber_roots_at_algebraic_parameter_intervals(
                &equation,
                CurveResultantParameter::First,
                &base,
                &intervals,
                policy,
            )
        };
        use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            let reports = count().unwrap();
            assert_eq!(reports.len(), N);
            assert!(reports.iter().all(|report| report.status
                == AlgebraicFiberRootCountStatus::BudgetExhausted
                && report.distinct_root_count.is_none()));
            let empty = count_bivariate_fiber_roots_at_algebraic_parameter_intervals(
                &equation,
                CurveResultantParameter::First,
                &base,
                &[],
                policy,
            )
            .unwrap();
            assert!(empty.is_empty());
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        /// The cache borrows its endpoint. A missing variation marks a root.
        type Boundary<'a> = (&'a Real, Option<usize>);
        assert!(refuse_row::<AlgebraicFiberRootCountReport, _>(N, count).is_err());
        assert!(refuse_row::<Boundary, _>(N + 1, count).is_err());
        let interrupted = refuse_row::<Boundary, _>(2 * (N + 1), count).unwrap();
        assert_eq!(interrupted.len(), N);
        for (index, report) in interrupted.iter().enumerate() {
            if index == N.div_ceil(2) {
                assert_eq!(
                    report.status,
                    AlgebraicFiberRootCountStatus::StorageUnavailable
                );
                assert_eq!(report.distinct_root_count, None);
            } else {
                assert_eq!(report.status, AlgebraicFiberRootCountStatus::Counted);
                assert_eq!(report.distinct_root_count, Some(usize::from(index == 0)));
            }
        }
        let reports = count().unwrap();
        assert_eq!(reports.len(), N);
        for (index, report) in reports.iter().enumerate() {
            assert_eq!(report.status, AlgebraicFiberRootCountStatus::Counted);
            assert_eq!(report.distinct_root_count, Some(usize::from(index == 0)));
            assert_eq!(report.certainty, hypersolve::PredicateCertainty::Exact);
        }
    }
}

/// The first eight columns already form an identity minor. Searching either
/// matrix must not build a table of all 12,870 or 24,310 column selections.
#[test]
fn affine_rank_does_not_materialize_column_combinations() {
    use hypersolve::{Constraint, Expr, Problem, SymbolId, analyze_exact_affine_rank};
    let mut problem = Problem::default();
    for column in 0..16 {
        problem.add_variable(format!("x{column}"), Real::zero());
        if column < 8 {
            problem.add_constraint(Constraint::equality(
                "independent",
                Expr::anonymous_symbol(SymbolId(column)),
            ));
        }
    }
    let analysis = problem.analyze();
    let layout = Layout::array::<Vec<usize>>(4096).unwrap();
    WATCH.set(Some(layout));
    let report = analyze_exact_affine_rank(&analysis, -64);
    assert_eq!(WATCH.take(), Some(layout));
    assert_eq!(report.coefficient_rank, Some(8));
    assert_eq!(report.augmented_rank, Some(8));
    assert_eq!(report.degrees_of_freedom, Some(8));
}

/// Monitor each coefficient layout independently. Preparing a map transfers
/// all three rows before a transformation asks for elimination storage.
#[test]
fn prepared_map_transfers_every_row() {
    use hypersolve::AlgebraicRootRationalMap;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut copied = [false; 3];
        for (slot, len) in copied.iter_mut().zip([3, 2, 1]) {
            let source = sqrt2();
            let equation = source.polynomial_coefficients.clone();
            let numerator = vec![Real::zero(), Real::one()];
            let denominator = vec![Real::one()];
            let layout = Layout::array::<Real>(len).unwrap();
            let addresses = [equation.as_ptr(), numerator.as_ptr(), denominator.as_ptr()];
            WATCH.set(Some(layout));
            let map = AlgebraicRootRationalMap::new(equation, numerator, denominator, policy);
            *slot = WATCH.take().is_none();
            assert_eq!(
                addresses,
                [
                    map.source_polynomial_coefficients().as_ptr(),
                    map.numerator_coefficients().as_ptr(),
                    map.denominator_coefficients().as_ptr()
                ]
            );
            assert!(map.transform(&source).representation.is_some());
        }
        assert_eq!(copied, [false; 3]);
    }
}

/// A refused matrix, reduction row, subset table or sign list must
/// terminate this attempt. Retry on the same pencil for t²−2 over `[1, 2]`.
#[test]
fn quotient_norm_storage() {
    use hypersolve::quotient_ring::{
        determinant_local_bernstein_signs_from_enclosures, quotient_ring_rational_map_matrices,
    };
    let source = ints(&[-2, 0, 1]);
    let numerator = ints(&[0, 1]);
    let denominator = ints(&[1]);
    let build = || quotient_ring_rational_map_matrices(&source, &numerator, &denominator);
    for skip in 0..2 {
        assert!(refuse_matching_row::<Real, _>(4, skip, build).is_err());
    }
    assert!(refuse_row::<Real, _>(3, build).is_err());
    let matrices = build().unwrap().unwrap();
    let lower = hyperreal::Rational::new(1);
    let upper = hyperreal::Rational::new(2);
    let signs =
        || determinant_local_bernstein_signs_from_enclosures(&matrices, &lower, &upper, -16);
    assert!(refuse_row::<Option<Vec<Real>>, _>(4, signs).is_err());
    assert!(refuse_row::<RealSign, _>(3, signs).is_err());
    assert_eq!(
        signs().unwrap(),
        Some((
            vec![RealSign::Negative, RealSign::Zero, RealSign::Positive],
            RealSign::Positive
        ))
    );
}

/// For x³−2 and x²−1 the product at ±1 is (−1)(−3) = 3.
/// Reject an input copy, the Sylvester matrix and its determinant
/// workspace separately. A new call must retain the signed result,
/// original degrees and pivot evidence.
#[test]
fn sylvester_workspace() {
    use hypersolve::{BareissPivot, resultant_univariate_polynomials};
    let left = ints(&[-2, 0, 0, 1]);
    let right = ints(&[-1, 0, 1]);
    let run = || resultant_univariate_polynomials(&left, &right, -64);
    let expected = run().unwrap();
    assert_eq!(expected.resultant, Real::from(3));
    assert_eq!(expected.left_coefficients, left);
    assert_eq!(expected.right_coefficients, right);
    assert_eq!(expected.sylvester_dimension, 5);
    let proof = expected.determinant.as_ref().unwrap();
    assert_eq!(proof.determinant, expected.resultant);
    assert_eq!(proof.pivots.len(), 4);
    for attempt in 0..7 {
        let failure = match attempt {
            0 => refuse_row::<Real, _>(4, run),
            1 => refuse_row::<Real, _>(3, run),
            2 => refuse_row::<Vec<Real>, _>(5, run),
            3 => refuse_row::<Real, _>(5, run),
            4 => refuse_matching_row::<Vec<Real>, _>(5, 1, run),
            5 => refuse_matching_row::<Real, _>(5, 9, run),
            _ => refuse_row::<BareissPivot, _>(4, run),
        };
        assert_eq!(
            failure.unwrap_err(),
            hypersolve::UnivariateResultantError::StorageUnavailable
        );
        assert_eq!(run().unwrap(), expected);
    }
    #[cfg(feature = "dispatch-trace")]
    check_quotient_dispatch(run, 0, 11, 2);
}

/// A row scale of two must be undone for both the determinant and its
/// pivot minors. Lose each kind of normalization row before retrying.
#[test]
fn sylvester_scaled_pivots() {
    use hypersolve::{BareissError, determinant_bareiss};
    let half = support::q(1, 2);
    let matrix = [
        vec![half.clone(), Real::zero(), Real::zero()],
        ints(&[0, 2, 0]),
        ints(&[0, 0, 3]),
    ];
    let run = || determinant_bareiss(&matrix, -64);
    for denied in [
        refuse_row::<&hyperreal::Rational, _>(3, run),
        refuse_row::<num::BigInt, _>(3, run),
        refuse_row::<Real, _>(3, run),
    ] {
        assert_eq!(denied.unwrap_err(), BareissError::StorageUnavailable);
    }
    #[cfg(feature = "dispatch-trace")]
    check_quotient_dispatch(run, 3, 3, 2);
    let report = run().unwrap();
    assert_eq!(report.determinant, Real::from(3));
    assert_eq!(report.pivots[0].value, half);
    assert_eq!(report.pivots[1].value, Real::one());
}

/// A diagonal pivot whose sign is unresolved at the requested precision
/// requires the pivot-free determinant. Refuse its identity and each
/// product grid separately. Retrying must still avoid a sign decision.
#[test]
fn sylvester_pivot_free_products() {
    use hypersolve::{BareissDeterminantMethod, BareissError, determinant_bareiss};
    let [_, upper] = Real::pi().certified_rational_interval(-256).unwrap();
    let delta = Real::from(upper) - Real::pi();
    let matrix = [vec![delta.clone(), Real::zero()], ints(&[0, 1])];
    let run = || determinant_bareiss(&matrix, -128);
    for skip in [2, 4, 6] {
        let denied = refuse_matching_row::<Real, _>(2, skip, run);
        assert_eq!(denied.unwrap_err(), BareissError::StorageUnavailable);
    }
    // Refine only after retry. A finer cached sign would bypass the fallback.
    let report = run().unwrap();
    assert_eq!(
        report.method,
        BareissDeterminantMethod::PivotFreeFaddeevLeverrier
    );
    let [lower, upper] = delta.certified_rational_interval(-300).unwrap();
    assert!(lower > hyperreal::Rational::new(0));
    let [lo, hi] = report
        .determinant
        .certified_rational_interval(-384)
        .unwrap();
    assert!(lower <= lo && hi <= upper);
}

/// A refused pseudo-division row cannot stand for zero remainder.
/// Replay (x²−1)/(x−1) and certify the common factor explicitly.
#[test]
fn sylvester_common_factor() {
    use hypersolve::{UnivariateSubresultantChainError, subresultant_chain_univariate_polynomials};
    let left = ints(&[-1, 0, 1]);
    let right = ints(&[-1, 1]);
    let run = || subresultant_chain_univariate_polynomials(&left, &right, -64);
    for skip in 0..4 {
        let denied = refuse_matching_row::<Real, _>(3, skip, run);
        assert_eq!(
            denied.unwrap_err(),
            UnivariateSubresultantChainError::StorageUnavailable
        );
    }
    let report = run().unwrap();
    assert_eq!(report.last_nonzero, right);
    assert!(report.has_nonconstant_common_factor);
    assert_eq!(report.steps.len(), 1);
    assert!(report.steps[0].zero_remainder);
    #[cfg(feature = "dispatch-trace")]
    check_quotient_dispatch(run, 0, 5, 0);
}

/// At a sample where Q drops from quadratic to 3, the fixed-size
/// determinant for 2x²−1 is 2² · 3². Reject a smaller declared degree
/// or an absent leading coefficient instead of inventing a scale.
#[test]
fn sylvester_degree_continuation() {
    use hypersolve::resultant_univariate_polynomials;
    let left = ints(&[-1, 0, 2]);
    let mut report = resultant_univariate_polynomials(&left, &ints(&[3, 0, 0]), -64).unwrap();
    assert_eq!(report.resultant, Real::from(9));
    assert_eq!(
        report.clone().into_resultant_with_right_degree(2),
        Some(Real::from(36))
    );
    report.left_coefficients.clear();
    assert_eq!(report.into_resultant_with_right_degree(2), None);
    let linear = resultant_univariate_polynomials(&left, &ints(&[3, 1]), -64).unwrap();
    assert_eq!(linear.into_resultant_with_right_degree(0), None);
}

/// Eliminate two quadratics with roots {1,2} and {3,4}. Losing the
/// 4×4 determinant or any Newton row must stop the image. The complete
/// eliminant retains both occurrences of the sum 5 and selects 1+3.
#[test]
fn sylvester_binary_sum() {
    use hypersolve::{
        AlgebraicRootArithmeticOp, AlgebraicRootBinaryTransformStatus as Status,
        transform_algebraic_roots_binary,
    };
    let f = support::point_isolator(&[2, -3, 1], Real::one());
    let g = support::point_isolator(&[12, -7, 1], Real::from(3));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run =
            || transform_algebraic_roots_binary(&f, &g, AlgebraicRootArithmeticOp::Add, policy);
        for attempt in 0..5 {
            let denied = if attempt == 0 {
                refuse_row::<num::BigInt, _>(16, run)
            } else {
                refuse_matching_row::<num::BigInt, _>(5, attempt - 1, run)
            };
            assert_eq!(denied.status, Status::StorageUnavailable);
            assert!(denied.representation.is_none());
        }
        let report = run();
        assert_eq!(report.status, Status::Transformed);
        let image = report.representation.unwrap();
        assert_eq!(image.exact_point_witness(), Some(&Real::from(4)));
        assert_eq!(
            image.polynomial_coefficients,
            ints(&[600, -490, 149, -20, 1])
        );
    }
}

/// For u=t² and u²=t, losing either the full Sylvester matrix or
/// its first numerator or denominator minor must withhold every map.
/// A refused minor retains the determinant error for the caller.
#[test]
fn sylvester_cofactor_lifts() {
    use hypersolve::{
        BareissError, BivariatePolynomial, CurveIntersectionParameterLiftStatus as Status,
        CurveResultantParameter, linear_parameter_lifts_bivariate_polynomial_system,
    };
    let p = BivariatePolynomial::new(vec![ints(&[0, 0, 1]), ints(&[-1])]);
    let q = BivariatePolynomial::new(vec![ints(&[0, 1]), vec![], ints(&[-1])]);
    let run = || {
        linear_parameter_lifts_bivariate_polynomial_system(
            &p,
            &q,
            CurveResultantParameter::First,
            Default::default(),
        )
    };
    let expected = run();
    assert_eq!(expected.status, Status::Constructed);
    assert!(!expected.maps.is_empty());
    let matrix = refuse_matching_row::<Vec<Real>, _>(3, 2, run);
    assert_eq!(matrix.status, Status::StorageUnavailable);
    assert!(matrix.maps.is_empty());
    assert!(matrix.determinant_error.is_none());
    for skip in [0, 2] {
        let minor = refuse_matching_row::<Vec<Real>, _>(2, skip, run);
        assert_eq!(minor.status, Status::StorageUnavailable);
        assert!(minor.maps.is_empty());
        assert_eq!(
            minor.determinant_error,
            Some(BareissError::StorageUnavailable)
        );
        assert_eq!(run(), expected);
    }
}

/// Distinguish an unavailable batch from a failed pair at either
/// proof stage. A repeated label must not merge the failed x²−1,
/// x−1 pair with the later coprime constants.
#[test]
fn resultant_schedule_storage() {
    use hypersolve::{
        UnivariateResultantError, UnivariateResultantPairInput,
        UnivariateResultantPairOutcome as Outcome, UnivariateResultantPairReport,
        UnivariateResultantScheduleError, UnivariateSubresultantChainError,
        schedule_univariate_resultant_pairs,
    };
    let inputs = [
        UnivariateResultantPairInput {
            pair_index: 4,
            left_coefficients: ints(&[-1, 0, 1]),
            right_coefficients: ints(&[-1, 1]),
        },
        UnivariateResultantPairInput {
            pair_index: 4,
            left_coefficients: ints(&[1]),
            right_coefficients: ints(&[2]),
        },
    ];
    let run = || schedule_univariate_resultant_pairs(&inputs, -64);
    assert_eq!(
        refuse_row::<UnivariateResultantPairReport, _>(inputs.len(), run),
        Err(UnivariateResultantScheduleError::StorageUnavailable),
    );
    // The left input is copied once before the two 3×3 matrices,
    // then again as the first step of the common-factor proof.
    for skip in [0, 7] {
        let batch = refuse_matching_row::<Real, _>(3, skip, run).unwrap();
        assert!(!batch.all_classified());
        assert_eq!(batch.unresolved_pairs(), 1);
        assert_eq!(batch.certified_coprime_pairs(), 1);
        assert_eq!(batch.certified_common_factor_pairs(), 0);
        assert_eq!(batch.pairs.len(), 2);
        assert!(batch.pairs.iter().all(|p| p.pair_index == 4));
        match (skip, &batch.pairs[0].outcome) {
            (0, Outcome::ResultantError(UnivariateResultantError::StorageUnavailable)) => {}
            (
                7,
                Outcome::SubresultantChainError {
                    resultant,
                    error: UnivariateSubresultantChainError::StorageUnavailable,
                },
            ) => {
                assert_eq!(resultant.resultant, Real::zero());
                assert_eq!(resultant.left_coefficients, inputs[0].left_coefficients);
            }
            _ => panic!("unexpected failure {:?}", batch.pairs[0]),
        }
        assert!(matches!(
            batch.pairs[1].outcome,
            Outcome::CertifiedCoprime(_)
        ));
        let retry = run().unwrap();
        assert!(retry.all_classified());
        assert_eq!(retry.certified_common_factor_pairs(), 1);
        assert_eq!(retry.pairs[1], batch.pairs[1]);
        let Outcome::CertifiedCommonFactor { chain, .. } = &retry.pairs[0].outcome else {
            panic!("missing common factor")
        };
        assert_eq!(chain.last_nonzero, inputs[0].right_coefficients);
    }
    #[cfg(feature = "dispatch-trace")]
    {
        let trace = check_quotient_dispatch(run, 0, 9, 3);
        assert_eq!(trace.path_count("real", "mul", "exact-rational"), 9);
        assert_eq!(trace.path_count("real", "sub", "same-symbolic-basis"), 4);
    }
}

/// Cancel when the power path copies its input or the chain reserves its
/// final step. Inspect the direct call before the scope drops its value.
#[test]
fn direct_resultant_and_chain_stop_before_publication() {
    use hypersolve::{
        UnivariateResultantError, UnivariateSubresultantChainError,
        UnivariateSubresultantChainStep, resultant_univariate_polynomials,
        subresultant_chain_univariate_polynomials,
        work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget},
    };
    let left = ints(&[-1, 0, 0, 0, 1]);
    let two = ints(&[2]);
    let factor = ints(&[-1, 1]);
    let power = || resultant_univariate_polynomials(&left, &two, -64);
    let chain = || subresultant_chain_univariate_polynomials(&left, &factor, -64);
    for (layout, scalar) in [
        (Layout::array::<Real>(5).unwrap(), true),
        (
            Layout::array::<UnivariateSubresultantChainStep>(4).unwrap(),
            false,
        ),
    ] {
        let token = CancellationToken::new();
        let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            WATCH.set(Some(layout));
            CANCEL_ON_WATCH.set(Some(token.clone()));
            let denial = if scalar {
                let Err(UnivariateResultantError::WorkDenied(denial)) = power() else {
                    panic!("cancelled power returned evidence")
                };
                denial
            } else {
                let Err(UnivariateSubresultantChainError::WorkDenied(denial)) = chain() else {
                    panic!("cancelled chain returned evidence")
                };
                denial
            };
            assert!(WATCH.take().is_none());
            assert!(CANCEL_ON_WATCH.take().is_none());
            assert_eq!(denial.kind(), WorkKind::Cancellation);
        });
        assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    }
    assert_eq!(power().unwrap().resultant, Real::from(16));
    assert_eq!(chain().unwrap().last_nonzero, factor);
}

/// Cancel during scalar elimination after the initial batch poll.
/// Neither the last pair nor an earlier successful prefix may escape
/// the schedule. Observe the error before the outer budget finishes.
#[test]
fn resultant_schedule_stops_before_publication() {
    use hypersolve::{
        UnivariateResultantPairInput,
        UnivariateResultantScheduleError::WorkDenied,
        schedule_univariate_resultant_pairs,
        work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget},
    };
    let inputs = [
        UnivariateResultantPairInput {
            pair_index: 0,
            left_coefficients: ints(&[2]),
            right_coefficients: ints(&[1]),
        },
        UnivariateResultantPairInput {
            pair_index: 1,
            left_coefficients: ints(&[1, 0, 0, 0, 1]),
            right_coefficients: ints(&[2]),
        },
    ];
    let run = || schedule_univariate_resultant_pairs(&inputs, -64);
    let token = CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        // The constant pair has no five-entry row. The second pair uses
        // the constant-resultant power rule without a matrix poll.
        WATCH.set(Some(Layout::array::<Real>(5).unwrap()));
        CANCEL_ON_WATCH.set(Some(token.clone()));
        let result = run();
        assert!(WATCH.take().is_none());
        assert!(CANCEL_ON_WATCH.take().is_none());
        let Err(WorkDenied(receipt)) = result else {
            panic!("cancelled batch returned evidence")
        };
        assert_eq!(receipt.kind(), WorkKind::Cancellation);
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    let batch = run().unwrap();
    assert_eq!(batch.certified_coprime_pairs(), 2);
    let hypersolve::UnivariateResultantPairOutcome::CertifiedCoprime(resultant) =
        &batch.pairs[1].outcome
    else {
        panic!("missing scalar power")
    };
    assert_eq!(resultant.resultant, Real::from(16));
}

/// Independent of x, 1+t²+u has norm (1+t²+u)³ over x³=2. Shape
/// padding separates the source powers from the seven-node Newton line.
/// Six leading unit axes make the rank buffers distinguishable from
/// scalar storage. The retained axes must stay in their original order.
#[test]
fn sampled_tensor_workspace() {
    use hypersolve::{
        DenseTensorPolynomial as Tensor, TensorConstraintResultantStatus as Status,
        resultant_tensor_polynomial_univariate_constraint as eliminate,
    };
    let constraint = ints(&[-2, 0, 0, 1]);
    let input = |n| {
        let mut row = vec![Real::zero(); n * 2];
        row[0] = Real::one();
        row[1] = Real::one();
        row[4] = Real::one();
        Tensor::try_new(vec![1, 1, 1, 1, 1, 1, n, 2], row).unwrap()
    };
    let padded = input(9);
    let compact = input(3);
    let expected = Tensor::try_new(
        vec![1, 1, 1, 1, 1, 7, 4],
        ints(&[
            1, 3, 3, 1, 0, 0, 0, 0, 3, 6, 3, 0, 0, 0, 0, 0, 3, 3, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0,
        ]),
    )
    .unwrap();
    for source in [&padded, &compact] {
        let run = || eliminate(source, &constraint, 0, -64);
        #[cfg(feature = "dispatch-trace")]
        check_quotient_dispatch(run, 0, 718, 559);
        for stage in 0..10 {
            let failure = match stage {
                0 => refuse_row::<usize, _>(8, run),
                1 => refuse_row::<usize, _>(7, run),
                2 => refuse_matching_row::<usize, _>(7, 1, run),
                3 => refuse_row::<Vec<Real>, _>(7, run),
                4 => refuse_row::<Real, _>(28, run),
                5 => refuse_matching_row::<Real, _>(28, 1, run),
                6..=8 => refuse_matching_row::<Real, _>(7, stage - 6, run),
                _ if source.dimensions()[6] == 9 => refuse_row::<Real, _>(9, run),
                _ => refuse_matching_row::<usize, _>(8, 1, run),
            };
            assert_eq!(failure.status, Status::AllocationFailed, "stage {stage}");
            assert!(failure.resultant.is_none());
            assert!(failure.resultant_error.is_none());
            let retry = run();
            assert_eq!(retry.status, Status::Constructed);
            assert_eq!(retry.degree_bounds, [0, 0, 0, 0, 0, 6, 3]);
            assert_eq!(retry.resultant.as_ref(), Some(&expected));
        }
    }
    let zero = Tensor::try_new(vec![1; 8], ints(&[0])).unwrap();
    let run = || eliminate(&zero, &constraint, 0, -64);
    let denied = refuse_matching_row::<usize, _>(7, 1, run);
    assert_eq!(denied.status, Status::AllocationFailed);
    assert!(denied.resultant.is_none());
    let retry = run();
    assert_eq!(retry.degree_bounds, [0; 7]);
    let tensor = retry.resultant.unwrap();
    assert_eq!(tensor.dimensions(), &[1; 7]);
    assert_eq!(tensor.coefficients(), &[Real::zero()]);
}

/// Cancel after the grid is reserved and during interpolation. A
/// constant fiber needs no Bareiss pivot, so the tensor layer must
/// observe cancellation even when no inner matrix can poll for it.
#[test]
fn sampled_tensor_cancellation() {
    use hypersolve::{
        DenseTensorPolynomial as Tensor, TensorConstraintResultantStatus as Status,
        resultant_tensor_polynomial_univariate_constraint as eliminate,
        work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget},
    };
    let source = Tensor::try_new(vec![1, 1, 1, 1, 1, 1, 3, 2], ints(&[1, 1, 0, 0, 1, 0])).unwrap();
    let constraint = ints(&[-2, 0, 0, 1]);
    let run = || eliminate(&source, &constraint, 0, -64);
    for layout in [
        Layout::array::<Real>(28).unwrap(),
        Layout::array::<Real>(7).unwrap(),
    ] {
        let token = CancellationToken::new();
        let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            WATCH.set(Some(layout));
            CANCEL_ON_WATCH.set(Some(token.clone()));
            let report = run();
            assert!(WATCH.take().is_none());
            assert!(CANCEL_ON_WATCH.take().is_none());
            assert_eq!(report.status, Status::BudgetExhausted);
            assert!(report.resultant.is_none());
        });
        assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
        let retry = run();
        assert_eq!(retry.status, Status::Constructed);
        let norm = retry.resultant.unwrap();
        let at_minus_one = eliminate(&norm, &ints(&[1, 1]), 6, -64).resultant.unwrap();
        assert_eq!(at_minus_one.coefficients(), ints(&[0, 0, 0, 0, 0, 0, 1]));
    }
}

/// With x on the middle axis, Res(x³−2, t+u−x) = (t+u)³−2.
/// Reject the first nested constraint copy and preserve its original
/// error. A retry must restore the signed coefficients in t,u order.
#[test]
fn sampled_tensor_nested_resultant() {
    use hypersolve::{
        DenseTensorPolynomial, TensorConstraintResultantStatus as Status, UnivariateResultantError,
        resultant_tensor_polynomial_univariate_constraint as eliminate,
    };
    let tensor =
        DenseTensorPolynomial::try_new(vec![2, 2, 2], ints(&[0, 1, -1, 0, 1, 0, 0, 0])).unwrap();
    let constraint = ints(&[-2, 0, 0, 1]);
    let run = || eliminate(&tensor, &constraint, 1, -64);
    let failure = refuse_matching_row::<Real, _>(4, 1, run);
    assert_eq!(failure.status, Status::AllocationFailed);
    assert_eq!(
        failure.resultant_error,
        Some(UnivariateResultantError::StorageUnavailable)
    );
    assert!(failure.resultant.is_none());
    let retry = run();
    assert_eq!(retry.status, Status::Constructed);
    let norm = retry.resultant.unwrap();
    assert_eq!(norm.dimensions(), &[4, 4]);
    assert_eq!(
        norm.coefficients(),
        ints(&[-2, 0, 0, 1, 0, 0, 3, 0, 0, 3, 0, 0, 1, 0, 0, 0])
    );
    #[cfg(feature = "dispatch-trace")]
    check_quotient_dispatch(run, 0, 272, 104);
}

/// The first norm for y = ∛2 + √2 samples a 4×4 grid. Reject the
/// samples and the canonical output separately. On retry eliminate both
/// sources and check (y³+6y−2)²−2(3y²+2)² at the positive selection.
#[test]
fn sampled_tensor_image_retry() {
    use hypersolve::{
        AlgebraicTensorImageStatus, DenseTensorPolynomial, IsolatedRootInterval,
        TensorConstraintResultantStatus, represent_algebraic_tensor_image,
    };
    let sources = [support::cbrt2(), sqrt2()];
    let relation =
        DenseTensorPolynomial::try_new(vec![2, 2, 2], ints(&[0, 1, -1, 0, -1, 0, 0, 0])).unwrap();
    let interval = IsolatedRootInterval {
        lower: Real::from(2),
        upper: Real::from(3),
        exact_root: None,
        distinct_root_count: 1,
    };
    let run = || represent_algebraic_tensor_image(&relation, &sources, &interval);
    for skip in 0..2 {
        let failure = refuse_matching_row::<Real, _>(16, skip, run);
        assert_eq!(
            failure.status,
            AlgebraicTensorImageStatus::StorageUnavailable
        );
        assert_eq!(failure.elimination_count, 0);
        assert!(failure.representation.is_none());
        let step = failure.failed_elimination.unwrap();
        assert_eq!(
            step.status,
            TensorConstraintResultantStatus::AllocationFailed
        );
        assert_eq!(step.degree_bounds, [3, 3]);
        assert!(step.resultant.is_none());
        let retry = run();
        assert_eq!(retry.status, AlgebraicTensorImageStatus::Transformed);
        assert_eq!(retry.elimination_count, 2);
        let root = retry.representation.unwrap();
        assert_eq!(
            root.polynomial_coefficients,
            ints(&[-4, -24, 12, -4, -6, 0, 1])
        );
        assert!(root.has_valid_local_evidence());
        assert!(
            real_order(&interval.lower, &root.interval.lower).is_le()
                && real_order(&root.interval.upper, &interval.upper).is_le()
        );
        assert!(
            real_order(
                &Real::eval_poly(&root.polynomial_coefficients, &root.interval.lower),
                &Real::zero()
            )
            .is_lt()
        );
        assert!(
            real_order(
                &Real::eval_poly(&root.polynomial_coefficients, &root.interval.upper),
                &Real::zero()
            )
            .is_gt()
        );
    }
}

/// Refuse the final linear equation for y = x at x = 2. Keep the
/// completed substitution count and let the caller retry the same input.
#[test]
fn tensor_linear_export_refusal() {
    use hypersolve::{
        AlgebraicRootRepresentation, AlgebraicTensorImageStatus as Status, DenseTensorPolynomial,
        represent_algebraic_tensor_image as image,
    };
    let relation = DenseTensorPolynomial::try_new(vec![2, 2], ints(&[0, 1, -1, 0])).unwrap();
    let sources = [AlgebraicRootRepresentation::from_exact_value(&Real::from(2)).unwrap()];
    let run = || image(&relation, &sources, &sources[0].interval);
    let failed = refuse_final_row::<Real, _>(2, run);
    assert_eq!(failed.status, Status::StorageUnavailable);
    assert_eq!(failed.elimination_count, 1);
    assert!(failed.failed_elimination.is_none() && failed.representation.is_none());
    let retry = run();
    assert_eq!(retry.status, Status::Transformed);
    assert_eq!(retry.elimination_count, 1);
    let root = retry.representation.unwrap();
    assert_eq!(root.polynomial_coefficients, ints(&[-2, 1]));
    assert!(root.has_valid_local_evidence());
    assert_eq!(root.exact_point_witness(), Some(&Real::from(2)));
}

/// Cancel on the copy of y − x and on its substituted row. This path
/// needs no determinant whose own budget check could stop the export.
#[test]
fn tensor_point_cancellation() {
    use hypersolve::{
        AlgebraicRootRepresentation, AlgebraicTensorImageStatus as Status, DenseTensorPolynomial,
        represent_algebraic_tensor_image as image,
        work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget},
    };
    let relation = DenseTensorPolynomial::try_new(vec![2, 2], ints(&[0, 1, -1, 0])).unwrap();
    let sources = [AlgebraicRootRepresentation::from_exact_value(&Real::from(2)).unwrap()];
    let run = || image(&relation, &sources, &sources[0].interval);
    for (length, completed) in [(4, 0), (2, 1)] {
        let token = CancellationToken::new();
        let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            WATCH.set(Some(Layout::array::<Real>(length).unwrap()));
            CANCEL_ON_WATCH.set(Some(token.clone()));
            let result = run();
            assert!(WATCH.take().is_none());
            assert!(CANCEL_ON_WATCH.take().is_none());
            assert_eq!(result.status, Status::BudgetExhausted);
            assert_eq!(result.elimination_count, completed);
            assert!(result.representation.is_none());
        });
        assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
        let retry = run();
        assert_eq!(retry.status, Status::Transformed);
        assert_eq!(
            retry.representation.unwrap().polynomial_coefficients,
            ints(&[-2, 1])
        );
    }
}

/// Refuse the variable, padded relation y − x² and enclosure row independently.
/// Both dense evaluation routes can retry and recover y = 2 from x = √2.
#[test]
fn dense_value_relation_storage() {
    use hypersolve::{
        DenseTensorPolynomial, represented_dense_value_refined,
        represented_dense_value_with_coefficient_precision,
    };
    let x2 = DenseTensorPolynomial::try_new(vec![3, 1], ints(&[0, 0, 1])).unwrap();
    let sources = [sqrt2()];
    for refine in [false, true] {
        let run = || {
            if refine {
                represented_dense_value_refined(&x2, &sources)
            } else {
                represented_dense_value_with_coefficient_precision(&x2, &sources, -64)
            }
        };
        for (length, skip) in [(2, 0), (6, 0), (2, 1)] {
            assert_eq!(
                refuse_matching_row::<Real, _>(length, skip, run),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            let Classification::Decided(value) = run() else {
                panic!("expected the selected square")
            };
            assert!(value.has_valid_local_evidence());
            assert_eq!(value.exact_point_witness(), Some(&Real::from(2)));
        }
    }
}

/// A missing interval row must stop tuple refinement before a different
/// proof can certify the sign of x at the selected positive root of x² = 2.
#[test]
fn dense_tuple_enclosure_refusal() {
    use hypersolve::{RealInterval, dense_tuple_sign_by_refinement};
    let sources = [sqrt2()];
    let polynomial = on_axis(1, 0, ints(&[0, 1]));
    let lifted = on_axis(2, 0, ints(&[0, 1]));
    let query =
        || dense_tuple_sign_by_refinement(&polynomial, &lifted, &sources, &Context::strict());
    assert_eq!(
        refuse_row::<RealInterval, _>(1, query),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(query(), Classification::Decided(RealSign::Positive));
}

/// Request cancellation when the source interval row is acquired.
/// Inspect the inner return before the outer work scope can mask it.
#[test]
fn dense_interval_cancellation() {
    use hypersolve::{
        RealInterval, dense_polynomial_interval,
        work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget},
    };
    let tensor = on_axis(1, 0, ints(&[0, 1]));
    let sources = [sqrt2()];
    let run = || dense_polynomial_interval(&tensor, &sources, Default::default());
    let token = CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        WATCH.set(Some(Layout::array::<RealInterval>(1).unwrap()));
        CANCEL_ON_WATCH.set(Some(token.clone()));
        let result = run();
        assert!(WATCH.take().is_none());
        assert!(CANCEL_ON_WATCH.take().is_none());
        assert_eq!(result, Err(UncertaintyReason::BudgetExhausted));
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    let retry = run().unwrap();
    assert_eq!(retry.lower, Real::one());
    assert_eq!(retry.upper, Real::from(2));
}

/// Five axis intervals have their own layout. Neither a quotient nor
/// a radical domain check may silently recompute a refused enclosure.
#[test]
fn dense_ratio_and_radical_enclosure_refusal() {
    use hypersolve::{RealInterval, dense_positive_square_root_sum_sign, represented_tensor_ratio};
    let sources = vec![sqrt2(); 5];
    let numerator = on_axis(6, 0, ints(&[2]));
    let denominator = on_axis(6, 0, ints(&[1]));
    let quotient = || represented_tensor_ratio(&numerator, &denominator, &sources);
    for skip in 0..2 {
        assert_eq!(
            refuse_matching_row::<RealInterval, _>(5, skip, quotient),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
    }
    let Classification::Decided(two) = quotient() else {
        panic!("2/1 must select two")
    };
    assert_eq!(two.exact_point_witness(), Some(&Real::from(2)));
    let one = on_axis(5, 0, ints(&[1]));
    let sign = || {
        dense_positive_square_root_sum_sign(&one, &one, &one, &sources, &Context::strict()).unwrap()
    };
    assert_eq!(
        refuse_row::<RealInterval, _>(5, sign),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(sign(), Classification::Decided(RealSign::Positive));
}

/// At x⁷ = 2 each padded input v + x⁷ − 2 reduces to v. The single
/// radical is 1 − √4. The two radical terms give (1 + √4)(1 − √1),
/// so the projected-zero premise holds independently of the sign test.
/// Refuse each input, remainder and product row in turn. Inspect budget
/// failures inside the work scope before its receipt can mask a lost reason.
#[test]
fn radical_sheet_storage() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
        with_coefficient_bit_limit,
    };
    use hypersolve::{
        dense_positive_square_root_sum_sign, dense_two_positive_square_root_sum_sign,
        dense_two_positive_square_root_sum_sign_at_projected_zero,
        radical_expression::TwoSquareRootExpression,
    };
    let sources = [support::root(
        &[-2, 0, 0, 0, 0, 0, 0, 1],
        Real::one(),
        Real::from(2),
    )];
    let row = |value: i64| {
        let mut coefficients = [0; 17];
        coefficients[0] = value - 2;
        coefficients[7] = 1;
        on_axis(1, 0, ints(&coefficients))
    };
    let expression = TwoSquareRootExpression {
        rational: row(1),
        first: row(1),
        second: row(-1),
        product: row(-1),
    };
    let (a, b) = (row(4), row(1));
    for mode in [support::Mode::Strict, support::Mode::Approximate] {
        let policy = Context::new(mode, support::Authority::Defer, false);
        let one = || {
            dense_positive_square_root_sum_sign(
                &expression.rational,
                &expression.second,
                &a,
                &sources,
                &policy,
            )
            .unwrap()
        };
        let both = || {
            dense_two_positive_square_root_sum_sign(&expression, &a, &b, &sources, &policy).unwrap()
        };
        let projected = || {
            dense_two_positive_square_root_sum_sign_at_projected_zero(
                &expression,
                &a,
                &b,
                &sources,
                &policy,
            )
            .unwrap()
        };
        for (index, run) in [
            &one as &dyn Fn() -> Classification<RealSign>,
            &both,
            &projected,
        ]
        .into_iter()
        .enumerate()
        {
            let expected = Classification::Decided(if index == 0 {
                RealSign::Negative
            } else {
                RealSign::Zero
            });
            // Inputs have width 17, reduced components width 7 and their
            // untrimmed squares width 13. The projected norm defers some
            // reductions, so its row schedule differs from the full sign.
            let requests = [[6, 13, 6], [12, 31, 20], [12, 26, 25]][index];
            for (width, count) in [17, 7, 13].into_iter().zip(requests) {
                for skip in 0..count {
                    assert_eq!(
                        refuse_matching_row::<Real, _>(width, skip, run),
                        Classification::Uncertain(UncertaintyReason::StorageUnavailable),
                        "query {index}, width {width}, request {skip}"
                    );
                }
                let token = CancellationToken::new();
                let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                    WATCH.set(Some(Layout::array::<Real>(width).unwrap()));
                    CANCEL_ON_WATCH.set(Some(token.clone()));
                    let result = run();
                    assert!(WATCH.take().is_none());
                    assert!(CANCEL_ON_WATCH.take().is_none());
                    assert_eq!(
                        result,
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                });
                assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
            }
            for bits in 1..=3 {
                let stopped = with_coefficient_bit_limit(bits, || {
                    assert_eq!(
                        run(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                });
                assert_eq!(
                    stopped.result.unwrap_err().kind(),
                    WorkKind::CoefficientGrowth
                );
            }
            assert_eq!(with_coefficient_bit_limit(4, run).result.unwrap(), expected);
            #[cfg(feature = "dispatch-trace")]
            {
                use hyperreal::dispatch_trace as trace;
                trace::reset();
                assert_eq!(trace::with_recording(run), expected);
                let snapshot = trace::take_trace();
                let (products, zeros, comparisons) =
                    [(51, 115, 6), (82, 223, 16), (82, 279, 16)][index];
                assert_eq!(
                    snapshot.path_count("real", "mul", "exact-rational"),
                    products
                );
                assert_eq!(snapshot.path_count("real", "constructor", "zero"), zeros);
                assert_eq!(
                    snapshot.path_count("hyperlimit", "compare_reals", "exact-rational"),
                    comparisons
                );
                assert_eq!(snapshot.correlation_summary().approximation_events, 0);
            }
            assert_eq!(run(), expected);
            assert_eq!(policy.policy.observed.get(), 0);
        }
    }
}

/// Check elimination rows, final publication and formal perturbation storage.
#[path = "tensor_sign_storage/resultants.rs"]
mod resultants;

/// Check selected-field residue storage, sign caching and quotient export.
#[path = "tensor_sign_storage/field_residues.rs"]
mod field_residues;

/// Compose 1 + s² + t² with (x³,y³). Both sixth powers must
/// survive a retry after refusal of the last table or coefficient row.
#[test]
fn composition_storage() {
    use hypersolve::{BivariatePolynomial, bivariate_arithmetic::bivariate_compose};
    let f = BivariatePolynomial::new(vec![ints(&[1, 0, 1]), vec![], ints(&[1])]);
    let x = BivariatePolynomial::new(vec![vec![], vec![], vec![], ints(&[1])]);
    let y = BivariatePolynomial::new(vec![ints(&[0, 0, 0, 1])]);
    let image = || bivariate_compose(&f, &x, &y);
    assert!(refuse_final_row::<Vec<Real>, _>(7, image).is_err());
    assert!(refuse_final_row::<Real, _>(7, image).is_err());
    let mut expected = vec![vec![Real::zero(); 7]; 7];
    for (i, j) in [(0, 0), (0, 6), (6, 0)] {
        expected[i][j] = Real::one();
    }
    assert_eq!(image().unwrap().coefficients, expected);
    let empty = BivariatePolynomial::new(vec![]);
    assert_eq!(bivariate_compose(&empty, &x, &y).unwrap(), empty);
}

/// Check cancellation and refused workspace across fixed-rank tensor projections.
#[path = "tensor_sign_storage/elimination_grids.rs"]
mod elimination_grids;

/// Check projection grids, signed recovery maps and zero residual storage.
#[path = "tensor_sign_storage/projection.rs"]
mod projection;

/// Stop at each allocation during axis extraction, root exclusion and GCD recovery.
#[path = "tensor_sign_storage/axis_factors.rs"]
mod axis_factors;

/// Check validation, compilation and differentiation under graph storage pressure.
#[cfg(feature = "expression-program")]
#[path = "tensor_sign_storage/expressions.rs"]
mod expressions;

/// The roots −3, −1, 2 give initial bounds [−8,8]. Splits at 0, −4
/// and −2 leave two simultaneous right siblings. The final allocation
/// is the first spill from the inline slot. Every child is then terminal.
#[test]
fn sturm_pending_cell_storage() {
    use hypersolve::{
        Expr, Problem, RootIsolationStatus, isolate_univariate_polynomial_expr,
        work_budget::{WorkBudget, with_budget},
    };
    let mut problem = Problem::default();
    let x = Expr::anonymous_symbol(problem.add_variable("x", Real::zero()).into());
    let p = (x.clone() + Expr::int(3)) * (x.clone() + Expr::int(1)) * (x - Expr::int(2));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || isolate_univariate_polynomial_expr(5, &p, &problem, policy);
        OBSERVED_NODE.set(Some(Layout::new::<()>()));
        let expected = run();
        let layout = OBSERVED_NODE.take().unwrap();
        assert_eq!(expected.status, RootIsolationStatus::Isolated);
        assert_eq!(expected.intervals.len(), 3);
        #[cfg(feature = "dispatch-trace")]
        {
            use hyperreal::dispatch_trace as trace;
            trace::reset();
            assert_eq!(trace::with_recording(run), expected);
            let snapshot = trace::take_trace();
            assert_eq!(
                snapshot.path_count("hyperlimit", "compare_reals", "exact-rational"),
                42
            );
            assert_eq!(snapshot.correlation_summary().approximation_events, 0);
        }
        let attempt = with_budget(WorkBudget::UNLIMITED, || {
            refuse_layout_from_end(layout, 0, run)
        });
        assert_eq!(attempt.usage.refinements, 6);
        let refused = attempt.result.unwrap();
        assert_eq!(refused.status, RootIsolationStatus::StorageUnavailable);
        assert!(refused.intervals.is_empty());
        assert_eq!(run(), expected);
    }
}

/// Descartes needs two full rows to form x¹⁰ − 1. Reflecting its odd
/// coefficients for the negative half-line can consume the final row.
#[test]
fn descartes_reuses_the_extracted_coefficients() {
    use hypersolve::count_descartes_univariate_polynomial_expr;
    let problem = tenth_power_problem();
    let layout = Layout::array::<Real>(11).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || {
            count_descartes_univariate_polynomial_expr(
                0,
                &problem.constraints[0].residual,
                &problem,
                policy,
            )
        };
        ROW.set(Some((layout, usize::MAX)));
        let report = run();
        let (_, remaining) = ROW.take().unwrap();
        assert_eq!(usize::MAX - remaining, 2);
        assert_eq!(report.positive_variations, Some(1));
        assert_eq!(report.negative_variations, Some(1));
        assert_eq!(report.zero_root_multiplicity, Some(0));
        #[cfg(feature = "dispatch-trace")]
        {
            use hyperreal::dispatch_trace as trace;
            trace::reset();
            assert_eq!(trace::with_recording(run), report);
            let snapshot = trace::take_trace();
            assert_eq!(
                snapshot.path_count("hyperlimit", "compare_reals", "exact-rational"),
                24
            );
            assert_eq!(snapshot.correlation_summary().approximation_events, 0);
        }
    }
}

/// Force the first stack spill in each borrowed query. Negation
/// suspends work before any coefficient allocation and the denominator
/// check descends before the numerator. A retry must see the same input.
#[test]
fn borrowed_expression_storage() {
    use hypersolve::{
        Expr, ExprEvalError, Problem, RootIsolationStatus, SymbolId,
        isolate_univariate_polynomial_expr,
    };
    let mut problem = Problem::default();
    let id = problem.add_variable("x", Real::one()).into();
    let x = Expr::anonymous_symbol(id);
    let nested = |value| (0..64).fold(value, |e: Expr, _| -e);
    let deep = nested(x.clone());
    let bindings = [(id, Real::one())].into();
    let replay = || deep.eval_real(&bindings);
    REFUSAL.set(Some((0, 0)));
    let refused = replay();
    assert_eq!(REFUSAL.take(), None);
    assert_eq!(refused, Err(ExprEvalError::StorageUnavailable));
    assert_eq!(replay(), Ok(Real::one()));

    // Five analysis tables precede the first spill of the structural walk.
    problem.add_constraint(hypersolve::Constraint::equality(
        "negative pairs",
        deep.clone(),
    ));
    let analyze = || hypersolve::ProblemAnalysis::try_from(&problem);
    REFUSAL.set(Some((0, 5)));
    let denied = analyze();
    assert_eq!(REFUSAL.take(), None);
    assert!(denied.is_err());
    let retry = analyze().unwrap();
    assert_eq!(retry.facts().structural_jacobian_nonzeros, 1);
    assert!(retry.affine_residuals()[0].is_some());

    let missing = Expr::symbol(SymbolId(1), "missing symbol");
    let lookup = || missing.eval_real(&bindings);
    assert_eq!(
        refuse_row::<u8, _>("missing symbol".len(), lookup),
        Err(ExprEvalError::StorageUnavailable)
    );
    assert!(
        matches!(lookup(), Err(ExprEvalError::UnboundSymbol(s)) if s.name.as_deref()==Some("missing symbol"))
    );

    let sum = (0..32).fold(Expr::int(2), |e, _| e + Expr::int(0));
    for e in [deep, x.clone() / nested(Expr::int(2)), x / sum] {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let run = || isolate_univariate_polynomial_expr(0, &e, &problem, policy);
            REFUSAL.set(Some((0, 0)));
            let denied = run();
            assert_eq!(REFUSAL.take(), None);
            assert_eq!(denied.status, RootIsolationStatus::StorageUnavailable);
            assert!(denied.intervals.is_empty());
            let retry = run();
            assert_eq!(retry.status, RootIsolationStatus::Isolated);
            assert_eq!(retry.intervals.len(), 1);
            assert_eq!(retry.symbol, Some(id));
        }
    }
}

/// A failed copy of a missing label is a storage error through replay,
/// ball replacement, batch diagnostics and active-set updates. Retry
/// first restores the label, then supplies the binding.
#[test]
fn replay_refusal_cause() {
    use hypersolve::{
        ActiveSetLoopStatus, ActiveSetRowStatus, ActiveSetUpdateAction, BatchCandidateStatus,
        CandidateResidualBall, CertifiedCandidateStatus, Constraint, EvalError, EvaluationContext,
        Expr, ExprEvalError, FailedConstraintStatus, Problem, SymbolId, certify_candidate,
        certify_candidate_batch, certify_candidate_with_residual_balls,
        diagnose_failed_constraints_from_certification, propose_active_set_update,
        run_active_set_update_loop,
    };
    let mut p = Problem::default();
    let label = "binding whose diagnostic name needs space";
    let id = SymbolId(412);
    p.add_constraint(Constraint::equality("row", Expr::symbol(id, label)));
    let analysis = p.analyze();
    let mut context = EvaluationContext::default();
    let error = EvalError::Expr(ExprEvalError::StorageUnavailable);
    let failure = CertifiedCandidateStatus::ReplayFailure {
        error: error.clone(),
    };
    let replay = refuse_row::<u8, _>(label.len(), || certify_candidate(&analysis, &context));
    assert_eq!(replay.rows[0].status, failure);
    assert!(replay.rows[0].signed_residual.is_none());
    assert_eq!(replay.replay_failure_rows, 1);
    assert!(!replay.has_certified_violation());
    assert!(!replay.has_only_uncertainty());
    assert!(!replay.all_satisfied());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let balls = [CandidateResidualBall {
            active_row: 0,
            radius: Real::zero(),
        }];
        let with_ball = refuse_row::<u8, _>(label.len(), || {
            certify_candidate_with_residual_balls(&analysis, &context, &balls, policy)
        })
        .unwrap();
        assert_eq!(with_ball, replay);
    }
    let diagnostic =
        diagnose_failed_constraints_from_certification(&analysis, replay.clone(), -512);
    assert_eq!(diagnostic.replay_failure_rows, 1);
    assert!(diagnostic.has_blocking_rows());
    assert_eq!(
        diagnostic.rows[0].status,
        FailedConstraintStatus::ReplayFailure
    );
    assert_eq!(
        diagnostic.rows[0].certification.as_ref().unwrap().status,
        failure
    );
    let batch = refuse_row::<u8, _>(label.len(), || {
        certify_candidate_batch(&analysis, std::slice::from_ref(&context))
    });
    assert_eq!(batch.replay_failure_candidates, 1);
    assert!(!batch.has_certified_candidate());
    assert_eq!(batch.candidates[0].replay_failure_constraints, [0]);
    assert_eq!(
        batch.candidates[0].status,
        BatchCandidateStatus::ReplayFailure
    );
    assert_eq!(batch.candidates[0].certification, replay);
    let update = refuse_row::<u8, _>(label.len(), || {
        propose_active_set_update(&analysis, &context, Default::default())
    });
    assert_eq!(
        update.audit.rows[0].status,
        ActiveSetRowStatus::ReplayFailure { error }
    );
    assert_eq!(update.rows[0].action, ActiveSetUpdateAction::ReplayFailure);
    assert_eq!(update.rows[0].audit_status, update.audit.rows[0].status);
    assert!(!update.has_complete_mask());
    let stopped = refuse_row::<u8, _>(label.len(), || {
        run_active_set_update_loop(&analysis, &context, &[true], Default::default())
    });
    assert_eq!(stopped.status, ActiveSetLoopStatus::ReplayFailure);
    assert!(stopped.final_mask.is_none());
    assert_eq!(stopped.iterations[0].update, update);

    let unbound = certify_candidate(&analysis, &context);
    assert!(
        matches!(&unbound.rows[0].status,CertifiedCandidateStatus::ReplayFailure {error: EvalError::Expr(ExprEvalError::UnboundSymbol(s))} if s.id==id && s.name.as_deref()==Some(label))
    );
    context.bind(id, Real::zero());
    assert!(certify_candidate(&analysis, &context).all_satisfied());
    assert!(propose_active_set_update(&analysis, &context, Default::default()).has_complete_mask());
}

/// Refuse exactly the copy of the missing variable's table label.
/// A fresh attempt must preserve that label and its binding key.
#[test]
fn affine_diagnostic_refusal() {
    use hypersolve::{AffineResidual, Expr, ExprEvalError, Problem};
    let mut problem = Problem::default();
    let name = "table binding with a distinct label length";
    let id = problem.add_variable(name, Real::one()).into();
    let form = AffineResidual::from_expr(&Expr::anonymous_symbol(id), &problem).unwrap();
    let missing = || form.eval_real(&problem.variables, &Default::default());
    assert_eq!(
        refuse_row::<u8, _>(name.len(), missing),
        Err(ExprEvalError::StorageUnavailable)
    );
    assert!(
        matches!(missing(),Err(ExprEvalError::UnboundSymbol(s)) if s.id==id && s.name.as_deref()==Some(name))
    );
}

/// Failed dense input reservation must preserve the source for retry.
/// Five columns exercise the general accumulation after preflight.
#[test]
fn affine_column_refusal() {
    use hypersolve::{AffineResidual, Expr, ExprEvalError, Problem, context_from_problem};
    let mut problem = Problem::default();
    let mut sum = Expr::zero();
    for _ in 0..5 {
        let id = problem.add_variable("x", Real::one()).into();
        sum = sum + Expr::anonymous_symbol(id);
    }
    let form = AffineResidual::from_expr(&sum, &problem).unwrap();
    let context = context_from_problem(&problem);
    let eval = || form.eval_real(&problem.variables, context.bindings());
    assert_eq!(
        refuse_row::<&Real, _>(5, eval),
        Err(ExprEvalError::StorageUnavailable)
    );
    assert_eq!(eval(), Ok(Real::from(5)));
}

/// Losing a dense input table does not disprove an affine or quadratic
/// shape. Both box proofs must retain the failing source index.
#[test]
fn krawczyk_binding_table_refusal() {
    use hypersolve::{
        AffineKrawczykStatus, Constraint, Expr, MultivariateQuadraticKrawczykStatus, Problem,
        VariableBall, certify_affine_krawczyk_box, certify_multivariate_quadratic_krawczyk_box,
        context_from_problem,
    };
    let mut problem = Problem::default();
    let id = problem.add_variable("x", Real::zero()).into();
    let mut inactive = Constraint::equality("inactive", Expr::int(9));
    inactive.active = false;
    problem.add_constraint(inactive);
    problem.add_constraint(Constraint::equality("origin", Expr::anonymous_symbol(id)));
    let context = context_from_problem(&problem);
    let analysis = problem.analyze();
    let bounds = [VariableBall {
        symbol: id,
        radius: Real::one(),
    }];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let affine = || certify_affine_krawczyk_box(&analysis, &context, &bounds, policy);
        let quadratic =
            || certify_multivariate_quadratic_krawczyk_box(&analysis, &context, &bounds, policy);
        let a = refuse_row::<&Real, _>(1, affine);
        let q = refuse_row::<&Real, _>(1, quadratic);
        let error = hypersolve::IntervalBoxError::StorageUnavailable {
            constraint_index: 1,
        };
        assert_eq!(a.status(), AffineKrawczykStatus::BoxError(error));
        assert_eq!(
            q.status(),
            MultivariateQuadraticKrawczykStatus::BoxError(error)
        );
        assert!(!a.certified_unique_root());
        assert!(!q.certified_unique_root());
        assert!(affine().certified_unique_root());
        assert!(quadratic().certified_unique_root());
    }
}

/// Refuse the ancestor stack, check table, path and source label in turn.
/// A failure on the second checked constraint must discard the first proof.
#[test]
fn domain_report_storage() {
    use hypersolve::{Constraint, EvaluationContext, Expr, Problem, certify_candidate_domains};
    use std::error::Error;
    let context = EvaluationContext::default();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut problem = Problem::default();
        let mut skipped = Constraint::equality("inactive", Expr::int(-1).sqrt());
        skipped.active = false;
        problem.add_constraint(skipped);
        let deep = (0..32).fold(Expr::int(4).sqrt(), |v, _| -v);
        problem.add_constraint(Constraint::equality("deep", deep));
        let run = || certify_candidate_domains(&problem, &context, policy);
        REFUSAL.set(Some((0, 0)));
        let failure = run().unwrap_err();
        assert_eq!(REFUSAL.take(), None);
        assert_eq!(failure.constraint_index, 1);
        assert!(
            failure
                .source()
                .unwrap()
                .is::<std::collections::TryReserveError>()
        );
        assert!(run().unwrap().all_checks_certified_valid());

        problem.constraints[1] = Constraint::equality("prior row", Expr::int(4).sqrt());
        let label = "domain report name using distinct length";
        problem.add_constraint(Constraint::equality(label, Expr::int(4).sqrt()));
        let run = || certify_candidate_domains(&problem, &context, policy);
        REFUSAL.set(Some((0, 0)));
        let table = run().unwrap_err();
        assert_eq!(REFUSAL.take(), None);
        assert_eq!(table.constraint_index, 1);
        let path = refuse_matching_row::<u8, _>("$.arg".len(), 1, run).unwrap_err();
        assert_eq!(path.constraint_index, 2);
        let name = refuse_row::<u8, _>(label.len(), run).unwrap_err();
        assert_eq!(name.constraint_index, 2);
        let retry = run().unwrap();
        assert_eq!(retry.active_constraint_count, 2);
        assert_eq!(retry.checks.len(), 2);
        assert!(retry.all_checks_certified_valid());
        assert_eq!(retry.checks[1].constraint_name, label);
        assert_eq!(retry.checks[1].expression_path, "$.arg");
    }
}

/// A missing occurrence's label belongs to the operand error. Refusal leaves
/// the containing report usable and retry recovers the complete occurrence.
#[test]
fn domain_operand_storage() {
    use hypersolve::{
        Constraint, DomainCheckStatus, EvaluationContext, Expr, ExprEvalError, Problem, SymbolId,
        SymbolRef, certify_candidate_domains,
    };
    let id = SymbolId(42);
    let label = "missing domain symbol with distinct length";
    let mut problem = Problem::default();
    problem.add_constraint(Constraint::equality("root", Expr::symbol(id, label).sqrt()));
    problem.add_constraint(Constraint::equality("next", Expr::int(1).ln()));
    let mut context = EvaluationContext::default();
    let run = || certify_candidate_domains(&problem, &context, PredicatePolicy::STRICT).unwrap();
    let report = refuse_row::<u8, _>(label.len(), run);
    assert_eq!(report.evaluation_failure_checks, 1);
    assert_eq!(report.certified_valid_checks, 1);
    assert_eq!(report.unknown_checks, 0);
    assert!(!report.has_certified_invalid_domain());
    assert!(!report.all_checks_certified_valid());
    assert_eq!(
        report.checks[0].status,
        DomainCheckStatus::EvaluationFailure(ExprEvalError::StorageUnavailable)
    );
    assert_eq!(
        run().checks[0].status,
        DomainCheckStatus::EvaluationFailure(ExprEvalError::UnboundSymbol(SymbolRef::new(
            id,
            Some(label.into())
        )))
    );
    context.bind(id, Real::one());
    assert!(
        certify_candidate_domains(&problem, &context, PredicatePolicy::STRICT)
            .unwrap()
            .all_checks_certified_valid()
    );
}

/// Refusing the narrowed domain must leave the common denominator proof
/// available to the next component. Its reciprocal is 1 + √2.
#[test]
fn refused_narrowed_domain_retries_in_batch() {
    use hypersolve::{
        AlgebraicRootPolynomialEvaluationReport, AlgebraicRootRationalImageStatus as Status,
        AlgebraicRootRepresentation, transform_algebraic_root_rational_images,
    };
    let root = sqrt2();
    let one = ints(&[1]);
    let denominator = ints(&[-1, 1]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let [failed, retry] = refuse_row::<
            (
                AlgebraicRootRepresentation,
                AlgebraicRootPolynomialEvaluationReport,
            ),
            _,
        >(1, || {
            transform_algebraic_root_rational_images(&root, [&one, &one], &denominator, policy)
        });
        assert_eq!(failed.status, Status::StorageUnavailable);
        assert!(failed.representation.is_none() && failed.quotient.is_none());
        assert_eq!(retry.status, Status::Transformed);
        support::assert_selects_root_of(
            &retry.representation.unwrap(),
            &(Real::one() + support::sqrt(2)),
            &[-1, -2, 1],
        );
    }
}

/// The first reduction of x² modulo x²−2 needs its own cache slot.
/// Refusal must neither fall back to a quotient nor poison the map.
#[test]
fn refused_reduced_map_retries_on_same_owner() {
    use hypersolve::{AlgebraicRootRationalImageStatus as Status, AlgebraicRootRationalMap};
    use std::sync::OnceLock;

    /// Match the private normalized map's two rows, constant and three lazy slots.
    type MapLayout = (
        Vec<Real>,
        Vec<Real>,
        Option<Real>,
        OnceLock<Box<()>>,
        OnceLock<Vec<Real>>,
        OnceLock<(Vec<Real>, Vec<Real>)>,
    );
    let root = sqrt2();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let map = AlgebraicRootRationalMap::new(
            root.polynomial_coefficients.clone(),
            ints(&[0, 0, 1]),
            ints(&[1]),
            policy,
        );
        let run = || map.transform(&root);
        let failed = refuse_row::<MapLayout, _>(1, run);
        assert_eq!(failed.status, Status::StorageUnavailable);
        assert!(failed.representation.is_none() && failed.numerator_image.is_none());
        let retry = run();
        assert_eq!(retry.status, Status::Transformed);
        assert_eq!(
            retry.representation.unwrap().exact_point_witness(),
            Some(&Real::from(2))
        );
        assert_eq!(run().status, Status::Transformed);
    }
}

/// A 256 multiplier needs ten rational bits. A denied determinant or
/// numerator must stop the intersection even when both lines are constant
/// over the empty source tuple. Retry the same crossing without a limit.
#[test]
fn projective_line_product_limits() {
    use hypersolve::work_budget::{WorkKind, with_coefficient_bit_limit};
    for [a, b, c] in [[256, 1, -1], [1, 256, -1], [1, 1, -256]] {
        let line = |values: [i64; 3]| values.map(|n| on_axis(1, 0, ints(&[n])));
        let solve = || {
            hypersolve::represented_projective_line_intersection(
                line([a, 0, c]),
                line([0, 1, -b]),
                &[],
            )
        };
        let denied = with_coefficient_bit_limit(9, || {
            assert_eq!(
                solve(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::CoefficientGrowth
        );
        let [x, y] = support::decided(solve());
        support::assert_selects(&x, &support::q(-c, a as u64));
        support::assert_selects(&y, &support::int(b));
    }
}

/// For α⁷ = 2, solve x = α⁵, y = 1 and the transposed system.
/// The six-slot line constant needs a twelve-slot padded equation
/// when the corresponding coordinate is divided by the determinant.
#[test]
fn projective_line_quotient_rows() {
    let sources = [support::root(
        &[-2, 0, 0, 0, 0, 0, 0, 1],
        Real::one(),
        Real::from(2),
    )];
    for transpose in [false, true] {
        let constant = |n| on_axis(2, 0, ints(&[n]));
        let lines_for_axes = || {
            let mut first = [
                constant(1),
                constant(0),
                on_axis(2, 0, ints(&[0, 0, 0, 0, 0, -1])),
            ];
            let mut second = [constant(0), constant(1), constant(-1)];
            if transpose {
                first.swap(0, 1);
                second.swap(0, 1);
            }
            (first, second)
        };
        let run = |(first, second)| {
            hypersolve::represented_projective_line_intersection(first, second, &sources)
        };
        let lines = lines_for_axes();
        assert_eq!(
            refuse_row::<Real, _>(12, || run(lines)),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        let lines = lines_for_axes();
        cancel_row::<Real>(12, || {
            assert_eq!(
                run(lines),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        let result = support::decided(run(lines_for_axes()));
        let axis = usize::from(transpose);
        support::assert_selects_root_of(
            &result[axis],
            &Real::from(32).root_n(7).unwrap(),
            &[-32, 0, 0, 0, 0, 0, 0, 1],
        );
        support::assert_selects(&result[1 - axis], &Real::one());
    }
}

/// Three determinant rows and six numerator rows precede either
/// coordinate proof for x = 2, y = 3. Refuse each output in turn.
#[test]
fn projective_line_minor_rows() {
    let lines = || [[1, 0, -2], [0, 1, -3]].map(|line| line.map(|n| on_axis(1, 0, ints(&[n]))));
    for skip in 0..9 {
        let [first, second] = lines();
        let result = refuse_matching_row::<Real, _>(1, skip, || {
            hypersolve::represented_projective_line_intersection(first, second, &[])
        });
        assert_eq!(
            result,
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
    }
    let [first, second] = lines();
    cancel_row::<Real>(1, || {
        assert_eq!(
            hypersolve::represented_projective_line_intersection(first, second, &[]),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    let [first, second] = lines();
    let [x, y] = support::decided(hypersolve::represented_projective_line_intersection(
        first,
        second,
        &[],
    ));
    support::assert_selects(&x, &Real::from(2));
    support::assert_selects(&y, &Real::from(3));
}

/// The quotient relation d·z − n spans two powers on each of
/// three axes. Refuse each variable, the product, the padded row
/// and both source equations. Retry with the same roots.
#[test]
fn direct_ratio_relation_rows() {
    let n = sqrt2();
    let d = support::sqrt3();
    let solve = || hypersolve::represented_ratio(&n, &d);
    for (length, skip) in [(2, 0), (2, 1), (2, 2), (4, 0), (8, 0), (3, 0), (3, 1)] {
        assert_eq!(
            refuse_matching_row::<Real, _>(length, skip, solve),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
    }
    cancel_row::<Real>(8, || {
        assert_eq!(
            solve(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    let image = support::decided(solve());
    support::assert_selects(&image, &(support::sqrt(2) / support::sqrt(3)).unwrap());
}

/// The difference x² − y² needs both three-power axes even though
/// x² = 2 and y² = 3. Neither component may escape the refused pair.
#[test]
fn vector_product_difference_row() {
    let u = [sqrt2(), support::sqrt3()];
    let v = [support::sqrt3(), sqrt2()];
    let solve = || hypersolve::represented_vector_dot_cross(&u, &v);
    assert_eq!(
        refuse_row::<Real, _>(9, solve),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    let [dot, cross] = support::decided(solve());
    support::assert_selects(&dot, &(Real::from(2) * support::sqrt(6)));
    support::assert_selects(&cross, &Real::from(-1));
}

/// An already cancelled scope cannot issue even a constant image.
/// Cancellation during allocation of a point equation also stops publication.
#[test]
fn affine_coordinate_cancellation() {
    use hypersolve::represented_affine_coordinate;
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let point = Real::one();
    let run = || represented_affine_coordinate(&[], &point);
    let token = CancellationToken::new();
    token.cancel();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        assert_eq!(
            run(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    cancel_row::<Real>(2, || {
        assert_eq!(
            run(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    support::assert_selects(&support::decided(run()), &point);
}

/// A unit image still needs its own polynomial and diagnostic.
/// Losing either copy cannot change the original selection.
#[test]
fn affine_coordinate_identity_copy() {
    let mut a = sqrt2();
    a.validation.message = Some("retained root".repeat(7));
    let one = Real::one();
    let zero = Real::zero();
    let run = || hypersolve::represented_affine_coordinate(&[(&a, &one)], &zero);
    let denied = Classification::Uncertain(UncertaintyReason::StorageUnavailable);
    assert_eq!(refuse_row::<Real, _>(3, run), denied);
    assert_eq!(
        refuse_row::<u8, _>(a.validation.message.as_ref().unwrap().len(), run),
        denied
    );
    assert_eq!(support::decided(run()), a);
}

/// Two independent axes and an output need eight coefficients for
/// z − x − y. A rejected final difference must remain retryable.
#[test]
fn affine_coordinate_difference_row() {
    let x = sqrt2();
    let y = support::cbrt2();
    let one = Real::one();
    let zero = Real::zero();
    let run = || hypersolve::represented_affine_coordinate(&[(&x, &one), (&y, &one)], &zero);
    assert_eq!(
        refuse_row::<Real, _>(8, run),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    support::assert_selects_root_of(
        &support::decided(run()),
        &(support::sqrt(2) + support::cbrt(2)),
        &[-4, -24, 12, -4, -6, 0, 1],
    );
}

/// A cancelled scope must reject a point image, a scalar tensor and
/// the unit quotient before using their shortcut proofs.
#[test]
fn coordinate_shortcuts_check_work_before_publication() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    use hypersolve::{
        represented_dense_value_refined, represented_ratio, represented_univariate_coordinate,
    };
    let one = Real::one();
    let root = support::exact(&one);
    let equation = ints(&[-1, 1]);
    let scalar = on_axis(1, 0, ints(&[1]));
    let point = || represented_univariate_coordinate(&equation, &one, &one, &root);
    let image = || represented_dense_value_refined(&scalar, &[]);
    let ratio = || represented_ratio(&root, &root);
    let stopped = Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    let token = CancellationToken::new();
    token.cancel();
    let receipt = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        let attempts = [point(), image(), ratio()];
        assert_eq!(
            attempts,
            [stopped.clone(), stopped.clone(), stopped.clone()]
        );
    });
    assert_eq!(receipt.result.unwrap_err().kind(), WorkKind::Cancellation);
    cancel_row::<Real>(2, || assert_eq!(point(), stopped));
    cancel_row::<Real>(2, || assert_eq!(image(), stopped));
    cancel_row::<Real>(2, || {
        assert_eq!(hypersolve::refine_source_bounds(&root, 0), stopped)
    });
    for selected in [
        point(),
        image(),
        ratio(),
        hypersolve::refine_source_bounds(&root, 0),
    ] {
        support::assert_selects(&support::decided(selected), &one);
    }
}

/// At x = √2 and r = √3, select x + 256r. Squaring the
/// candidate term gives a coefficient too wide for ten bits.
/// The full relation spans three powers of both x and the output.
#[test]
fn nested_coordinate_relation_refusal() {
    use hypersolve::work_budget::{WorkKind, with_coefficient_bit_limit};
    let sources = [sqrt2()];
    let r = support::sqrt3();
    let [x, b, one, zero, d] = [
        on_axis(2, 0, ints(&[0, 1])),
        on_axis(2, 0, ints(&[256])),
        on_axis(2, 0, ints(&[1])),
        on_axis(2, 0, ints(&[0])),
        on_axis(2, 0, ints(&[3])),
    ];
    let solve =
        || hypersolve::represented_tensor_nested_ratio(&x, &b, &one, &zero, &d, &sources, &r);
    assert_eq!(
        refuse_row::<Real, _>(9, solve),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    let denied = with_coefficient_bit_limit(10, || {
        assert_eq!(
            solve(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    assert_eq!(
        denied.result.unwrap_err().kind(),
        WorkKind::CoefficientGrowth
    );
    support::assert_selects(
        &support::decided(solve()),
        &(support::sqrt(2) + Real::from(256) * support::sqrt(3)),
    );
}

/// Keep the successful scalar dispatch for a constant intersection, a
/// quotient and all three vector routes. Each input is prepared before
/// recording except the two constant lines. No approximation is needed.
#[cfg(feature = "dispatch-trace")]
#[test]
fn represented_coordinate_dispatch() {
    use hypersolve::{
        represented_projective_line_intersection, represented_ratio, represented_vector_dot_cross,
    };
    let a = [sqrt2(), support::sqrt3()];
    let b = [support::sqrt3(), sqrt2()];
    let p = [support::exact(&Real::one()), support::exact(&Real::from(2))];
    let t = |n| on_axis(1, 0, ints(&[n]));
    let line =
        || represented_projective_line_intersection([t(1), t(0), t(-2)], [t(0), t(1), t(-3)], &[]);
    let ratio = || represented_ratio(&a[0], &a[1]);
    let vectors = || represented_vector_dot_cross(&a, &b);
    let affine = || represented_vector_dot_cross(&a, &p);
    let point = || represented_vector_dot_cross(&p, &p);
    for (trace, products) in [
        (
            check_quotient_dispatch(|| support::decided(line()), 0, 19, 12),
            5,
        ),
        (
            check_quotient_dispatch(|| support::decided(ratio()), 9, 80, 24),
            80,
        ),
        (
            check_quotient_dispatch(|| support::decided(vectors()), 37, 280, 69),
            287,
        ),
        (
            check_quotient_dispatch(|| support::decided(affine()), 8, 64, 24),
            64,
        ),
        (
            check_quotient_dispatch(|| support::decided(point()), 0, 1, 2),
            4,
        ),
    ] {
        assert_eq!(trace.path_count("real", "mul", "exact-rational"), products);
    }
}

/// Interrupt the last witnessed equation copy, both before and after
/// the refinement cache exists. A retry must return the same selection.
#[test]
fn source_box_cancellation_during_witness_copy() {
    use hypersolve::recursive_quadratic_field::RecursiveQuadraticField;
    let source = sqrt2();
    let unit = support::constant(1, Real::one());
    let field = support::decided(RecursiveQuadraticField::base(
        vec![source.clone()],
        unit.clone(),
        unit,
    ))
    .unwrap();
    let base = field.retained_base();
    let witness = base.source_real_witnesses()[0].as_ref().unwrap();
    for steps in [0, 8, 8] {
        cancel_row::<Real>(source.polynomial_coefficients.len(), || {
            assert_eq!(
                base.source_box(steps).unwrap_err(),
                UncertaintyReason::BudgetExhausted
            );
        });
        let roots = base.source_box(steps).unwrap();
        assert_eq!(roots.len(), 1);
        assert_eq!(
            roots[0].polynomial_coefficients,
            source.polynomial_coefficients
        );
        assert_eq!(roots[0].exact_point_witness(), Some(witness));
    }
}

#[path = "tensor_sign_storage/affine_rank.rs"]
mod affine_rank;

#[path = "tensor_sign_storage/sparse_pattern.rs"]
mod sparse_pattern;

#[path = "tensor_sign_storage/simplex_projection.rs"]
mod simplex_projection;

#[path = "tensor_sign_storage/sparse_replay.rs"]
mod sparse_replay;
