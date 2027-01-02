//! Follow dense tensor storage through reduction, radical embedding,
//! interval evaluation and sign queries at selected algebraic roots.

use super::*;
use hypersolve::dense_polynomial_tuple_sign_owned;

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
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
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
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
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
/// Retry must put the term on the requested basis element and preserve
/// the tensor rank even for the three constant zeros.
#[test]
fn checked_radical_basis_storage() {
    use hypersolve::radical_expression::TwoSquareRootExpression as Pair;
    for (slot, embed) in [
        (0, Pair::from_rational as fn(_) -> _),
        (1, Pair::from_first_radical),
        (2, Pair::from_second_radical),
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
        assert_eq!(parts[slot], term(), "wrong basis slot {slot}");
        for (index, part) in parts.iter().enumerate() {
            if index != slot {
                assert_eq!(part.dimensions(), &[1], "zero in slot {index}");
            }
        }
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
        assert_eq!(REFUSAL.take(), None);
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
        assert_eq!(REFUSAL.take(), None);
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
