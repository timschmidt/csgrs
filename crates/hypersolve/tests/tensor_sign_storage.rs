//! Exercise tensor queries, Sturm proofs, scalar basis conversion and selected polynomial arithmetic with unavailable storage.

/// Selected √2 and a deferring one-root authority with a hook at the fallback boundary.
#[path = "support/represented_roots.rs"]
mod support;

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use hyperreal::{Real, RealSign};
use hypersolve::classification::{Classification, UncertaintyReason};
use hypersolve::root_isolation::{SturmError, prove_univariate_nonnegativity};
use hypersolve::{PredicatePolicy, UnivariateSturmPoint, UnivariateSturmSequence};
use hypersolve::{dense_polynomial_tuple_sign, dense_polynomial_tuple_sign_owned};
use support::{Context, ints, on_axis, sqrt2};

thread_local! {
    /// Reject a matching row after a fixed number of identical layouts.
    /// Unrelated scalar allocations do not advance the counter.
    static ROW: Cell<Option<(Layout,usize)>> = const { Cell::new(None) };
    /// Smallest unavailable single allocation while evaluating a previously built polynomial.
    static SIZE_LIMIT: Cell<Option<usize>> = const { Cell::new(None) };
    /// Size and ordinal of the checked reservation to refuse on this test thread.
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
        let refuse = REFUSAL
            .try_with(|slot| match slot.get() {
                Some((size, 0)) => {
                    slot.set(None);
                    layout.size() == size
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
        DenseTensorPolynomial, dense_polynomial_value_interval,
        dense_polynomial_value_interval_with_coefficient_precision,
        dense_two_positive_square_root_interval_with_coefficient_precision,
        radical_expression::TwoSquareRootExpression,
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
    let exact = || dense_polynomial_value_interval(&expression.rational, &sources);
    let rounded = || {
        dense_polynomial_value_interval_with_coefficient_precision(
            &expression.rational,
            &sources,
            -32,
        )
    };
    let radicals = || {
        dense_two_positive_square_root_interval_with_coefficient_precision(
            &expression,
            &four,
            &nine,
            &sources,
            Some(&witnesses),
            Some(-32),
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
        RecursiveQuadraticField::base(Vec::new(), one.clone(), one).unwrap(),
    );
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
            assert_eq!(error, SelectedPolynomialArithmeticError::StorageUnavailable);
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

/// Withhold the first allocation with this exact layout only during the proof.
fn refuse_row<T, R>(length: usize, prove: impl FnOnce() -> R) -> R {
    refuse_matching_row::<T, _>(length, 0, prove)
}

/// Count only matching buffers so a second proof stage can be refused
/// independently of the first, including on targets with smaller pointers.
fn refuse_matching_row<T, R>(length: usize, skip: usize, prove: impl FnOnce() -> R) -> R {
    ROW.set(Some((Layout::array::<T>(length).unwrap(), skip)));
    let result = prove();
    assert_eq!(ROW.take(), None, "proof did not request the expected row");
    result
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
    let legacy =
        hypersolve::certify_univariate_polynomial_nonnegative(&polynomial, &lower, &upper, policy);
    SIZE_LIMIT.set(None);
    assert_eq!(legacy, None);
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

/// √2−3x+x² decreases strictly from positive to negative on [0,1].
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
            AxisFactorError, trivariate_from_axis_bivariate_coefficients,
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
    let source = trivariate_from_axis_bivariate_coefficients(&primitive, 2, [0, 1]).unwrap();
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
        Err(AxisFactorError::StorageUnavailable)
    );
    let (actual, quotient) = normalize().unwrap().unwrap();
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
    assert_eq!(isolate()[0].intervals.len(), 2);
    assert_eq!(descartes()[0].status, DescartesRootCountStatus::Counted);
    assert_eq!(bernstein()[0].status, BernsteinRootCountStatus::Counted);
    assert_eq!(subdivide()[0].status, BernsteinSubdivisionStatus::Completed);
}
