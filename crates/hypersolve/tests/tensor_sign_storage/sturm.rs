//! Check root ownership and signed images after refusal of Sturm,
//! Bernstein and ordered-field workspace, including publication buffers.

use super::*;
use hypersolve::root_isolation::prove_univariate_nonnegativity;
use hypersolve::{UnivariateSturmPoint, UnivariateSturmSequence};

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
                assert_eq!(first.lower, support::q(1, 4));
                assert_eq!(first.upper, support::q(1, 4));
                assert_eq!(first.distinct_root_count, 1);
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
/// selector or substituted equation. The root of x⁵+1 in (−2, 1] needs
/// a sign proof too, since its interval extends across zero.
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
        let rejected = image(&negative, branch);
        assert_eq!(rejected.status, Status::NegativeRadicand);
        assert_eq!(rejected.branch, branch);
        assert!(rejected.representation.is_none());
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
        assert_eq!(expected.constraint_index, 5);
        assert_eq!(expected.symbol, Some(hypersolve::SymbolId(0)));
        assert_eq!(expected.degree, Some(3));
        for (interval, (lo, hi)) in expected.intervals.iter().zip([(-4, -2), (-2, 0), (0, 8)]) {
            assert_eq!(interval.lower, Real::from(lo));
            assert_eq!(interval.upper, Real::from(hi));
            assert_eq!(interval.distinct_root_count, 1);
            assert_eq!(interval.exact_root, None);
        }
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
