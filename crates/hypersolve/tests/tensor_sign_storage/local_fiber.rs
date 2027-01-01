//! Interrupt selected fiber computations before the outer work receipt
//! can hide a completed result or an incorrect progress count.

use super::{PredicatePolicy, Real, cancel_each, ints, refuse_final_row, sqrt2};
use hypersolve::{
    AlgebraicFiberDiagonalDeflationStatus as Deflation,
    AlgebraicFiberRationalReductionStatus as Reduction,
    AlgebraicFiberRootIsolationConfig as Config, AlgebraicFiberRootIsolationStatus as Isolation,
    AlgebraicFiberRootRefiner as Refiner, BivariatePolynomial as Polynomial,
    CurveResultantParameter::First, IsolatedRootInterval,
    deflate_bivariate_fiber_diagonal_root_at_algebraic_parameter as deflate,
    isolate_bivariate_fiber_roots_at_algebraic_parameter as isolate,
    reduce_bivariate_rational_function_at_algebraic_parameter as reduce,
};

/// Remove (y−x)² at x=√2. Only an uninterrupted call may return y+1.
#[test]
fn diagonal_cancellation() {
    let root = sqrt2();
    let equation = Polynomial::new(vec![ints(&[0, 0, 1, 1]), ints(&[0, -2, -2]), ints(&[1, 1])]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let retry = cancel_each(
            || deflate(&equation, First, &root, policy),
            |report| {
                assert_eq!(report.status, Deflation::BudgetExhausted);
                assert_eq!(report.multiplicity, 0);
                assert!(report.reduced_polynomial.is_none());
            },
        );
        assert_eq!(retry.status, Deflation::Deflated);
        assert_eq!(retry.multiplicity, 2);
        assert_eq!(
            retry.reduced_polynomial,
            Some(Polynomial::new(vec![ints(&[1, 1])]))
        );
        assert_eq!(retry.certainty, hyperlimit::Certainty::Exact);
    }
}

/// In the quotient by y²−2, y²/1 is the constant two.
/// An interrupted reduction must withhold both export rows.
#[test]
fn quotient_cancellation() {
    let root = sqrt2();
    let fiber = Polynomial::new(vec![ints(&[-2, 0, 1])]);
    let numerator = Polynomial::new(vec![ints(&[0, 0, 1])]);
    let denominator = Polynomial::new(vec![ints(&[1])]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let retry = cancel_each(
            || reduce(&fiber, &numerator, &denominator, First, &root, policy),
            |report| {
                assert_eq!(report.status, Reduction::BudgetExhausted);
                assert!(report.numerator_coefficients.is_empty());
                assert!(report.denominator_coefficients.is_empty());
            },
        );
        assert_eq!(retry.status, Reduction::ReducedToRetainedField);
        assert_eq!(retry.numerator_coefficients, ints(&[2]));
        assert_eq!(retry.denominator_coefficients, ints(&[1]));
        assert_eq!(retry.certainty, hyperlimit::Certainty::Exact);
    }
}

/// (y−1)² has one distinct root on [0,3]. One dyadic cut cannot
/// hit it, so the shared Bernstein attempt must yield to Sturm.
#[test]
fn sturm_cancellation() {
    let root = sqrt2();
    let fiber = Polynomial::new(vec![ints(&[1, -2, 1])]);
    let config = Config {
        max_subdivision_depth: 1,
        refinement_steps: 0,
    };
    let lower = Real::zero();
    let upper = Real::from(3);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let retry = cancel_each(
            || isolate(&fiber, First, &root, &lower, &upper, config, policy),
            |report| {
                assert_eq!(report.status, Isolation::BudgetExhausted);
                assert!(report.intervals.is_empty());
            },
        );
        assert_eq!(retry.status, Isolation::Isolated);
        assert_eq!(retry.intervals.len(), 1);
        assert_eq!(retry.intervals[0].distinct_root_count, 1);
        assert_eq!(retry.intervals[0].lower, lower);
        assert_eq!(retry.intervals[0].upper, upper);
        assert_eq!(retry.sturm_sequence_length, 2);
        assert_eq!(retry.certainty, hyperlimit::Certainty::Exact);
    }
}

/// Admission may only expose a refiner after the last specialized row.
#[test]
fn admission_cancellation() {
    let root = sqrt2();
    let fiber = Polynomial::new(vec![ints(&[-1, 1])]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        cancel_each(
            || Refiner::try_new(&fiber, First, &root, policy).map(drop),
            |answer| {
                let report = answer.unwrap_err();
                assert_eq!(report.status, Isolation::BudgetExhausted);
                assert!(report.intervals.is_empty());
            },
        )
        .unwrap();
    }
}

/// Select y=1 explicitly so the refiner must still verify and export a point.
fn one() -> IsolatedRootInterval {
    IsolatedRootInterval {
        lower: Real::one(),
        upper: Real::one(),
        exact_root: Some(Real::one()),
        distinct_root_count: 1,
    }
}

/// The last allocation belongs to the output interval even on point replay.
#[test]
fn refinement_cancellation() {
    let root = sqrt2();
    let fiber = Polynomial::new(vec![ints(&[-1, 1])]);
    let point = one();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let refiner =
            std::cell::RefCell::new(Refiner::try_new(&fiber, First, &root, policy).unwrap());
        let retry = cancel_each(
            || refiner.borrow_mut().refine(&point, 0),
            |report| {
                assert_eq!(report.status, Isolation::BudgetExhausted);
                assert!(report.intervals.is_empty());
            },
        );
        assert_eq!(retry.status, Isolation::Isolated);
        assert_eq!(retry.intervals, std::slice::from_ref(&point));
    }
}

/// A refused singleton export must allow another call on the same refiner.
#[test]
fn refinement_storage() {
    let root = sqrt2();
    let fiber = Polynomial::new(vec![ints(&[-1, 1])]);
    let point = one();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let refiner =
            std::cell::RefCell::new(Refiner::try_new(&fiber, First, &root, policy).unwrap());
        let run = || refiner.borrow_mut().refine(&point, 0);
        let stopped = refuse_final_row::<IsolatedRootInterval, _>(1, run);
        assert_eq!(stopped.status, Isolation::StorageUnavailable);
        assert!(stopped.intervals.is_empty());
        assert_eq!(run().intervals, std::slice::from_ref(&point));
    }
}

/// A one-step allowance isolates √2 only partway through four requested
/// bisections. Both direct and reusable queries must retain that work.
#[test]
fn bernstein_progress() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, with_budget};
    let root = sqrt2();
    let fiber = Polynomial::new(vec![ints(&[-2, 0, 1])]);
    let interval = IsolatedRootInterval {
        lower: Real::one(),
        upper: Real::from(2),
        exact_root: None,
        distinct_root_count: 1,
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for reusable in [false, true] {
            let mut refiner = Refiner::try_new(&fiber, First, &root, policy).unwrap();
            let mut query = || {
                if reusable {
                    refiner.refine(&interval, 4)
                } else {
                    isolate(
                        &fiber,
                        First,
                        &root,
                        &interval.lower,
                        &interval.upper,
                        Config {
                            refinement_steps: 4,
                            ..Config::default()
                        },
                        policy,
                    )
                }
            };
            let attempt = with_budget(
                WorkBudget {
                    refinements: 1,
                    promotions: 0,
                },
                || {
                    let report = query();
                    assert_eq!(report.status, Isolation::BudgetExhausted);
                    assert!(report.intervals.is_empty());
                    assert_eq!(report.subdivision_steps, 1);
                },
            );
            assert_eq!(attempt.usage.refinements, 1);
            assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::RootRefinement);
            let retry = query();
            assert_eq!(retry.status, Isolation::Isolated);
            assert_eq!(retry.subdivision_steps, 4);
            assert_eq!(retry.intervals.len(), 1);
            assert_eq!(retry.intervals[0].distinct_root_count, 1);
        }
    }
}

/// The first Sturm result grows the empty interval vector. A failed
/// export keeps the completed chain length and Bernstein subdivision.
#[test]
fn sturm_storage() {
    let root = sqrt2();
    let fiber = Polynomial::new(vec![ints(&[1, -2, 1])]);
    let config = Config {
        max_subdivision_depth: 1,
        refinement_steps: 0,
    };
    let lower = Real::zero();
    let upper = Real::from(3);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || isolate(&fiber, First, &root, &lower, &upper, config, policy);
        let failure = refuse_final_row::<IsolatedRootInterval, _>(4, run);
        assert_eq!(failure.status, Isolation::StorageUnavailable);
        assert_eq!(failure.sturm_sequence_length, 2);
        assert_eq!(failure.subdivision_steps, 1);
        assert!(failure.intervals.is_empty());
        let retry = run();
        assert_eq!(retry.status, Isolation::Isolated);
        assert_eq!(retry.intervals.len(), 1);
        assert_eq!(retry.intervals[0].distinct_root_count, 1);
    }
}

/// (y−1)²(y−2)² on [0,3] requires both children of a Sturm split.
/// Check the exact left-first isolators and the parent revision's
/// comparison and construction counts on all four completed queries.
#[cfg(feature = "dispatch-trace")]
#[test]
fn completed_dispatch() {
    use super::check_quotient_dispatch;
    let root = sqrt2();
    let lower = Real::zero();
    let upper = Real::from(3);
    let config = Config {
        max_subdivision_depth: 5,
        refinement_steps: 2,
    };
    let repeated = Polynomial::new(vec![ints(&[4, -12, 13, -6, 1])]);
    let diagonal = Polynomial::new(vec![ints(&[0, 0, 1, 1]), ints(&[0, -2, -2]), ints(&[1, 1])]);
    let square = Polynomial::new(vec![ints(&[0, 0, 1])]);
    let fiber = Polynomial::new(vec![ints(&[-2, 0, 1])]);
    let unit = Polynomial::new(vec![ints(&[1])]);
    let selection = IsolatedRootInterval {
        lower: Real::one(),
        upper: Real::from(2),
        exact_root: None,
        distinct_root_count: 1,
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let split = || isolate(&repeated, First, &root, &lower, &upper, config, policy);
        let report = split();
        assert_eq!(report.status, Isolation::Isolated);
        assert_eq!(report.subdivision_steps, 10);
        assert_eq!(report.sturm_sequence_length, 3);
        assert_eq!(report.certainty, hyperlimit::Certainty::Exact);
        assert_eq!(report.intervals.len(), 2);
        for (cell, (left, right)) in report.intervals.iter().zip([(6, 9), (15, 18)]) {
            assert_eq!(&cell.lower * Real::from(8), Real::from(left));
            assert_eq!(&cell.upper * Real::from(8), Real::from(right));
            assert_eq!(cell.distinct_root_count, 1);
            assert!(cell.exact_root.is_none());
        }
        for (trace, expected) in [
            (check_quotient_dispatch(split, 2, 211, 21), 9),
            (
                check_quotient_dispatch(|| deflate(&diagonal, First, &root, policy), 4, 36, 1),
                6,
            ),
            (
                check_quotient_dispatch(
                    || reduce(&fiber, &square, &unit, First, &root, policy),
                    0,
                    13,
                    4,
                ),
                4,
            ),
            (
                check_quotient_dispatch(
                    || {
                        Refiner::try_new(&fiber, First, &root, policy)
                            .unwrap()
                            .refine(&selection, 4)
                    },
                    0,
                    26,
                    6,
                ),
                5,
            ),
        ] {
            assert_eq!(
                trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                expected
            );
        }
    }
}
