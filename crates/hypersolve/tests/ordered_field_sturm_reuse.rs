//! Preparation counts distinguish arithmetic reuse from refinement budgets.
#[path = "../../hyperreal/tests/support/real_order.rs"]
mod fixture_order;
use fixture_order::real_order;

use hyperreal::Real;
use hypersolve::work_budget::{
    CancellationToken, WorkBudget, WorkKind, with_budget, with_cancellable_budget,
};
use hypersolve::{
    OrderedFieldPolynomialContext, OrderedFieldRootIsolationStatus as Status,
    isolate_ordered_field_polynomial_roots as bernstein,
    isolate_ordered_field_polynomial_roots_complete as isolate,
};
use std::{cell::Cell, cmp::Ordering};

/// Keep work denial separate from coefficient failures in the test context.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Failure {
    /// The shared scope rejected work before publication.
    Work(
        /// Original limit, usage, request and work kind.
        hypersolve::work_budget::BudgetExceeded,
    ),
    /// A real comparison could not establish a sign.
    Comparison,
    /// The solver could not reserve its own buffer.
    Storage,
    /// The fixture refused the requested one-based coefficient copy.
    Copy(
        /// Number of the refused copy.
        usize,
    ),
}

/// Exact real arithmetic with observable chain preparations and controllable sign callbacks.
#[derive(Default)]
struct Field {
    /// Retentions attempted in this proof, including a refused copy.
    copies: usize,
    /// One-based copy to refuse independently of arithmetic or sign work.
    refuse_copy: Option<usize>,
    /// Number of requests for a remainder-chain budget.
    preparations: Cell<usize>,
    /// Maximum eliminations for each requested chain.
    limit: Option<usize>,
    /// Number of speculative zero signs to decline before returning exact decisions again.
    zeros_to_decline: usize,
    /// Token cancelled by the first authoritative sign callback.
    cancel_on_sign: Option<CancellationToken>,
}
impl OrderedFieldPolynomialContext<Real> for Field {
    /// Preserve work receipts independently of injected storage failures.
    type Error = Failure;
    /// Distinguish a failed solver reservation from the configured copy refusal.
    fn storage_error(_: std::collections::TryReserveError) -> Self::Error {
        Failure::Storage
    }
    /// Retain the exact denial for comparison with the enclosing scope.
    fn work_error(denial: hypersolve::work_budget::BudgetExceeded) -> Self::Error {
        Failure::Work(denial)
    }
    /// Retain the represented coefficient without invoking field arithmetic.
    fn copy_coefficient(&mut self, value: &Real) -> Result<Real, Self::Error> {
        self.copies += 1;
        if self.refuse_copy == Some(self.copies) {
            return Err(Failure::Copy(self.copies));
        }
        Ok(value.clone())
    }
    /// Copies a represented real into the test field.
    fn constant(&mut self, x: &Real) -> Result<Real, Self::Error> {
        Ok(x.clone())
    }
    /// Adds represented reals using exact arithmetic.
    fn add(&mut self, a: &Real, b: &Real) -> Result<Real, Self::Error> {
        Ok(a + b)
    }
    /// Forms the exact product of two field elements.
    fn multiply(&mut self, a: &Real, b: &Real) -> Result<Real, Self::Error> {
        Ok(a * b)
    }
    /// Multiplies by the represented real parameter.
    fn scale(&mut self, a: &Real, b: &Real) -> Result<Real, Self::Error> {
        Ok(a * b)
    }
    /// Keeps the original coefficient scale throughout each test.
    fn normalize_positive_scale(&mut self, _: &mut [Real]) -> Result<(), Self::Error> {
        Ok(())
    }
    /// Signals any requested cancellation before comparing with zero.
    fn sign(&mut self, x: &Real) -> Result<Ordering, Self::Error> {
        if let Some(token) = self.cancel_on_sign.take() {
            token.cancel();
        }
        x.certified_cmp_until(&Real::zero(), Real::DEFAULT_COMPARISON_FLOOR)
            .ordering()
            .ok_or(Failure::Comparison)
    }
    /// Declines the configured number of zeros and otherwise returns the field decision.
    fn sign_if_separated(&mut self, x: &Real) -> Result<Option<Ordering>, Self::Error> {
        if self.zeros_to_decline > 0 && x.definitely_zero() {
            self.zeros_to_decline -= 1;
            return Ok(None);
        }
        self.sign(x).map(Some)
    }
    /// Counts each chain preparation and returns the injected elimination limit.
    fn remainder_elimination_budget(&self) -> Option<usize> {
        self.preparations.set(self.preparations.get() + 1);
        self.limit
    }
}
/// Embeds ascending integer coefficients as exact real numbers.
fn polynomial(c: &[i32]) -> Vec<Real> {
    c.iter().copied().map(Real::from).collect()
}
/// Evaluates an original equation by Horner substitution.
fn evaluate(c: &[Real], x: &Real) -> Real {
    c.iter().rev().fold(Real::zero(), |sum, c| sum * x + c)
}
/// Checks one preparation per deflation stage while selecting all ordered roots.
#[test]
fn complete_isolation_prepares_one_chain_per_temporary_polynomial() {
    for (coefficients, lower, expected_roots, expected_chains, expected_steps) in [
        (vec![-2, 0, 1], 1, 1, 1, 8),
        (vec![0, -2, 0, 1], -2, 3, 2, 17),
        (vec![0, 0, 4, 0, -4, 0, 1], -2, 3, 2, 17),
    ] {
        let original = polynomial(&coefficients);
        let mut field = Field::default();
        let result = isolate(original.clone(), &lower.into(), &2.into(), 8, &mut field).unwrap();
        assert_eq!(result.status, Status::Isolated);
        assert_eq!(result.intervals.len(), expected_roots);
        let preparations = field.preparations.get();
        assert!(
            result
                .intervals
                .windows(2)
                .all(|pair| real_order(&pair[0].upper, &pair[1].lower).is_le())
        );
        let positive = Real::from(2).sqrt().unwrap();
        let expected = if lower == 1 {
            vec![positive]
        } else {
            vec![-&positive, Real::zero(), positive]
        };
        for (interval, expected) in result.intervals.iter().zip(expected) {
            assert_eq!(interval.distinct_root_count, 1);
            if let Some(root) = &interval.exact_root {
                assert_eq!(root, &expected);
                assert_eq!((&interval.lower, &interval.upper), (root, root));
                assert_eq!(root, &Real::zero());
                assert!(evaluate(&original, root).definitely_zero());
            } else {
                assert!(!evaluate(&original, &interval.lower).definitely_zero());
                assert!(!evaluate(&original, &interval.upper).definitely_zero());
                assert!(!expected.definitely_zero());
                assert!(
                    real_order(&interval.lower, &expected).is_lt()
                        && real_order(&expected, &interval.upper).is_lt()
                );
            }
        }
        assert_eq!(
            preparations, expected_chains,
            "chain preparations for {coefficients:?}"
        );
        assert_eq!(
            result.subdivision_steps, expected_steps,
            "subdivisions for {coefficients:?}"
        );
    }
}
/// Exercises shared refinement exhaustion and a separate local elimination limit.
#[test]
fn prepared_isolation_preserves_exhaustion_and_larger_retry() {
    let low = with_budget(
        WorkBudget {
            refinements: 2,
            promotions: 0,
        },
        || {
            let result = isolate(
                polynomial(&[-2, 0, 1]),
                &1.into(),
                &2.into(),
                8,
                &mut Field::default(),
            )
            .unwrap();
            assert_eq!(result.status, Status::BudgetExhausted);
            assert!(result.intervals.is_empty());
        },
    );
    assert!(low.result.is_err());
    assert_eq!(low.usage.refinements, 2);
    let retry = with_budget(
        WorkBudget {
            refinements: 8,
            promotions: 0,
        },
        || {
            isolate(
                polynomial(&[-2, 0, 1]),
                &1.into(),
                &2.into(),
                8,
                &mut Field::default(),
            )
            .unwrap()
        },
    );
    assert_eq!(retry.result.unwrap().status, Status::Isolated);
    assert_eq!(retry.usage.refinements, 8);
    assert_eq!(retry.usage.promotions, 0);
    let limited = with_budget(WorkBudget::ZERO, || {
        isolate(
            polynomial(&[-2, 0, 1]),
            &1.into(),
            &2.into(),
            8,
            &mut Field {
                limit: Some(0),
                ..Field::default()
            },
        )
        .unwrap()
    });
    let report = limited.result.unwrap();
    assert_eq!(report.status, Status::CompleteFallbackRequired);
    assert!(report.intervals.is_empty());
    assert_eq!(limited.usage.refinements, 0);
}

/// Open-interval Bernstein variations cannot certify a closed boundary whose sign declined.
#[test]
fn unknown_boundary_sign_preserves_every_root_on_retry() {
    let half = (Real::one() / Real::from(2)).unwrap();
    for (coefficients, roots) in [
        (vec![0, 1], vec![Real::zero()]),
        (vec![-1, 1], vec![Real::one()]),
        (vec![1, -4, 4], vec![half]),
        (vec![0, -1, 1], vec![Real::zero(), Real::one()]),
    ] {
        for declined in [1, usize::MAX] {
            let mut field = Field {
                zeros_to_decline: declined,
                ..Field::default()
            };
            let p = polynomial(&coefficients);
            let bounded = bernstein(
                p.clone(),
                &Real::zero(),
                &Real::one(),
                Default::default(),
                &mut field,
            )
            .unwrap();
            assert!(field.zeros_to_decline < declined);
            assert_eq!(
                bounded.status,
                Status::CompleteFallbackRequired,
                "{coefficients:?} yielded {:?}",
                bounded.intervals
            );
            assert!(bounded.intervals.is_empty());
            let complete = isolate(p, &Real::zero(), &Real::one(), 8, &mut field).unwrap();
            assert_eq!(complete.status, Status::Isolated);
            assert_eq!(complete.intervals.len(), roots.len());
            for (interval, expected) in complete.intervals.iter().zip(&roots) {
                assert_eq!(interval.exact_root.as_ref(), Some(expected));
            }
        }
    }
}

/// Cancellation during a sign decision discards both rootless and nonempty results before returning.
#[test]
fn bernstein_observes_cancellation_before_returning_roots() {
    for coefficients in [&[1][..], &[0, 1]] {
        let token = CancellationToken::default();
        let outcome = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            let mut field = Field {
                cancel_on_sign: Some(token.clone()),
                ..Field::default()
            };
            let result = bernstein(
                polynomial(coefficients),
                &Real::zero(),
                &Real::one(),
                Default::default(),
                &mut field,
            )
            .unwrap();
            assert_eq!(result.status, Status::BudgetExhausted);
            assert!(result.intervals.is_empty());
            assert_eq!(field.copies, 0, "no tableau after cancellation");
        });
        assert_eq!(outcome.result.unwrap_err().kind(), WorkKind::Cancellation);
    }
}

/// A cancellation raised while validating the range must survive
/// the final report without copying coefficients. Reuse the same field
/// after unwinding the work scope and recover the exact endpoint.
#[test]
fn sturm_cancellation_then_endpoint_retry() {
    let token = CancellationToken::default();
    let mut field = Field {
        cancel_on_sign: Some(token.clone()),
        ..Field::default()
    };
    let run = |field: &mut Field| {
        isolate(polynomial(&[0, 0, 1]), &0.into(), &1.into(), 0, field).unwrap()
    };
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        let report = run(&mut field);
        assert_eq!(field.copies, 0);
        assert_eq!(field.preparations.get(), 0);
        assert_eq!(report.status, Status::BudgetExhausted);
        assert!(report.intervals.is_empty());
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    let retry = run(&mut field);
    assert_eq!(retry.status, Status::Isolated);
    assert_eq!(retry.intervals.len(), 1);
    assert_eq!(retry.intervals[0].exact_root, Some(Real::zero()));
}

/// A valid range closer than the comparison precision can resolve still has a rootless constant.
#[test]
fn unresolved_order_of_a_valid_range_never_reports_invalid_input() {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let lower = &sine * &sine + &cosine * &cosine;
    let upper = Real::one() + Real::from(2).powi_i64(-4096).unwrap();
    let result = bernstein(
        polynomial(&[1]),
        &lower,
        &upper,
        Default::default(),
        &mut Field::default(),
    )
    .unwrap();
    assert!(
        matches!(
            result.status,
            Status::CompleteFallbackRequired | Status::Isolated
        ),
        "{:?}",
        result.status
    );
    assert!(result.intervals.is_empty());
}

/// Interleaves represented cuts with nonpoint selectors after several quotient restarts.
#[test]
fn bernstein_keeps_points_and_nonpoint_intervals_in_subdivision_order() {
    // t(4t²-1)(2t²-1) has three dyadic roots and two irrational roots on [-1, 1].
    let result = bernstein(
        polynomial(&[0, 1, 0, -6, 0, 8]),
        &(-Real::one()),
        &Real::one(),
        Default::default(),
        &mut Field::default(),
    )
    .unwrap();
    assert_eq!(result.status, Status::Isolated);
    assert_eq!(result.intervals.len(), 5);
    let half = (Real::one() / Real::from(2)).unwrap();
    let radical = half.clone().sqrt().unwrap();
    for (interval, expected) in
        result
            .intervals
            .iter()
            .zip([-&radical, -&half, Real::zero(), half, radical])
    {
        assert_eq!(interval.distinct_root_count, 1);
        if expected.exact_rational().is_some() {
            assert_eq!(interval.exact_root.as_ref(), Some(&expected));
            assert_eq!(interval.lower, expected);
            assert_eq!(interval.upper, expected);
        } else {
            assert!(interval.exact_root.is_none());
            assert!(
                real_order(&interval.lower, &expected).is_lt()
                    && real_order(&expected, &interval.upper).is_lt()
            );
        }
    }
}

/// Repeated roots at represented boundaries can be deflated even on irrational parameter ranges.
#[test]
fn bernstein_deflates_a_repeated_radical_at_an_endpoint_or_split() {
    let alpha = Real::from(2).sqrt().unwrap();
    let twice = Real::from(2) * &alpha;
    let equation = vec![Real::from(2), -&twice, Real::one()];
    for (lower, upper) in [
        (Real::zero(), alpha.clone()),
        (alpha.clone(), twice.clone()),
        (Real::zero(), twice),
    ] {
        let result = bernstein(
            equation.clone(),
            &lower,
            &upper,
            Default::default(),
            &mut Field::default(),
        )
        .unwrap();
        assert_eq!(result.status, Status::Isolated);
        assert_eq!(result.intervals.len(), 1);
        let point = &result.intervals[0];
        assert_eq!(point.distinct_root_count, 1);
        assert_eq!(point.exact_root.as_ref(), Some(&alpha));
        assert_eq!(point.lower, alpha);
        assert_eq!(point.upper, alpha);
    }
}

/// The repeated roots at 1/4 and 3/4 exercise a deflation restart.
/// Retain the full arithmetic schedule on both the bounded decline
/// and completed Sturm count after making the work rows fallible.
#[cfg(feature = "dispatch-trace")]
#[test]
fn ordered_field_partition_dispatch() {
    use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
    use hypersolve::OrderedFieldRootIsolationConfig;
    let row = polynomial(&[9, -96, 352, -512, 256]);
    for (complete, additions, products, divisions, status) in [
        (false, 130, 180, 47, Status::CompleteFallbackRequired),
        (true, 124, 151, 6, Status::Isolated),
    ] {
        let mut field = Field::default();
        reset();
        let report = with_recording(|| {
            if complete {
                isolate(row.clone(), &Real::zero(), &Real::one(), 4, &mut field)
            } else {
                bernstein(
                    row.clone(),
                    &Real::zero(),
                    &Real::one(),
                    OrderedFieldRootIsolationConfig {
                        max_subdivision_depth: 12,
                        refinement_steps: 4,
                    },
                    &mut field,
                )
            }
        })
        .unwrap();
        let trace = take_trace();
        assert_eq!(report.status, status);
        assert_eq!(
            trace.path_count("real", "add", "same-symbolic-basis"),
            additions
        );
        assert_eq!(trace.path_count("real", "mul", "exact-rational"), products);
        assert_eq!(trace.path_count("real", "div", "same-class"), divisions);
    }
}

/// Reject each retention on a successful path separately. Even a late
/// refusal must reach the caller and leave the field reusable.
fn refuse_each_copy<T: std::fmt::Debug + PartialEq>(
    run: impl Fn(&mut Field) -> Result<T, Failure>,
) -> T {
    let mut field = Field::default();
    let expected = run(&mut field).unwrap();
    let count = field.copies;
    assert!(count > 0);
    for index in 1..=count {
        field.copies = 0;
        field.refuse_copy = Some(index);
        assert_eq!(
            run(&mut field),
            Err(Failure::Copy(index)),
            "copy {index}/{count}"
        );
        assert_eq!(field.copies, index);
        field.refuse_copy = None;
        field.copies = 0;
        assert_eq!(run(&mut field).unwrap(), expected);
        assert_eq!(field.copies, count);
    }
    expected
}

/// Exercise both pseudo-division schedules, including a negative leading
/// coefficient, and the initial coefficient of synthetic division.
#[test]
fn quotient_and_remainder_copy_failures() {
    use hypersolve::{
        ordered_field_polynomial_gcd as gcd, ordered_field_polynomial_linear_quotient as divide,
        ordered_field_polynomial_sign_remainder as reduce,
    };
    let linear = polynomial(&[-3, 1]);
    let quadratic = polynomial(&[2, -3, 1]);
    assert_eq!(
        refuse_each_copy(|f| divide(&linear, &3.into(), f)),
        polynomial(&[1])
    );
    // The modulus has roots 1 and 2. At either root x² equals 3x−2
    // and x⁵ equals 31x−30. Both leading signs have absolute value 1.
    for modulus in [&quadratic, &polynomial(&[-2, 3, -1])] {
        for (power, expected) in [(2, [-2, 3]), (5, [-30, 31])] {
            let mut input = vec![Real::zero(); power + 1];
            input[power] = Real::one();
            assert_eq!(
                refuse_each_copy(|f| reduce(&input, modulus, f)),
                Some(polynomial(&expected))
            );
        }
    }
    assert_eq!(
        refuse_each_copy(|f| gcd(&quadratic, &linear, f)),
        polynomial(&[1])
    );
}

/// The selected positive root of x²−2 strictly exceeds one. Losing
/// any part of its derivative product or endpoint evaluation must
/// yield an error even when a sign or zero would otherwise be proved.
#[test]
fn selected_sign_copy_failures() {
    use hypersolve::{
        IsolatedRootInterval, ordered_field_count_roots_between_values as count,
        ordered_field_sign_at_selected_root as sign,
        ordered_field_vanishes_at_selected_root as vanishes,
    };
    let equation = polynomial(&[-2, 0, 1]);
    let predicate = polynomial(&[-1, 1]);
    let interval = IsolatedRootInterval {
        lower: Real::one(),
        upper: 2.into(),
        exact_root: None,
        distinct_root_count: 1,
    };
    assert_eq!(
        refuse_each_copy(|f| count(&equation, &interval.lower, &interval.upper, f)),
        Some(1)
    );
    assert_eq!(
        refuse_each_copy(|f| sign(&equation, &predicate, &interval, f)),
        Some(Ordering::Greater)
    );
    assert_eq!(
        refuse_each_copy(|f| vanishes(&equation, &equation, &interval, f)),
        Some(true)
    );
}

/// The endpoint zero survives a restart to separate the other two
/// roots. Neither a partial partition nor a fallback status may mask
/// refusal in a Bernstein tableau or prepared Sturm chain.
#[test]
fn isolation_copy_failures() {
    let input = polynomial(&[0, 3, -16, 16]);
    for complete in [false, true] {
        let report = refuse_each_copy(|field| {
            if complete {
                isolate(input.clone(), &Real::zero(), &Real::one(), 4, field)
            } else {
                bernstein(
                    input.clone(),
                    &Real::zero(),
                    &Real::one(),
                    Default::default(),
                    field,
                )
            }
        });
        assert_eq!(report.status, Status::Isolated);
        assert_eq!(report.intervals.len(), 3);
        for (root, n) in report.intervals.iter().zip([0, 1, 3]) {
            let x = (Real::from(n) / Real::from(4)).unwrap();
            assert_eq!(root.distinct_root_count, 1);
            assert!(real_order(&root.lower, &x).is_le() && real_order(&x, &root.upper).is_le());
            assert_eq!(evaluate(&input, &x), Real::zero());
        }
    }
}

/// The work scope suppresses its final value, but intermediate proofs also
/// need to stop before callers can use them. Exercise ordinary answers,
/// zero shortcuts and an inconclusive reduction without charging a unit.
#[test]
fn stopped_direct_queries_withhold_shortcuts_and_retry() {
    use hypersolve::{
        IsolatedRootInterval, ordered_field_count_roots as count,
        ordered_field_count_roots_between_values as count_values,
        ordered_field_polynomial_gcd as gcd, ordered_field_polynomial_linear_quotient as quotient,
        ordered_field_polynomial_sign_at_value as evaluate_sign,
        ordered_field_polynomial_sign_remainder as reduce,
        ordered_field_sign_at_selected_root as sign,
        ordered_field_vanishes_at_selected_root as vanishes,
    };

    let p = polynomial(&[-2, 0, 1]);
    let one = Real::one();
    let interval = IsolatedRootInterval {
        lower: one.clone(),
        upper: 2.into(),
        exact_root: None,
        distinct_root_count: 1,
    };
    let mut field = Field::default();
    let constant = std::slice::from_ref(&one);
    for kind in [WorkKind::Cancellation, WorkKind::RootRefinement] {
        let token = CancellationToken::new();
        let stopped = with_cancellable_budget(WorkBudget::ZERO, &token, || {
            if kind == WorkKind::Cancellation {
                token.cancel();
            } else {
                hypersolve::work_budget::consume(kind, 1).unwrap_err();
            }
            let denial = hypersolve::work_budget::exhaustion().unwrap();
            let expected = Failure::Work(denial);
            assert_eq!(evaluate_sign(&[], &one, &mut field), Err(expected));
            assert_eq!(quotient(constant, &one, &mut field), Err(expected));
            assert_eq!(reduce(&p, &[], &mut field), Err(expected));
            assert_eq!(gcd(&[], &[], &mut field), Err(expected));
            assert_eq!(
                count(constant, &one, &interval.upper, &mut field),
                Err(expected)
            );
            assert_eq!(
                count_values(&p, &one, &interval.upper, &mut field),
                Err(expected)
            );
            assert_eq!(sign(&p, &[], &interval, &mut field), Err(expected));
            assert_eq!(vanishes(&p, &[], &interval, &mut field), Err(expected));
            assert_eq!(field.copies, 0);
            assert_eq!(field.preparations.get(), 0);
        });
        assert_eq!(stopped.result.unwrap_err().kind(), kind);
    }
    let retry = with_budget(WorkBudget::ZERO, || {
        assert_eq!(evaluate_sign(&[], &one, &mut field), Ok(Ordering::Equal));
        assert_eq!(quotient(constant, &one, &mut field), Ok(vec![]));
        assert_eq!(reduce(&p, &[], &mut field), Ok(None));
        assert_eq!(gcd(&[], &[], &mut field), Ok(vec![]));
        assert_eq!(
            count(constant, &one, &interval.upper, &mut field),
            Ok(Some(0))
        );
        assert_eq!(
            count_values(&p, &one, &interval.upper, &mut field),
            Ok(Some(1))
        );
        assert_eq!(
            sign(&p, &[], &interval, &mut field),
            Ok(Some(Ordering::Equal))
        );
        assert_eq!(vanishes(&p, &[], &interval, &mut field), Ok(Some(true)));
    });
    retry.result.unwrap();
}

/// The last callback may deliver an exact sign and request cancellation
/// together. Withhold both that sign and a root count derived from it.
#[test]
fn final_sign_cancellation_withholds_direct_answers() {
    let one = Real::one();
    let constant = std::slice::from_ref(&one);
    for count in [false, true] {
        let token = CancellationToken::new();
        let mut field = Field {
            cancel_on_sign: Some(token.clone()),
            ..Field::default()
        };
        let mut run = || {
            if count {
                hypersolve::ordered_field_count_roots(constant, &Real::zero(), &one, &mut field)
                    .map(|n| assert_eq!(n, Some(0)))
            } else {
                hypersolve::ordered_field_polynomial_sign_at_value(constant, &one, &mut field)
                    .map(|order| assert_eq!(order, Ordering::Greater))
            }
        };
        let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            let Failure::Work(denial) = run().unwrap_err() else {
                panic!("lost cancellation receipt");
            };
            assert_eq!(denial.kind(), WorkKind::Cancellation);
            assert_eq!(denial.requested(), 0);
        });
        assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
        run().unwrap();
    }
}
