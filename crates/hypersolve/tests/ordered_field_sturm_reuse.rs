//! Preparation counts distinguish arithmetic reuse from refinement budgets.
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

/// Exact real arithmetic with observable chain preparations and controllable sign callbacks.
#[derive(Default)]
struct Field {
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
    /// Represents an undecided scalar comparison.
    type Error = ();
    /// Copies a represented real into the test field.
    fn constant(&mut self, x: &Real) -> Result<Real, ()> {
        Ok(x.clone())
    }
    /// Adds represented reals using exact arithmetic.
    fn add(&mut self, a: &Real, b: &Real) -> Result<Real, ()> {
        Ok(a + b)
    }
    /// Forms the exact product of two field elements.
    fn multiply(&mut self, a: &Real, b: &Real) -> Result<Real, ()> {
        Ok(a * b)
    }
    /// Multiplies by the represented real parameter.
    fn scale(&mut self, a: &Real, b: &Real) -> Result<Real, ()> {
        Ok(a * b)
    }
    /// Keeps the original coefficient scale throughout each test.
    fn normalize_positive_scale(&mut self, _: &mut [Real]) {}
    /// Signals any requested cancellation before comparing with zero.
    fn sign(&mut self, x: &Real) -> Result<Ordering, ()> {
        if let Some(token) = self.cancel_on_sign.take() {
            token.cancel();
        }
        x.partial_cmp(&Real::zero()).ok_or(())
    }
    /// Declines the configured number of zeros and otherwise returns the field decision.
    fn sign_if_separated(&mut self, x: &Real) -> Result<Option<Ordering>, ()> {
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
    let mut samples = Vec::new();
    for (coefficients, lower, expected_roots, expected_chains) in [
        (vec![-2, 0, 1], 1, 1, 1),
        (vec![0, -2, 0, 1], -2, 3, 2),
        (vec![0, 0, 4, 0, -4, 0, 1], -2, 3, 2),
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
                .all(|pair| pair[0].upper <= pair[1].lower)
        );
        let positive = Real::from(2).sqrt().unwrap();
        let expected = if lower == 1 {
            vec![positive]
        } else {
            vec![-&positive, Real::zero(), positive]
        };
        for (interval, expected) in result.intervals.iter().zip(expected) {
            if let Some(root) = &interval.exact_root {
                assert_eq!(root, &expected);
                assert_eq!(root, &Real::zero());
                assert!(evaluate(&original, root).definitely_zero());
            } else {
                assert!(!evaluate(&original, &interval.lower).definitely_zero());
                assert!(!evaluate(&original, &interval.upper).definitely_zero());
                assert!(!expected.definitely_zero());
                assert!(interval.lower < expected && expected < interval.upper);
            }
        }
        samples.push((
            coefficients.len() - 1,
            preparations,
            expected_chains,
            result.subdivision_steps,
        ));
    }
    eprintln!("complete isolation (degree, preparations, expected, subdivisions): {samples:?}");
    assert!(
        samples
            .iter()
            .all(|(_, actual, expected, _)| actual == expected),
        "each temporary polynomial needs one prepared chain: {samples:?}"
    );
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
        });
        assert_eq!(outcome.result.unwrap_err().kind(), WorkKind::Cancellation);
    }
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
            assert!(interval.lower < expected && expected < interval.upper);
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
