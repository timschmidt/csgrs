//! Cancellation during direct axis proofs must reach the caller before any result escapes.

use super::*;
use hypersolve::bivariate_components::extract_bivariate_axis_components;
use hypersolve::bivariate_topology::{BivariateTopologyError, bivariate_polynomial_gcd};
use hypersolve::work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget};
use hypersolve::{
    BivariatePolynomial, BivariatePolynomialAxisFactorStatus as Status,
    extract_bivariate_polynomial_system_axis_factors, saturate_rootless_bivariate_axis_factors,
};

/// Count allocations after warmup, then cancel once per ordinal without withholding
/// memory. Inspect the inner answer before the outer budget can mask a stale result.
/// The fresh retry must reproduce the complete answer on the same inputs.
fn cancel_each<T: std::fmt::Debug + PartialEq>(run: impl Fn() -> T, stopped: impl Fn(T)) -> T {
    let expected = run();
    let count = with_cancellable_budget(WorkBudget::UNLIMITED, &CancellationToken::new(), || {
        REFUSAL.set(Some((0, usize::MAX)));
        let answer = run();
        let (_, remaining) = REFUSAL.take().unwrap();
        assert_eq!(answer, expected);
        usize::MAX - remaining
    })
    .result
    .unwrap();
    assert!(count > 0);
    for at in 0..count {
        let token = CancellationToken::new();
        let attempt = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            CANCEL_ON_ORDINAL.set(Some(token.clone()));
            REFUSAL.set(Some((0, at)));
            let answer = run();
            let pending = REFUSAL.take();
            let unused = CANCEL_ON_ORDINAL.take();
            assert!(
                pending.is_none() && unused.is_none() && token.is_cancelled(),
                "{at}/{count}"
            );
            stopped(answer);
        });
        assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
    }
    let retry = run();
    assert_eq!(retry, expected);
    retry
}

/// The pair p, 2p with p = (t−2)(u+3) has one common fiber per axis.
fn pair() -> [BivariatePolynomial; 2] {
    [1, 2].map(|k| BivariatePolynomial::new(vec![ints(&[-6 * k, -2 * k]), ints(&[3 * k, k])]))
}

/// Preserve the two independent supports in first-then-second order.
fn supports() -> [BivariatePolynomial; 2] {
    [
        BivariatePolynomial::new(vec![ints(&[-2]), ints(&[1])]),
        BivariatePolynomial::new(vec![ints(&[3, 1])]),
    ]
}

/// Both divisions leave constants, including when the second equation vanishes.
fn residual(second: i64) -> [BivariatePolynomial; 2] {
    [1, second].map(|k| BivariatePolynomial::new(vec![ints(&[k])]))
}

/// Both primitive and reduced answers require live work. No stopped report
/// may leak either axis, a partially divided pair or a reusable component.
#[test]
fn axis_content_publication() {
    let extract = |[a, b]: &[BivariatePolynomial; 2]| {
        cancel_each(
            || extract_bivariate_polynomial_system_axis_factors(a, b),
            |report| {
                assert_eq!(report.status, Status::BudgetExhausted);
                assert!(report.first_parameter_factor.is_empty());
                assert!(report.second_parameter_factor.is_empty());
                assert!(report.reduced_equations.is_none());
            },
        )
    };
    assert_eq!(extract(&supports()).status, Status::Primitive);
    let equations = pair();
    for (k, second) in [(0, residual(0)[1].clone()), (2, equations[1].clone())] {
        let report = extract(&[equations[0].clone(), second]);
        assert_eq!(report.status, Status::Reduced);
        assert_eq!(report.first_parameter_factor, ints(&[-2, 1]));
        assert_eq!(report.second_parameter_factor, ints(&[3, 1]));
        assert_eq!(report.reduced_equations, Some(residual(k)));
    }
    let field = axis_equations(&Real::from(2).sqrt().unwrap());
    assert_eq!(extract(&field).status, Status::Reduced);
    let answer = cancel_each(
        || {
            extract_bivariate_axis_components(&equations)
                .map(|v| v.map(|c| (c.supports, c.residual_equations)))
        },
        |answer| {
            assert_eq!(
                answer,
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            )
        },
    );
    assert_eq!(
        answer,
        Classification::Decided(Some((supports().to_vec(), residual(2))))
    );
}

/// Exclude roots on the closed box. The right endpoint t=2 and the
/// double interior root of (2t−1)² both prevent removal. A singleton
/// must also exclude roots, and reversing either interval invalidates the proof.
#[test]
fn closed_box_saturation() {
    let zero = Real::zero();
    let one = Real::one();
    let check = |equations: &[BivariatePolynomial; 2], end: &Real| {
        cancel_each(
            || saturate_rootless_bivariate_axis_factors(equations, [[&zero, end]; 2]),
            |answer| {
                assert_eq!(
                    answer,
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                )
            },
        )
    };
    assert_eq!(
        check(&pair(), &one),
        Classification::Decided(Some(residual(2)))
    );
    assert_eq!(
        check(&pair(), &Real::from(2)),
        Classification::Decided(None)
    );
    let repeated = BivariatePolynomial::new(vec![ints(&[1]), ints(&[-4]), ints(&[4])]);
    assert_eq!(
        check(&[repeated.clone(), repeated], &one),
        Classification::Decided(None)
    );
    let field = axis_equations(&Real::from(2).sqrt().unwrap());
    let expected = [1, 2].map(|a| BivariatePolynomial::new(vec![ints(&[a, 1])]));
    assert_eq!(check(&field, &one), Classification::Decided(Some(expected)));

    let equations = pair();
    let singleton = [&zero, &zero];
    let root = Real::from(-3);
    let reduce = |bounds| saturate_rootless_bivariate_axis_factors(&equations, bounds);
    assert_eq!(
        reduce([singleton; 2]),
        Classification::Decided(Some(residual(2)))
    );
    for bounds in [
        [singleton, [&root, &root]],
        [singleton, [&root, &one]],
        [singleton, [&one, &zero]],
        [[&one, &zero], singleton],
    ] {
        assert_eq!(reduce(bounds), Classification::Decided(None));
    }
}

/// Check monic normalization, constant and zero shortcuts, trial division
/// and the relatively prime case independently of the outer scope's error.
#[test]
fn gcd_publication() {
    let [p, _] = pair();
    let [x, y] = supports();
    let [one, zero] = residual(0);
    let constant = BivariatePolynomial::new(vec![ints(&[3])]);
    for (a, b, expected) in [
        (&x, &constant, &one),
        (&zero, &p, &p),
        (&x, &y, &one),
        (&p, &x, &x),
    ] {
        let answer = cancel_each(
            || bivariate_polynomial_gcd(a, b, Default::default()),
            |answer| assert_eq!(answer, Err(BivariateTopologyError::BudgetExhausted)),
        );
        assert_eq!(&answer.unwrap(), expected);
    }
}
