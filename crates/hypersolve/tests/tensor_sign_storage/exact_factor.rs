//! Cancel while discovering a factor, before a containing proof can mask the inner result.

use super::{cancel_each, cancel_row, ints, refuse_row};
use hyperreal::{Rational, Real};
use hypersolve::exact_factor::{
    bivariate_bilinear_factor_from_roots, bivariate_exact_square_root,
    exact_rational_polynomial_root,
};
use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
use hypersolve::{BivariatePolynomial as P, PolynomialProofError};

/// Inspect the proof before the outer scope can withhold its value.
fn cancelled<T>(answer: Result<Option<T>, PolynomialProofError>) {
    let Err(PolynomialProofError::BudgetExceeded(receipt)) = answer else {
        panic!("factor search lost cancellation");
    };
    assert_eq!(receipt.kind(), WorkKind::Cancellation);
}

/// The only real root of (3x−2)(x²+1) is 2/3.
#[test]
fn rational() {
    let row = ints(&[-2, 3, -2, 3]);
    let solve = || exact_rational_polynomial_root(&row);
    cancel_row::<Rational>(4, || {
        cancelled(solve());
    });
    assert_eq!(
        refuse_row::<Rational, _>(4, solve),
        Err(PolynomialProofError::StorageUnavailable)
    );
    assert_eq!(
        cancel_each(solve, cancelled).unwrap(),
        Some(super::support::q(2, 3))
    );
}

/// Reconstruct 1 + 2y + 3x from its square. Deny work at the
/// residual grid, then verify every recovered slot including xy.
#[test]
fn square() {
    let polynomial = square_input();
    let solve = || bivariate_exact_square_root(&polynomial);
    cancel_row::<Vec<Real>>(3, || {
        cancelled(solve());
    });
    assert_eq!(
        refuse_row::<Vec<Real>, _>(3, solve),
        Err(PolynomialProofError::StorageUnavailable)
    );
    let root = cancel_each(solve, cancelled).unwrap().unwrap();
    assert_eq!(root.coefficients, vec![ints(&[1, 2]), ints(&[3, 0])]);
    assert_eq!(root.product(&root).unwrap(), polynomial);
}

/// Coefficients of (1 + 2y + 3x)² by direct expansion.
fn square_input() -> P {
    P::new(vec![ints(&[1, 4, 4]), ints(&[6, 12, 0]), ints(&[9, 0, 0])])
}

/// Three samples of x = 1 + y must give the normalized factor 1 + y − x.
#[test]
fn bilinear() {
    let samples = [0, 1, 2].map(Real::from);
    let roots = [1, 2, 3].map(Real::from);
    let solve = || bivariate_bilinear_factor_from_roots(samples.each_ref(), roots.each_ref());
    cancel_row::<Vec<Real>>(2, || {
        cancelled(solve());
    });
    assert_eq!(
        refuse_row::<Vec<Real>, _>(2, solve),
        Err(PolynomialProofError::StorageUnavailable)
    );
    assert_eq!(
        cancel_each(solve, cancelled).unwrap().unwrap().coefficients,
        vec![ints(&[1, 1]), ints(&[-1])]
    );
}

/// A cancelled miss cannot be used as permission to try a different algorithm.
/// Even the zero square requires a completed output allocation.
#[test]
fn misses_and_zero() {
    let no_ratio = ints(&[-2, 0, 1]);
    let nonsquare = P::new(vec![ints(&[1, 0, 1])]);
    let zero = P::new(Vec::new());
    assert_eq!(
        cancel_each(|| exact_rational_polynomial_root(&no_ratio), cancelled),
        Ok(None)
    );
    assert_eq!(
        cancel_each(|| bivariate_exact_square_root(&nonsquare), cancelled),
        Ok(None)
    );
    let recovered = cancel_each(|| bivariate_exact_square_root(&zero), cancelled)
        .unwrap()
        .unwrap();
    assert_eq!(recovered.coefficients, vec![ints(&[0])]);
}

/// The search itself needs no promotions. A denied request that precedes
/// it must survive even if the input could be dismissed immediately.
#[test]
fn first_denial() {
    let row = ints(&[-2, 3, -2, 3]);
    let grid = square_input();
    let samples = [0, 1, 2].map(Real::from);
    let roots = [1, 2, 3].map(Real::from);
    let stopped = with_budget(WorkBudget::ZERO, || {
        let denial = consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
        let expected = PolynomialProofError::BudgetExceeded(denial);
        assert_eq!(exact_rational_polynomial_root(&[]), Err(expected));
        assert_eq!(bivariate_exact_square_root(&grid), Err(expected));
        assert_eq!(
            bivariate_bilinear_factor_from_roots(samples.each_ref(), roots.each_ref()),
            Err(expected)
        );
    });
    assert_eq!(
        stopped.result.unwrap_err().kind(),
        WorkKind::AlgebraicPromotion
    );
    let completed = with_budget(WorkBudget::ZERO, || {
        assert_eq!(
            exact_rational_polynomial_root(&row).unwrap(),
            Some(super::support::q(2, 3))
        );
        assert!(bivariate_exact_square_root(&grid).unwrap().is_some());
        assert!(
            bivariate_bilinear_factor_from_roots(samples.each_ref(), roots.each_ref())
                .unwrap()
                .is_some()
        );
    });
    completed.result.unwrap();
}
