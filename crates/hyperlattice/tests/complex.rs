//! Complex arithmetic, unresolved divisor and display regressions.
//!
//! Expectations use scalar formulas or exact literal values; these checks cover the
//! listed fixtures and ownership forms, not every symbolic representation or domain.

/// Shared exact-rational fixture constructors used by these tests.
mod common;

use common::{frac, r, unknown_zero};
use hyperlattice::{Complex, Problem, Real};

/// Check the BitXor power alias sends i squared to exact -1+0i.
#[test]
fn complex_i_squared() {
    assert_eq!((Complex::i() ^ 2).unwrap(), Complex::new(r(-1), r(0)));
}

/// Check all four ownership forms against the scalar ac-bd/ad+bc formulas for one rational fixture; structural equality suffices for these exact components.
#[test]
fn complex_multiplication_preserves_exact_components_for_all_ownership_forms() {
    let lhs = Complex::new(frac(3, 7), frac(-5, 11));
    let rhs = Complex::new(frac(13, 17), frac(19, 23));
    let expected = Complex::new(
        &lhs.re * &rhs.re - &lhs.im * &rhs.im,
        &lhs.re * &rhs.im + &lhs.im * &rhs.re,
    );

    assert_eq!(lhs.clone() * rhs.clone(), expected);
    assert_eq!(lhs.clone() * &rhs, expected);
    assert_eq!(&lhs * rhs.clone(), expected);
    assert_eq!(&lhs * &rhs, expected);
}

/// Check four division ownership forms and checked division against the conjugate/norm scalar formulas for one nonzero rational divisor.
#[test]
fn complex_division_preserves_exact_components_for_all_ownership_forms() {
    let lhs = Complex::new(frac(3, 7), frac(-5, 11));
    let rhs = Complex::new(frac(13, 17), frac(19, 23));
    let denominator = &rhs.re * &rhs.re + &rhs.im * &rhs.im;
    let expected = Complex::new(
        (((&lhs.re * &rhs.re) + (&lhs.im * &rhs.im)) / &denominator).unwrap(),
        (((&lhs.im * &rhs.re) - (&lhs.re * &rhs.im)) / &denominator).unwrap(),
    );

    assert_eq!((lhs.clone() / rhs.clone()).unwrap(), expected);
    assert_eq!((lhs.clone() / &rhs).unwrap(), expected);
    assert_eq!((&lhs / rhs.clone()).unwrap(), expected);
    assert_eq!((&lhs / &rhs).unwrap(), expected);
    assert_eq!(lhs.div_checked(rhs).unwrap(), expected);
}

/// Check exponent −1 and reciprocal on 3+4i against (3−4i)/25.
#[test]
fn complex_negative_one_power_uses_reciprocal_semantics() {
    let value = Complex::new(r(3), r(4));
    let expected = Complex::new(frac(3, 25), frac(-4, 25));
    assert_eq!(value.clone().powi(-1).unwrap(), expected);
    assert_eq!(value.clone().powi_checked(-1).unwrap(), expected);
    assert_eq!(value.clone().powi(-1).unwrap(), value.reciprocal().unwrap());
}

/// The fourth roots of unity stay small through all 64 exponent bits.
/// The least signed exponent is a multiple of four, its successor has
/// residue one and the largest signed exponent has residue three.
#[test]
fn powers_of_i_cover_the_signed_exponent_limits() {
    for (exponent, expected) in [
        (i64::MIN, Complex::one()),
        (i64::MIN + 1, Complex::i()),
        (i64::MAX, -Complex::i()),
    ] {
        assert_eq!(Complex::i().powi(exponent).unwrap(), expected);
        assert_eq!(Complex::i().powi_checked(exponent).unwrap(), expected);
        assert_eq!((Complex::i() ^ exponent).unwrap(), expected);
    }
    assert_eq!(Complex::zero().powi(i64::MIN), Err(Problem::DivideByZero));
    assert_eq!(
        Complex::zero().powi_checked(i64::MIN),
        Err(Problem::DivideByZero)
    );
}

/// Check default rational and alternate decimal spelling for 1/2+2i; does not establish forwarding of outer width/precision flags.
#[test]
fn complex_display_forwards_real_formatting() {
    let value = Complex::new(frac(1, 2), r(2));

    assert_eq!(format!("{value}"), "(1/2 + 2i)");
    assert_eq!(format!("{value:#}"), "(0.5 + 2i)");
}

/// Check selected ordinary/checked zero-divisor errors, checked zero-to-zero power, and exact division by real two; unknown-zero cases are not covered here.
#[test]
fn checked_complex_operations_reject_zero_denominators() {
    let value = Complex::new(r(3), r(4));
    let zero_complex: Complex = Complex::zero();

    assert_eq!(
        zero_complex.clone().reciprocal(),
        Err(Problem::DivideByZero)
    );
    assert_eq!(
        value.clone() / zero_complex.clone(),
        Err(Problem::DivideByZero)
    );
    assert_eq!(value.clone() / Real::zero(), Err(Problem::DivideByZero));
    assert_eq!(zero_complex.clone().powi(-1), Err(Problem::DivideByZero));
    assert_eq!(
        zero_complex.clone().powi_checked(0),
        Err(Problem::NotANumber)
    );
    assert_eq!(
        zero_complex.reciprocal_checked(),
        Err(Problem::DivideByZero)
    );
    assert_eq!(
        value.clone().div_real_checked(Real::zero()),
        Err(Problem::DivideByZero)
    );
    assert_eq!(
        value.div_real_checked(r(2)).unwrap(),
        Complex::new(frac(3, 2), frac(2, 1))
    );
}

/// A fresh sine difference is nonzero but lacks a cheap sign certificate.
/// Checked operations must distinguish this state from an exact zero denominator.
/// At exponent zero a known nonzero imaginary component suffices on its own.
#[test]
fn checked_complex_operations_preserve_unknown_zero() {
    let unresolved = Complex::new(unknown_zero(), r(0));
    assert_eq!(
        unresolved.clone().powi_checked(0),
        Err(Problem::UnknownZero)
    );
    assert_eq!(
        unresolved.clone().powi_checked(-1),
        Err(Problem::UnknownZero)
    );
    assert_eq!(
        unresolved.clone().reciprocal_checked(),
        Err(Problem::UnknownZero)
    );
    assert_eq!(
        Complex::one().div_checked(unresolved),
        Err(Problem::UnknownZero)
    );
    assert_eq!(
        Complex::one().div_real_checked(unknown_zero()),
        Err(Problem::UnknownZero)
    );
    assert_eq!(
        Complex::one().div_checked(Complex::zero()),
        Err(Problem::DivideByZero)
    );
    assert_eq!(
        Complex::new(unknown_zero(), r(1)).powi_checked(0),
        Ok(Complex::one())
    );
}
