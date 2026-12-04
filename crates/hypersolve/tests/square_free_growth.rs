//! Primitive square-free reduction of a heavily repeated, rationally scaled polynomial.

use hyperreal::{Rational, Real};
use hypersolve::{PredicatePolicy, square_free_part};
use num::BigInt;

/// Expand two distinct primitive linear factors of multiplicities twelve and eight,
/// then compare all three coefficients with the independently signed primitive product.
#[test]
fn wide_repeated_factors_preserve_the_exact_square_free_scale() {
    let b = (BigInt::from(1) << 128_usize) + 13_u8;
    let a = -(&b * 2_u8) + 1_u8;
    let d = (BigInt::from(1) << 96_usize) + 19_u8;
    let c = &d + 7_u8;
    let mut polynomial = vec![BigInt::from(1)];
    for (constant, linear, multiplicity) in [(&a, &b, 12), (&c, &d, 8)] {
        for _ in 0..multiplicity {
            let mut product = vec![BigInt::from(0); polynomial.len() + 1];
            for (power, coefficient) in polynomial.iter().enumerate() {
                product[power] += coefficient * constant;
                product[power + 1] += coefficient * linear;
            }
            polynomial = product;
        }
    }
    // A negative rational scale must not survive into the primitive result.
    let scale = Rational::fraction(-5, 7).unwrap();
    let input: Vec<_> = polynomial
        .into_iter()
        .map(|coefficient| Real::new(Rational::from_bigint(coefficient) * &scale))
        .collect();
    // Rational input discards its common denominator and integer content, so
    // the square-free part is the primitive product of the two distinct
    // factors. It keeps the sign of the input's negative leading coefficient.
    let expected = [&a * &c, &a * &d + &b * &c, &b * &d]
        .into_iter()
        .map(|coefficient| Real::new(Rational::from_bigint(-coefficient)))
        .collect::<Vec<_>>();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let reduced = square_free_part(input.clone(), policy).unwrap();
        assert_eq!(reduced, expected);
        assert_eq!(square_free_part(reduced, policy).as_ref(), Some(&expected));
    }
}
