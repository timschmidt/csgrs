//! Regression witnesses for sound immediate equality of exact scalars.
//!
//! Rational cases compare against independent BigRational arithmetic. A symbolic
//! trigonometric identity checks that changing refinement precision never turns
//! unresolved equality into a false inequality. These finite tests exercise the
//! cheap query and shared caches; they do not make it a complete equality solver.

use super::Real;
use crate::Rational;
use num::{BigInt, BigRational, One};

/// Compare every returned rational equality decision with an independent fraction oracle.
///
/// Build 75 small signed fractions and nine positive wide fractions at 129, 521
/// and 4097 bit shifts, then examine all 84-by-84 ordered pairs. Every `Some`
/// answer must agree with BigRational equality and with the reversed query.
/// Unknown answers are allowed, but at least 5625 pairs must be decided overall;
/// this aggregate lower bound does not assert that every small pair was decided.
/// Construction failures and mismatches panic. The corpus is finite, with no
/// claim of universal equality completeness or measured performance bounds.
#[test]
fn immediate_rational_equality_matches_an_independent_fraction_oracle() {
    let mut values = Vec::new();
    for n in -7..=7 {
        for d in [1, 2, 3, 7, 11] {
            values.push((
                Real::new(Rational::fraction(n, d).unwrap()),
                BigRational::new(BigInt::from(n), BigInt::from(d)),
            ));
        }
    }
    for bits in [129_usize, 521, 4097] {
        let wide = BigInt::one() << bits;
        for offset in [1, 3, 7] {
            let n: BigInt = &wide + offset;
            let d: BigInt = &wide + 11;
            values.push((
                Real::new(
                    Rational::from_bigint_fraction(n.clone(), d.magnitude().clone()).unwrap(),
                ),
                BigRational::new(n, d),
            ));
        }
    }
    let mut decided = 0;
    for (left, a) in &values {
        for (right, b) in &values {
            if let Some(equal) = left.immediate_equality(right) {
                assert_eq!(equal, a == b);
                assert_eq!(right.immediate_equality(left), Some(equal));
                decided += 1;
            }
        }
    }
    assert!(
        decided >= 75 * 75,
        "the bounded integer/fraction domain must decide"
    );
}

/// Keep `sin(e)^2 + cos(e)^2 - 1` from being declared unequal to exact zero.
///
/// Warm the same expression's certified interval caches at binary precisions
/// -8, -128, -16 and -96, then reject `Some(false)` in both query directions.
/// `None` and `Some(true)` are both admissible: this fixture checks soundness,
/// not mandatory discovery of the identity. Missing intervals and contradictions
/// panic. The precision sequence exercises cache reuse, not a total resource bound.
#[test]
fn immediate_equality_does_not_turn_symbolic_uncertainty_into_inequality() {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let zero = &sine * &sine + &cosine * &cosine - Real::one();
    let origin = Real::zero();
    for precision in [-8, -128, -16, -96] {
        zero.certified_rational_interval(precision).unwrap();
        assert_ne!(zero.immediate_equality(&origin), Some(false));
        assert_ne!(origin.immediate_equality(&zero), Some(false));
    }
}
