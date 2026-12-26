//! One-sided coprimality certificates over the rationals and selected algebraic extensions.
//!
//! The extension filter tests the resultant against the entire defining
//! polynomial, including its other factors. A shared factor on another
//! sheet can prevent certification. The caller then uses its selected root.
//! Vector reservations are checked. Scalar residues and integer arithmetic
//! can allocate separately.
//!
//! A subresultant chain decides whether two polynomials share a factor, but
//! its exact rational coefficients can grow far beyond the size of the inputs.
//! Reduction modulo a prime `p` is a cheap one-sided certificate: when `p`
//! divides no denominator and neither leading numerator, every common factor
//! over the rationals survives reduction with its degree intact (Gauss's
//! lemma), so a constant gcd modulo `p` proves the inputs coprime. A
//! nonconstant modular gcd is only evidence, since an unlucky prime can divide
//! the resultant.

use std::collections::TryReserveError;

use crate::integer_interpolation::reserved_row;
use hyperreal::{Rational, Real};
use num::{BigUint, ToPrimitive};

/// Large primes below `2^61`, chosen independently of any input.
const PRIMES: [u64; 4] = [
    2_305_843_009_213_693_951,
    2_305_843_009_213_693_921,
    2_305_843_009_213_693_907,
    2_305_843_009_213_693_669,
];

/// Outcome of a modular coprimality test.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ModularCoprimality {
    /// Two nonzero inputs have a constant operand or a constant GCD at a good prime.
    Coprime,
    /// At least one prime preserved both degrees, and every such trial found a
    /// nonconstant gcd. The exact gcd over the rationals remains unknown.
    CommonFactorLikely,
    /// A coefficient lacks a stored rational value, a polynomial is zero
    /// or every prime loses a degree or denominator. No conclusion.
    Inconclusive,
    /// A coefficient or residue row could not be reserved. Retry with
    /// both original polynomials after restoring storage.
    StorageUnavailable,
}

/// Tests two polynomials, given by coefficients in ascending powers, for a
/// nonconstant common factor modulo several fixed primes.
///
/// High exact zeros are ignored. Zero polynomials and coefficients
/// without stored rational values give `Inconclusive`. Only
/// [`ModularCoprimality::Coprime`] is a certificate. A refused row
/// gives [`ModularCoprimality::StorageUnavailable`] even if an earlier
/// prime suggested a common factor.
pub fn univariate_polynomials_modular_coprimality(
    first: &[Real],
    second: &[Real],
) -> ModularCoprimality {
    let Ok(first) = exact_trimmed(first) else {
        return ModularCoprimality::StorageUnavailable;
    };
    let Ok(second) = exact_trimmed(second) else {
        return ModularCoprimality::StorageUnavailable;
    };
    let (Some(first), Some(second)) = (first, second) else {
        return ModularCoprimality::Inconclusive;
    };
    if first.is_empty() || second.is_empty() {
        return ModularCoprimality::Inconclusive;
    }
    if first.len() == 1 || second.len() == 1 {
        // A nonzero constant shares no nonconstant factor.
        return ModularCoprimality::Coprime;
    }
    let mut good_primes = 0;
    for prime in PRIMES {
        let Ok(first) = reduce_all(&first, prime) else {
            return ModularCoprimality::StorageUnavailable;
        };
        let Ok(second) = reduce_all(&second, prime) else {
            return ModularCoprimality::StorageUnavailable;
        };
        let (Some(first), Some(second)) = (first, second) else {
            continue;
        };
        if first.last() == Some(&0) || second.last() == Some(&0) {
            continue;
        }
        good_primes += 1;
        if gcd_degree(first, second, prime) == 0 {
            return ModularCoprimality::Coprime;
        }
    }
    if good_primes == 0 {
        ModularCoprimality::Inconclusive
    } else {
        ModularCoprimality::CommonFactorLikely
    }
}

/// Certifies that two polynomials in `y` over `Q(alpha)` share no nonconstant
/// factor, where `alpha` is a root of `defining` (ascending exact rationals),
/// which need not be irreducible.
///
/// Coefficients are polynomials in `alpha` (ascending exact rationals). Let
/// `R(x) = Res_y(A, B)` and `m1` the minimal polynomial of `alpha`, a primitive
/// factor of `defining`. A common factor forces `R(alpha) = 0`, so `m1 | R`.
/// For a prime `p` dividing no denominator nor the leading coefficient of
/// `defining`, and with neither leading coefficient in `y` vanishing modulo
/// `p`, reduction commutes with the resultant and Gauss's lemma keeps
/// `m1 mod p` a nonconstant common divisor of `R mod p` and `defining mod p`.
/// A constant `gcd(R mod p, defining mod p)` therefore proves coprimality.
/// `R mod p` is interpolated from univariate resultants at sample points
/// where both leading coefficients survive. `false` is not a certificate of
/// a common factor. Borrow each coefficient in ascending order.
/// Refused views, modular images or interpolation rows stop the filter
/// before another prime or a selected-field calculation is attempted.
pub(crate) fn algebraic_extension_polynomials_certainly_coprime<'a>(
    first: impl ExactSizeIterator<Item = &'a [Real]>,
    second: impl ExactSizeIterator<Item = &'a [Real]>,
    defining: &[Real],
) -> Result<bool, TryReserveError> {
    let (Some(first), Some(second), Some(defining)) = (
        exact_nested(first)?,
        exact_nested(second)?,
        exact_trimmed(defining)?,
    ) else {
        return Ok(false);
    };
    if defining.len() < 2 || first.len() < 2 || second.len() < 2 {
        return Ok(false);
    }
    let x_degree = |polynomial: &[Vec<&Rational>]| {
        polynomial
            .iter()
            .map(|coefficient| coefficient.len().saturating_sub(1))
            .max()
            .unwrap_or(0)
    };
    // deg_x Res_y(A, B) <= deg_y(A) deg_x(B) + deg_y(B) deg_x(A).
    let Some(degree_bound) = (first.len() - 1)
        .checked_mul(x_degree(&second))
        .and_then(|left| {
            (second.len() - 1)
                .checked_mul(x_degree(&first))?
                .checked_add(left)
        })
    else {
        return Ok(false);
    };
    for prime in SMALL_PRIMES {
        let Some(defining) = reduce_all(&defining, prime)? else {
            continue;
        };
        if *defining.last().expect("nonconstant defining polynomial") == 0 {
            continue;
        }
        let (Some(first), Some(second)) = (
            reduce_nested(&first, prime)?,
            reduce_nested(&second, prime)?,
        ) else {
            continue;
        };
        if first.last().is_none_or(|lead| lead.iter().all(|&c| c == 0))
            || second
                .last()
                .is_none_or(|lead| lead.iter().all(|&c| c == 0))
        {
            continue;
        }
        let Some(resultant) = interpolated_resultant(&first, &second, degree_bound, prime)? else {
            continue;
        };
        if resultant.iter().all(|&c| c == 0) {
            // Zero modulo p: either a genuine common factor or an unlucky
            // prime; neither certifies coprimality.
            continue;
        }
        if gcd_degree(resultant, defining, prime) == 0 {
            return Ok(true);
        }
    }
    Ok(false)
}

/// `Res_y(A, B) mod p` as a polynomial in `x`, interpolated from exact
/// univariate resultants at points where both leading coefficients
/// survive. Too few distinct points declines this prime. Keep the
/// sample table and both evaluation rows across the whole scan.
fn interpolated_resultant(
    first: &[Vec<u64>],
    second: &[Vec<u64>],
    degree_bound: usize,
    prime: u64,
) -> Result<Option<Vec<u64>>, TryReserveError> {
    let (Some(first_lead), Some(second_lead)) = (first.last(), second.last()) else {
        return Ok(None);
    };
    if !matches!(u64::try_from(degree_bound), Ok(degree) if degree < prime) {
        return Ok(None);
    }
    let Some(count) = degree_bound.checked_add(1) else {
        return Ok(None);
    };
    let mut points = reserved_row(count)?;
    let mut a = reserved_row(first.len())?;
    let mut b = reserved_row(second.len())?;
    for value in 0..prime {
        if evaluate(first_lead, value, prime) == 0 || evaluate(second_lead, value, prime) == 0 {
            continue;
        }
        a.clear();
        b.clear();
        a.extend(first.iter().map(|row| evaluate(row, value, prime)));
        b.extend(second.iter().map(|row| evaluate(row, value, prime)));
        points.push((value, univariate_resultant(&mut a, &mut b, prime)));
        if points.len() > degree_bound {
            return interpolate(&points, prime).map(Some);
        }
    }
    Ok(None)
}

/// Resultant of two univariate polynomials with nonzero leading
/// coefficients over the prime field, by the Euclidean recurrence
/// `Res(a, b) = (-1)^(deg a deg b) lc(b)^(deg a - deg r) Res(b, a mod b)`.
/// Reduce the two owned buffers in place. The caller can refill both
/// at the next point without resizing either one.
fn univariate_resultant<'a>(
    mut first: &'a mut Vec<u64>,
    mut second: &'a mut Vec<u64>,
    prime: u64,
) -> u64 {
    let mut result = 1_u64;
    loop {
        trim(first);
        trim(second);
        if first.is_empty() || second.is_empty() {
            return 0;
        }
        let first_degree = first.len() - 1;
        let second_degree = second.len() - 1;
        if second_degree == 0 {
            return mul(result, power(second[0], first_degree as u64, prime), prime);
        }
        remainder(first, second, prime);
        if first.is_empty() {
            return 0;
        }
        let remainder_degree = first.len() - 1;
        if first_degree % 2 == 1 && second_degree % 2 == 1 {
            result = (prime - result) % prime;
        }
        result = mul(
            result,
            power(
                *second.last().expect("nonzero divisor"),
                (first_degree - remainder_degree) as u64,
                prime,
            ),
            prime,
        );
        std::mem::swap(&mut first, &mut second);
    }
}

/// Euclidean remainder over the prime field. The divisor must have a nonzero last coefficient.
fn remainder(left: &mut Vec<u64>, divisor: &[u64], prime: u64) {
    let lead_inverse = inverse(*divisor.last().expect("nonzero divisor"), prime);
    while left.len() >= divisor.len() {
        let factor = mul(
            *left.last().expect("nonempty dividend"),
            lead_inverse,
            prime,
        );
        let shift = left.len() - divisor.len();
        for (index, coefficient) in divisor.iter().enumerate() {
            let term = mul(factor, *coefficient, prime);
            let slot = &mut left[shift + index];
            *slot = (*slot + prime - term) % prime;
        }
        trim(left);
        if left.is_empty() {
            break;
        }
    }
}

/// Raise a residue to an unsigned power modulo the prime by repeated squaring.
fn power(mut base: u64, mut exponent: u64, prime: u64) -> u64 {
    let mut result = 1;
    while exponent > 0 {
        if exponent & 1 == 1 {
            result = mul(result, base, prime);
        }
        base = mul(base, base, prime);
        exponent >>= 1;
    }
    result
}

/// Newton interpolation at distinct points. Overwrite divided differences
/// with ascending monomial coefficients. At step i the suffix starting
/// at i + 1 already holds the expansion for the remaining points.
fn interpolate(points: &[(u64, u64)], prime: u64) -> Result<Vec<u64>, TryReserveError> {
    let count = points.len();
    let mut row = reserved_row(count)?;
    row.extend(points.iter().map(|&(_, value)| value));
    for level in 1..count {
        for index in (level..count).rev() {
            let numerator = (row[index] + prime - row[index - 1]) % prime;
            let denominator = (points[index].0 + prime - points[index - level].0) % prime;
            row[index] = mul(numerator, inverse(denominator, prime), prime);
        }
    }
    // Add the next constant to (x - root) times the suffix. A forward
    // traversal reads each higher coefficient before overwriting it.
    for index in (0..count).rev() {
        for power in index..count - 1 {
            row[power] = (row[power] + prime - mul(row[power + 1], points[index].0, prime)) % prime;
        }
    }
    Ok(row)
}

/// Prime fields used to interpolate the resultant while preserving both input degrees.
const SMALL_PRIMES: [u64; 8] = [
    32_749, 32_719, 32_717, 32_713, 32_707, 32_693, 32_687, 32_653,
];

/// Borrow the rational coefficients of each power of y, trimming zeros in x independently.
fn exact_nested<'a>(
    polynomial: impl ExactSizeIterator<Item = &'a [Real]>,
) -> Result<Option<Vec<Vec<&'a Rational>>>, TryReserveError> {
    let mut rows = reserved_row(polynomial.len())?;
    for coefficient in polynomial {
        let Some(row) = exact_trimmed(coefficient)? else {
            return Ok(None);
        };
        rows.push(row);
    }
    Ok(Some(rows))
}

/// Reduce signed rationals without trimming. A vanishing denominator
/// rejects this prime. The caller tests any required leading powers.
fn reduce_all(coefficients: &[&Rational], prime: u64) -> Result<Option<Vec<u64>>, TryReserveError> {
    let mut reduced = reserved_row(coefficients.len())?;
    for coefficient in coefficients {
        let denominator = residue(coefficient.denominator(), prime);
        if denominator == 0 {
            return Ok(None);
        }
        let mut value = mul(
            residue(coefficient.numerator(), prime),
            inverse(denominator, prime),
            prime,
        );
        if coefficient.is_negative() && value != 0 {
            value = prime - value;
        }
        reduced.push(value);
    }
    Ok(Some(reduced))
}

/// Reduce each coefficient polynomial in x and preserve its position among the powers of y.
fn reduce_nested(
    polynomial: &[Vec<&Rational>],
    prime: u64,
) -> Result<Option<Vec<Vec<u64>>>, TryReserveError> {
    let mut rows = reserved_row(polynomial.len())?;
    for coefficient in polynomial {
        let Some(row) = reduce_all(coefficient, prime)? else {
            return Ok(None);
        };
        rows.push(row);
    }
    Ok(Some(rows))
}

/// Evaluate ascending coefficients in the prime field by descending Horner steps.
fn evaluate(coefficients: &[u64], at: u64, prime: u64) -> u64 {
    coefficients
        .iter()
        .rev()
        .fold(0, |accumulator, &coefficient| {
            (mul(accumulator, at, prime) + coefficient) % prime
        })
}

/// Borrow stored rational coefficients and drop trailing exact zeros. A nonrational entry declines the filter.
fn exact_trimmed(coefficients: &[Real]) -> Result<Option<Vec<&Rational>>, TryReserveError> {
    let mut exact = reserved_row(coefficients.len())?;
    for coefficient in coefficients {
        let Some(value) = coefficient.exact_rational_ref() else {
            return Ok(None);
        };
        exact.push(value);
    }
    while exact
        .last()
        .is_some_and(|coefficient| coefficient.is_zero())
    {
        exact.pop();
    }
    Ok(Some(exact))
}

/// Reduce a magnitude exactly. A one-word coefficient needs no
/// temporary integer. Larger values keep every limb until reduction.
fn residue(value: &BigUint, prime: u64) -> u64 {
    if let Some(word) = value.to_u64() {
        return word % prime;
    }
    (value % prime)
        .to_u64()
        .expect("a residue is below its u64 modulus")
}

/// Multiply residues in a double-width accumulator before reducing to the prime field.
fn mul(left: u64, right: u64, prime: u64) -> u64 {
    ((u128::from(left) * u128::from(right)) % u128::from(prime)) as u64
}

/// Invert a nonzero residue by Fermat’s little theorem. One is its
/// own inverse, including for the denominator of every integer.
fn inverse(value: u64, prime: u64) -> u64 {
    if value == 1 {
        return 1;
    }
    power(value, prime - 2, prime)
}

/// Remove high zero coefficients in place. The zero polynomial becomes empty.
fn trim(polynomial: &mut Vec<u64>) {
    while polynomial.last() == Some(&0) {
        polynomial.pop();
    }
}

/// Degree of the monic gcd over the prime field, by the Euclidean algorithm.
fn gcd_degree(mut left: Vec<u64>, mut right: Vec<u64>, prime: u64) -> usize {
    trim(&mut left);
    trim(&mut right);
    while !right.is_empty() {
        remainder(&mut left, &right, prime);
        std::mem::swap(&mut left, &mut right);
    }
    left.len().saturating_sub(1)
}

/// Coprimality witnesses over the rationals and selected algebraic extensions.
#[cfg(test)]
mod tests {
    use super::*;

    /// Build ascending exact integer coefficients for a test polynomial.
    fn polynomial(coefficients: &[i64]) -> Vec<Real> {
        coefficients
            .iter()
            .map(|&value| Real::from(value))
            .collect()
    }

    /// Over F₃ the resultant of y − x and y + 1 is x + 1. The three field
    /// elements suffice for a quadratic bound, and a fourth distinct sample cannot exist.
    #[test]
    fn interpolation_requires_enough_distinct_field_elements() {
        let first = [vec![0, 2], vec![1]];
        let second = [vec![1], vec![1]];
        assert_eq!(
            interpolated_resultant(&first, &second, 2, 3).unwrap(),
            Some(vec![1, 1, 0])
        );
        for bound in [3, usize::MAX] {
            assert_eq!(
                interpolated_resultant(&first, &second, bound, 3).unwrap(),
                None
            );
        }
    }

    /// Reconstruct every monomial on reordered, nonconsecutive samples.
    /// A linear combination then follows by linearity over the field.
    #[test]
    fn interpolation_preserves_each_power_on_permuted_points() {
        let prime = 17;
        for count in 1..=17 {
            for power in 0..count {
                let points = (0..count)
                    .map(|i| {
                        let x = (5 * i as u64 + 3) % prime;
                        let value = (0..power).fold(1, |y, _| y * x % prime);
                        (x, value)
                    })
                    .collect::<Vec<_>>();
                let mut expected = vec![0; count];
                expected[power] = 1;
                assert_eq!(interpolate(&points, prime).unwrap(), expected);
            }
        }
    }

    /// At x = 0 the degree of xy − 1 drops. On the other samples
    /// Res(xy − 1, y³ + 2y + 3) = 1 + 2x² + 3x³. Swapping odd
    /// degrees changes the sign. A shared factor gives the zero row.
    #[test]
    fn resultant_reuses_rows_after_excluded_points_and_degree_swaps() {
        let a = [vec![6], vec![0, 1]];
        let b = [vec![3], vec![2], vec![], vec![1]];
        assert_eq!(
            interpolated_resultant(&a, &b, 3, 7).unwrap(),
            Some(vec![1, 0, 2, 3])
        );
        assert_eq!(
            interpolated_resultant(&b, &a, 3, 7).unwrap(),
            Some(vec![6, 0, 5, 4])
        );
        assert_eq!(
            interpolated_resultant(&a, &a, 2, 7).unwrap(),
            Some(vec![0, 0, 0])
        );
        assert_eq!(interpolated_resultant(&a, &b, 6, 7).unwrap(), None);
    }

    /// At x = 1, both polynomials have a factor y. Their resultant has degree
    /// 2^32 in x, which would alias a constant if its interpolation bound wrapped.
    #[cfg(target_pointer_width = "32")]
    #[test]
    fn extension_resultant_degree_does_not_wrap_to_a_constant() {
        let degree = 1 << 16;
        let mut first = vec![Vec::new(); degree + 1];
        first[degree] = polynomial(&[1]);
        let mut constant = vec![Real::zero(); degree + 1];
        constant[0] = Real::from(-1);
        constant[degree] = Real::one();
        let second = [constant, polynomial(&[1])];
        assert!(
            !algebraic_extension_polynomials_certainly_coprime(
                first.iter().map(Vec::as_slice),
                second.iter().map(Vec::as_slice),
                &polynomial(&[-1, 1]),
            )
            .unwrap()
        );
    }

    /// At the word boundary, use the independent identity 2⁶⁴ ≡ 8
    /// modulo 2⁶¹ − 1. Keep both the high and low limbs in a mixed input.
    #[test]
    fn residues_preserve_the_word_boundary_and_wide_coefficients() {
        let prime = PRIMES[0];
        let word = BigUint::from(u64::MAX);
        let carry = &word + 1u8;
        assert_eq!(residue(&BigUint::from(0u8), prime), 0);
        assert_eq!(residue(&word, prime), 7);
        assert_eq!(residue(&carry, prime), 8);
        assert_eq!(residue(&((&carry << 64usize) + word), prime), 71);
        assert_eq!(inverse(1, prime), 1);
        assert_eq!(inverse(2, prime), 1 << 60);
    }

    /// Quadratics with disjoint rational roots admit a modular coprimality proof.
    #[test]
    fn distinct_linear_factors_are_certified_coprime() {
        // (x - 1)(x - 2) and (x - 3)(x + 5)
        assert_eq!(
            univariate_polynomials_modular_coprimality(
                &polynomial(&[2, -3, 1]),
                &polynomial(&[-15, 2, 1]),
            ),
            ModularCoprimality::Coprime
        );
    }

    /// Scaling by one third preserves a common rational factor at every good prime.
    #[test]
    fn a_shared_factor_is_never_certified_coprime() {
        // (x - 1)(x - 2) and (x - 1)(x + 7), with rational scaling.
        let second = polynomial(&[-7, 6, 1])
            .into_iter()
            .map(|value| (value / Real::from(3)).unwrap())
            .collect::<Vec<_>>();
        assert_eq!(
            univariate_polynomials_modular_coprimality(&polynomial(&[2, -3, 1]), &second),
            ModularCoprimality::CommonFactorLikely
        );
    }

    /// Both an irrational input and a padded zero polynomial decline the rational filter.
    #[test]
    fn irrational_or_zero_inputs_are_inconclusive() {
        let irrational = vec![Real::from(2).sqrt().unwrap(), Real::one()];
        assert_eq!(
            univariate_polynomials_modular_coprimality(&irrational, &polynomial(&[1, 1])),
            ModularCoprimality::Inconclusive
        );
        assert_eq!(
            univariate_polynomials_modular_coprimality(&polynomial(&[0, 0]), &polynomial(&[1, 1])),
            ModularCoprimality::Inconclusive
        );
    }

    /// Build the y-coefficients as polynomials in the extension generator.
    fn over_sqrt_two(coefficients: &[&[i64]]) -> Vec<Vec<Real>> {
        coefficients
            .iter()
            .map(|coefficient| polynomial(coefficient))
            .collect()
    }

    /// The two distinct conjugates of the square root of two define coprime linear factors.
    #[test]
    fn conjugate_linear_factors_over_sqrt_two_are_certified_coprime() {
        // y - alpha and y + alpha with alpha^2 = 2.
        assert!(
            algebraic_extension_polynomials_certainly_coprime(
                over_sqrt_two(&[&[0, -1], &[1]]).iter().map(Vec::as_slice),
                over_sqrt_two(&[&[0, 1], &[1]]).iter().map(Vec::as_slice),
                &polynomial(&[-2, 0, 1]),
            )
            .unwrap()
        );
    }

    /// A linear factor at the selected root must survive the extension-field filter.
    #[test]
    fn a_shared_extension_factor_is_never_certified_coprime() {
        // y - alpha divides y^2 - 2 over Q(sqrt 2).
        assert!(
            !algebraic_extension_polynomials_certainly_coprime(
                over_sqrt_two(&[&[0, -1], &[1]]).iter().map(Vec::as_slice),
                over_sqrt_two(&[&[-2], &[0], &[1]])
                    .iter()
                    .map(Vec::as_slice),
                &polynomial(&[-2, 0, 1]),
            )
            .unwrap()
        );
    }

    /// Check common and disjoint fibers across both factors of a reducible defining polynomial.
    #[test]
    fn a_reducible_defining_polynomial_never_certifies_a_shared_factor() {
        // defining = (x^2 - 2)(x - 3); if alpha = 3 then y - alpha and y - 3
        // share a factor. Specializing alpha to a root of x^2 - 2 modulo p
        // would wrongly certify them coprime; the resultant keeps x - 3.
        assert!(
            !algebraic_extension_polynomials_certainly_coprime(
                over_sqrt_two(&[&[0, -1], &[1]]).iter().map(Vec::as_slice),
                over_sqrt_two(&[&[-3], &[1]]).iter().map(Vec::as_slice),
                &polynomial(&[6, -2, -3, 1]),
            )
            .unwrap()
        );
        // Conjugate factors stay coprime at every root of that polynomial.
        assert!(
            algebraic_extension_polynomials_certainly_coprime(
                over_sqrt_two(&[&[0, -1], &[1]]).iter().map(Vec::as_slice),
                over_sqrt_two(&[&[0, 1], &[1]]).iter().map(Vec::as_slice),
                &polynomial(&[6, -2, -3, 1]),
            )
            .unwrap()
        );
    }

    /// A nonzero constant with a nonzero linear operand certifies coprimality directly.
    #[test]
    fn nonzero_constants_are_coprime_to_everything() {
        assert_eq!(
            univariate_polynomials_modular_coprimality(&polynomial(&[4]), &polynomial(&[0, 1])),
            ModularCoprimality::Coprime
        );
    }
}
