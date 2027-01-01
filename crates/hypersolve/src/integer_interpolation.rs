//! Exact integer polynomial kernels for rational resultants, selected fields and root counts.
//!
//! Coefficients are stored in ascending powers. Quotients, modular products, inverses and
//! remainders restore the input scale. Root polynomials can discard positive rational
//! content, while a GCD also chooses a positive leading sign. Sturm rows retain their signs.
//! The modular routines propose candidates over small prime fields and replay the required
//! identities over the integers before returning a reconstructed GCD or inverse.

mod bivariate;
/// Supply signed subresultant rows of positively rescaled inputs until the callback stops.
pub(crate) use bivariate::rational_fiber_subresultants;

use std::collections::TryReserveError;

use hyperreal::{Rational, Real};
use num::{BigInt, Integer, One, Signed, Zero};

/// Clear denominators and divide out positive common content across stored rational coefficients.
/// Preserve sign, order and padding, including an empty slice. A coefficient outside the stored
/// rational representation declines this path.
pub(crate) fn primitive_integer_polynomial(polynomial: &[Real]) -> Option<Vec<Real>> {
    let rationals = polynomial
        .iter()
        .map(Real::exact_rational_ref)
        .collect::<Option<Vec<_>>>()?;
    Some(
        Rational::primitive_bigint_ratio(&rationals)
            .into_iter()
            .map(Rational::from_bigint)
            .map(Real::from)
            .collect(),
    )
}

/// Return the positive-leading primitive GCD over the rationals, using modular images followed by
/// a signed pseudo-remainder fallback. Two zero inputs give one zero coefficient.
/// Clear two rational rows, keeping storage failure separate from a field
/// coefficient. Only an inconclusive modular image permits the exact
/// pseudo-remainder fallback. Empty input represents the zero polynomial.
pub(crate) fn primitive_gcd_rows(
    left: &[Real],
    right: &[Real],
) -> Result<Option<Vec<Real>>, TryReserveError> {
    let Some(mut left) = trimmed_integer_row(left)? else {
        return Ok(None);
    };
    let Some(mut right) = trimmed_integer_row(right)? else {
        return Ok(None);
    };
    if left.len() < right.len() {
        std::mem::swap(&mut left, &mut right);
    }
    if let Some(gcd) = modular_integer_polynomial_gcd(&left, &right)? {
        return real_row(gcd).map(Some);
    }
    while !is_zero_integer_polynomial(&right) {
        let remainder = primitive_pseudo_remainder(left, &right);
        left = right;
        right = remainder;
    }
    real_row(primitive_integer_part(left)).map(Some)
}

/// Normalize one row and keep a single zero even for empty input.
/// A nonrational coefficient permits the general field algorithm.
fn trimmed_integer_row(row: &[Real]) -> Result<Option<Vec<BigInt>>, TryReserveError> {
    if row.is_empty() {
        return Ok(Some(trim_integer_polynomial(reserved_row(1)?)));
    }
    Ok(rational_integer_row(row)?.map(trim_integer_polynomial))
}

/// Divide primitive integer rows, then restore the ratio of the
/// original leading coefficients. A failed divisibility check or
/// nonrational entry declines this route. A refused input, quotient
/// or output row stops the proof before general field division.
pub(crate) fn rational_polynomial_exact_quotient(
    dividend: &[Real],
    divisor: &[Real],
) -> Result<Option<Vec<Real>>, TryReserveError> {
    let Some(first) = trimmed_integer_row(dividend)? else {
        return Ok(None);
    };
    let Some(second) = trimmed_integer_row(divisor)? else {
        return Ok(None);
    };
    let degree = first.len() - 1;
    let Some(quotient) = divide_integer_row(first, &second)? else {
        return Ok(None);
    };
    let mut output = reserved_row(quotient.len())?;
    if is_zero_integer_polynomial(&quotient) {
        output.push(Real::zero());
    } else {
        // Nonzero exact division requires nonempty rational inputs.
        let scale = dividend[degree]
            .exact_rational_ref()
            .expect("cleared dividend")
            / divisor[second.len() - 1]
                .exact_rational_ref()
                .expect("cleared divisor")
            / Rational::from_bigint(quotient[quotient.len() - 1].clone());
        output.extend(
            quotient
                .into_iter()
                .map(|coefficient| Real::new(Rational::from_bigint(coefficient) * &scale)),
        );
    }
    Ok(Some(output))
}

/// Convolve two nonempty integer coefficient vectors and trim high zeros.
/// A layout that cannot hold the full product fails before multiplication.
fn integer_convolution(
    first: &[BigInt],
    second: &[BigInt],
) -> Result<Vec<BigInt>, TryReserveError> {
    let length = first.len() + second.len() - 1;
    let mut result = reserved_row(length)?;
    result.resize_with(length, BigInt::zero);
    for (i, first) in first.iter().enumerate() {
        for (j, second) in second.iter().enumerate() {
            result[i + j] += first * second;
        }
    }
    Ok(trim_integer_polynomial(result))
}

/// Multiplies rational polynomials in one quotient ring without reducing a
/// rational fraction for every coefficient product. Integer pseudo-division
/// retains its exact scale; only the final reduced coefficients return to Real.
/// A nonrational coefficient, empty operand or constant modulus declines
/// this route. Failure to reserve any coefficient row stops the product.
pub(crate) fn rational_polynomial_product_modulo(
    left: &[Real],
    right: &[Real],
    modulus: &[Real],
) -> Result<Option<Vec<Real>>, TryReserveError> {
    if left.is_empty() || right.is_empty() || modulus.is_empty() {
        return Ok(None);
    }
    let Some(first) = trimmed_integer_row(left)? else {
        return Ok(None);
    };
    let Some(second) = trimmed_integer_row(right)? else {
        return Ok(None);
    };
    let Some(modulus) = trimmed_integer_row(modulus)? else {
        return Ok(None);
    };
    if modulus.len() < 2 {
        return Ok(None);
    }
    if is_zero_integer_polynomial(&first) || is_zero_integer_polynomial(&second) {
        let mut zero = reserved_row(1)?;
        zero.push(Real::zero());
        return Ok(Some(zero));
    }
    let source_scale = |source: &[Real], primitive: &[BigInt]| {
        let pivot = primitive.iter().position(|value| !value.is_zero())?;
        (&source[pivot] / Real::from(Rational::from_bigint(primitive[pivot].clone()))).ok()
    };
    let Some(left_scale) = source_scale(left, &first) else {
        return Ok(None);
    };
    let Some(right_scale) = source_scale(right, &second) else {
        return Ok(None);
    };
    let source_scale = left_scale * right_scale;
    let product = integer_convolution(&first, &second)?;
    let Some((remainder, denominator)) = integer_polynomial_remainder_modulo(product, &modulus)
    else {
        return Ok(None);
    };
    let Ok(scale) = source_scale / Real::from(Rational::from_bigint(denominator)) else {
        return Ok(None);
    };
    let mut output = reserved_row(remainder.len())?;
    output.extend(
        remainder
            .into_iter()
            .map(|value| Real::from(Rational::from_bigint(value)) * &scale),
    );
    Ok(Some(output))
}

/// Reduce a stored rational dividend by integer pseudo-division. Keep
/// its integer content, then restore the exact value from one nonzero
/// coefficient and the accumulated division scale. A common factor of
/// the modulus has no effect on the remainder.
///
/// Return the trimmed coefficients, including one zero for a zero
/// remainder. The iterator owns the integers so a tensor can reuse its
/// dividend slots. Empty input, nonrational coefficients or a constant
/// modulus decline this path. Row refusal is an error, even if field
/// division would otherwise be available. Big integers allocate separately.
pub(crate) fn rational_polynomial_remainder_modulo(
    polynomial: &[Real],
    modulus: &[Real],
) -> Result<Option<impl ExactSizeIterator<Item = Real> + use<>>, TryReserveError> {
    if polynomial.is_empty() || modulus.len() < 2 {
        return Ok(None);
    }
    let Some(dividend) = integer_coefficients_over_common_denominator(polynomial)? else {
        return Ok(None);
    };
    let Some(modulus) = rational_integer_row(modulus)? else {
        return Ok(None);
    };
    let modulus = trim_integer_polynomial(modulus);
    if modulus.len() < 2 {
        return Ok(None);
    }
    let (remainder, scale) = if let Some(pivot) = dividend.iter().position(|n| !n.is_zero()) {
        let source = polynomial[pivot]
            .exact_rational_ref()
            .expect("the dividend was cleared from stored rationals");
        let source_scale = source / Rational::from_bigint(dividend[pivot].clone());
        let Some((row, denominator)) = integer_polynomial_remainder_modulo(dividend, &modulus)
        else {
            return Ok(None);
        };
        (row, Some(source_scale / Rational::from_bigint(denominator)))
    } else {
        // A trimmed zero row has exactly one entry and no scale pivot.
        (dividend, None)
    };
    Ok(Some(remainder.into_iter().map(move |value| match &scale {
        Some(scale) => Real::new(Rational::from_bigint(value) * scale),
        None => Real::zero(),
    })))
}

/// Reduce an integer dividend by a trimmed nonconstant modulus. Return the integer remainder
/// numerator and its nonzero scale. Cancel only content shared with that scale to preserve the
/// value in the quotient ring.
fn integer_polynomial_remainder_modulo(
    mut remainder: Vec<BigInt>,
    modulus: &[BigInt],
) -> Option<(Vec<BigInt>, BigInt)> {
    let degree = modulus.len().checked_sub(1)?;
    let leading = modulus.last()?;
    let mut scale = BigInt::one();
    while remainder.len() > degree && !is_zero_integer_polynomial(&remainder) {
        let shift = remainder.len() - modulus.len();
        let top = remainder.last()?;
        let (remainder_scale, modulus_scale) = coprime_leading_terms(leading, top);
        if !remainder_scale.is_one() {
            for coefficient in &mut remainder {
                *coefficient *= &remainder_scale;
            }
        }
        for (power, coefficient) in modulus.iter().enumerate() {
            remainder[shift + power] -= &modulus_scale * coefficient;
        }
        scale *= remainder_scale;
        while remainder.len() > 1 && remainder.last().is_some_and(BigInt::is_zero) {
            remainder.pop();
        }
        // Only remove content shared with the accumulated scale: arbitrary
        // primitive normalization would change the represented field element.
        if !scale.is_one() {
            let mut common = scale.clone();
            for coefficient in &remainder {
                common = BigInt::from(
                    Rational::gcd_magnitudes(common.magnitude(), coefficient.magnitude())
                        .into_owned(),
                );
                if common.is_one() {
                    break;
                }
            }
            if !common.is_one() {
                for coefficient in &mut remainder {
                    *coefficient /= &common;
                }
                scale /= common;
            }
        }
    }
    Some((remainder, scale))
}

/// Invert a stored rational polynomial modulo a nonconstant rational row.
/// First remove the positive rational content of each input. Require the
/// reconstructed numerator times the primitive source minus the denominator
/// to be exactly divisible by the primitive modulus over the integers.
/// Restore the inverse scale of the original source before returning.
/// Try at most 256 primes, attempting rational reconstruction after every
/// four usable images. A nonunit image or inconclusive reconstruction
/// leaves inversion at the selected root open. A refused row stops the
/// proof immediately, including during integer replay and publication.
/// Magnitudes inside individual integers can still allocate separately.
pub(crate) fn rational_polynomial_inverse_modulo(
    polynomial: &[Real],
    modulus: &[Real],
) -> Result<Option<Vec<Real>>, TryReserveError> {
    let Some(source) = trimmed_integer_row(polynomial)? else {
        return Ok(None);
    };
    let Some(modulus) = trimmed_integer_row(modulus)? else {
        return Ok(None);
    };
    let degree = modulus.len() - 1;
    if degree == 0 {
        return Ok(None);
    }
    let Some(pivot) = source.iter().position(|coefficient| !coefficient.is_zero()) else {
        return Ok(None);
    };
    let Ok(source_scale) =
        Real::from(Rational::from_bigint(source[pivot].clone())) / &polynomial[pivot]
    else {
        return Ok(None);
    };
    let mut next_prime = 2_147_483_647_u64;
    let mut reconstruction = None;
    let mut images = 0_usize;
    for _ in 0..256 {
        let Some(prime) = previous_prime(next_prime) else {
            break;
        };
        next_prime = prime - 2;
        let reduce = |polynomial: &[BigInt]| -> Result<_, TryReserveError> {
            let mut row = reserved_row(polynomial.len())?;
            row.extend(
                polynomial
                    .iter()
                    .map(|value| bigint_modulo_u64(value, prime)),
            );
            Ok(row)
        };
        let modular_modulus = reduce(&modulus)?;
        if modular_modulus.last() == Some(&0) {
            continue;
        }
        let Some(inverse) = modular_polynomial_inverse(reduce(&source)?, modular_modulus, prime)?
        else {
            // A bad prime says nothing about invertibility at the selected root.
            return Ok(None);
        };
        debug_assert_eq!(inverse.len(), degree);
        if extend_modular_reconstruction(&mut reconstruction, &inverse, prime)?.is_none() {
            return Ok(None);
        }
        images += 1;
        if !images.is_multiple_of(4) {
            continue;
        }
        let (reconstruction_modulus, residues) =
            reconstruction.as_ref().expect("accepted modular image");
        let Some((numerator, denominator)) =
            reconstruct_rational_polynomial(reconstruction_modulus, residues)?
        else {
            continue;
        };
        let mut residual = integer_convolution(&source, &numerator)?;
        residual[0] -= &denominator;
        if divide_integer_row(residual, &modulus)?.is_none() {
            continue;
        }
        let mut inverse = reserved_row(numerator.len())?;
        for value in numerator {
            let Ok(coefficient) =
                Rational::from_bigint_fraction(value, denominator.magnitude().clone())
            else {
                return Ok(None);
            };
            inverse.push(Real::from(coefficient) * &source_scale);
        }
        while inverse.len() > 1 && inverse.last() == Some(&Real::zero()) {
            inverse.pop();
        }
        return Ok(Some(inverse));
    }
    Ok(None)
}

/// Reserve a complete coefficient row or table before writing any entries.
/// The caller remains responsible for allocations inside individual scalars.
pub(crate) fn reserved_row<T>(length: usize) -> Result<Vec<T>, TryReserveError> {
    let mut row = Vec::new();
    row.try_reserve_exact(length)?;
    Ok(row)
}

/// Materialize one exact-size sequence after reserving all its slots.
pub(crate) fn collect_row<T>(
    values: impl ExactSizeIterator<Item = T>,
) -> Result<Vec<T>, TryReserveError> {
    let mut row = reserved_row(values.len())?;
    row.extend(values);
    Ok(row)
}

/// Reserve a short coefficient row before moving its entries. Even
/// constant and linear polynomials need storage for exact field arithmetic.
pub(crate) fn array_row<T, const N: usize>(entries: [T; N]) -> Result<Vec<T>, TryReserveError> {
    let mut row = reserved_row(N)?;
    row.extend(entries);
    Ok(row)
}

/// Clear a rational row under one positive scale without trimming its degree.
/// Only a nonrational representation permits a field fallback. Refusing the
/// reference table or the integer output is a separate failure.
pub(crate) fn rational_integer_row(
    coefficients: &[Real],
) -> Result<Option<Vec<BigInt>>, TryReserveError> {
    rational_integer_entries(coefficients.len(), coefficients.iter())
}

/// Read exactly `length` entries in coefficient order and clear a
/// single positive scale across the whole stream, including ragged
/// bivariate rows. A nonrational entry declines the integer path.
fn rational_integer_entries<'a>(
    length: usize,
    coefficients: impl Iterator<Item = &'a Real>,
) -> Result<Option<Vec<BigInt>>, TryReserveError> {
    let mut values = reserved_row(length)?;
    for coefficient in coefficients {
        let Some(value) = coefficient.exact_rational_ref() else {
            return Ok(None);
        };
        values.push(value);
    }
    let mut row = Vec::new();
    Rational::write_primitive_bigint_ratio(&values, &mut row)?;
    Ok(Some(row))
}

/// Move one signed integer row into exact scalar slots, preserving ascending order.
pub(crate) fn real_row(row: Vec<BigInt>) -> Result<Vec<Real>, TryReserveError> {
    let mut output = reserved_row(row.len())?;
    output.extend(row.into_iter().map(Rational::from_bigint).map(Real::from));
    Ok(output)
}

/// Normalize a field-chain member only when all coefficients have stored
/// rational parts. Preserve storage refusal through both conversions.
pub(crate) fn sturm_primitive_row(
    coefficients: &[Real],
) -> Result<Option<Vec<Real>>, TryReserveError> {
    rational_integer_row(coefficients)?
        .map(real_row)
        .transpose()
}

/// Build the sign-preserving integer Sturm chain for a nonempty row.
/// Only a coefficient outside the stored rational representation returns
/// `Ok(None)`. A constant has one row and needs no derivative.
/// Multiply each signed coefficient directly by its native exponent.
/// Row reservation is fallible, but coefficient products can still
/// allocate digits internally, including when a carry grows the result.
pub(crate) fn primitive_integer_sturm_sequence(
    coefficients: &[Real],
) -> Result<Option<Vec<Vec<Real>>>, TryReserveError> {
    let Some(first) = rational_integer_row(coefficients)? else {
        return Ok(None);
    };
    let first = trim_integer_polynomial(first);
    if first.len() == 1 {
        let mut sequence = reserved_row(1)?;
        sequence.push(real_row(first)?);
        return Ok(Some(sequence));
    }
    let mut derivative = reserved_row(first.len() - 1)?;
    derivative.extend(
        first
            .iter()
            .enumerate()
            .skip(1)
            .map(|(degree, coefficient)| coefficient * degree),
    );
    primitive_integer_signed_sequence(first, primitive_integer_content_part(derivative)).map(Some)
}

/// Build a signed chain for a rational pair, removing only positive
/// scales. Either row may contain trailing zeros. A nonrational entry
/// declines the integer path. A refused conversion or remainder row
/// stops the query before a field chain can replace this one.
pub(crate) fn primitive_integer_signed_remainder_sequence(
    first: &[Real],
    second: &[Real],
) -> Result<Option<Vec<Vec<Real>>>, TryReserveError> {
    let Some(first) = trimmed_integer_row(first)? else {
        return Ok(None);
    };
    let Some(second) = trimmed_integer_row(second)? else {
        return Ok(None);
    };
    primitive_integer_signed_sequence(first, second).map(Some)
}

/// Keep the two rows needed for the next reduction, moving older rows
/// into the output. A constant divisor or an exact division ends the chain.
/// Every nonzero pseudo-remainder is negated before the next reduction.
fn primitive_integer_signed_sequence(
    mut first: Vec<BigInt>,
    mut second: Vec<BigInt>,
) -> Result<Vec<Vec<Real>>, TryReserveError> {
    let mut sequence = Vec::new();
    while !is_zero_integer_polynomial(&second) {
        sequence.try_reserve(1)?;
        if second.len() == 1 {
            sequence.push(real_row(first)?);
            first = second;
            break;
        }
        let mut dividend = reserved_row(first.len())?;
        dividend.extend_from_slice(&first);
        sequence.push(real_row(first)?);
        let mut remainder = primitive_pseudo_remainder(dividend, &second);
        for coefficient in &mut remainder {
            *coefficient = -std::mem::take(coefficient);
        }
        first = second;
        second = remainder;
    }
    sequence.try_reserve(1)?;
    sequence.push(real_row(first)?);
    Ok(sequence)
}

/// Run Euclidean division in the prime field and scale the last nonzero row to monic. The integer
/// GCD caller admits only degree-preserving reductions of nonzero inputs.
fn modular_polynomial_gcd(left: &mut Vec<u64>, right: &mut Vec<u64>, prime: u64) -> Option<()> {
    modular_trim(left);
    modular_trim(right);
    while !modular_is_zero(right) {
        modular_eliminate(left, right, prime, |_, _| {})?;
        std::mem::swap(left, right);
    }
    let leading_inverse = modular_power(*left.last()?, prime.checked_sub(2)?, prime);
    for coefficient in left {
        *coefficient = modular_multiply(*coefficient, leading_inverse, prime);
    }
    Some(())
}

/// Reduce a trimmed dividend in place by a nonzero trimmed divisor.
/// Only callers that need the quotient retain the canceled leading scales.
fn modular_eliminate(
    dividend: &mut Vec<u64>,
    divisor: &[u64],
    prime: u64,
    mut record: impl FnMut(usize, u64),
) -> Option<()> {
    let divisor_degree = divisor.len().checked_sub(1)?;
    let inverse = modular_power(*divisor.last()?, prime.checked_sub(2)?, prime);
    while !modular_is_zero(dividend) && dividend.len() >= divisor.len() {
        let shift = dividend.len() - divisor.len();
        let scale = modular_multiply(*dividend.last()?, inverse, prime);
        record(shift, scale);
        for (index, coefficient) in divisor.iter().enumerate().take(divisor_degree + 1) {
            let product = modular_multiply(scale, *coefficient, prime);
            let target = shift + index;
            dividend[target] = (dividend[target] + prime - product) % prime;
        }
        modular_trim(dividend);
    }
    Some(())
}

/// Invert a nonempty residue row modulo a trimmed polynomial of degree d > 0.
/// Return d slots for reconstruction, or decline on a nonconstant GCD.
/// Each Euclidean remainder carries its coefficient of the source modulo
/// the defining polynomial. Update that coefficient as each quotient term
/// is canceled. For consecutive nonzero remainders A, B the coefficient
/// of B has degree d − deg(A), so multiplying it by the quotient needs
/// degree d − deg(B) at most. Stop at a constant B. Both coefficient
/// rows therefore fit in d slots and need no further modular division.
fn modular_polynomial_inverse(
    mut current: Vec<u64>,
    mut previous: Vec<u64>,
    prime: u64,
) -> Result<Option<Vec<u64>>, TryReserveError> {
    let degree = previous.len() - 1;
    modular_trim(&mut current);
    if modular_eliminate(&mut current, &previous, prime, |_, _| {}).is_none() {
        return Ok(None);
    }
    let mut previous_coefficient = reserved_row(degree)?;
    previous_coefficient.push(0);
    let mut current_coefficient = reserved_row(degree)?;
    current_coefficient.push(1);
    while current.len() > 1 {
        let length = previous.len() - current.len() + current_coefficient.len();
        debug_assert!(length <= degree);
        previous_coefficient.resize(length, 0);
        if modular_eliminate(&mut previous, &current, prime, |shift, scale| {
            for (target, coefficient) in previous_coefficient
                [shift..shift + current_coefficient.len()]
                .iter_mut()
                .zip(&current_coefficient)
            {
                *target = (*target + prime - modular_multiply(scale, *coefficient, prime)) % prime;
            }
        })
        .is_none()
        {
            return Ok(None);
        }
        std::mem::swap(&mut previous, &mut current);
        std::mem::swap(&mut previous_coefficient, &mut current_coefficient);
    }
    if current[0] == 0 {
        return Ok(None);
    }
    let scale = modular_power(current[0], prime - 2, prime);
    for coefficient in &mut current_coefficient {
        *coefficient = modular_multiply(*coefficient, scale, prime);
    }
    current_coefficient.resize(degree, 0);
    Ok(Some(current_coefficient))
}

/// Raise a residue to a nonnegative power by repeated squaring modulo the supplied prime.
fn modular_power(mut base: u64, mut exponent: u64, modulus: u64) -> u64 {
    let mut result = 1_u64;
    while exponent != 0 {
        if exponent & 1 != 0 {
            result = modular_multiply(result, base, modulus);
        }
        base = modular_multiply(base, base, modulus);
        exponent >>= 1;
    }
    result
}

/// Reduce a full-width product modulo a nonzero modulus using a double-width intermediate.
fn modular_multiply(left: u64, right: u64, modulus: u64) -> u64 {
    (u128::from(left) * u128::from(right) % u128::from(modulus)) as u64
}

/// Reduce signed integer limbs in most-significant-first order and return the least nonnegative
/// residue modulo a nonzero word.
fn bigint_modulo_u64(value: &BigInt, modulus: u64) -> u64 {
    let modulus_wide = u128::from(modulus);
    let limb_radix = ((u128::from(u64::MAX) + 1) % modulus_wide) as u64;
    let mut remainder = 0_u64;
    for limb in value.iter_u64_digits().rev() {
        remainder = ((u128::from(remainder) * u128::from(limb_radix) + u128::from(limb % modulus))
            % modulus_wide) as u64;
    }
    if value.is_negative() && remainder != 0 {
        modulus - remainder
    } else {
        remainder
    }
}

/// Remove high zero powers, representing the zero residue polynomial by one zero.
fn modular_trim(polynomial: &mut Vec<u64>) {
    while polynomial.len() > 1 && polynomial.last() == Some(&0) {
        polynomial.pop();
    }
    if polynomial.is_empty() {
        polynomial.push(0);
    }
}

/// Recognize a residue row containing only zeros, including the empty row.
fn modular_is_zero(polynomial: &[u64]) -> bool {
    polynomial.iter().all(|coefficient| *coefficient == 0)
}

/// Reconstructs the primitive integer GCD from degree-preserving modular
/// images and accepts it only after exact division of both source polynomials.
/// Unlucky primes can only raise the modular GCD degree; keeping the smallest
/// degree seen and requiring exact divisibility makes every returned result a
/// complete characteristic-zero certificate. Exhausting the reconstruction
/// schedule deliberately falls through to the fraction-free PRS.
/// A refused exact division row stops before a new prime or fallback.
/// The reconstruction tables also propagate refusal. Integer magnitudes
/// allocate independently.
fn modular_integer_polynomial_gcd(
    left: &[BigInt],
    right: &[BigInt],
) -> Result<Option<Vec<BigInt>>, TryReserveError> {
    if is_zero_integer_polynomial(left) || is_zero_integer_polynomial(right) {
        return Ok(None);
    }
    let mut next_prime = 2_147_483_647_u64;
    let mut best_degree = None;
    let mut reconstruction: Option<(BigInt, Vec<BigInt>)> = None;
    let mut reconstruction_images = 0_usize;

    // Each image contributes about 31 modulus bits. The rational uniqueness
    // bound therefore covers roughly four-thousand-bit numerator/denominator
    // height before the complete PRS fallback; geometric repeated factors are
    // ordinarily much smaller.
    for _ in 0..256 {
        let Some(prime) = previous_prime(next_prime) else {
            return Ok(None);
        };
        let Some(next) = prime.checked_sub(2) else {
            return Ok(None);
        };
        next_prime = next;
        // Keep only the monic image during reconstruction and exact division.
        // Retaining the spent row here raises the peak for equal-degree factors.
        let mut modular_gcd = reserved_row(left.len())?;
        let mut divisor = reserved_row(right.len())?;
        modular_gcd.extend(left.iter().map(|value| bigint_modulo_u64(value, prime)));
        divisor.extend(right.iter().map(|value| bigint_modulo_u64(value, prime)));
        if modular_gcd.last() == Some(&0) || divisor.last() == Some(&0) {
            continue;
        }
        if modular_polynomial_gcd(&mut modular_gcd, &mut divisor, prime).is_none() {
            return Ok(None);
        }
        drop(divisor);
        let degree = modular_gcd.len().saturating_sub(1);
        if degree == 0 {
            let mut unit = reserved_row(1)?;
            unit.push(BigInt::one());
            return Ok(Some(unit));
        }
        match best_degree {
            Some(best) if degree > best => continue,
            Some(best) if degree == best => {}
            Some(_) | None => {
                best_degree = Some(degree);
                reconstruction = None;
                reconstruction_images = 0;
            }
        }
        if extend_modular_reconstruction(&mut reconstruction, &modular_gcd, prime)?.is_none() {
            return Ok(None);
        }
        drop(modular_gcd);
        reconstruction_images += 1;
        if !reconstruction_images.is_multiple_of(4) {
            continue;
        }
        let Some((reconstruction_modulus, coefficients)) = reconstruction.as_ref() else {
            return Ok(None);
        };
        let Some((candidate, _)) =
            reconstruct_rational_polynomial(reconstruction_modulus, coefficients)?
        else {
            continue;
        };
        let candidate = primitive_integer_part(candidate);
        if candidate.len().saturating_sub(1) == degree
            && integer_quotient_rows(left, &candidate)?.is_some()
            && integer_quotient_rows(right, &candidate)?.is_some()
        {
            return Ok(Some(candidate));
        }
    }
    Ok(None)
}

/// Extend all residues by a fresh prime. The first image reserves
/// the full width. A later width mismatch or invalid prime lower bound
/// declines the lift before changing any coefficient.
fn extend_modular_reconstruction(
    reconstruction: &mut Option<(BigInt, Vec<BigInt>)>,
    image: &[u64],
    prime: u64,
) -> Result<Option<()>, TryReserveError> {
    if prime < 2 {
        return Ok(None);
    }
    let Some((modulus, coefficients)) = reconstruction else {
        let mut values = reserved_row(image.len())?;
        values.extend(image.iter().copied().map(BigInt::from));
        *reconstruction = Some((BigInt::from(prime), values));
        return Ok(Some(()));
    };
    if coefficients.len() != image.len() {
        return Ok(None);
    }
    let modulus_image = bigint_modulo_u64(modulus, prime);
    let modulus_inverse = modular_power(modulus_image, prime - 2, prime);
    for (coefficient, image) in coefficients.iter_mut().zip(image) {
        let coefficient_image = bigint_modulo_u64(coefficient, prime);
        let delta = (*image + prime - coefficient_image) % prime;
        let lift = modular_multiply(delta, modulus_inverse, prime);
        *coefficient += &*modulus * BigInt::from(lift);
    }
    *modulus *= prime;
    Ok(Some(()))
}

/// Reconstruct one row within the square-root uniqueness bound. Clear all
/// denominators together for subsequent exact replay. An unresolved residue
/// needs more images. A refused pair table or numerator row stops this lift.
fn reconstruct_rational_polynomial(
    modulus: &BigInt,
    residues: &[BigInt],
) -> Result<Option<(Vec<BigInt>, BigInt)>, TryReserveError> {
    let bound = BigInt::from((modulus.magnitude() >> 1_usize).sqrt());
    if bound.is_zero() {
        return Ok(None);
    }
    let mut rationals = reserved_row(residues.len())?;
    for residue in residues {
        let Some(pair) = rational_reconstruction(residue, modulus, &bound) else {
            return Ok(None);
        };
        rationals.push(pair);
    }
    let common_denominator = rationals
        .iter()
        .fold(BigInt::one(), |common, (_, denominator)| {
            let gcd = BigInt::from(
                Rational::gcd_magnitudes(common.magnitude(), denominator.magnitude()).into_owned(),
            );
            common / gcd * denominator
        });
    let mut numerators = reserved_row(rationals.len())?;
    numerators.extend(
        rationals
            .into_iter()
            .map(|(numerator, denominator)| numerator * (&common_denominator / denominator)),
    );
    Ok(Some((numerators, common_denominator)))
}

/// Use extended Euclid to find a reduced signed numerator and positive denominator within the
/// supplied height bound, satisfying the residue congruence. Return no candidate if either bound
/// or coprimality fails.
fn rational_reconstruction(
    residue: &BigInt,
    modulus: &BigInt,
    bound: &BigInt,
) -> Option<(BigInt, BigInt)> {
    if residue.is_zero() {
        return Some((BigInt::zero(), BigInt::one()));
    }
    let mut previous_remainder = modulus.clone();
    let mut remainder = residue.clone();
    let mut previous_denominator = BigInt::zero();
    let mut denominator = BigInt::one();
    while &remainder.abs() > bound {
        if remainder.is_zero() {
            return None;
        }
        let quotient = &previous_remainder / &remainder;
        let next_remainder = previous_remainder - &quotient * &remainder;
        let next_denominator = previous_denominator - quotient * &denominator;
        previous_remainder = remainder;
        remainder = next_remainder;
        previous_denominator = denominator;
        denominator = next_denominator;
    }
    if denominator.is_zero() || &denominator.abs() > bound {
        return None;
    }
    if denominator.is_negative() {
        remainder = -remainder;
        denominator = -denominator;
    }
    // Extended Euclid maintains
    // `remainder == residue * denominator (mod modulus)` at every step.
    // The bound and coprimality checks are therefore the complete rational
    // reconstruction certificate; the final polynomial candidate is still
    // checked by exact division of both GCD inputs or of the inverse residual.
    if !Rational::gcd_magnitudes(remainder.magnitude(), denominator.magnitude()).is_one() {
        return None;
    }
    Some((remainder, denominator))
}

/// Multiplies integer polynomials without changing their coefficient scale.
/// Dense products use balanced base-2^k digits. The radix strictly exceeds
/// twice the largest possible convolution coefficient, so signed decoding
/// recovers every coefficient exactly, including cancellation and carries.
/// Return all product slots, even high zeros. Empty operands give an empty
/// row. A refused output row stops the determinant before any
/// multiplication. If a packed digit width cannot be represented,
/// decline this specialization. Packed magnitudes allocate separately.
pub(crate) fn integer_polynomial_product(
    first: &[BigInt],
    second: &[BigInt],
) -> Result<Option<Vec<BigInt>>, TryReserveError> {
    if first.is_empty() || second.is_empty() {
        return Ok(Some(Vec::new()));
    }
    let length = first.len().saturating_add(second.len() - 1);
    let mut product = reserved_row(length)?;
    let nonzero =
        |polynomial: &[BigInt]| polynomial.iter().filter(|value| !value.is_zero()).count();
    let first_nonzero = nonzero(first);
    let second_nonzero = nonzero(second);
    let terms = first_nonzero.min(second_nonzero);
    if terms < 8 || first_nonzero.saturating_mul(second_nonzero) < 1024 {
        product.resize_with(length, BigInt::zero);
        for (i, a) in first.iter().enumerate().filter(|(_, a)| !a.is_zero()) {
            for (j, b) in second.iter().enumerate().filter(|(_, b)| !b.is_zero()) {
                product[i + j] += a * b;
            }
        }
        return Ok(Some(product));
    }
    let first_bits = first
        .iter()
        .map(BigInt::bits)
        .max()
        .expect("nonempty polynomial");
    let second_bits = second
        .iter()
        .map(BigInt::bits)
        .max()
        .expect("nonempty polynomial");
    let term_bits = u64::from(usize::BITS - (terms - 1).leading_zeros());
    let Some(digit_bits) = first_bits
        .checked_add(second_bits)
        .and_then(|bits| bits.checked_add(term_bits + 1))
        .and_then(|bits| usize::try_from(bits).ok())
    else {
        return Ok(None);
    };
    let encode = |polynomial: &[BigInt]| {
        polynomial
            .iter()
            .rev()
            .fold(BigInt::zero(), |value, coefficient| {
                (value << digit_bits) + coefficient
            })
    };
    let radix = BigInt::one() << digit_bits;
    let half = &radix >> 1_usize;
    let mask = &radix - BigInt::one();
    let mut encoded = encode(first) * encode(second);
    for _ in 0..length {
        let mut coefficient = &encoded & &mask;
        encoded >>= digit_bits;
        if coefficient >= half {
            coefficient -= &radix;
            encoded += 1_u8;
        }
        product.push(coefficient);
    }
    debug_assert!(encoded.is_zero());
    Ok(Some(product))
}

/// Preserve the dividend for a later certificate. Copy only the outer
/// integer slots fallibly. Individual magnitude copies can still allocate.
fn integer_quotient_rows(
    dividend: &[BigInt],
    divisor: &[BigInt],
) -> Result<Option<Vec<BigInt>>, TryReserveError> {
    let mut remainder = reserved_row(dividend.len())?;
    remainder.extend_from_slice(dividend);
    divide_integer_row(remainder, divisor)
}

/// Consume the dividend as scratch. A zero divisor, nonintegral scale
/// or nonzero remainder declines the quotient. Zero divided by a nonzero
/// polynomial returns a single zero. Refused quotient storage is separate.
pub(crate) fn divide_integer_row(
    mut remainder: Vec<BigInt>,
    divisor: &[BigInt],
) -> Result<Option<Vec<BigInt>>, TryReserveError> {
    let Some(degree) = divisor
        .iter()
        .rposition(|coefficient| !coefficient.is_zero())
    else {
        return Ok(None);
    };
    let divisor = &divisor[..=degree];
    while remainder.len() > 1 && remainder.last().is_some_and(BigInt::is_zero) {
        remainder.pop();
    }
    let length = remainder.len().saturating_sub(degree).max(1);
    let mut quotient = reserved_row(length)?;
    quotient.resize_with(length, BigInt::zero);
    while !is_zero_integer_polynomial(&remainder) && remainder.len() >= divisor.len() {
        let (scale, residual) = remainder[remainder.len() - 1].div_rem(&divisor[degree]);
        if !residual.is_zero() {
            return Ok(None);
        }
        let shift = remainder.len() - divisor.len();
        for (index, coefficient) in divisor[..degree].iter().enumerate() {
            remainder[shift + index] -= &scale * coefficient;
        }
        quotient[shift] = scale;
        remainder.pop();
        while remainder.len() > 1 && remainder.last().is_some_and(BigInt::is_zero) {
            remainder.pop();
        }
    }
    Ok(is_zero_integer_polynomial(&remainder).then_some(quotient))
}

/// Search downward through odd candidates for the next reconstruction prime, including the
/// starting value when eligible. The callers start below 2³¹ and use a bounded schedule.
fn previous_prime(mut candidate: u64) -> Option<u64> {
    if candidate.is_multiple_of(2) {
        candidate = candidate.checked_sub(1)?;
    }
    loop {
        if is_prime(candidate) {
            return Some(candidate);
        }
        candidate = candidate.checked_sub(2)?;
    }
}

/// Check the reconstruction schedule’s odd candidates below 2³¹ by small divisors and five strong
/// probable-prime bases. Only that range is used by the modular kernels.
fn is_prime(candidate: u64) -> bool {
    if candidate < 2 {
        return false;
    }
    for prime in [2_u64, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37] {
        if candidate.is_multiple_of(prime) {
            return candidate == prime;
        }
    }
    let exponent_twos = (candidate - 1).trailing_zeros();
    let odd_exponent = (candidate - 1) >> exponent_twos;
    'witness: for base in [2_u64, 3, 5, 7, 11] {
        let mut value = modular_power(base % candidate, odd_exponent, candidate);
        if value == 1 || value == candidate - 1 {
            continue;
        }
        for _ in 1..exponent_twos {
            value = modular_multiply(value, value, candidate);
            if value == candidate - 1 {
                continue 'witness;
            }
        }
        return false;
    }
    true
}

/// Clear one nonempty dividend under its positive common denominator,
/// keeping integer content and trimming only high zeros. Borrow the
/// coefficients on both passes so only the integer row needs storage.
/// A nonrational coefficient declines before that row is allocated.
fn integer_coefficients_over_common_denominator(
    polynomial: &[Real],
) -> Result<Option<Vec<BigInt>>, TryReserveError> {
    let mut common = num::BigUint::one();
    for coefficient in polynomial {
        let Some(value) = coefficient.exact_rational_ref() else {
            return Ok(None);
        };
        let denominator = value.denominator();
        if !denominator.is_one() && *denominator != common {
            common = common.lcm(denominator);
        }
    }
    let mut row = reserved_row(polynomial.len())?;
    for coefficient in polynomial {
        let value = coefficient
            .exact_rational_ref()
            .expect("the first pass established a stored rational");
        let magnitude = BigInt::from(value.numerator() * (&common / value.denominator()));
        row.push(if value.is_negative() {
            -magnitude
        } else {
            magnitude
        });
    }
    Ok(Some(trim_integer_polynomial(row)))
}

/// Divide two signed leading coefficients by their positive common
/// magnitude. At least one must be nonzero. Keeping both signs makes
/// the leading terms cancel even when a scale is negative. A borrowed
/// divisor needs no copy, but the two quotients can allocate.
fn coprime_leading_terms(left: &BigInt, right: &BigInt) -> (BigInt, BigInt) {
    let gcd = Rational::gcd_magnitudes(right.magnitude(), left.magnitude());
    let divide =
        |value: &BigInt| BigInt::from_biguint(value.sign(), value.magnitude() / gcd.as_ref());
    (divide(left), divide(right))
}

/// Eliminate leading terms using their integer GCD, then undo the sign of all leading multipliers.
/// The returned primitive row is a positive multiple of the rational remainder unless it is zero.
/// Requires a trimmed nonzero divisor.
fn primitive_pseudo_remainder(mut remainder: Vec<BigInt>, divisor: &[BigInt]) -> Vec<BigInt> {
    debug_assert!(!is_zero_integer_polynomial(divisor));
    let divisor_degree = divisor.len() - 1;
    let divisor_leading = &divisor[divisor_degree];
    let mut steps = 0_usize;
    while !is_zero_integer_polynomial(&remainder) && remainder.len() > divisor_degree {
        let remainder_degree = remainder.len() - 1;
        let shift = remainder_degree - divisor_degree;
        let remainder_leading = &remainder[remainder_degree];
        // CORE's fraction-free reduction cancels the leading-coefficient
        // gcd before scaling either polynomial.  The resulting combination
        // is still an exact pseudo-remainder up to a nonzero integer factor,
        // but avoids manufacturing that factor in every coefficient.
        let (remainder_scale, divisor_scale) =
            coprime_leading_terms(divisor_leading, remainder_leading);
        for coefficient in &mut remainder {
            *coefficient *= &remainder_scale;
        }
        for (index, coefficient) in divisor.iter().enumerate() {
            remainder[index + shift] -= &divisor_scale * coefficient;
        }
        while remainder.len() > 1 && remainder.last().is_some_and(BigInt::is_zero) {
            remainder.pop();
        }
        steps += 1;
    }
    if divisor_leading.is_negative() && !steps.is_multiple_of(2) {
        for coefficient in &mut remainder {
            *coefficient = -std::mem::take(coefficient);
        }
    }
    primitive_integer_content_part(remainder)
}

/// Remove zeros above the degree and use a single zero coefficient for the zero polynomial.
fn trim_integer_polynomial(mut polynomial: Vec<BigInt>) -> Vec<BigInt> {
    while polynomial.len() > 1 && polynomial.last().is_some_and(BigInt::is_zero) {
        polynomial.pop();
    }
    if polynomial.is_empty() {
        polynomial.push(BigInt::zero());
    }
    polynomial
}

/// Remove positive integer content from a trimmed row and preserve its sign.
fn primitive_integer_content_part(polynomial: Vec<BigInt>) -> Vec<BigInt> {
    let mut polynomial = trim_integer_polynomial(polynomial);
    let content = integer_polynomial_content(&polynomial);
    if !content.is_zero() && !content.is_one() {
        for coefficient in &mut polynomial {
            *coefficient /= &content;
        }
    }
    polynomial
}

/// Return a primitive polynomial with positive leading coefficient, or a single zero for zero.
fn primitive_integer_part(polynomial: Vec<BigInt>) -> Vec<BigInt> {
    let mut polynomial = primitive_integer_content_part(polynomial);
    if polynomial
        .last()
        .is_some_and(|coefficient| coefficient < &BigInt::zero())
    {
        for coefficient in &mut polynomial {
            *coefficient = -std::mem::take(coefficient);
        }
    }
    polynomial
}

/// Compute the nonnegative coefficient GCD. Start at a smallest nonzero magnitude by bit length
/// and stop as soon as the GCD reaches one. An all-zero or empty row has content zero.
fn integer_polynomial_content(polynomial: &[BigInt]) -> BigInt {
    let Some((smallest_index, smallest)) = polynomial
        .iter()
        .enumerate()
        .filter(|(_, coefficient)| !coefficient.is_zero())
        .min_by_key(|(_, coefficient)| coefficient.magnitude().bits())
    else {
        return BigInt::zero();
    };
    let mut content = smallest.abs();
    for (index, coefficient) in polynomial.iter().enumerate() {
        if index == smallest_index || coefficient.is_zero() {
            continue;
        }
        let divisor = Rational::gcd_magnitudes(content.magnitude(), coefficient.magnitude());
        if divisor.as_ref() != content.magnitude() {
            content = BigInt::from(divisor.into_owned());
        }
        // One is the terminal content. Continuing through large resultant
        // coefficients can otherwise spend most of a primitive PRS in GCDs
        // whose outcome is already known.
        if content.is_one() {
            break;
        }
    }
    content
}

/// Test whether every stored integer coefficient is zero. An empty slice also denotes zero.
fn is_zero_integer_polynomial(polynomial: &[BigInt]) -> bool {
    polynomial.iter().all(BigInt::is_zero)
}

/// Copy only stored integral values, preserving signs, padding and the
/// shared relation scale. Clearing each relation independently would
/// change the roots of the image polynomial.
pub(crate) fn integer_coefficients(row: &[Real]) -> Result<Option<Vec<BigInt>>, TryReserveError> {
    let mut output = reserved_row(row.len())?;
    for value in row {
        let Some(integer) = value
            .exact_rational_ref()
            .and_then(Rational::to_big_integer)
        else {
            return Ok(None);
        };
        output.push(integer);
    }
    Ok(Some(output))
}

/// Interpolate values at consecutive integers starting at zero by forward differences. Multiply
/// through by the degree factorial and remove positive common content. Preserve sample count as
/// output length, including padding and empty input. Noninteger samples decline this path.
/// Return a refused reservation before publishing any coefficients. The
/// work rows grow linearly with the number of samples. Integer payloads
/// grow independently and can allocate additional digits.
pub(crate) fn interpolate_integer_samples_up_to_scale(
    samples: &[Real],
) -> Result<Option<Vec<Real>>, TryReserveError> {
    if samples.is_empty() {
        return Ok(Some(Vec::new()));
    }
    let Some(mut differences) = integer_coefficients(samples)? else {
        return Ok(None);
    };
    let mut forward_differences = reserved_row(samples.len())?;
    while !differences.is_empty() {
        forward_differences.push(differences[0].clone());
        for index in 0..differences.len().saturating_sub(1) {
            let (prefix, suffix) = differences.split_at_mut(index + 1);
            prefix[index] = &suffix[0] - &prefix[index];
        }
        differences.pop();
    }

    // Newton interpolation is
    //   p(x) = sum_k Delta^k p(0) * x(x-1)...(x-k+1) / k!.
    // A defining polynomial is invariant under one nonzero scale, so build
    // n! * p(x) using integers throughout and remove its common content once.
    let degree = samples.len() - 1;
    let mut result = reserved_row(samples.len())?;
    result.resize(samples.len(), BigInt::zero());
    let mut falling_factorial = reserved_row(samples.len())?;
    falling_factorial.push(BigInt::one());
    let mut factorial_scale = (1..=degree).map(BigInt::from).product::<BigInt>();
    for (order, difference) in forward_differences.into_iter().enumerate() {
        let scale = difference * &factorial_scale;
        for (coefficient, basis) in result.iter_mut().zip(&falling_factorial) {
            *coefficient += basis * &scale;
        }
        if order < degree {
            let order = BigInt::from(order);
            let old_len = falling_factorial.len();
            falling_factorial.push(BigInt::zero());
            for power in (1..=old_len).rev() {
                falling_factorial[power] =
                    &falling_factorial[power - 1] - &order * &falling_factorial[power];
            }
            falling_factorial[0] *= -&order;
            factorial_scale /= BigInt::from(old_len);
        }
    }
    let content = integer_polynomial_content(&result);
    if !content.is_zero() && !content.is_one() {
        for coefficient in &mut result {
            if !coefficient.is_zero() {
                *coefficient /= &content;
            }
        }
    }
    real_row(result).map(Some)
}

/// Independent coefficient and divisibility oracles for the integer kernels.
#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    /// Wrap a signed fixture coefficient as an exact integer scalar.
    fn real(value: i64) -> Real {
        Real::from(value)
    }

    /// Construct a fixture coefficient from its exact numerator and positive denominator.
    fn rational(numerator: i64, denominator: u64) -> Real {
        Real::from(Rational::fraction(numerator, denominator).unwrap())
    }

    /// Orientation matters even for repeated roots. Clearing seventeenths
    /// gives primitive input rows. The two ordinary remainders are −1
    /// and 1−2x², so a Sturm step must reverse their signs.
    #[test]
    fn signed_sturm_rows_preserve_orientation() {
        for (input, derivative, last) in [
            (&[1, -8, 8][..], &[-1, 2][..], &[1][..]),
            (&[1, 0, -4, 0, 4][..], &[0, -1, 0, 2][..], &[-1, 0, 2][..]),
        ] {
            for sign in [-1, 1] {
                let row: Vec<_> = input.iter().map(|x| rational(sign * x, 17)).collect();
                let expected = [input, derivative, last]
                    .map(|values| values.iter().map(|x| real(sign * x)).collect::<Vec<_>>());
                assert_eq!(
                    primitive_integer_sturm_sequence(&row).unwrap().unwrap(),
                    expected
                );
            }
        }
    }

    /// Both orientations divide by the same positive content even
    /// when its high bits lie outside the native GCD path.
    #[test]
    fn coprime_leading_terms_retain_both_signs() {
        for scale in [BigInt::one(), (BigInt::one() << 193_usize) + 7] {
            for (a, b) in [(-1, 3), (4, -1), (-5, -7), (0, -1)] {
                assert_eq!(
                    coprime_leading_terms(&(&scale * a), &(&scale * b)),
                    (BigInt::from(a), BigInt::from(b))
                );
            }
        }
    }

    /// Form a dense reference product and reduce by strict rational field division.
    fn ordinary_product_remainder(left: &[Real], right: &[Real], modulus: &[Real]) -> Vec<Real> {
        let mut product = vec![Real::zero(); left.len() + right.len() - 1];
        for (i, first) in left.iter().enumerate() {
            for (j, second) in right.iter().enumerate() {
                product[i + j] += first * second;
            }
        }
        crate::root_isolation::divide_for_proof(product, modulus, crate::PredicatePolicy::STRICT)
            .unwrap()
            .1
    }

    proptest! {
        /// Compare primitive-integer multiplication and scale restoration with ordinary rational
        /// field division on generated coefficient vectors.
        #[test]
        fn rational_product_modulo_preserves_the_exact_scale(
            left in prop::collection::vec((-20_i64..=20, 1_u64..=17), 1..10),
            right in prop::collection::vec((-20_i64..=20, 1_u64..=17), 1..10),
            modulus in prop::collection::vec((-20_i64..=20, 1_u64..=17), 2..10),
        ) {
            prop_assume!(modulus.last().unwrap().0 != 0);
            let values = |coefficients: Vec<(i64, u64)>| coefficients.into_iter()
                .map(|(numerator, denominator)| rational(numerator, denominator)).collect::<Vec<_>>();
            let (left, right, modulus) = (values(left), values(right), values(modulus));
            prop_assert_eq!(
                rational_polynomial_product_modulo(&left, &right, &modulus).unwrap(),
                Some(ordinary_product_remainder(&left, &right, &modulus)),
            );
        }

        /// Exercise remainders of rational dividends carrying controlled common factors as large
        /// as 6^300.
        #[test]
        fn rational_remainder_modulo_matches_field_division_with_any_content(
            polynomial in prop::collection::vec((-20_i64..=20, 1_u64..=17), 1..14),
            modulus in prop::collection::vec((-20_i64..=20, 1_u64..=17), 2..7),
            content_exponent in 0_u32..=300,
        ) {
            // The remainder is unique over Q, so a dividend that shares a
            // large integer content must reduce exactly as field division
            // does, whether or not that content is removed first.
            prop_assume!(modulus.last().unwrap().0 != 0);
            let values = |coefficients: Vec<(i64, u64)>| coefficients.into_iter()
                .map(|(numerator, denominator)| rational(numerator, denominator)).collect::<Vec<_>>();
            let content = Real::from(Rational::from_bigint(BigInt::from(6_u8).pow(content_exponent)));
            let polynomial: Vec<_> = values(polynomial)
                .into_iter()
                .map(|coefficient| coefficient * &content)
                .collect();
            let modulus = values(modulus);
            // Field division returns the trimmed remainder, with `[0]` for
            // zero; local-field reduction relies on the same storage.
            let expected = crate::root_isolation::divide_for_proof(
                polynomial.clone(),
                &modulus,
                crate::PredicatePolicy::STRICT,
            )
            .unwrap()
            .1;
            prop_assert_eq!(
                rational_polynomial_remainder_modulo(&polynomial, &modulus)
                    .unwrap().map(|row| row.collect::<Vec<_>>()),
                Some(expected),
            );
        }
    }

    /// Reduce 4,096-bit numerators against a negative-leading modulus and exercise unsupported
    /// inputs alongside exact zero.
    #[test]
    fn rational_product_modulo_handles_wide_coefficients_and_guards_its_domain() {
        let values = |count: usize, shift: usize| {
            (0..count)
                .map(|index| {
                    let numerator = (BigInt::one() << (4096 + 17 * index)) + (index + 1);
                    let denominator = (BigInt::one() << (shift + index)) + 3_u8;
                    Real::from(
                        Rational::from_bigint_fraction(numerator, denominator.magnitude().clone())
                            .unwrap(),
                    )
                })
                .collect::<Vec<_>>()
        };
        let left = values(10_usize, 192_usize);
        let right = values(9_usize, 256_usize);
        let mut modulus = vec![Real::zero(); 12];
        modulus[0] = rational(-2, 7);
        modulus[3] = rational(3, 11);
        modulus[11] = rational(-5, 13);
        assert_eq!(
            rational_polynomial_product_modulo(&left, &right, &modulus).unwrap(),
            Some(ordinary_product_remainder(&left, &right, &modulus))
        );
        assert_eq!(
            rational_polynomial_product_modulo(&[Real::zero()], &right, &modulus).unwrap(),
            Some(vec![Real::zero()])
        );
        let irrational = Real::from(2).sqrt().unwrap();
        assert!(
            rational_polynomial_product_modulo(std::slice::from_ref(&irrational), &right, &modulus)
                .unwrap()
                .is_none()
        );
        assert!(
            rational_polynomial_product_modulo(&left, std::slice::from_ref(&irrational), &modulus)
                .unwrap()
                .is_none()
        );
        assert!(
            rational_polynomial_product_modulo(&left, &right, &[irrational, Real::one()])
                .unwrap()
                .is_none()
        );
        for invalid in [vec![], vec![Real::zero()], vec![Real::one()]] {
            assert!(
                rational_polynomial_product_modulo(&left, &right, &invalid)
                    .unwrap()
                    .is_none()
            );
        }
        assert!(
            rational_polynomial_product_modulo(&[], &right, &modulus)
                .unwrap()
                .is_none()
        );
    }

    /// Recover x−2 from two rationally rescaled products with coprime cofactors.
    #[test]
    fn primitive_integer_gcd_avoids_rational_coefficient_growth() {
        // (x - 2)(x + 3) and (x - 2)(x² + 1), with unrelated rational
        // scales, have the primitive gcd x - 2.
        let left = [rational(-3, 1), rational(1, 2), rational(1, 2)];
        let right = [
            rational(-2, 3),
            rational(1, 3),
            rational(-2, 3),
            rational(1, 3),
        ];

        assert_eq!(
            primitive_gcd_rows(&left, &right).unwrap(),
            Some(vec![real(-2), real(1)])
        );
    }

    /// Stored zeros above either polynomial’s degree leave exact integer division unchanged.
    #[test]
    fn exact_integer_quotient_accepts_padded_divisors() {
        let dividend = [-6, -1, 1, 0].map(BigInt::from);
        for divisor in [vec![-3, 1], vec![-3, 1, 0], vec![-3, 1, 0, 0]] {
            let divisor: Vec<_> = divisor.into_iter().map(BigInt::from).collect();
            assert_eq!(
                integer_quotient_rows(&dividend, &divisor).unwrap(),
                Some(vec![BigInt::from(2), BigInt::one()])
            );
        }
        assert_eq!(integer_quotient_rows(&dividend, &[]).unwrap(), None);
        assert_eq!(
            integer_quotient_rows(&dividend, &[BigInt::zero(), BigInt::zero()]).unwrap(),
            None
        );
    }

    /// Distinguish the zero quotient from a zero divisor, nondivisibility and a nonrational
    /// coefficient.
    #[test]
    fn exact_quotient_declines_nondivisibility_and_nonrational_coefficients() {
        assert_eq!(
            rational_polynomial_exact_quotient(&[Real::zero()], &[real(1), real(2)]).unwrap(),
            Some(vec![Real::zero()]),
        );
        assert!(
            rational_polynomial_exact_quotient(&[Real::one()], &[Real::zero()])
                .unwrap()
                .is_none()
        );
        assert!(
            rational_polynomial_exact_quotient(&[real(1), real(1)], &[real(1), real(2)])
                .unwrap()
                .is_none()
        );
        assert!(
            rational_polynomial_exact_quotient(&[real(2).sqrt().unwrap()], &[real(1)])
                .unwrap()
                .is_none()
        );
    }

    /// In y, divide y⁴ + x by xy² − 1. Pseudo-division needs the
    /// full multiplier x³ despite skipping a power. The signed row
    /// is −x⁴ − x. Empty inner coefficients still occupy their powers.
    #[test]
    fn fiber_rows_keep_skipped_powers_and_stop_at_the_requested_prefix() {
        let a = [
            vec![real(0), real(1)],
            vec![],
            vec![],
            vec![],
            vec![real(1)],
        ];
        let b = [vec![real(-1)], vec![], vec![real(0), real(1)]];
        let second = vec![vec![real(-1)], vec![real(0)], vec![real(0), real(1)]];
        let last = vec![vec![real(0), real(-1), real(0), real(0), real(-1)]];
        for limit in [1, 2] {
            let mut rows = Vec::new();
            let result = rational_fiber_subresultants(
                a.iter().map(Vec::as_slice),
                b.iter().map(Vec::as_slice),
                |row| {
                    rows.push(row);
                    Ok::<_, TryReserveError>(rows.len() < limit)
                },
            );
            assert_eq!(result.unwrap(), Some(()));
            assert_eq!(rows, [second.clone(), last.clone()][..limit]);
        }
    }

    /// Require a unit GCD for exact sparse polynomials of degree 128 and 127.
    #[test]
    fn modular_gcd_certifies_coprimality_without_integer_coefficient_growth() {
        let mut left = vec![Real::zero(); 129];
        left[0] = real(1);
        left[128] = real(1);
        let mut right = vec![Real::zero(); 128];
        right[0] = real(3);
        right[127] = real(128);
        assert_eq!(
            primitive_gcd_rows(&left, &right).unwrap(),
            Some(vec![Real::one()])
        );
    }

    /// Compare signed multi-limb reduction against the independent floor remainder.
    #[test]
    fn limb_modulo_matches_exact_signed_remainders() {
        let wide = (BigInt::one() << 521_usize) + (BigInt::one() << 257_usize) + 123_456_789_u64;
        for value in [wide.clone(), -wide, BigInt::zero()] {
            for modulus in [65_521_u64, 2_147_483_647] {
                assert_eq!(
                    BigInt::from(bigint_modulo_u64(&value, modulus)),
                    value.mod_floor(&BigInt::from(modulus))
                );
            }
        }
    }

    /// Require the common monic linear factor from the modular GCD path.
    #[test]
    fn modular_gcd_retains_a_shared_factor() {
        let shared = [real(-2), real(1)];
        let left = [real(-6), real(1), real(1)];
        let right = [real(-2), real(1), real(-2), real(1)];
        assert_eq!(
            primitive_gcd_rows(&left, &right).unwrap(),
            Some(shared.to_vec())
        );
    }

    /// Recover a quadratic common factor whose coefficients require several modular images.
    #[test]
    fn modular_reconstruction_certifies_a_wide_primitive_gcd() {
        let wide = BigInt::one() << 192_usize;
        let factor = vec![&wide + 17_u8, -(&wide >> 1_usize) + 5_u8, BigInt::one()];
        let left = multiply_integer_polynomials(&factor, &[BigInt::from(-2_i8), BigInt::one()]);
        let right = multiply_integer_polynomials(&factor, &[BigInt::from(3_i8), BigInt::one()]);

        assert_eq!(
            modular_integer_polynomial_gcd(&left, &right).unwrap(),
            Some(factor)
        );
    }

    /// In F₅[x] modulo (x−1)²(x+1), a unit is nonzero at both
    /// 1 and −1. Its product with the inverse must equal one there
    /// and have zero derivative at 1. These three conditions determine
    /// the residue modulo this cubic, including its repeated factor.
    #[test]
    fn modular_inverse_replays_a_repeated_factor() {
        for code in 0..5_u64.pow(6) {
            let source: Vec<_> = (0..6).map(|i| code / 5_u64.pow(i) % 5).collect();
            let at_one = |row: &[u64]| row.iter().sum::<u64>() % 5;
            let at_minus_one = |row: &[u64]| {
                row.iter()
                    .enumerate()
                    .map(|(i, x)| if i % 2 == 0 { *x } else { 5 - x })
                    .sum::<u64>()
                    % 5
            };
            let derivative = |row: &[u64]| {
                row.iter()
                    .enumerate()
                    .map(|(i, x)| i as u64 * x)
                    .sum::<u64>()
                    % 5
            };
            let result = modular_polynomial_inverse(source.clone(), vec![1, 4, 4, 1], 5).unwrap();
            assert_eq!(
                result.is_some(),
                at_one(&source) != 0 && at_minus_one(&source) != 0
            );
            if let Some(inverse) = result {
                assert_eq!(inverse.len(), 3);
                assert_eq!(at_one(&source) * at_one(&inverse) % 5, 1);
                assert_eq!(at_minus_one(&source) * at_minus_one(&inverse) % 5, 1);
                assert_eq!(
                    (derivative(&source) * at_one(&inverse)
                        + at_one(&source) * derivative(&inverse))
                        % 5,
                    0
                );
            }
        }
    }

    /// Compare a degree-17 modular inverse with its finite geometric sum
    /// and decline zero divisors and unsupported inputs.
    #[test]
    fn modular_inverse_reconstructs_wide_coefficients_and_rejects_nonunits() {
        let wide = BigInt::one() << 64_usize;
        let degree = 17_usize;
        let mut modulus = vec![Real::zero(); degree + 1];
        modulus[0] = Real::one();
        modulus[degree] = Real::one();
        let source = vec![Real::from(Rational::from_bigint(-&wide)), Real::one()];
        let denominator = wide.pow(degree as u32) + BigInt::one();
        let expected = (0..degree)
            .map(|power| {
                Real::from(
                    Rational::from_bigint_fraction(
                        -wide.pow((degree - 1 - power) as u32),
                        denominator.magnitude().clone(),
                    )
                    .unwrap(),
                )
            })
            .collect::<Vec<_>>();
        assert_eq!(
            rational_polynomial_inverse_modulo(&source, &modulus).unwrap(),
            Some(expected)
        );
        assert!(
            rational_polynomial_inverse_modulo(&[real(-2), real(1)], &[real(-4), real(0), real(1)])
                .unwrap()
                .is_none()
        );
        assert!(
            rational_polynomial_inverse_modulo(&[Real::zero()], &modulus)
                .unwrap()
                .is_none()
        );
        assert!(
            rational_polynomial_inverse_modulo(&source, &[Real::one()])
                .unwrap()
                .is_none()
        );
        assert!(
            rational_polynomial_inverse_modulo(&[real(2).sqrt().unwrap()], &modulus)
                .unwrap()
                .is_none()
        );
    }

    /// Compute a direct coefficient convolution as an independent test oracle, preserving zero
    /// slots.
    fn multiply_integer_polynomials(left: &[BigInt], right: &[BigInt]) -> Vec<BigInt> {
        if left.is_empty() || right.is_empty() {
            return Vec::new();
        }
        let mut product = vec![BigInt::zero(); left.len() + right.len() - 1];
        for (left_index, left_coefficient) in left.iter().enumerate() {
            for (right_index, right_coefficient) in right.iter().enumerate() {
                product[left_index + right_index] += left_coefficient * right_coefficient;
            }
        }
        product
    }

    /// Compare packed and sparse products with coefficient convolution across sign choices,
    /// cancellation, padding and operand widths.
    #[test]
    fn packed_integer_products_preserve_signed_coefficients_and_zero_slots() {
        for (left_len, right_len) in [(0, 0), (0, 17), (1, 33), (7, 101), (32, 32), (65, 71)] {
            for bits in [1_usize, 63, 257, 1024] {
                let wide = (BigInt::one() << bits) - 1_u8;
                for signs in 0..4 {
                    let coefficients = |length: usize, alternate: bool| {
                        (0..length)
                            .map(|index| {
                                let value = &wide + BigInt::from(index % 5);
                                if alternate && index.is_multiple_of(2) {
                                    value
                                } else {
                                    -value
                                }
                            })
                            .collect::<Vec<_>>()
                    };
                    let mut left = coefficients(left_len, signs & 1 != 0);
                    let mut right = coefficients(right_len, signs & 2 != 0);
                    for sparse in [false, true] {
                        if sparse {
                            for polynomial in [&mut left, &mut right] {
                                for coefficient in polynomial.iter_mut().step_by(3) {
                                    *coefficient = BigInt::zero();
                                }
                                if let Some(last) = polynomial.last_mut() {
                                    *last = BigInt::zero();
                                }
                            }
                        }
                        assert_eq!(
                            integer_polynomial_product(&left, &right).unwrap(),
                            Some(multiply_integer_polynomials(&left, &right)),
                            "lengths=({left_len},{right_len}), bits={bits}, signs={signs}, sparse={sparse}",
                        );
                    }
                }
            }
        }
        let ones = vec![BigInt::one(); 64];
        let alternating = (0..64)
            .map(|i| BigInt::from(1 - 2 * (i % 2)))
            .collect::<Vec<_>>();
        assert_eq!(
            integer_polynomial_product(&ones, &alternating).unwrap(),
            Some(multiply_integer_polynomials(&ones, &alternating)),
        );
    }

    proptest! {
        /// Generate signed coefficients with wide shifts and compare each product coefficient
        /// against convolution.
        #[test]
        fn generated_integer_products_match_independent_convolution(
            left in prop::collection::vec(-100_i64..=100, 1..=80),
            right in prop::collection::vec(-100_i64..=100, 1..=80),
            shift in 0_usize..=160,
        ) {
            let left = left.into_iter().map(|value| BigInt::from(value) << shift).collect::<Vec<_>>();
            let right = right.into_iter().map(BigInt::from).collect::<Vec<_>>();
            prop_assert_eq!(
                integer_polynomial_product(&left, &right).unwrap(),
                Some(multiply_integer_polynomials(&left, &right)),
            );
        }

        /// Multiply integer factors and rescale dividend and divisor independently before
        /// recovering the known rational quotient.
        #[test]
        fn generated_exact_quotient_preserves_independent_rational_scales(
            divisor in prop::collection::vec(-9_i64..=9, 1..=8),
            quotient in prop::collection::vec(-9_i64..=9, 1..=8),
            dividend_scale in -7_i64..=7,
            divisor_scale in -7_i64..=7,
            denominator in 1_u64..=9,
        ) {
            prop_assume!(divisor.last().is_some_and(|coefficient| *coefficient != 0));
            prop_assume!(quotient.last().is_some_and(|coefficient| *coefficient != 0));
            prop_assume!(dividend_scale != 0 && divisor_scale != 0);
            let divisor = divisor.into_iter().map(BigInt::from).collect::<Vec<_>>();
            let quotient = quotient.into_iter().map(BigInt::from).collect::<Vec<_>>();
            let product = multiply_integer_polynomials(&divisor, &quotient);
            let numerator_scale = rational(dividend_scale, denominator);
            let divisor_scale = real(divisor_scale);
            let scaled = |polynomial: &[BigInt], scale: &Real| polynomial.iter()
                .map(|coefficient| Real::new(Rational::from_bigint(coefficient.clone())) * scale)
                .collect::<Vec<_>>();
            let expected = scaled(&quotient, &(&numerator_scale / &divisor_scale).unwrap());
            prop_assert_eq!(
                rational_polynomial_exact_quotient(
                    &scaled(&product, &numerator_scale),
                    &scaled(&divisor, &divisor_scale),
                ).unwrap(),
                Some(expected),
            );
        }

        /// Compare the inverse of a scaled linear form modulo x²+c with its conjugate divided by
        /// its norm.
        #[test]
        fn generated_modular_inverse_preserves_rational_scales(
            constant in -9_i64..=9,
            linear in -9_i64..=9,
            denominator in 1_u64..=9,
            positive in 1_i64..=9,
            modulus_scale in -9_i64..=9,
        ) {
            prop_assume!(constant != 0 || linear != 0);
            prop_assume!(modulus_scale != 0);
            // In Q[x]/(x^2+positive), (b+a*x)^-1 is
            // (b-a*x)/(b^2+positive*a^2), with no real-factor ambiguity.
            let source = [rational(constant, denominator), rational(linear, denominator)];
            let modulus = [real(positive * modulus_scale), Real::zero(), real(modulus_scale)];
            let norm = (constant * constant + positive * linear * linear) as u64;
            let mut expected = vec![rational(constant * denominator as i64, norm), rational(-linear * denominator as i64, norm)];
            if linear == 0 { expected.pop(); }
            prop_assert_eq!(rational_polynomial_inverse_modulo(&source, &modulus).unwrap(), Some(expected));
        }

        /// Multiply a known primitive factor by distinct monic linear cofactors and recover that
        /// factor exactly.
        #[test]
        fn generated_primitive_integer_gcd_recovers_shared_factor(
            factor in prop::collection::vec(-5_i64..=5, 1..=4),
            left_root in -5_i64..=5,
            right_root in -5_i64..=5,
        ) {
            prop_assume!(factor.last().is_some_and(|coefficient| *coefficient != 0));
            prop_assume!(left_root != right_root);
            let factor = primitive_integer_part(
                factor.into_iter().map(BigInt::from).collect()
            );
            let left = multiply_integer_polynomials(
                &factor,
                &[BigInt::from(-left_root), BigInt::one()],
            );
            let right = multiply_integer_polynomials(
                &factor,
                &[BigInt::from(-right_root), BigInt::one()],
            );
            let as_reals = |polynomial: Vec<BigInt>| {
                polynomial
                    .into_iter()
                    .map(Rational::from_bigint)
                    .map(Real::from)
                    .collect::<Vec<_>>()
            };
            let expected = as_reals(factor);

            prop_assert_eq!(
                primitive_gcd_rows(&as_reals(left), &as_reals(right)).unwrap(),
                Some(expected),
            );
        }
    }

    /// Check a cubic and an integer-valued quadratic with fractional power-basis coefficients.
    #[test]
    fn scaled_integer_interpolation_preserves_primitive_power_basis() {
        let samples = [real(5), real(4), real(15), real(50)];
        let scaled = interpolate_integer_samples_up_to_scale(&samples)
            .unwrap()
            .unwrap();
        assert_eq!(scaled, vec![real(5), real(-3), Real::zero(), real(2)]);

        let integer_valued_samples = [Real::zero(), Real::zero(), Real::one()];
        let scaled = interpolate_integer_samples_up_to_scale(&integer_valued_samples)
            .unwrap()
            .unwrap();
        assert_eq!(scaled, vec![Real::zero(), real(-1), Real::one()]);
    }

    /// Recover the constant one from 23 samples, retaining the 22 high zero slots.
    #[test]
    fn scaled_integer_interpolation_supports_factorials_beyond_i64() {
        let samples = vec![Real::one(); 23];
        let scaled = interpolate_integer_samples_up_to_scale(&samples)
            .unwrap()
            .unwrap();

        assert_eq!(scaled[0], Real::one());
        assert!(
            scaled[1..]
                .iter()
                .all(|coefficient| coefficient == &Real::zero())
        );
    }

    /// A noninteger rational sample declines integer interpolation.
    #[test]
    fn scaled_integer_interpolation_rejects_fractional_samples() {
        let fractional = Real::from(Rational::fraction(1, 2).unwrap());
        assert!(
            interpolate_integer_samples_up_to_scale(&[fractional])
                .unwrap()
                .is_none()
        );
    }
}
