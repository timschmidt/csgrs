//! Exact integer polynomial kernels for rational resultants, selected fields and root counts.
//!
//! Coefficients are stored in ascending powers. Quotients, modular products, inverses and
//! remainders restore the input scale. Root polynomials can discard positive rational
//! content, while a GCD also chooses a positive leading sign. Sturm rows retain their signs.
//! A degree-preserving reduction can prove coprimality directly. Reconstructed
//! nonconstant GCDs and inverses need integer divisibility checks. The two
//! reconstruction schedules each try at most 256 primes. They do not poll
//! for cancellation inside those attempts or bound the cost of a scalar operation.

mod bivariate;
/// Supply signed subresultant rows of positively rescaled inputs until the callback stops.
pub(crate) use bivariate::rational_fiber_subresultants;

use std::collections::TryReserveError;

use hyperreal::{Rational, Real};
use num::{BigInt, Integer, One, Signed, Zero};

/// Clear one positive rational scale in place. Keep signs, order, high
/// zeros and the empty row. A coefficient without a stored rational
/// representation leaves the entire row unchanged. Reserve both scratch
/// rows before writing so a refusal cannot publish a normalized prefix.
/// Individual scalar payloads can still allocate independently.
pub(crate) fn normalize_positive_scale(coefficients: &mut [Real]) -> Result<(), TryReserveError> {
    let Some(row) = rational_integer_row(coefficients)? else {
        return Ok(());
    };
    for (coefficient, integer) in coefficients.iter_mut().zip(row) {
        *coefficient = Real::from(Rational::from_bigint(integer));
    }
    Ok(())
}

/// Return the positive-leading primitive GCD over the rationals.
/// Empty input represents zero. Two zero inputs yield one zero coefficient.
/// A nonrational entry declines the integer route. Only an inconclusive
/// modular image permits the exact pseudo-remainder fallback. A refused
/// row propagates through either route.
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
///
/// Reuse Hyperreal's signed integer pool for small coefficients, including
/// both units. A failed word conversion transfers the original magnitude
/// intact. Only the row reservation is fallible here. Private scalar
/// storage can still abort, including on a cold reuse-only miss.
pub(crate) fn real_row(row: Vec<BigInt>) -> Result<Vec<Real>, TryReserveError> {
    let mut output = reserved_row(row.len())?;
    output.extend(row.into_iter().map(|integer| {
        Real::from(match i64::try_from(&integer) {
            Ok(word) => Rational::new(word),
            Err(_) => Rational::from_bigint(integer),
        })
    }));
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

/// Bound the GCD degree from above using primes that preserve both
/// input degrees. A constant modular GCD proves coprimality directly.
/// For positive degree, keep the smallest bound seen and require a
/// primitive candidate of that degree to divide both inputs exactly.
/// If reconstruction fails, the caller uses pseudo-remainders.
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
mod tests;
