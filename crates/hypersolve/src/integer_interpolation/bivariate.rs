//! Fraction-free subresultants in the fiber variable over the integer
//! polynomial ring. Reserve coefficient rows before filling them.
//! Integer magnitudes and scalar conversions allocate independently.

use super::*;

/// Ascending fiber powers with nonempty integer polynomials in the retained
/// variable as coefficients. The empty outer vector denotes zero.
type Polynomial = Vec<Vec<BigInt>>;

/// Emit Brown's subresultant sequence starting at the second polynomial.
/// The caller supplies nonincreasing fiber degrees and ascending coefficients
/// within each input. Clear one positive scale per input. Exact division
/// in `Z[t]` accounts for degree gaps without assuming irreducibility.
///
/// The callback checks degrees at the selected root. `Ok(false)` accepts
/// the prefix and stops before computing another row. Propagate callback
/// errors and refused buffers. `Ok(None)` declines the specialization for
/// a nonrational entry, invalid degrees or failed exact division. The
/// caller must then discard any prefix already delivered.
pub(crate) fn rational_fiber_subresultants<'a, E: From<TryReserveError>>(
    first: impl ExactSizeIterator<Item = &'a [Real]> + Clone,
    second: impl ExactSizeIterator<Item = &'a [Real]> + Clone,
    mut retain: impl FnMut(Vec<Vec<Real>>) -> Result<bool, E>,
) -> Result<Option<()>, E> {
    let Some(first) = integer_coefficients(first)? else {
        return Ok(None);
    };
    let Some(mut second) = integer_coefficients(second)? else {
        return Ok(None);
    };
    if second.is_empty() || first.len() < second.len() {
        return Ok(None);
    }
    let mut emit = |row: &Polynomial| {
        let mut output = reserved_row(row.len())?;
        for coefficient in row {
            let mut values = reserved_row(coefficient.len())?;
            values.extend(
                coefficient
                    .iter()
                    .cloned()
                    .map(Rational::from_bigint)
                    .map(Real::from),
            );
            output.push(values);
        }
        retain(output)
    };
    if !emit(&second)? {
        return Ok(Some(()));
    }
    let gap = first.len() - second.len();
    let mut next = pseudo_remainder(first, &second)?;
    if next.is_empty() {
        return Ok(Some(()));
    }
    if gap % 2 == 0 {
        for coefficient in &mut next {
            negate(coefficient);
        }
    }
    let mut scale = power(&second[second.len() - 1], gap)?;
    negate(&mut scale);
    while !next.is_empty() {
        let gap = second.len() - next.len();
        if !emit(&next)? || next.len() == 1 {
            break;
        }
        let mut divisor = product(&second[second.len() - 1], &power(&scale, gap)?)?;
        negate(&mut divisor);
        let mut remainder = pseudo_remainder(second, &next)?;
        for coefficient in &mut remainder {
            let Some(quotient) = divide_integer_row(std::mem::take(coefficient), &divisor)? else {
                return Ok(None);
            };
            *coefficient = trim_integer_polynomial(quotient);
        }
        let leading = &next[next.len() - 1];
        let mut negative_leading = reserved_row(leading.len())?;
        negative_leading.extend(leading.iter().map(|value| -value));
        scale = if gap > 1 {
            let Some(quotient) =
                divide_integer_row(power(&negative_leading, gap)?, &power(&scale, gap - 1)?)?
            else {
                return Ok(None);
            };
            quotient
        } else {
            negative_leading
        };
        second = next;
        next = trim(remainder);
    }
    Ok(Some(()))
}

/// Clear denominators across all powers together. Reshape by the original
/// ragged lengths before trimming. Keep an empty inner row as one zero.
fn integer_coefficients<'a>(
    coefficients: impl ExactSizeIterator<Item = &'a [Real]> + Clone,
) -> Result<Option<Polynomial>, TryReserveError> {
    let length = coefficients
        .clone()
        .fold(0usize, |sum, row| sum.saturating_add(row.len()));
    let Some(primitive) = rational_integer_entries(length, coefficients.clone().flatten())? else {
        return Ok(None);
    };
    let mut entries = primitive.into_iter();
    let mut rows = reserved_row(coefficients.len())?;
    for coefficient in coefficients {
        let mut row = reserved_row(coefficient.len().max(1))?;
        row.extend(entries.by_ref().take(coefficient.len()));
        rows.push(trim_integer_polynomial(row));
    }
    Ok(Some(trim(rows)))
}

/// Multiply in the retained variable. Exponent zero gives the constant one.
fn power(polynomial: &[BigInt], exponent: usize) -> Result<Vec<BigInt>, TryReserveError> {
    let mut result = reserved_row(1)?;
    result.push(BigInt::one());
    for _ in 0..exponent {
        result = product(&result, polynomial)?;
    }
    Ok(result)
}

/// Reverse the sign of a retained-variable coefficient without changing its powers.
fn negate(coefficient: &mut [BigInt]) {
    for value in coefficient {
        *value = -std::mem::take(value);
    }
}

/// Remove high fiber powers whose entire retained-variable coefficient vanishes.
fn trim(mut polynomial: Polynomial) -> Polynomial {
    while polynomial
        .last()
        .is_some_and(|coefficient| is_zero_integer_polynomial(coefficient))
    {
        polynomial.pop();
    }
    polynomial
}

/// Convolve two nonempty integer coefficient vectors and trim high zeros.
/// A layout that cannot hold the full product fails before multiplication.
fn product(first: &[BigInt], second: &[BigInt]) -> Result<Vec<BigInt>, TryReserveError> {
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

/// Pseudo-divide trimmed polynomials of nonincreasing degree with nonzero
/// divisor. The leading term cancels identically, so move it out before
/// scaling lower terms. Complete the nominal scaling for skipped powers.
/// A nonzero constant divisor leaves zero.
fn pseudo_remainder(
    mut dividend: Polynomial,
    divisor: &Polynomial,
) -> Result<Polynomial, TryReserveError> {
    let leading = divisor.last().expect("nonzero subresultant divisor");
    if divisor.len() == 1 {
        return Ok(Vec::new());
    }
    let mut steps = dividend.len() - divisor.len() + 1;
    while dividend.len() >= divisor.len() {
        let shift = dividend.len() - divisor.len();
        let top = dividend
            .pop()
            .expect("at least as many coefficients as the divisor");
        for coefficient in &mut dividend {
            *coefficient = product(coefficient, leading)?;
        }
        for (index, coefficient) in divisor[..divisor.len() - 1].iter().enumerate() {
            let subtract = product(coefficient, &top)?;
            let target = &mut dividend[shift + index];
            if target.len() < subtract.len() {
                target.try_reserve_exact(subtract.len() - target.len())?;
                target.resize_with(subtract.len(), BigInt::zero);
            }
            for (target, value) in target.iter_mut().zip(subtract) {
                *target -= value;
            }
            *target = trim_integer_polynomial(std::mem::take(target));
        }
        dividend = trim(dividend);
        steps -= 1;
    }
    for _ in 0..steps {
        for coefficient in &mut dividend {
            *coefficient = product(coefficient, leading)?;
        }
    }
    Ok(dividend)
}
