//! Determinants of square matrices over a selected algebraic field with
//! one polynomial variable. An image uses the free variable z. A source
//! subresultant reduces products modulo the retained fiber in u.
//!
//! Coefficients are in ascending powers. Only a manifest rational unit
//! can serve as a pivot in the quotient, where a nonzero residue may be
//! a zero divisor. The division-free recurrence works in both rings.
//! Poll the enclosing scope before filling matrix rows. Recursion retains
//! the principal minors, and a single scalar operation can still be costly.

use super::*;

#[cfg(test)]
mod tests;

/// Test whether every coefficient has an immediately zero numerator, including the empty polynomial.
fn is_structurally_zero(polynomial: &[LocalFieldElement]) -> bool {
    polynomial
        .iter()
        .all(local_field_element_is_structurally_zero)
}

/// Construct the multiplicative identity as a constant of the current field.
fn one(field: &LocalAlgebraicField) -> Result<LocalPolynomial, LocalFieldError> {
    Ok(array_row([LocalFieldElement::from_polynomial(
        array_row([Real::one()])?,
        field,
    )?])?)
}

/// Add corresponding powers or subtract the second row from the first.
/// A structural zero allows copying or negating the other row without
/// a sign query. Otherwise trim the sum over the selected base.
pub(super) fn combine(
    first: &[LocalFieldElement],
    second: &[LocalFieldElement],
    subtract: bool,
    field: &mut LocalAlgebraicField,
) -> Result<LocalPolynomial, LocalFieldError> {
    if is_structurally_zero(second) {
        return Ok(copy_local_polynomial(first)?);
    }
    if is_structurally_zero(first) {
        return Ok(if subtract {
            negated(second)?
        } else {
            copy_local_polynomial(second)?
        });
    }
    let mut result = reserved_row(first.len().max(second.len()))?;
    for power in 0..first.len().max(second.len()) {
        // At most one side needs padding. Borrow every stored coefficient,
        // including its selected-field denominator.
        let padding;
        let (left, right) = match (first.get(power), second.get(power)) {
            (Some(left), Some(right)) => (left, right),
            (Some(left), None) => {
                padding = LocalFieldElement::constant(Real::zero())?;
                (left, &padding)
            }
            (None, Some(right)) => {
                padding = LocalFieldElement::constant(Real::zero())?;
                (&padding, right)
            }
            (None, None) => unreachable!("power is below the larger coefficient count"),
        };
        result.push(if subtract {
            left.subtract(right, field)?
        } else {
            left.add(right, field)?
        });
    }
    trim_local_polynomial(&mut result, field)?;
    Ok(result)
}

/// Convolve in increasing power order. Skip structural zeros and supply
/// explicit zeros for untouched slots. A length overflow or refused
/// scratch row stops the product before any coefficient is returned.
pub(super) fn multiply(
    first: &[LocalFieldElement],
    second: &[LocalFieldElement],
    field: &mut LocalAlgebraicField,
) -> Result<LocalPolynomial, LocalFieldError> {
    if is_structurally_zero(first) || is_structurally_zero(second) {
        return Ok(local_polynomial_zero()?);
    }
    let length = first
        .len()
        .checked_add(second.len())
        .and_then(|length| length.checked_sub(1))
        .ok_or(LocalFieldError::StorageUnavailable)?;
    let mut result: Vec<Option<LocalFieldElement>> = reserved_row(length)?;
    result.resize_with(length, || None);
    for (first_power, first_coefficient) in first.iter().enumerate() {
        check_work()?;
        if local_field_element_is_structurally_zero(first_coefficient) {
            continue;
        }
        for (second_power, second_coefficient) in second.iter().enumerate() {
            if local_field_element_is_structurally_zero(second_coefficient) {
                continue;
            }
            let product = first_coefficient.multiply(second_coefficient, field)?;
            let target = &mut result[first_power + second_power];
            match target {
                Some(retained) => *retained = retained.add(&product, field)?,
                None => *target = Some(product),
            }
        }
    }
    let mut product = reserved_row(length)?;
    for coefficient in result {
        product.push(match coefficient {
            Some(value) => value,
            None => LocalFieldElement::constant(Real::zero())?,
        });
    }
    trim_local_polynomial(&mut product, field)?;
    Ok(product)
}

/// Multiply by one base-field element and trim on the selected sheet.
pub(super) fn scale(
    polynomial: &[LocalFieldElement],
    scale: &LocalFieldElement,
    field: &mut LocalAlgebraicField,
) -> Result<LocalPolynomial, LocalFieldError> {
    if is_structurally_zero(polynomial) || local_field_element_is_structurally_zero(scale) {
        return Ok(local_polynomial_zero()?);
    }
    let mut result = reserved_row(polynomial.len())?;
    for coefficient in polynomial {
        result.push(coefficient.multiply(scale, field)?);
    }
    trim_local_polynomial(&mut result, field)?;
    Ok(result)
}

/// Clone the coefficient sequence with every numerator negated, retaining its denominators.
pub(super) fn negated(
    polynomial: &[LocalFieldElement],
) -> Result<LocalPolynomial, TryReserveError> {
    let mut row = copy_local_polynomial(polynomial)?;
    for coefficient in &mut row {
        coefficient.negate();
    }
    Ok(row)
}

/// In the source quotient reduce each product by the fiber equation.
/// For a free image variable retain every power.
fn multiply_reduced(
    first: &[LocalFieldElement],
    second: &[LocalFieldElement],
    modulus: Option<&[LocalFieldElement]>,
    field: &mut LocalAlgebraicField,
) -> Result<LocalPolynomial, LocalFieldError> {
    let product = multiply(first, second, field)?;
    match modulus {
        Some(modulus) => local_polynomial_remainder(product, modulus, field),
        None => Ok(product),
    }
}

/// Eliminates a manifest rational unit before expanding a determinant.
///
/// Schur reduction needs only this scalar's inverse, even when the source
/// quotient has zero divisors. Moving row r and column c to the front changes
/// the determinant by (-1)^(r+c). Every product keeps the same source modulus.
fn eliminate_scalar_unit(
    entries: &[LocalPolynomial],
    dimension: usize,
    modulus: Option<&[LocalFieldElement]>,
    field: &mut LocalAlgebraicField,
) -> Result<Option<LocalPolynomial>, LocalFieldError> {
    let Some((index, pivot)) = entries.iter().enumerate().find_map(|(index, entry)| {
        let [value] = entry.as_slice() else {
            return None;
        };
        let [constant] = value.numerator.as_slice() else {
            return None;
        };
        (value.denominator.is_none()
            && constant.exact_rational_ref().is_some()
            && !constant.definitely_zero())
        .then_some((index, constant))
    }) else {
        return Ok(None);
    };
    let pivot_row = index / dimension;
    let pivot_column = index % dimension;
    let inverse = LocalFieldElement::from_polynomial(
        array_row([(Real::one() / pivot).map_err(|_| LocalFieldError::Undecided)?])?,
        field,
    )?;
    // The caller already checked the enclosing square layout.
    let mut minor = reserved_row((dimension - 1) * (dimension - 1))?;
    for row in 0..dimension {
        check_work()?;
        if row == pivot_row {
            continue;
        }
        let multiplier = scale(&entries[row * dimension + pivot_column], &inverse, field)?;
        for column in 0..dimension {
            if column == pivot_column {
                continue;
            }
            let removed = multiply_reduced(
                &multiplier,
                &entries[pivot_row * dimension + column],
                modulus,
                field,
            )?;
            minor.push(combine(
                &entries[row * dimension + column],
                &removed,
                true,
                field,
            )?);
        }
    }
    let minor_determinant = determinant(&minor, dimension - 1, modulus, field)?;
    let signed_pivot = if (pivot_row + pivot_column).is_multiple_of(2) {
        pivot.clone()
    } else {
        -pivot
    };
    Ok(Some(scale(
        &minor_determinant,
        &LocalFieldElement::from_polynomial(array_row([signed_pivot])?, field)?,
        field,
    )?))
}

/// Determinant over a commutative polynomial or source quotient ring.
/// Manifest rational units reduce source-quotient matrices first. Otherwise,
/// division-free Berkowitz arithmetic needs no inverse in the quotient ring.
/// A failed pivot proof can use that fallback while the work scope remains
/// live. A refused pivot table, denied refinement or cancellation
/// stops the determinant before another algorithm can run.
pub(super) fn determinant(
    entries: &[LocalPolynomial],
    dimension: usize,
    modulus: Option<&[LocalFieldElement]>,
    field: &mut LocalAlgebraicField,
) -> Result<LocalPolynomial, LocalFieldError> {
    check_work()?;
    if entries.len()
        != dimension
            .checked_mul(dimension)
            .ok_or(LocalFieldError::Undecided)?
    {
        return Err(LocalFieldError::Undecided);
    }
    if dimension > 2 && modulus.is_some() {
        let pivot = eliminate_scalar_unit(entries, dimension, modulus, field);
        check_work()?;
        match pivot {
            Ok(Some(determinant)) => return Ok(determinant),
            Err(
                error @ (LocalFieldError::BudgetExhausted | LocalFieldError::StorageUnavailable),
            ) => return Err(error),
            Ok(None) | Err(_) => {}
        }
    }
    let mut determinant = match dimension {
        0 => one(field)?,
        1 => copy_local_polynomial(&entries[0])?,
        2 => {
            let diagonal = multiply_reduced(&entries[0], &entries[3], modulus, field)?;
            let off_diagonal = multiply_reduced(&entries[1], &entries[2], modulus, field)?;
            combine(&diagonal, &off_diagonal, true, field)?
        }
        _ => {
            let mut characteristic = characteristic_polynomial(entries, dimension, modulus, field)?;
            let mut determinant = characteristic.pop().ok_or(LocalFieldError::Undecided)?;
            if dimension % 2 == 1 {
                for coefficient in &mut determinant {
                    coefficient.negate();
                }
            }
            determinant
        }
    };
    check_work()?;
    trim_local_polynomial(&mut determinant, field)?;
    Ok(determinant)
}

/// Compute det(tI − A) in descending powers of t by the Berkowitz recurrence.
/// For A = `[[a, R], [C, M]]`, convolve the characteristic row of M with
/// (1, −a, −RC, −RMC, …), stopping at the constant coefficient.
/// The working vector holds successive MᵏC. No division by a residue or
/// by the coefficient index is needed.
fn characteristic_polynomial(
    entries: &[LocalPolynomial],
    dimension: usize,
    modulus: Option<&[LocalFieldElement]>,
    field: &mut LocalAlgebraicField,
) -> Result<Vec<LocalPolynomial>, LocalFieldError> {
    if entries.len()
        != dimension
            .checked_mul(dimension)
            .ok_or(LocalFieldError::Undecided)?
    {
        return Err(LocalFieldError::Undecided);
    }
    if dimension == 0 {
        return Ok(array_row([one(field)?])?);
    }
    if dimension == 1 {
        return Ok(array_row([one(field)?, negated(&entries[0])?])?);
    }

    let minor_dimension = dimension - 1;
    let mut minor = reserved_row(minor_dimension * minor_dimension)?;
    for row in 1..dimension {
        check_work()?;
        for column in 1..dimension {
            minor.push(copy_local_polynomial(&entries[row * dimension + column])?);
        }
    }
    check_work()?;
    let minor_characteristic = characteristic_polynomial(&minor, minor_dimension, modulus, field)?;

    check_work()?;
    let mut first_column = reserved_row(dimension + 1)?;
    first_column.push(one(field)?);
    first_column.push(negated(&entries[0])?);
    let row = &entries[1..dimension];
    let mut vector = reserved_row(minor_dimension)?;
    for source_row in 1..dimension {
        vector.push(copy_local_polynomial(&entries[source_row * dimension])?);
    }
    for power in 0..minor_dimension {
        check_work()?;
        let mut product: Option<LocalPolynomial> = None;
        for (left, right) in row.iter().zip(&vector) {
            if is_structurally_zero(left) || is_structurally_zero(right) {
                continue;
            }
            let term = multiply_reduced(left, right, modulus, field)?;
            product = Some(match product {
                Some(product) => combine(&product, &term, false, field)?,
                None => term,
            });
        }
        let mut product = product.map_or_else(local_polynomial_zero, Ok)?;
        for coefficient in &mut product {
            coefficient.negate();
        }
        first_column.push(product);
        if power + 1 == minor_dimension {
            break;
        }
        let mut next = reserved_row(minor_dimension)?;
        for matrix_row in 0..minor_dimension {
            check_work()?;
            let mut value: Option<LocalPolynomial> = None;
            for matrix_column in 0..minor_dimension {
                if is_structurally_zero(&minor[matrix_row * minor_dimension + matrix_column])
                    || is_structurally_zero(&vector[matrix_column])
                {
                    continue;
                }
                let term = multiply_reduced(
                    &minor[matrix_row * minor_dimension + matrix_column],
                    &vector[matrix_column],
                    modulus,
                    field,
                )?;
                value = Some(match value {
                    Some(value) => combine(&value, &term, false, field)?,
                    None => term,
                });
            }
            next.push(value.map_or_else(local_polynomial_zero, Ok)?);
        }
        vector = next;
    }

    let mut characteristic = reserved_row(dimension + 1)?;
    for output_power in 0..=dimension {
        check_work()?;
        let mut coefficient: Option<LocalPolynomial> = None;
        for source_power in 0..minor_characteristic.len().min(output_power + 1) {
            let factor = &first_column[output_power - source_power];
            if is_structurally_zero(factor)
                || is_structurally_zero(&minor_characteristic[source_power])
            {
                continue;
            }
            let term =
                multiply_reduced(factor, &minor_characteristic[source_power], modulus, field)?;
            coefficient = Some(match coefficient {
                Some(coefficient) => combine(&coefficient, &term, false, field)?,
                None => term,
            });
        }
        characteristic.push(coefficient.map_or_else(local_polynomial_zero, Ok)?);
    }
    Ok(characteristic)
}
