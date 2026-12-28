//! Optional Bezout inverses over the retained selected coefficient field.

use super::*;

/// Remove trailing coefficients proved zero in the selected parent field. An unresolved sign stops inversion with its error.
fn trim<C: SelectedAlgebraContext>(
    polynomial: &mut Vec<SelectedPolynomialValue>,
    policy: &C,
) -> Result<(), SelectedPolynomialError<C::Error>> {
    while let Some(leading) = polynomial.last() {
        if leading.sign_strict(policy)? != RealSign::Zero {
            break;
        }
        polynomial.pop();
    }
    Ok(())
}

/// Divide ascending coefficients by a nonempty monic divisor in the parent field.
/// Each leading term cancels exactly, leaving a remainder below the divisor degree.
fn monic_div_rem(
    mut polynomial: Vec<SelectedPolynomialValue>,
    divisor: &[SelectedPolynomialValue],
    parent: &SelectedPolynomialField,
) -> ArithmeticResult<(Vec<SelectedPolynomialValue>, Vec<SelectedPolynomialValue>)> {
    let degree = divisor.len() - 1;
    let count = polynomial.len().saturating_sub(degree).max(1);
    let mut quotient = reserved_row(count).map_err(|_| StorageUnavailable)?;
    quotient.resize(count, parent.constant(Real::zero())?);
    while polynomial.len() > degree {
        let leading = polynomial
            .pop()
            .expect("a leading coefficient is eliminated");
        let shift = polynomial.len() - degree;
        quotient[shift] = leading.clone();
        if leading.has_structurally_zero_numerator() {
            continue;
        }
        for (index, coefficient) in divisor[..degree].iter().enumerate() {
            polynomial[shift + index] =
                polynomial[shift + index].subtract(&leading.multiply(coefficient)?)?;
        }
    }
    Ok((quotient, polynomial))
}

/// Use an extended Euclidean computation against the defining polynomial to invert an extension value globally.
/// A shared factor can prevent global inversion even when the value is nonzero on its selected root.
/// In that case the caller can retain the local quotient. The Euclidean rows
/// carry their Bézout coefficients through each monic rescaling. A constant
/// remainder yields an inverse of the numerator, which is multiplied by the
/// original denominator. Reuse the product for negation. A refused
/// scratch row stops division before any local quotient fallback.
pub(super) fn reciprocal<C: SelectedAlgebraContext>(
    value: &SelectedPolynomialValue,
    policy: &C,
) -> Result<Option<SelectedPolynomialValue>, SelectedPolynomialError<C::Error>> {
    let FieldData::Extension { parent, monic, .. } = value.field().0.as_ref() else {
        return Ok(None);
    };
    let Coordinates::Extension {
        numerator,
        denominator,
    } = &value.0.coordinates
    else {
        return Ok(None);
    };
    // Constant numerators still need their parent-field inverse. In particular,
    // a proved parent image can leave a selected field with a linear relation;
    // keeping projective denominators there would undo normalization below it.
    let one = parent.constant(Real::one())?;
    let mut previous = copy_row(monic).map_err(|_| StorageUnavailable)?;
    let mut current = copy_row(numerator).map_err(|_| StorageUnavailable)?;
    let mut previous_coefficient =
        array_row([parent.constant(Real::zero())?]).map_err(|_| StorageUnavailable)?;
    let mut current_coefficient = array_row([one.clone()]).map_err(|_| StorageUnavailable)?;
    loop {
        trim(&mut current, policy)?;
        let Some(leading) = current.last() else {
            // A nonconstant gcd need not vanish at the selected real root.
            // Decline global inversion and keep its original local quotient.
            return Ok(None);
        };
        let inverse = leading.reciprocal_strict(policy)?;
        for coefficient in current.iter_mut().chain(&mut current_coefficient) {
            *coefficient = coefficient.multiply(&inverse)?;
        }
        // Both the remainder and its Bezout coefficient received the same
        // nonzero factor. Their relation modulo the original polynomial holds.
        *current.last_mut().expect("the row is nonzero") = one.clone();
        if current.len() == 1 {
            let inverse = value.field().reduce(current_coefficient)?;
            let product = multiply(denominator, &inverse, parent)?;
            return value
                .field()
                .extension_value(product, array_row([one]).map_err(|_| StorageUnavailable)?)
                .map(Some)
                .map_err(Into::into);
        }
        let (quotient, remainder) = monic_div_rem(previous, &current, parent)?;
        let mut negative = multiply(&quotient, &current_coefficient, parent)?;
        for coefficient in &mut negative {
            *coefficient = coefficient.scale(&Real::from(-1))?;
        }
        let next = value
            .field()
            .reduce(add(&previous_coefficient, &negative, parent)?)?;
        previous = current;
        current = remainder;
        previous_coefficient = current_coefficient;
        current_coefficient = next;
    }
}
