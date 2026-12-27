//! Positive common scaling for temporary ordered-field polynomials.

use super::*;

/// Lift the tuple to one selected field and clear its positive denominators together.
/// Normalize parent coefficients under a single common scale before rebuilding each numerator.
/// Incompatible fields, refused rows and failed arithmetic leave the caller's tuple intact.
pub(super) fn positive_scale(
    field: &SelectedPolynomialField,
    coefficients: &[SelectedPolynomialValue],
) -> ArithmeticResult<Vec<SelectedPolynomialValue>> {
    let mut values = reserved_row(coefficients.len()).map_err(|_| StorageUnavailable)?;
    for coefficient in coefficients {
        values.push(field.lift(coefficient)?);
    }
    match field.0.as_ref() {
        FieldData::Recursive(native) => {
            let one = unavailable(native.constant(Real::one()))?;
            let mut parts = reserved_row(values.len()).map_err(|_| StorageUnavailable)?;
            for value in &values {
                let Coordinates::Recursive(scalar) = &value.0.coordinates else {
                    return Err(SelectedPolynomialArithmeticError::IncompatibleField);
                };
                parts.push((scalar.numerator.clone(), scalar.denominator.clone()));
            }
            let mut numerators = clear_denominators(parts, [one.clone(), one.clone()], |a, b| {
                unavailable(a.multiply(b))
            })?;
            RecursiveQuadraticValue::normalize_positive_scale(&mut numerators)
                .map_err(|_| StorageUnavailable)?;
            for (value, numerator) in values.iter_mut().zip(numerators) {
                *value = SelectedPolynomialValue(Arc::new(ValueData {
                    field: field.clone(),
                    coordinates: Coordinates::Recursive(RecursiveQuadraticProjectiveScalar {
                        numerator,
                        denominator: one.clone(),
                    }),
                }));
            }
        }
        FieldData::Extension { parent, .. } => {
            let one = [parent.constant(Real::one())?];
            let mut parts = reserved_row(values.len()).map_err(|_| StorageUnavailable)?;
            for value in &values {
                let Coordinates::Extension {
                    numerator,
                    denominator,
                } = &value.0.coordinates
                else {
                    return Err(SelectedPolynomialArithmeticError::IncompatibleField);
                };
                parts.push((
                    copy_row(numerator).map_err(|_| StorageUnavailable)?,
                    copy_row(denominator).map_err(|_| StorageUnavailable)?,
                ));
            }
            let units = [
                copy_row(&one).map_err(|_| StorageUnavailable)?,
                copy_row(&one).map_err(|_| StorageUnavailable)?,
            ];
            let numerators = clear_denominators(parts, units, |a, b| {
                if matches!(a.as_slice(), [value] if value.stored_one()) {
                    return copy_row(b).map_err(|_| StorageUnavailable);
                }
                if matches!(b.as_slice(), [value] if value.stored_one()) {
                    return copy_row(a).map_err(|_| StorageUnavailable);
                }
                field.reduce(multiply(a, b, parent)?)
            })?;
            // Scale the entire ragged row at once. Recover each boundary from
            // the original numerator and reuse its verified storage.
            let count = numerators
                .iter()
                .try_fold(0usize, |sum, row| sum.checked_add(row.len()))
                .ok_or(StorageUnavailable)?;
            let mut coefficients = reserved_row(count).map_err(|_| StorageUnavailable)?;
            for row in &numerators {
                coefficients.extend_from_slice(row);
            }
            let normalized = positive_scale(parent, &coefficients)?;
            let mut offset = 0;
            for (value, mut numerator) in values.iter_mut().zip(numerators) {
                let end = offset + numerator.len();
                numerator.clone_from_slice(&normalized[offset..end]);
                offset = end;
                *value = SelectedPolynomialValue(Arc::new(ValueData {
                    field: field.clone(),
                    coordinates: Coordinates::Extension {
                        numerator,
                        denominator: copy_row(&one).map_err(|_| StorageUnavailable)?,
                    },
                }));
            }
        }
    }
    Ok(values)
}

/// Multiply each numerator by the product of the other denominators in input order.
/// Start both passes at unity and transfer each prefix into its reserved slot.
/// Propagate the first storage or multiplication failure before returning any row.
fn clear_denominators<T>(
    parts: Vec<(T, T)>,
    [mut product, mut suffix]: [T; 2],
    multiply: impl Fn(&T, &T) -> ArithmeticResult<T>,
) -> ArithmeticResult<Vec<T>> {
    let mut prefixes = reserved_row(parts.len()).map_err(|_| StorageUnavailable)?;
    for (_, denominator) in &parts {
        let next = multiply(&product, denominator)?;
        prefixes.push(product);
        product = next;
    }
    let mut result = reserved_row(parts.len()).map_err(|_| StorageUnavailable)?;
    for ((numerator, denominator), prefix) in parts.into_iter().zip(prefixes).rev() {
        result.push(multiply(&multiply(&numerator, &prefix)?, &suffix)?);
        suffix = multiply(&denominator, &suffix)?;
    }
    result.reverse();
    Ok(result)
}
