//! Polynomial evaluation in a shared projective selected field.

use super::*;
use crate::integer_interpolation::{array_row, reserved_row};

/// Evaluate the homogeneous form of `P` in one retained coordinate field.
///
/// A coefficient at `(i,j)` contributes `c * x^i * y^j * w^(degree-i-j)`.
/// This polynomial is defined even at `w = 0`. Interpreting it as
/// `w^degree * P(x/w, y/w)` requires the caller to establish a nonzero `w`.
/// Evaluate several equations at a common degree to retain the same scale.
///
/// All three coordinates must belong to one retained field, including for a
/// zero polynomial. Embed independently constructed fields before evaluation.
/// Incompatible fields or insufficient degree for a potentially nonzero
/// term give `Unsupported`. Preserve storage and arithmetic failures. The
/// three tables of powers each have `degree + 1` entries. Their length alone
/// does not bound the cost of arithmetic inside the field.
pub fn evaluate_bivariate_homogeneous_polynomial(
    polynomial: &BivariatePolynomial,
    x: &RecursiveQuadraticValue,
    y: &RecursiveQuadraticValue,
    w: &RecursiveQuadraticValue,
    degree: usize,
) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
    check_arithmetic_work()?;
    let field = w.field();
    if !field.same_field(&x.field()) || !field.same_field(&y.field()) {
        return Err(UncertaintyReason::Unsupported);
    }
    let powers = |value: &RecursiveQuadraticValue| {
        let mut powers = reserved_row(
            degree
                .checked_add(1)
                .ok_or(UncertaintyReason::StorageUnavailable)?,
        )?;
        powers.push(field.constant(Real::one())?);
        for i in 0..degree {
            powers.push(powers[i].multiply(value)?);
        }
        Ok::<_, UncertaintyReason>(powers)
    };
    let xs = powers(x)?;
    let ys = powers(y)?;
    let ws = powers(w)?;
    let mut result = field.constant(Real::zero())?;
    for (i, row) in polynomial.coefficients.iter().enumerate() {
        for (j, coefficient) in row.iter().enumerate() {
            if coefficient.definitely_zero() {
                continue;
            }
            let k = degree
                .checked_sub(i.checked_add(j).ok_or(UncertaintyReason::Unsupported)?)
                .ok_or(UncertaintyReason::Unsupported)?;
            let term = xs[i]
                .multiply(&ys[j])?
                .multiply(&ws[k])?
                .scale(coefficient)?;
            result = result.add(&term)?;
        }
    }
    check_arithmetic_work()?;
    Ok(result)
}

/// Substitutes polynomial homogeneous coordinates into a bivariate equation.
///
/// A term `c x^i y^j` contributes `c X(t)^i Y(t)^j W(t)^(degree-i-j)`
/// to the returned ascending coefficients. At zero weight only terms with
/// `i + j == degree` survive. Wherever `W(t)` is nonzero, the result equals
/// `W(t)^degree * P(X(t)/W(t), Y(t)/W(t))`. Each coefficient retains the input
/// field and its joint selections. `degree` may exceed the
/// active total degree of `P` when several equations need a common degree.
///
/// All three coordinate polynomials must be nonempty and use one field.
/// Incompatible fields or insufficient degree give `Unsupported`. Preserve
/// storage and arithmetic failures. The result retains homogeneous factors.
/// Callers interpreting it on a rational chart must preserve the original
/// denominator guards, parameter domain and branch selection. Each power
/// table holds `degree + 1` polynomials whose lengths can grow with both
/// the coordinate degrees and the chosen homogenizing degree.
/// Scale each temporary product in place. Refusing a table or row
/// discards the partial sum. Individual field values and their scalar
/// operations may still allocate separately.
pub fn compose_bivariate_homogeneous_polynomial(
    polynomial: &BivariatePolynomial,
    x: &[RecursiveQuadraticValue],
    y: &[RecursiveQuadraticValue],
    w: &[RecursiveQuadraticValue],
    degree: usize,
) -> Result<Vec<RecursiveQuadraticValue>, UncertaintyReason> {
    check_arithmetic_work()?;
    let count = degree
        .checked_add(1)
        .ok_or(UncertaintyReason::StorageUnavailable)?;
    let field = w.first().ok_or(UncertaintyReason::Unsupported)?.field();
    if x.is_empty()
        || y.is_empty()
        || x.iter()
            .chain(y)
            .chain(w)
            .any(|value| !field.same_field(&value.field()))
    {
        return Err(UncertaintyReason::Unsupported);
    }
    for (i, row) in polynomial.coefficients.iter().enumerate() {
        for (j, coefficient) in row.iter().enumerate() {
            if !coefficient.definitely_zero()
                && i.checked_add(j).ok_or(UncertaintyReason::Unsupported)? > degree
            {
                return Err(UncertaintyReason::Unsupported);
            }
        }
    }
    let powers = |coordinate: &[RecursiveQuadraticValue]| {
        let mut powers = reserved_row(count)?;
        powers.push(array_row([field.constant(Real::one())?])?);
        for i in 0..degree {
            powers.push(recursive_quadratic_polynomial_multiply(
                &powers[i], coordinate,
            )?);
        }
        Ok::<_, UncertaintyReason>(powers)
    };
    let xs = powers(x)?;
    let ys = powers(y)?;
    let ws = powers(w)?;
    let mut result = array_row([field.constant(Real::zero())?])?;
    for (i, row) in polynomial.coefficients.iter().enumerate() {
        for (j, coefficient) in row.iter().enumerate() {
            if coefficient.definitely_zero() {
                continue;
            }
            let k = degree
                .checked_sub(i.checked_add(j).ok_or(UncertaintyReason::Unsupported)?)
                .ok_or(UncertaintyReason::Unsupported)?;
            let product = recursive_quadratic_polynomial_multiply(&xs[i], &ys[j])?;
            let mut term = recursive_quadratic_polynomial_multiply(&product, &ws[k])?;
            for value in &mut term {
                *value = value.scale(coefficient)?;
            }
            result = recursive_quadratic_polynomial_combine(&result, &term, false)?;
        }
    }
    check_arithmetic_work()?;
    Ok(result)
}
