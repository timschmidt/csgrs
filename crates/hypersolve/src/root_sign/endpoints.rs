//! Root counts with endpoints retained in the same exact coefficient field.

use super::*;

/// Borrow a Sturm evaluation point for the lifetime of one signed-remainder traversal.
pub(super) enum FieldEndpoint<'a, C> {
    /// Horner evaluation uses the field's scalar multiplication.
    Real(
        /// External exact real used as the scalar in each Horner step.
        &'a Real,
    ),
    /// Horner evaluation multiplies in the coefficient field, preserving selected-root dependencies.
    Value(
        /// Element interpreted by the same field context as the polynomial coefficients.
        &'a C,
    ),
}

impl<C> FieldEndpoint<'_, C> {
    /// Return the sign at this endpoint, propagating the first field operation error.
    pub(super) fn sign_at<F: OrderedFieldPolynomialContext<C>>(
        &self,
        polynomial: &[C],
        field: &mut F,
    ) -> Result<Ordering, F::Error> {
        match self {
            Self::Real(point) => field_polynomial_sign(polynomial, point, field),
            Self::Value(point) => sign_at_value(polynomial, point, field),
        }
    }
}

/// Signs an ascending-coefficient polynomial at a retained field value.
/// The context owns coefficient/argument compatibility and exact sign decisions.
/// After work admission, empty input returns zero. Otherwise retain the leading coefficient,
/// apply one Horner step per lower power and sign the result. Copy errors propagate.
///
/// A shared work denial returns the field's [work error](OrderedFieldPolynomialContext::work_error).
pub fn ordered_field_polynomial_sign_at_value<C, F: OrderedFieldPolynomialContext<C>>(
    polynomial: &[C],
    point: &C,
    field: &mut F,
) -> Result<Ordering, F::Error> {
    checked_field_query(field, |field| sign_at_value(polynomial, point, field))
}

/// Horner evaluation inside an admitted count or a direct field-value query.
/// The caller owns the work checks for the complete operation.
fn sign_at_value<C, F: OrderedFieldPolynomialContext<C>>(
    polynomial: &[C],
    point: &C,
    field: &mut F,
) -> Result<Ordering, F::Error> {
    let Some((leading, remaining)) = polynomial.split_last() else {
        return Ok(Ordering::Equal);
    };
    let mut value = field.copy_coefficient(leading)?;
    for coefficient in remaining.iter().rev() {
        value = field.multiply(&value, point)?;
        value = field.add(&value, coefficient)?;
    }
    field.sign(&value)
}

/// Counts distinct roots in an open interval whose endpoints are exact values
/// in the coefficient field. No independent represented coordinates are needed.
///
/// The shared signed-remainder authority, positive-scale normalization and
/// bounded-remainder refusal are identical to [`ordered_field_count_roots`].
/// Reversed/zero-width intervals, endpoint roots, the zero polynomial and an
/// unavailable bounded chain return `None`. Nonzero constants return `Some(0)`.
/// Incompatible fields, undecided signs and failed copies retain the context error.
///
/// A shared work denial returns the field's [work error](OrderedFieldPolynomialContext::work_error).
pub fn ordered_field_count_roots_between_values<C, F: OrderedFieldPolynomialContext<C>>(
    defining: &[C],
    lower: &C,
    upper: &C,
    field: &mut F,
) -> Result<Option<usize>, F::Error> {
    checked_field_query(field, |field| {
        let negative_lower = field.scale(lower, &Real::from(-1))?;
        let width = field.add(upper, &negative_lower)?;
        if field.sign(&width)? != Ordering::Greater {
            return Ok(None);
        }
        count_roots_at_endpoints(
            defining,
            [FieldEndpoint::Value(lower), FieldEndpoint::Value(upper)],
            field,
        )
    })
}
