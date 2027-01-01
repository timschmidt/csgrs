//! Scalar basis conversion shared by curve and tensor surface consumers.

use super::*;
use crate::bivariate_arithmetic::{polynomial_add_scaled, power_product, power_table_with_unit};
use crate::curve_resultant::scale_exact_polynomial;
use crate::integer_interpolation::reserved_row;

/// Convert scalar Bernstein controls to ascending power coefficients,
/// including trailing zeros. Empty input denotes the zero polynomial.
/// This convenience allocates the result infallibly. Use
/// [`write_bernstein_power_basis`] to reuse storage or handle refusal.
pub fn bernstein_scalar_power_basis(values: &[Real]) -> Vec<Real> {
    let mut result = Vec::with_capacity(values.len());
    expand_bernstein(values, &mut result);
    result
}

/// Replace `output` with the ascending power coefficients of a scalar
/// Bernstein polynomial. Preserve the control count, including trailing
/// zeros. Empty input clears the output.
///
/// Reserve space for the entire result before replacing any entries.
/// A reservation error leaves the previous output intact. A vector
/// with room for the controls needs no further coefficient buffer.
/// Scalar arithmetic can still allocate and grow with the degree.
///
/// Through degree 32 the conversion sums scaled controls in basis
/// order. Higher degrees use forward differences
/// `binomial(n,k) * delta^k(values)[0]`. Both take quadratic scalar work.
pub fn write_bernstein_power_basis(
    values: &[Real],
    output: &mut Vec<Real>,
) -> Result<(), std::collections::TryReserveError> {
    output.try_reserve_exact(values.len().saturating_sub(output.len()))?;
    output.clear();
    expand_bernstein(values, output);
    Ok(())
}

/// Fill an empty vector with room for all controls. Copy a high-degree
/// net into the output before forming differences in those same slots.
fn expand_bernstein(values: &[Real], output: &mut Vec<Real>) {
    let Some(degree) = values.len().checked_sub(1) else {
        return;
    };
    if degree <= NATIVE_BERNSTEIN_MAX_DEGREE {
        output.resize(values.len(), Real::zero());
        bernstein_scalars_to_power_basis(values, output);
        return;
    }
    output.extend_from_slice(values);
    expand_differences(output);
}

/// Replace a nonempty row of Bernstein controls with ascending powers.
/// Each forward difference pass frees the last active slot for a
/// coefficient. Reverse the completed row once to restore power order.
pub(super) fn expand_differences(output: &mut [Real]) {
    let degree = output.len() - 1;
    let mut binomial = Real::one();
    for power in 0..=degree {
        let coefficient = &binomial * &output[0];
        let last = degree - power;
        for index in 0..last {
            output[index] = &output[index + 1] - &output[index];
        }
        output[last] = coefficient;
        if last == 0 {
            break;
        }
        binomial = (binomial * Real::from(last as u128) / Real::from((power + 1) as u128))
            .expect("positive integer binomial divisor");
    }
    output.reverse();
}

/// Expand the B-spline basis functions active on one positive-length knot span.
///
/// Returns `degree + 1` polynomials with ascending powers of the original knot
/// coordinate. Entry `j` belongs to control `span-degree+j`. With
/// `count = knots.len() - degree - 1`, require `0 < degree < count` and
/// `degree <= span < count`. The entire knot vector must be nondecreasing.
/// Repeated knots outside the active interval are allowed. Zero denominators
/// in the Cox–de Boor recurrence contribute zero terms.
///
/// Invalid dimensions, an out-of-range span, a decrease, a zero-length
/// active span, an undecided knot order and a failed exact division have
/// distinct statuses. A refused basis table, product, scaled term or
/// sum returns [`BsplineKnotSpanSubstitutionStatus::StorageUnavailable`]
/// without a partial basis. Cancellation or an earlier work denial returns
/// [`BsplineKnotSpanSubstitutionStatus::BudgetExhausted`] and leaves the
/// receipt in the enclosing work scope. The recurrence uses cubic scalar work
/// and quadratic live coefficient slots in the degree. The knot scan
/// is linear. `min_precision` bounds individual sign refinement, not
/// total work, scalar allocation or coefficient growth.
pub fn bspline_span_basis_power_basis(
    knots: &[Real],
    degree: usize,
    span: usize,
    min_precision: i32,
) -> Result<Vec<Vec<Real>>, BsplineKnotSpanSubstitutionStatus> {
    span_work()?;
    let basis = expand_span(knots, degree, span, min_precision);
    span_work().and(basis)
}

/// Certify the requested knot cell and build one row of the Cox–de Boor
/// triangle at a time. Poll at each knot gap and active basis function.
fn expand_span(
    knots: &[Real],
    degree: usize,
    span: usize,
    min_precision: i32,
) -> Result<Vec<Vec<Real>>, BsplineKnotSpanSubstitutionStatus> {
    use BsplineKnotSpanSubstitutionStatus as Status;
    let count = knots
        .len()
        .checked_sub(degree.checked_add(1).ok_or(Status::InvalidDegree)?)
        .ok_or(Status::InvalidKnotVectorLength)?;
    if degree == 0 || count <= degree {
        return Err(Status::InvalidDegree);
    }
    if span < degree || span >= count {
        return Err(Status::SpanOutOfRange);
    }
    let positive = |value: &Real| match value.certified_sign_until(min_precision) {
        CertifiedRealSign::Known {
            sign: RealSign::Negative,
            ..
        } => Err(Status::DecreasingKnotVector),
        CertifiedRealSign::Known {
            sign: RealSign::Zero,
            ..
        } => Ok(false),
        CertifiedRealSign::Known {
            sign: RealSign::Positive,
            ..
        } => Ok(true),
        CertifiedRealSign::Unknown { .. } => Err(Status::UndecidedKnotOrder),
    };
    for pair in knots.windows(2) {
        span_work()?;
        positive(&(&pair[1] - &pair[0]))?;
    }
    if !positive(&(&knots[span + 1] - &knots[span]))? {
        return Err(Status::ZeroLengthSpan);
    }
    let refused = |_| Status::StorageUnavailable;
    let mut previous = power_table_with_unit(0).map_err(refused)?;
    for order in 1..=degree {
        let mut next = reserved_row(order + 1).map_err(refused)?;
        for local in 0..=order {
            span_work()?;
            let i = span - order + local;
            let mut value = Vec::new();
            if local > 0 {
                let gap = &knots[i + order] - &knots[i];
                if positive(&gap)? {
                    let factor = (Real::one() / gap).map_err(|_| Status::DivisionFailed)?;
                    let term = power_product(&previous[local - 1], &[-&knots[i], Real::one()])
                        .map_err(refused)?;
                    value = scale_exact_polynomial(&term, &factor).map_err(refused)?;
                }
            }
            if local < order {
                let gap = &knots[i + order + 1] - &knots[i + 1];
                if positive(&gap)? {
                    let factor = (Real::one() / gap).map_err(|_| Status::DivisionFailed)?;
                    let term = power_product(
                        &previous[local],
                        &[knots[i + order + 1].clone(), Real::from(-1)],
                    )
                    .map_err(refused)?;
                    value = polynomial_add_scaled(&value, &term, &factor).map_err(refused)?;
                }
            }
            next.push(value);
        }
        previous = next;
    }
    Ok(previous)
}
