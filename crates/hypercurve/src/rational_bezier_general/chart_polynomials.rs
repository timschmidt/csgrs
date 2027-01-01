//! Ascending power rows for homogeneous chart evaluation and inversion.
//! Keep the full authored lengths, including high zero coefficients.
//! Reserve coefficient vectors before filling them. Scalar operations
//! retain their own allocation and precision contracts.

use super::*;
use crate::policy::{classify_with_work, poll_work};
use crate::storage::workspace;

/// Pair a projective line with (X,Y,W). A missing high coefficient
/// contributes zero and three empty rows still give the zero constant.
pub(super) fn homogeneous_linear_form(
    curve: &RationalParametricCurve2,
    coefficients: &[Real; 3],
) -> Classification<Vec<Real>> {
    let coordinates = [&curve.x_numerator, &curve.y_numerator, &curve.weight];
    let size = coordinates.iter().fold(1, |n, row| n.max(row.len()));
    let mut form = decided!(workspace(size));
    form.resize_with(size, Real::zero);
    for (coordinate, scale) in coordinates.into_iter().zip(coefficients) {
        decided!(poll_work());
        add_scaled_power_polynomial(&mut form, coordinate, scale);
    }
    decided_after_work(form)
}

/// Add a scaled row without changing its degree or allocating a second
/// accumulator. Callers supply space for every source coefficient.
pub(super) fn add_scaled_power_polynomial(target: &mut [Real], source: &[Real], scale: &Real) {
    for (target, source) in target[..source.len()].iter_mut().zip(source) {
        *target = &*target + source * scale;
    }
}

/// Add two chart rows, preserving the high slots of the longer one.
pub(super) fn add_power_polynomials(left: &[Real], right: &[Real]) -> Classification<Vec<Real>> {
    let size = left.len().max(right.len());
    let mut sum = decided!(workspace(size));
    sum.extend_from_slice(left);
    sum.resize_with(size, Real::zero);
    add_scaled_power_polynomial(&mut sum, right, &Real::one());
    decided_after_work(sum)
}

/// Multiply every coefficient by one scalar, including the high zeros
/// used to align a homogeneous coordinate with its weight.
pub(super) fn scale_power_polynomial(
    coefficients: &[Real],
    scale: &Real,
) -> Classification<Vec<Real>> {
    let mut row = decided!(workspace(coefficients.len()));
    row.extend(coefficients.iter().map(|coefficient| coefficient * scale));
    decided_after_work(row)
}

/// Subtract ascending coefficients, padding on either side by zero.
/// A refused row cannot certify equality at a chart endpoint.
pub(super) fn subtract_power_polynomials(
    left: &[Real],
    right: &[Real],
) -> Classification<Vec<Real>> {
    let size = left.len().max(right.len());
    let mut row = decided!(workspace(size));
    row.extend((0..size).map(|index| {
        left.get(index).cloned().unwrap_or_else(Real::zero)
            - right.get(index).cloned().unwrap_or_else(Real::zero)
    }));
    decided_after_work(row)
}

/// Replace N/D by (N−start·D)/(span·D) without cancelling factors.
/// A negative span reverses orientation. The caller checks the original
/// domain and nonzero denominator before accepting a selected image.
/// Withhold both rows if any allocation or work check fails.
pub(super) fn local_parameter_map(
    numerator: &[Real],
    denominator: &[Real],
    start: &Real,
    span: &Real,
) -> Classification<(Vec<Real>, Vec<Real>)> {
    classify_with_work(|| {
        let shift = decided!(scale_power_polynomial(denominator, start));
        let offset = decided!(subtract_power_polynomials(numerator, &shift));
        let weight = decided!(scale_power_polynomial(denominator, span));
        Classification::Decided((offset, weight))
    })
}

impl PolynomialGraph2 {
    /// Pull back the graph's affine coordinate along a homogeneous
    /// curve. This gives a candidate parameter before range and incidence
    /// checks, including for curves with unequal coordinate degrees.
    pub(super) fn parameter_map(
        &self,
        basis: &RationalParametricCurve2,
    ) -> Classification<(Vec<Real>, Vec<Real>)> {
        let coordinate = match self.axis {
            Axis2::X => &basis.x_numerator,
            Axis2::Y => &basis.y_numerator,
        };
        local_parameter_map(coordinate, &basis.weight, &self.origin, &self.scale)
    }
}

/// Form D(t)u−N(t) with t indexing rows, including a zero tu
/// coefficient for affine maps. The residual solver needs the whole
/// correspondence before removing any paired visits.
pub(super) fn correspondence_grid(
    numerator: &[Real; 2],
    denominator: &[Real; 2],
) -> Classification<BivariatePolynomial> {
    use crate::storage::pair;
    classify_with_work(|| {
        let row = |i: usize| pair(-&numerator[i], denominator[i].clone());
        pair(decided!(row(0)), decided!(row(1))).map(BivariatePolynomial::new)
    })
}
