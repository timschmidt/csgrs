//! Checked power-basis workspace for rational images and Leibniz derivatives.
//! Reservations here cover coefficient and result vectors. Scalar expression
//! storage and the consuming field's own allocations have separate owners.

use super::*;
use crate::policy::{classification_after_work, decided_after_work};
use crate::rational_bezier_general::accumulate_power_product;
use UncertaintyReason::StorageUnavailable;

/// Reserve all slots before forming any values. An unaddressable element
/// layout and a refused allocation both prevent publication of the result.
pub(super) fn workspace<T>(len: usize) -> Classification<Vec<T>> {
    let mut values = Vec::new();
    if values.try_reserve_exact(len).is_err() {
        return Classification::Uncertain(StorageUnavailable);
    }
    Classification::Decided(values)
}

/// Reserve the full slice before cloning scalar or image handles.
pub(crate) fn copy<T: Clone>(values: &[T]) -> Classification<Vec<T>> {
    let mut result = decided!(workspace(values.len()));
    result.extend_from_slice(values);
    Classification::Decided(result)
}

/// Reserve one zeroed accumulator for one or more polynomial products.
/// A zero-length operand contributes no terms. Subtract one before adding
/// so the dimension test is for the number of coefficients actually needed.
pub(super) fn product_buffer(lengths: &[(usize, usize)]) -> Classification<Vec<Real>> {
    let mut size = 0;
    for &(a, b) in lengths {
        if a == 0 || b == 0 {
            continue;
        }
        let Some(count) = a.checked_add(b - 1) else {
            return Classification::Uncertain(StorageUnavailable);
        };
        size = size.max(count);
    }
    let mut coefficients = decided!(workspace(size));
    coefficients.resize(size, Real::zero());
    Classification::Decided(coefficients)
}

/// Multiply without trimming. An empty derivative stays empty, while an
/// explicit zero polynomial retains every source coefficient position.
pub(super) fn product(a: &[Real], b: &[Real]) -> Classification<Vec<Real>> {
    let mut values = decided!(product_buffer(&[(a.len(), b.len())]));
    accumulate_power_product(&mut values, a, b, false);
    Classification::Decided(values)
}

/// Form both products before combining corresponding powers for a dot
/// product or determinant. Keep the order of scalar operations unchanged.
pub(super) fn bilinear(
    x: &[Real],
    y: &[Real],
    u: &[Real],
    v: &[Real],
    dot: bool,
) -> Classification<Vec<Real>> {
    let (first, second) = if dot { (u, v) } else { (v, u) };
    let mut result = decided!(product(x, first));
    let other = decided!(product(y, second));
    decided!(extend(&mut result, other.len()));
    if dot {
        for (a, b) in result.iter_mut().zip(other) {
            *a = &*a + b;
        }
    } else {
        for (i, a) in result.iter_mut().enumerate() {
            *a = &*a - other.get(i).cloned().unwrap_or_else(Real::zero);
        }
    }
    Classification::Decided(result)
}

/// Supply missing high-degree zeros before a coefficientwise operation.
fn extend(values: &mut Vec<Real>, len: usize) -> Classification<()> {
    if len > values.len() {
        if values.try_reserve_exact(len - values.len()).is_err() {
            return Classification::Uncertain(StorageUnavailable);
        }
        values.resize(len, Real::zero());
    }
    Classification::Decided(())
}

/// Replace a source polynomial by its derivative in the same allocation.
/// Reading the next slot before overwriting its predecessor leaves each
/// undifferentiated term available until its last use.
fn differentiate(values: &mut Vec<Real>) {
    for degree in 1..values.len() {
        values[degree - 1] = &values[degree] * Real::from(degree as u64);
    }
    values.pop();
}

/// Subtract the weighted Leibniz term after forming the product. Preserve
/// coefficient order and the full length even when leading terms cancel.
fn subtract_term(
    values: &mut Vec<Real>,
    a: &[Real],
    b: &[Real],
    factor: &Real,
) -> Classification<()> {
    let mut term = decided!(product(a, b));
    for coefficient in &mut term {
        *coefficient = &*coefficient * factor;
    }
    decided!(extend(values, term.len()));
    for (i, value) in values.iter_mut().enumerate() {
        *value = &*value - term.get(i).cloned().unwrap_or_else(Real::zero);
    }
    Classification::Decided(())
}

/// Differentiate the original rational chart, then map each derivative into
/// its consuming field. Reduction applies only to values at the selected root.
/// A callback refusal withholds the entire sequence, including earlier images.
pub(crate) fn map_rational_derivatives_from_power_basis<T, E>(
    mut x_numerator: Vec<Real>,
    mut y_numerator: Vec<Real>,
    mut denominator: Vec<Real>,
    max_order: usize,
    mut reduce: impl FnMut(Vec<Real>) -> Result<Classification<Vec<Real>>, E>,
    mut image: impl FnMut(RationalTangentPolynomials) -> Result<Classification<T>, E>,
) -> Result<Classification<Vec<T>>, E> {
    decided!(decided_after_work(()), Ok);
    if max_order == 0 {
        return Ok(Classification::Decided(Vec::new()));
    }
    let mut images = decided!(workspace(max_order), Ok);
    // A_0 through A_(max_order-1) can occur on the right-hand side.
    let mut numerators = decided!(workspace(max_order), Ok);
    let denominator_degree = denominator
        .iter()
        .rposition(|c| !c.definitely_zero())
        .unwrap_or(0);
    let mut denominator_derivatives = decided!(workspace(max_order.min(denominator_degree)), Ok);
    let mut reduced = |input: Classification<Vec<Real>>| -> Result<Classification<Vec<Real>>, E> {
        let values = decided!(input, Ok);
        Ok(classification_after_work(reduce(values)?))
    };
    let denominator_image = decided!(reduced(copy(&denominator))?, Ok);
    let mut previous_denominator_power = decided!(copy(&[Real::one()]), Ok);
    let mut denominator_power = decided!(copy(&denominator_image), Ok);
    numerators.push((
        decided!(reduced(copy(&x_numerator))?, Ok),
        decided!(reduced(copy(&y_numerator))?, Ok),
    ));
    for order in 1..=max_order {
        // Congruence at a selected root need not survive differentiation.
        differentiate(&mut x_numerator);
        differentiate(&mut y_numerator);
        if order <= denominator_degree {
            differentiate(&mut denominator);
            let derivative = decided!(reduced(copy(&denominator))?, Ok);
            let term = product(&derivative, &previous_denominator_power);
            denominator_derivatives.push(decided!(reduced(term)?, Ok));
        }
        let x = decided!(reduced(copy(&x_numerator))?, Ok);
        let mut dx = decided!(product(&x, &denominator_power), Ok);
        let y = decided!(reduced(copy(&y_numerator))?, Ok);
        let mut dy = decided!(product(&y, &denominator_power), Ok);
        // With C = N/D and C^(k) = A_k / D^(k+1), Leibniz gives
        // A_k = N_k D^k - sum_j binomial(k,j) D_j D^(j-1) A_(k-j).
        // No inverse modulo the full source polynomial is needed.
        for (index, derivative) in denominator_derivatives.iter().enumerate() {
            if derivative.iter().all(Real::definitely_zero) {
                continue;
            }
            let j = index + 1;
            let Some(factor) = crate::rational_bezier_general::exact_binomial(order, j) else {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            };
            let (px, py) = &numerators[order - j];
            decided!(subtract_term(&mut dx, derivative, px, &factor), Ok);
            decided!(subtract_term(&mut dy, derivative, py, &factor), Ok);
        }
        let dx_numerator = decided!(reduced(Classification::Decided(dx))?, Ok);
        let dy_numerator = decided!(reduced(Classification::Decided(dy))?, Ok);
        if order < max_order {
            numerators.push((
                decided!(copy(&dx_numerator), Ok),
                decided!(copy(&dy_numerator), Ok),
            ));
        }
        previous_denominator_power = denominator_power;
        let power = product(&previous_denominator_power, &denominator_image);
        denominator_power = decided!(reduced(power)?, Ok);
        let next = image(RationalTangentPolynomials {
            dx_numerator,
            dy_numerator,
            denominator: decided!(copy(&denominator_power), Ok),
        })?;
        images.push(decided!(classification_after_work(next), Ok));
    }
    Ok(decided_after_work(images))
}
