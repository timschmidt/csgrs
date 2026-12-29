//! Dense power-basis tensors for selected algebraic coordinates.
//!
//! Each dimension counts coefficients, including the constant coefficient.
//! The last axis varies fastest. A tuple tensor has one axis per selected
//! source. An output relation has one additional axis for the unknown. A
//! dimension of one on that axis makes the expression independent of it.
//!
//! The layout operations check their own row reservations. Cloning a
//! scalar or evaluating a polynomial may allocate separately. An optional
//! result carries no work receipt. Callers of a nested proof still need
//! to check its work scope before proceeding.

use hyperreal::Real;

use crate::algebraic::AlgebraicRootRepresentation;
use crate::classification::{Classification, UncertaintyReason};
use crate::curve_resultant::BivariatePolynomial;
use crate::integer_interpolation::reserved_row;
use crate::tensor_resultant::{
    DenseTensorPolynomial, embedded_flat_index, row_major_strides, unit_extents,
};

/// Append a degree-zero output axis, preserving every coefficient and source axis.
/// A scalar becomes a one-entry polynomial. Refused output rows give `None`.
pub fn dense_tensor_with_output_axis(
    polynomial: &DenseTensorPolynomial,
) -> Option<DenseTensorPolynomial> {
    let mut dimensions = Vec::new();
    dimensions
        .try_reserve_exact(polynomial.dimensions().len().checked_add(1)?)
        .ok()?;
    dimensions.extend_from_slice(polynomial.dimensions());
    dimensions.push(1);
    let mut coefficients = reserved_row(polynomial.coefficients().len()).ok()?;
    coefficients.extend(polynomial.coefficients().iter().cloned());
    DenseTensorPolynomial::try_new(dimensions, coefficients)
}

/// Pad a ragged bivariate power grid with exact zeros. An empty grid yields
/// a zero constant with dimensions `[1, 1]`. The first power selects a
/// row and the second selects a column. Grid overflow or refused shape
/// or coefficient storage gives `None`.
pub fn bivariate_dense_tensor(polynomial: &BivariatePolynomial) -> Option<DenseTensorPolynomial> {
    let first_count = polynomial.coefficients.len().max(1);
    let second_count = polynomial
        .coefficients
        .iter()
        .map(Vec::len)
        .max()
        .unwrap_or(1)
        .max(1);
    let coefficient_count = first_count.checked_mul(second_count)?;
    let mut coefficients = reserved_row(coefficient_count).ok()?;
    coefficients.resize_with(coefficient_count, Real::zero);
    for (first, row) in polynomial.coefficients.iter().enumerate() {
        for (second, coefficient) in row.iter().enumerate() {
            coefficients[first * second_count + second] = coefficient.clone();
        }
    }
    let mut dimensions = reserved_row(2).ok()?;
    dimensions.extend_from_slice(&[first_count, second_count]);
    DenseTensorPolynomial::try_new(dimensions, coefficients)
}

/// Pad the bivariate grid and append a degree-zero output axis.
/// Both grids are live during the lift. Either construction may return
/// `None` for unrepresentable or refused storage.
pub fn bivariate_tensor_with_output_axis(
    polynomial: &BivariatePolynomial,
) -> Option<DenseTensorPolynomial> {
    dense_tensor_with_output_axis(&bivariate_dense_tensor(polynomial)?)
}

/// Copy the dimensions and exact coefficients using checked reservations for both buffers.
#[inline]
pub fn try_clone_dense_tensor(polynomial: &DenseTensorPolynomial) -> Option<DenseTensorPolynomial> {
    let dimensions = polynomial.copy_dimensions()?;
    let mut coefficients = reserved_row(polynomial.coefficients().len()).ok()?;
    coefficients.extend(polynomial.coefficients().iter().cloned());
    DenseTensorPolynomial::try_new(dimensions, coefficients)
}

/// Reduce a tensor with exactly one axis per source modulo the supplied
/// defining polynomials. Each remainder agrees with the input at every root
/// of the corresponding equation, including the selected root. A reducible
/// equation can leave a nonzero remainder that vanishes at the selected tuple.
/// Supply valid equations in axis order. An axis whose nominal degree
/// is already below the equation degree needs no division. This operation
/// does not validate the isolators or prove that a remainder is nonzero.
///
/// Return [`UncertaintyReason::Unsupported`] on a rank mismatch or an
/// unusable divisor. Preserve the strict leading-coefficient decision,
/// refused storage and stopped work as distinct failures. Even a constant
/// tuple must pass the work check. No partial remainder is returned.
pub fn dense_reduce_selected_tuple_relations(
    polynomial: DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
) -> Result<DenseTensorPolynomial, UncertaintyReason> {
    reduce_source_axes(polynomial, sources, 0)
}

/// Reduce the occupied powers of each source, leaving `outputs` trailing
/// axes untouched. Skip a nominally smaller degree without inspecting
/// the equation further. Callers supply validated source equations and
/// choose zero trailing axes for a tuple or one for an output relation.
/// Poll work before rank validation and before publishing even an identity.
pub(crate) fn reduce_source_axes(
    mut polynomial: DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    outputs: usize,
) -> Result<DenseTensorPolynomial, UncertaintyReason> {
    crate::work_budget::check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
    if polynomial.dimensions().len().checked_sub(outputs) != Some(sources.len()) {
        return Err(UncertaintyReason::Unsupported);
    }
    for (axis, source) in sources.iter().enumerate() {
        let modulus = &source.polynomial_coefficients;
        if modulus.is_empty() {
            return Err(UncertaintyReason::Unsupported);
        }
        if polynomial.dimensions()[axis] >= modulus.len()
            && let Classification::Uncertain(reason) =
                polynomial.reduce_axis_in_place(axis, modulus, crate::PredicatePolicy::STRICT)
        {
            return Err(reason);
        }
    }
    crate::work_budget::check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
    Ok(polynomial)
}

/// Extract a last-axis coefficient while retaining that axis with dimension one.
/// A power beyond the stored extent yields an exact zero grid with the
/// same source axes. Rank zero gives `None`. For a validated non-scalar
/// tensor, `None` means the output shape or coefficient row was refused.
pub fn dense_last_axis_coefficient(
    polynomial: &DenseTensorPolynomial,
    power: usize,
) -> Option<DenseTensorPolynomial> {
    let target_count = *polynomial.dimensions().last()?;
    let mut dimensions = polynomial.copy_dimensions()?;
    *dimensions.last_mut()? = 1;
    let count = polynomial.coefficients().len() / target_count;
    let mut coefficients = reserved_row(count).ok()?;
    if power >= target_count {
        coefficients.resize(count, Real::zero());
    } else {
        for fiber in polynomial.coefficients().chunks_exact(target_count) {
            coefficients.push(fiber[power].clone());
        }
    }
    DenseTensorPolynomial::try_new(dimensions, coefficients)
}

/// Reduce the source axes of an output relation modulo their defining
/// polynomials, keeping the final output variable free. Requires exactly
/// one more axis than sources and has the same reduction preconditions as
/// [`dense_reduce_selected_tuple_relations`]. A rank mismatch or empty
/// equation gives `Unsupported`. Return the first failed strict reduction,
/// including unavailable storage. Even a source-free output checks work
/// before publication.
pub fn dense_reduce_selected_root_relations(
    polynomial: DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
) -> Result<DenseTensorPolynomial, UncertaintyReason> {
    reduce_source_axes(polynomial, sources, 1)
}

/// Substitute target variable `axes[i]` for source variable `i`. Repeated
/// target indices identify variables. Their exponents add and terms with
/// the same resulting monomial sum. Unused axes retain dimension one.
/// The map must cover every source axis with an in-range target index.
/// An invalid map, unrepresentable extent or refused buffer reservation gives
/// `None`. A scalar can embed at rank zero or as a constant on any admitted rank.
pub fn dense_tensor_embed_axes(
    polynomial: &DenseTensorPolynomial,
    target_rank: usize,
    axes: &[usize],
) -> Option<DenseTensorPolynomial> {
    if polynomial.dimensions().len() != axes.len() || axes.iter().any(|axis| *axis >= target_rank) {
        return None;
    }
    let mut dimensions = unit_extents(target_rank)?;
    for (dimension, axis) in polynomial.dimensions().iter().zip(axes) {
        dimensions[*axis] = dimensions[*axis].checked_add(dimension.checked_sub(1)?)?;
    }
    let coefficient_count = dimensions
        .iter()
        .try_fold(1_usize, |count, dimension| count.checked_mul(*dimension))?;
    let mut coefficients = Vec::new();
    coefficients.try_reserve_exact(coefficient_count).ok()?;
    coefficients.resize_with(coefficient_count, Real::zero);
    let mut target_exponents = Vec::<usize>::new();
    target_exponents.try_reserve_exact(target_rank).ok()?;
    target_exponents.resize(target_rank, 0);
    for (source_index, coefficient) in polynomial.coefficients().iter().enumerate() {
        let mut remaining = source_index;
        target_exponents.fill(0);
        for source_axis in (0..polynomial.dimensions().len()).rev() {
            let dimension = polynomial.dimensions()[source_axis];
            let exponent = remaining % dimension;
            remaining /= dimension;
            target_exponents[axes[source_axis]] =
                target_exponents[axes[source_axis]].checked_add(exponent)?;
        }
        let target_index = target_exponents
            .iter()
            .zip(&dimensions)
            .try_fold(0_usize, |index, (exponent, dimension)| {
                index.checked_mul(*dimension)?.checked_add(*exponent)
            })?;
        coefficients[target_index] += coefficient;
    }
    DenseTensorPolynomial::try_new(dimensions, coefficients)
}

/// Packs coefficient-field tensors into a dense polynomial whose final axis
/// is the later curve parameter. Entry `k` supplies its coefficient of
/// degree `k`. Coefficients must be nonempty as a list and share a rank.
/// Each source extent is the largest on that axis across the inputs.
/// Shorter dimensions are padded with exact zeros. Scalars pack into
/// a univariate polynomial. Return `None` on an empty or mixed-rank list,
/// size overflow or refused shape, stride or coefficient storage.
pub fn dense_tensor_from_polynomial_coefficients(
    coefficients: &[&DenseTensorPolynomial],
) -> Option<DenseTensorPolynomial> {
    let first = coefficients.first()?;
    let source_rank = first.dimensions().len();
    if coefficients
        .iter()
        .any(|coefficient| coefficient.dimensions().len() != source_rank)
    {
        return None;
    }
    let mut dimensions = unit_extents(source_rank.checked_add(1)?)?;
    for coefficient in coefficients {
        for (dimension, candidate) in dimensions.iter_mut().zip(coefficient.dimensions()) {
            *dimension = (*dimension).max(*candidate);
        }
    }
    dimensions[source_rank] = coefficients.len();
    let coefficient_count = dimensions
        .iter()
        .try_fold(1_usize, |count, dimension| count.checked_mul(*dimension))?;
    let strides = row_major_strides(&dimensions)?;
    let mut packed = reserved_row(coefficient_count).ok()?;
    packed.resize_with(coefficient_count, Real::zero);
    for (power, coefficient) in coefficients.iter().enumerate() {
        for (flat_index, value) in coefficient.coefficients().iter().enumerate() {
            // The source strides already include the final power count.
            let base = embedded_flat_index(coefficient.dimensions(), &strides, flat_index)?;
            packed[base + power] = value.clone();
        }
    }
    DenseTensorPolynomial::try_new(dimensions, packed)
}

/// Reuse an explicit rational or reconstruct a proved rational normal form.
/// Returns `None` when the scalar exposes neither representation.
pub fn rational_tensor_constant(value: &Real) -> Option<Real> {
    if value.exact_rational_ref().is_some() {
        return Some(value.clone());
    }
    value.exact_rational_normal_form().map(Real::new)
}

/// Differentiate each last-axis power series while retaining the source axes.
/// Constants have a one-coefficient zero derivative. A rank-zero input has
/// no differentiation axis and yields `None`. For a validated non-scalar
/// tensor, `None` means a refused output row. No leading zeros are trimmed.
pub fn dense_last_axis_derivative(
    polynomial: &DenseTensorPolynomial,
) -> Option<DenseTensorPolynomial> {
    let target_count = *polynomial.dimensions().last()?;
    let derivative_count = target_count.saturating_sub(1).max(1);
    let mut dimensions = polynomial.copy_dimensions()?;
    *dimensions.last_mut()? = derivative_count;
    let fiber_count = polynomial.coefficients().len().checked_div(target_count)?;
    let coefficient_count = fiber_count.checked_mul(derivative_count)?;
    let mut coefficients = Vec::new();
    coefficients.try_reserve_exact(coefficient_count).ok()?;
    for fiber in polynomial.coefficients().chunks_exact(target_count) {
        if target_count == 1 {
            coefficients.push(Real::zero());
            continue;
        }
        for (power, coefficient) in fiber.iter().enumerate().skip(1) {
            coefficients.push(coefficient * Real::from(u64::try_from(power).ok()?));
        }
    }
    DenseTensorPolynomial::try_new(dimensions, coefficients)
}

/// Evaluate each last-axis power series at the exact parameter using
/// [`Real::eval_poly`]. Keep all source extents and a unit final extent, even for
/// a constant result. Rank zero yields `None`. For a validated non-scalar
/// tensor, `None` means a refused output row.
pub fn dense_specialize_last_axis(
    polynomial: &DenseTensorPolynomial,
    parameter: &Real,
) -> Option<DenseTensorPolynomial> {
    let target_count = *polynomial.dimensions().last()?;
    let mut dimensions = polynomial.copy_dimensions()?;
    *dimensions.last_mut()? = 1;
    let fiber_count = polynomial.coefficients().len().checked_div(target_count)?;
    let mut coefficients = reserved_row(fiber_count).ok()?;
    for fiber in polynomial.coefficients().chunks_exact(target_count) {
        coefficients.push(Real::eval_poly(fiber, parameter));
    }
    DenseTensorPolynomial::try_new(dimensions, coefficients)
}

/// Whether every stored coefficient is explicitly rational zero. A false result
/// leaves open cancellation at a selected tuple or within a symbolic coefficient.
pub fn dense_tensor_is_stored_zero(polynomial: &DenseTensorPolynomial) -> bool {
    polynomial.coefficients().iter().all(|coefficient| {
        coefficient
            .exact_rational_ref()
            .is_some_and(|value| value.is_zero())
    })
}

/// Check coefficient order and shape across bivariate conversion, lifting and cloning.
#[cfg(test)]
mod tests {
    use super::*;

    /// The missing coefficient of st is zero and lifting preserves the four stored values.
    #[test]
    fn bivariate_grids_embed_with_an_output_axis() {
        // 1 + 2t + 3s, with a ragged first row.
        let polynomial = BivariatePolynomial::new(vec![
            vec![Real::from(1), Real::from(2)],
            vec![Real::from(3)],
        ]);
        let dense = bivariate_dense_tensor(&polynomial).unwrap();
        assert_eq!(dense.dimensions(), &[2, 2]);
        assert_eq!(dense.coefficients(), &[1, 2, 3, 0].map(Real::from));
        let lifted = bivariate_tensor_with_output_axis(&polynomial).unwrap();
        assert_eq!(lifted.dimensions(), &[2, 2, 1]);
        assert_eq!(lifted.coefficients(), dense.coefficients());
        let clone = try_clone_dense_tensor(&dense).unwrap();
        assert_eq!(clone.dimensions(), dense.dimensions());
        assert_eq!(clone.coefficients(), dense.coefficients());
    }
}
