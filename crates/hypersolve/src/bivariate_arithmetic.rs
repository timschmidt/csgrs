//! Exact arithmetic on bivariate parameter polynomials.
//!
//! Coefficient grids follow [`BivariatePolynomial`]: `coefficients[i][j]`
//! multiplies `s^i * t^j`, and rows may be ragged. Every operation is exact
//! on its represented coefficients. Arithmetic and storage-degree queries use
//! coefficient structure. Factor checks can require certified zero or nonzero
//! decisions, and exact division can decline a quotient.

use crate::classification::{Classification, UncertaintyReason};
use crate::curve_resultant::zero_grid;
use crate::integer_interpolation::{array_row, reserved_row};
use hyperreal::{Real, ZeroKnowledge};
use std::collections::TryReserveError;

use crate::curve_resultant::{BivariatePolynomial, CurveResultantParameter};
use crate::root_isolation::copy_row;

/// Substitute two polynomial coordinate maps into a bivariate polynomial.
///
/// Return `polynomial(first(s,t), second(s,t))`. Both maps retain the same
/// variables throughout nested Horner evaluation. Empty or ragged rows
/// contribute zero for missing coefficients. Explicit padding may remain.
///
/// Return a reservation error if a constant, product or sum cannot fit
/// its coefficient grid. No partial polynomial escapes. Scalar arithmetic
/// can allocate separately, and the output degree can grow with both maps.
pub fn bivariate_compose(
    polynomial: &BivariatePolynomial,
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
) -> Result<BivariatePolynomial, TryReserveError> {
    let mut result = BivariatePolynomial::new(Vec::new());
    for row in polynomial.coefficients.iter().rev() {
        let mut value = BivariatePolynomial::new(Vec::new());
        for coefficient in row.iter().rev() {
            let product = value.product(second)?;
            let mut constant = reserved_row(1)?;
            constant.push(copy_row(std::slice::from_ref(coefficient))?);
            value = product.sum(&BivariatePolynomial::new(constant))?;
        }
        result = result.product(first)?.sum(&value)?;
    }
    Ok(result)
}

/// Apply the homogeneous substitution in ascending source power order.
/// After checking i+j ≤ degree, both indices and the remaining weight
/// exponent are inside the three power tables. A missing exponent
/// declines the degree without publishing any earlier terms.
fn homogeneous_terms(
    polynomial: &BivariatePolynomial,
    [x, y, w]: [&BivariatePolynomial; 3],
    degree: usize,
) -> Result<Option<BivariatePolynomial>, TryReserveError> {
    let xs = x.powers(degree)?;
    let ys = y.powers(degree)?;
    let ws = w.powers(degree)?;
    let mut result = BivariatePolynomial::new(Vec::new());
    for (i, row) in polynomial.coefficients.iter().enumerate() {
        for (j, coefficient) in row.iter().enumerate() {
            if coefficient.definitely_zero() {
                continue;
            }
            let Some(k) = i.checked_add(j).and_then(|power| degree.checked_sub(power)) else {
                return Ok(None);
            };
            let term = bivariate_scale(xs[i].product(&ys[j])?.product(&ws[k])?, coefficient);
            result = result.sum(&term)?;
        }
    }
    Ok(Some(result))
}

/// Substitutes `first = numerator(s) / denominator(s)`, retaining the second variable.
///
/// Returns `denominator^d * polynomial(numerator/denominator, t)`, where `d`
/// is the highest first-variable power not known to be zero. The second-variable
/// degree does not insert extra denominator factors. This exact arithmetic
/// neither cancels factors nor proves a nonzero denominator; callers must
/// preserve the original guard, including at removable poles.
/// Failure to reserve a power, product or sum drops the entire substitution.
/// Scalar payloads may allocate separately.
pub fn bivariate_substitute_first_rational(
    polynomial: &BivariatePolynomial,
    numerator: &[Real],
    denominator: &[Real],
) -> Result<BivariatePolynomial, TryReserveError> {
    let degree = bivariate_first_active_degree(polynomial);
    let numerators = polynomial_powers(numerator, degree)?;
    let denominators = polynomial_powers(denominator, degree)?;
    let mut result = BivariatePolynomial::new(Vec::new());
    for (power, row) in polynomial.coefficients.iter().take(degree + 1).enumerate() {
        let factor = power_product(&numerators[power], &denominators[degree - power])?;
        result = result.sum(&bivariate_outer_product(&factor, row)?)?;
    }
    Ok(result)
}

/// Highest total power `i + j` of a coefficient not known to be zero.
///
/// Empty and zero polynomials return `Some(0)`. `None` denotes integer
/// overflow. Unlike the sum of stored axis degrees, this is the degree needed
/// for homogeneous composition; over-homogenizing inserts avoidable powers
/// of the denominator at every subsequent rational image.
pub fn bivariate_active_total_degree(polynomial: &BivariatePolynomial) -> Option<usize> {
    let mut degree = 0;
    for (i, row) in polynomial.coefficients.iter().enumerate() {
        for (j, coefficient) in row.iter().enumerate() {
            if !coefficient.definitely_zero() {
                degree = degree.max(i.checked_add(j)?);
            }
        }
    }
    Some(degree)
}

/// Return `Q(s,t) = P(t,s)` in ascending powers. Each column becomes a
/// full row, filling missing coefficients with exact zeros. Swapping twice
/// therefore preserves values but can pad ragged rows. An input with no
/// coefficient slots gives an empty grid.
///
/// A refused table or row discards the partial transpose. The coordinate
/// domains, branch selectors and traversal remain the caller's responsibility.
pub fn bivariate_swap_parameters(
    polynomial: &BivariatePolynomial,
) -> Result<BivariatePolynomial, TryReserveError> {
    // Seed the whole rectangle with a single shared zero before copying
    // stored entries. This preserves scalar construction order on ragged grids.
    let rows = polynomial
        .coefficients
        .iter()
        .map(Vec::len)
        .max()
        .unwrap_or(0);
    let mut grid = zero_grid(rows, polynomial.coefficients.len())?;
    for (i, row) in polynomial.coefficients.iter().enumerate() {
        for (j, value) in row.iter().enumerate() {
            grid[j][i] = value.clone();
        }
    }
    Ok(BivariatePolynomial::new(grid))
}

/// Reserve a dense power-basis row, including any high zero padding.
/// An unrepresentable length fails before any scalar is constructed.
pub(crate) fn zero_power_row(length: usize) -> Result<Vec<Real>, TryReserveError> {
    let mut row = reserved_row(length)?;
    row.resize(length, Real::zero());
    Ok(row)
}

/// Multiply two power rows without trimming. A missing factor gives an
/// empty row. The two live slices each fit in isize::MAX bytes.
#[inline]
pub(crate) fn power_product(first: &[Real], second: &[Real]) -> Result<Vec<Real>, TryReserveError> {
    if first.is_empty() || second.is_empty() {
        return Ok(Vec::new());
    }
    let mut row = zero_power_row(first.len() + second.len() - 1)?;
    accumulate_polynomial_product(&mut row, first, second);
    Ok(row)
}

/// Return powers zero through `maximum` in ascending coefficient order.
/// Power zero is one even for an empty input. Higher powers of an empty
/// input have empty rows. Explicit high zeros retain their slots.
/// An unrepresentable or refused table or coefficient row drops the
/// prefix. Scalar arithmetic has separate allocation and work costs.
pub fn polynomial_powers(
    polynomial: &[Real],
    maximum: usize,
) -> Result<Vec<Vec<Real>>, TryReserveError> {
    let mut powers = power_table_with_unit(maximum)?;
    for power in 1..=maximum {
        powers.push(power_product(&powers[power - 1], polynomial)?);
    }
    Ok(powers)
}

/// Reserve all rows through `maximum` and install the constant one.
/// A saturated count exceeds the addressable table size and fails
/// before constructing the unit.
pub(crate) fn power_table_with_unit(maximum: usize) -> Result<Vec<Vec<Real>>, TryReserveError> {
    let mut powers = reserved_row(maximum.saturating_add(1))?;
    let mut unit = reserved_row(1)?;
    unit.push(Real::one());
    powers.push(unit);
    Ok(powers)
}

/// Set the first parameter to `value` and return ascending powers of the second.
///
/// The widest input row sets the length, even when high coefficients
/// vanish. Missing entries contribute exact zeros. An empty grid or a
/// grid of empty rows yields an empty row. Evaluate columns by Horner's
/// rule, using the scalar polynomial evaluator for a three-row grid when
/// both the argument and some coefficient lack direct rational representations.
/// Reserve the whole result before evaluation. A refusal leaves the source
/// intact. Scalar expressions can allocate separately.
pub fn bivariate_specialize_first(
    polynomial: &BivariatePolynomial,
    value: &Real,
) -> Result<Vec<Real>, TryReserveError> {
    let second_count = polynomial
        .coefficients
        .iter()
        .map(Vec::len)
        .max()
        .unwrap_or(0);
    let mut result = reserved_row(second_count)?;
    result.extend((0..second_count).map(|second_power| {
        if polynomial.coefficients.len() == 3 && value.exact_rational_ref().is_none() {
            let coefficients: [Real; 3] = std::array::from_fn(|first_power| {
                polynomial.coefficients[first_power]
                    .get(second_power)
                    .cloned()
                    .unwrap_or_else(Real::zero)
            });
            if coefficients
                .iter()
                .any(|coefficient| coefficient.exact_rational_ref().is_none())
            {
                return Real::eval_poly(&coefficients, value);
            }
        }
        polynomial
            .coefficients
            .iter()
            .rev()
            .fold(Real::zero(), |accumulator, row| {
                accumulator * value + row.get(second_power).cloned().unwrap_or_else(Real::zero)
            })
    }));
    Ok(result)
}

/// Set the second parameter to `value` and return ascending powers of the first.
///
/// Evaluate each stored row once, in order, including an exact zero for
/// each empty row. Preserve trailing zeros. Only a grid with no rows
/// gives an empty result. Reserve every output slot before evaluation.
/// On refusal the source remains reusable. Scalar expressions have
/// separate storage costs.
pub fn bivariate_specialize_second(
    polynomial: &BivariatePolynomial,
    value: &Real,
) -> Result<Vec<Real>, TryReserveError> {
    let mut result = reserved_row(polynomial.coefficients.len())?;
    result.extend(
        polynomial
            .coefficients
            .iter()
            .map(|row| Real::eval_poly(row, value)),
    );
    Ok(result)
}

/// Return the ascending coefficients of `P(x,x)`. Sum entries with
/// equal total power in row order. The last stored total power sets
/// the length even when its coefficient cancels. A grid with no slots
/// gives a single zero. A refused row returns no coefficients.
///
/// The caller must establish that both coordinates select the same
/// value before using this restriction to decide a sign.
pub fn bivariate_substitute_second_equal_first(
    polynomial: &BivariatePolynomial,
) -> Result<Vec<Real>, TryReserveError> {
    let degree = polynomial
        .coefficients
        .iter()
        .enumerate()
        .flat_map(|(first, row)| {
            row.iter()
                .enumerate()
                .map(move |(second, _)| first + second)
        })
        .max()
        .unwrap_or(0);
    let mut coefficients = zero_power_row(degree + 1)?;
    for (first, row) in polynomial.coefficients.iter().enumerate() {
        for (second, coefficient) in row.iter().enumerate() {
            coefficients[first + second] += coefficient;
        }
    }
    Ok(coefficients)
}

/// Return `P(x,1−x)` in ascending powers. This identifies the two
/// parameters on a line. To reverse the second coordinate while keeping
/// two free variables, use [`bivariate_complement_second_parameter`].
/// The output has the same padding as an affine restriction. A refused
/// power table, power row or output row discards the entire result.
pub fn bivariate_substitute_second_equal_one_minus_first(
    polynomial: &BivariatePolynomial,
) -> Result<Vec<Real>, TryReserveError> {
    let degree = second_storage_degree(polynomial);
    let mut powers = power_table_with_unit(degree)?;
    for power in 1..=degree {
        powers.push(power_product(
            &powers[power - 1],
            &[Real::one(), Real::from(-1_i8)],
        )?);
    }
    restrict_with_affine_powers(polynomial, &powers)
}

/// Restricts a bivariate polynomial to `second = offset + scale * first`.
/// Keep the full stored degree bound, including trailing zeros. The
/// empty polynomial gives a single zero. Failure to reserve any power
/// or the output row discards the substitution.
pub fn bivariate_substitute_second_equal_affine_first(
    polynomial: &BivariatePolynomial,
    scale: &Real,
    offset: &Real,
) -> Result<Vec<Real>, TryReserveError> {
    let powers = polynomial_powers(
        &[offset.clone(), scale.clone()],
        second_storage_degree(polynomial),
    )?;
    restrict_with_affine_powers(polynomial, &powers)
}

/// Largest stored second power, including high zeros. Use zero when
/// there are no slots so the constant power remains available.
fn second_storage_degree(polynomial: &BivariatePolynomial) -> usize {
    polynomial
        .coefficients
        .iter()
        .map(Vec::len)
        .max()
        .unwrap_or(0)
        .saturating_sub(1)
}

/// Accumulate `x^i (a + bx)^j` in source order. The table contains
/// every power through the stored second degree, including the unit.
/// Failure to reserve the full sum of the two degree bounds is terminal.
fn restrict_with_affine_powers(
    polynomial: &BivariatePolynomial,
    affine_powers: &[Vec<Real>],
) -> Result<Vec<Real>, TryReserveError> {
    let degree = polynomial.coefficients.len().saturating_sub(1) + (affine_powers.len() - 1);
    let mut coefficients = zero_power_row(degree + 1)?;
    for (first, row) in polynomial.coefficients.iter().enumerate() {
        for (second, coefficient) in row.iter().enumerate() {
            for (power, factor) in affine_powers[second].iter().enumerate() {
                coefficients[first + power] += coefficient * factor;
            }
        }
    }
    Ok(coefficients)
}

/// Returns `first_left(s) * second_left(t) - first_right(s) * second_right(t)`.
/// Keep both parameter axes and all stored padding. A refused factor
/// grid or difference row discards the complete equation.
pub fn bivariate_parameter_difference(
    first_left: &[Real],
    second_left: &[Real],
    first_right: &[Real],
    second_right: &[Real],
) -> Result<BivariatePolynomial, TryReserveError> {
    bivariate_outer_product(first_left, second_left)?
        .difference(&bivariate_outer_product(first_right, second_right)?)
}

/// Return the separable product `first(s) * second(t)` in ascending
/// powers. Each entry of the first slice supplies a row as long as
/// the second slice, even for zero coefficients. An empty first
/// slice gives no rows. Reserve the rectangle using one shared zero seed
/// before multiplying. Refusal of any row discards the grid.
/// Scalar payloads have separate allocation costs.
pub fn bivariate_outer_product(
    first: &[Real],
    second: &[Real],
) -> Result<BivariatePolynomial, TryReserveError> {
    let mut coefficients = zero_grid(first.len(), second.len())?;
    for (first_power, first_coefficient) in first.iter().enumerate() {
        for (second_power, second_coefficient) in second.iter().enumerate() {
            coefficients[first_power][second_power] = first_coefficient * second_coefficient;
        }
    }
    Ok(BivariatePolynomial::new(coefficients))
}

/// Add with zero extension to the rectangle spanning both stored grids.
/// The dense allocation can abort on failure.
/// Use [`BivariatePolynomial::sum`] to propagate a refused reservation.
pub fn bivariate_add(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
) -> BivariatePolynomial {
    bivariate_combine(first, second, false)
}

/// Subtract the second grid from the first, supplying zero for missing
/// coefficients. The output rectangle includes all stored padding.
/// Use [`BivariatePolynomial::difference`] to propagate allocation failure.
pub fn bivariate_subtract(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
) -> BivariatePolynomial {
    bivariate_combine(first, second, true)
}

/// Allocate the joint rectangle from a shared zero and accumulate the
/// first operand before applying the sign of the second. Allocation
/// failure can abort before either grid is read for arithmetic.
fn bivariate_combine(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    subtract_second: bool,
) -> BivariatePolynomial {
    let (rows, columns) = combined_shape(first, second);
    combine_into(
        first,
        second,
        subtract_second,
        vec![vec![Real::zero(); columns]; rows],
    )
}

/// Smallest rectangle containing both stored grids, including explicit padding.
fn combined_shape(first: &BivariatePolynomial, second: &BivariatePolynomial) -> (usize, usize) {
    let first_count = first.coefficients.len().max(second.coefficients.len());
    let second_count = first
        .coefficients
        .iter()
        .chain(&second.coefficients)
        .map(Vec::len)
        .max()
        .unwrap_or(0);
    (first_count, second_count)
}

/// Add both grids to a preallocated rectangle, negating the second
/// contribution for subtraction. Preserve the scalar operation order.
fn combine_into(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    subtract_second: bool,
    mut coefficients: Vec<Vec<Real>>,
) -> BivariatePolynomial {
    for (target, source) in coefficients.iter_mut().zip(&first.coefficients) {
        for (target, source) in target.iter_mut().zip(source) {
            *target += source;
        }
    }
    for (target, source) in coefficients.iter_mut().zip(&second.coefficients) {
        for (target, source) in target.iter_mut().zip(source) {
            if subtract_second {
                *target -= source;
            } else {
                *target += source;
            }
        }
    }
    BivariatePolynomial::new(coefficients)
}

/// Form `first * first_scale - second * second_scale` on the joint
/// rectangle of both stored grids. Keep all slots after cancellation.
/// The dense allocation can abort on failure.
pub fn bivariate_scaled_difference(
    first: &BivariatePolynomial,
    first_scale: &Real,
    second: &BivariatePolynomial,
    second_scale: &Real,
) -> BivariatePolynomial {
    let (first_count, second_count) = combined_shape(first, second);
    let mut coefficients = vec![vec![Real::zero(); second_count]; first_count];
    for (target, source) in coefficients.iter_mut().zip(&first.coefficients) {
        for (target, source) in target.iter_mut().zip(source) {
            *target += source * first_scale;
        }
    }
    for (target, source) in coefficients.iter_mut().zip(&second.coefficients) {
        for (target, source) in target.iter_mut().zip(source) {
            *target -= source * second_scale;
        }
    }
    BivariatePolynomial::new(coefficients)
}

/// Convolve each column with the same ascending polynomial in the
/// first parameter. An empty factor or a grid with no scalar slots
/// gives an empty grid. Otherwise retain the full product height and
/// widest source row, including high zero padding.
///
/// Reserve the table and every row before multiplying. A refusal
/// discards the grid and leaves both inputs available for retry.
/// Storage inside scalar operations is separate.
pub fn bivariate_multiply_first_parameter(
    polynomial: &BivariatePolynomial,
    factor: &[Real],
) -> Result<BivariatePolynomial, TryReserveError> {
    if factor.is_empty() || polynomial.coefficients.iter().all(Vec::is_empty) {
        return Ok(BivariatePolynomial::new(Vec::new()));
    }
    let first_count = polynomial.coefficients.len() + factor.len() - 1;
    let second_count = polynomial
        .coefficients
        .iter()
        .map(Vec::len)
        .max()
        .unwrap_or(0);
    let mut coefficients = zero_grid(first_count, second_count)?;
    for (first_power, row) in polynomial.coefficients.iter().enumerate() {
        for (factor_power, factor) in factor.iter().enumerate() {
            for (second_power, coefficient) in row.iter().enumerate() {
                coefficients[first_power + factor_power][second_power] += coefficient * factor;
            }
        }
    }
    Ok(BivariatePolynomial::new(coefficients))
}

/// Convolve both axes, retaining all stored high powers. If either
/// grid has no scalar slots, return no rows. The full rectangular
/// allocation can abort on failure. [`BivariatePolynomial::product`]
/// reports a reservation error for the same coefficient shape.
pub fn bivariate_multiply(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
) -> BivariatePolynomial {
    let Some((rows, columns)) = product_shape(first, second) else {
        return BivariatePolynomial::new(Vec::new());
    };
    product_into(first, second, vec![vec![Real::zero(); columns]; rows])
}

/// Exact bivariate product, or `None` if the result grid cannot be allocated.
/// Initializes each cell separately. [`BivariatePolynomial::product`] shares
/// the zero seed and preserves the reservation error.
pub fn try_bivariate_multiply(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
) -> Option<BivariatePolynomial> {
    let Some((rows, columns)) = product_shape(first, second) else {
        return Some(BivariatePolynomial::new(Vec::new()));
    };
    Some(product_into(
        first,
        second,
        try_zero_bivariate_coefficients(rows, columns)?,
    ))
}

/// Stored convolution shape. No rows are needed if either input has
/// no scalar slots. Each axis length comes from a live vector of
/// nonzero-sized elements and is at most isize::MAX, so two lengths
/// can be added in usize. Allocation still checks the output layout.
fn product_shape(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
) -> Option<(usize, usize)> {
    let width = |p: &BivariatePolynomial| p.coefficients.iter().map(Vec::len).max().unwrap_or(0);
    let (a, b) = (width(first), width(second));
    if a == 0 || b == 0 {
        return None;
    }
    Some((
        first.coefficients.len() + second.coefficients.len() - 1,
        a + b - 1,
    ))
}

/// Accumulate the power-basis convolution in left-major order into
/// a zero rectangle of the full stored product shape.
fn product_into(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    mut coefficients: Vec<Vec<Real>>,
) -> BivariatePolynomial {
    for (first_power, first_row) in first.coefficients.iter().enumerate() {
        for (second_power, second_row) in second.coefficients.iter().enumerate() {
            for (first_column, first_coefficient) in first_row.iter().enumerate() {
                for (second_column, second_coefficient) in second_row.iter().enumerate() {
                    coefficients[first_power + second_power][first_column + second_column] +=
                        first_coefficient * second_coefficient;
                }
            }
        }
    }
    BivariatePolynomial::new(coefficients)
}

impl BivariatePolynomial {
    /// Compute `w^degree * self(x/w, y/w)` as a polynomial in the two
    /// shared source variables. The cleared polynomial is defined at
    /// zeros of `w`. The original rational map still excludes those
    /// points. This arithmetic supplies no injectivity certificate.
    ///
    /// A term of total degree above `degree` that is not known to vanish
    /// gives `Unsupported`. An unrepresentable or refused power table,
    /// product or sum gives `StorageUnavailable`. The work scope is
    /// checked before construction and publication. The degree alone
    /// bounds neither scalar allocations nor total work.
    pub fn compose_homogeneous(
        &self,
        x: &Self,
        y: &Self,
        w: &Self,
        degree: usize,
    ) -> Classification<Self> {
        if crate::work_budget::exhaustion().is_some() {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        let image = homogeneous_terms(self, [x, y, w], degree);
        if crate::work_budget::exhaustion().is_some() {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        match image {
            Ok(Some(value)) => Classification::Decided(value),
            Ok(None) => Classification::Uncertain(UncertaintyReason::Unsupported),
            Err(_) => Classification::Uncertain(UncertaintyReason::StorageUnavailable),
        }
    }

    /// Add exact coefficients with zero extension to the joint rectangle.
    /// A refused table or row stops construction. Scalar allocations are separate.
    pub fn sum(&self, other: &Self) -> Result<Self, TryReserveError> {
        let (rows, columns) = combined_shape(self, other);
        Ok(combine_into(self, other, false, zero_grid(rows, columns)?))
    }

    /// Subtract the second grid from the first with zero extension.
    /// A refused table or row stops construction. Scalar allocations are separate.
    pub fn difference(&self, other: &Self) -> Result<Self, TryReserveError> {
        let (rows, columns) = combined_shape(self, other);
        Ok(combine_into(self, other, true, zero_grid(rows, columns)?))
    }

    /// Return the power table from the constant one through `self^maximum`
    /// in ascending order. Successive convolutions preserve padding.
    /// A polynomial with no coefficient slots has empty positive powers.
    ///
    /// Reserve the table before constructing the unit. A count beyond
    /// the addressable range or a refused product grid discards the
    /// entire table. Scalar operations have separate allocation costs.
    pub fn powers(&self, maximum: usize) -> Result<Vec<Self>, TryReserveError> {
        let mut powers = reserved_row(maximum.saturating_add(1))?;
        let mut grid = reserved_row(1)?;
        let mut row = reserved_row(1)?;
        row.push(Real::one());
        grid.push(row);
        powers.push(Self::new(grid));
        for i in 1..=maximum {
            powers.push(powers[i - 1].product(self)?);
        }
        Ok(powers)
    }

    /// Convolve both axes exactly, including stored padding. A grid
    /// with no scalar entries gives an empty product grid. Check the table
    /// and each row before multiplying. Scalar allocations are separate.
    pub fn product(&self, other: &Self) -> Result<Self, TryReserveError> {
        let Some((rows, columns)) = product_shape(self, other) else {
            return Ok(Self::new(Vec::new()));
        };
        Ok(product_into(self, other, zero_grid(rows, columns)?))
    }

    /// Differentiate on one axis without trimming ragged rows or leading
    /// zeros. Reserve the output table and each coefficient row before use.
    /// Individual scalar operations can still allocate independently.
    pub fn partial_derivative(
        &self,
        parameter: CurveResultantParameter,
    ) -> Result<Self, TryReserveError> {
        let rows = derivative_rows(self, parameter);
        let mut coefficients = reserved_row(rows.len())?;
        for row in rows {
            let mut output = reserved_row(row.len())?;
            output.extend(row);
            coefficients.push(output);
        }
        Ok(Self::new(coefficients))
    }
}

/// Scale the owned grid in place without trimming even for a zero
/// factor. Scalar products can allocate their own storage.
pub fn bivariate_scale(mut polynomial: BivariatePolynomial, scale: &Real) -> BivariatePolynomial {
    for coefficient in polynomial.coefficients.iter_mut().flatten() {
        *coefficient *= scale;
    }
    polynomial
}

/// Convolve ascending rows in left-major order, retaining high zero
/// coefficients. An empty factor gives an empty product. Otherwise
/// the full product row is allocated and failure can abort.
pub fn polynomial_multiply(first: &[Real], second: &[Real]) -> Vec<Real> {
    if first.is_empty() || second.is_empty() {
        return Vec::new();
    }
    let mut product = vec![Real::zero(); first.len() + second.len() - 1];
    accumulate_polynomial_product(&mut product, first, second);
    product
}

/// Compute `a b − c d` in ascending powers. An empty factor gives an
/// empty product. The result keeps the longer product's length, including
/// any high coefficients that cancel. For a rational tangent, pass
/// `(X′, W, X, W′)` and check the original denominator separately.
///
/// Reserve both coefficient rows before arithmetic and reuse the first
/// for the result. Return `None` if a row cannot be sized or reserved.
/// This covers the rows only. Scalar arithmetic can allocate separately.
pub fn polynomial_product_difference(
    a: &[Real],
    b: &[Real],
    c: &[Real],
    d: &[Real],
) -> Option<Vec<Real>> {
    let length = |x: &[Real], y: &[Real]| {
        if x.is_empty() || y.is_empty() {
            Some(0)
        } else {
            x.len().checked_add(y.len() - 1)
        }
    };
    let left_len = length(a, b)?;
    let right_len = length(c, d)?;
    let len = left_len.max(right_len);
    let mut result = Vec::new();
    let mut right = Vec::new();
    result.try_reserve_exact(len).ok()?;
    right.try_reserve_exact(right_len).ok()?;
    if left_len != 0 {
        result.resize(left_len, Real::zero());
        accumulate_polynomial_product(&mut result, a, b);
    }
    if right_len != 0 {
        right.resize(right_len, Real::zero());
        accumulate_polynomial_product(&mut right, c, d);
    }
    Some(subtract_products(result, right))
}

/// Subtract equally indexed powers, supplying exact zeros on either side.
/// The left buffer must already have room for the longer product.
pub(crate) fn subtract_products(mut result: Vec<Real>, right: Vec<Real>) -> Vec<Real> {
    debug_assert!(result.capacity() >= right.len());
    let mut terms = right.into_iter();
    for coefficient in &mut result {
        *coefficient = &*coefficient - terms.next().unwrap_or_else(Real::zero);
    }
    for coefficient in terms {
        result.push(Real::zero() - coefficient);
    }
    result
}

/// Add each coefficient product in left-major order. The caller supplies
/// space through the highest possible power, even if its coefficient vanishes.
fn accumulate_polynomial_product(product: &mut [Real], first: &[Real], second: &[Real]) {
    for (first_degree, first_coefficient) in first.iter().enumerate() {
        for (second_degree, second_coefficient) in second.iter().enumerate() {
            let term = first_coefficient * second_coefficient;
            product[first_degree + second_degree] = &product[first_degree + second_degree] + term;
        }
    }
}

/// Allocates a zero coefficient grid, or `None` if its size overflows or the
/// allocation fails.
pub fn try_zero_bivariate_coefficients(
    first_count: usize,
    second_count: usize,
) -> Option<Vec<Vec<Real>>> {
    independent_zero_grid(first_count, second_count).ok()
}

/// Reserve the outer table of a rectangular grid or tensor. Check every
/// prefix of its extent product before allocating the first row. An
/// overflow requests an impossible capacity for the nonempty vector
/// headers so the caller receives the standard capacity error.
pub(crate) fn reserved_table<T>(
    rows: usize,
    inner: &[usize],
) -> Result<Vec<Vec<T>>, TryReserveError> {
    let cells = inner
        .iter()
        .try_fold(rows, |n, &extent| n.checked_mul(extent));
    reserved_row(cells.map_or(usize::MAX, |_| rows))
}

/// Preserve per-cell zero construction for arithmetic that counts those
/// scalar calls. Unlike the shared zero seed in `zero_grid`, initialize
/// each slot separately after checking its row.
pub(crate) fn independent_zero_grid(
    rows: usize,
    columns: usize,
) -> Result<Vec<Vec<Real>>, TryReserveError> {
    let mut coefficients = reserved_table(rows, &[columns])?;
    for _ in 0..rows {
        let mut row = reserved_row(columns)?;
        row.resize_with(columns, Real::zero);
        coefficients.push(row);
    }
    Ok(coefficients)
}

/// Sum ascending coefficients with missing powers treated as zero.
/// Retain the longer length after cancellation. The result allocation
/// can abort on failure.
pub fn polynomial_add(first: &[Real], second: &[Real]) -> Vec<Real> {
    sum_coefficients(first, second).collect()
}

/// Add ascending coefficients with exact zero extension on the shorter
/// side. No leading slot is removed when the highest terms cancel.
fn sum_coefficients<'a>(
    first: &'a [Real],
    second: &'a [Real],
) -> impl ExactSizeIterator<Item = Real> + 'a {
    (0..first.len().max(second.len())).map(|index| {
        first.get(index).cloned().unwrap_or_else(Real::zero)
            + second.get(index).cloned().unwrap_or_else(Real::zero)
    })
}

/// Compute `sum + scale * term` in ascending powers, retaining the
/// longer length even for zero scale or exact cancellation. Form the
/// scaled coefficients before adding in basis order. Refusal of
/// either row returns no partial polynomial.
pub fn polynomial_add_scaled(
    sum: &[Real],
    term: &[Real],
    scale: &Real,
) -> Result<Vec<Real>, TryReserveError> {
    let scaled = crate::curve_resultant::scale_exact_polynomial(term, scale)?;
    reserved_sum(sum, &scaled)
}

/// Reserve the longer row before adding either coefficient sequence.
/// Preserve explicit high zeros even when both sequences cancel.
fn reserved_sum(first: &[Real], second: &[Real]) -> Result<Vec<Real>, TryReserveError> {
    let values = sum_coefficients(first, second);
    let mut row = reserved_row(values.len())?;
    row.extend(values);
    Ok(row)
}

/// Return `scale * (first + second)` in ascending powers. In contrast
/// to [`polynomial_add_scaled`], the factor applies to both operands.
/// Missing high powers contribute zero. Preserve the longer input length
/// even when leading terms cancel, including at a Bernstein midpoint.
///
/// Reserve one output row before any arithmetic, add in coefficient
/// order and scale in place. Individual scalars can allocate separately.
pub fn scale_polynomial_sum(
    first: &[Real],
    second: &[Real],
    scale: &Real,
) -> Result<Vec<Real>, TryReserveError> {
    let values = sum_coefficients(first, second);
    let mut row = reserved_row(values.len())?;
    row.extend(values);
    for coefficient in &mut row {
        *coefficient = &*coefficient * scale;
    }
    Ok(row)
}

/// Subtract the second ascending row from the first. Missing powers
/// on either side contribute zero. Retain the longer length after
/// cancellation. The result allocation can abort on failure.
pub fn polynomial_subtract(first: &[Real], second: &[Real]) -> Vec<Real> {
    let length = first.len().max(second.len());
    (0..length)
        .map(|index| {
            first.get(index).cloned().unwrap_or_else(Real::zero)
                - second.get(index).cloned().unwrap_or_else(Real::zero)
        })
        .collect()
}

/// Scale every ascending coefficient into a new row of the same
/// length, even for a zero factor. Allocation failure can abort.
pub fn polynomial_scale(coefficients: &[Real], scale: &Real) -> Vec<Real> {
    coefficients
        .iter()
        .map(|coefficient| coefficient * scale)
        .collect()
}

/// Compute a single power in ascending coefficient order. The zeroth
/// power is one, even for the empty row. Positive powers of an empty
/// row are empty. Explicit high zeros keep their coefficient positions.
///
/// For nonempty input multiply once per step in left-major order, keeping
/// the running power and the next product. Reject an unaddressable final
/// row before starting and return a reservation error if any row is
/// refused. Scalar arithmetic can allocate separately. The exponent
/// controls the number of steps even for a nonempty constant polynomial.
pub fn polynomial_power(
    coefficients: &[Real],
    exponent: usize,
) -> Result<Vec<Real>, TryReserveError> {
    if coefficients.is_empty() && exponent != 0 {
        return Ok(Vec::new());
    }
    let length = coefficients
        .len()
        .saturating_sub(1)
        .saturating_mul(exponent)
        .saturating_add(1);
    if std::alloc::Layout::array::<Real>(length).is_err() {
        // Ask Vec for its capacity error without attempting an allocation.
        return reserved_row(length);
    }
    let mut result = array_row([Real::one()])?;
    for _ in 0..exponent {
        result = power_product(&result, coefficients)?;
    }
    Ok(result)
}

/// Return `P(s,1−t)`, keeping both parameters independent. The affine
/// pullback trims structurally zero tails and propagates a refused
/// coefficient table or row. Reversing traversal and selector data
/// remains the caller's responsibility.
pub fn bivariate_complement_second_parameter(
    polynomial: &BivariatePolynomial,
) -> Result<BivariatePolynomial, TryReserveError> {
    polynomial.substitute_affine(
        &Real::one(),
        &Real::zero(),
        &Real::from(-1_i8),
        &Real::one(),
    )
}

impl BivariatePolynomial {
    /// Substitute `N(x)/D(x)` for the specified parameter, keeping the other
    /// parameter and the original axis order. Each pair gives the constant
    /// and linear coefficients. The result is multiplied by `D(x)^d`, where
    /// `d` is the stored degree of the replaced axis, including padding.
    ///
    /// On a chart where `D` is nonzero the cleared polynomial has exactly
    /// the pulled-back zero set. Its sign must account for the denominator
    /// when `d` is odd. The caller proves the guard and any required
    /// invertibility. This operation neither trims nor selects roots.
    ///
    /// Refusal of a power table, product or output grid drops the partial
    /// substitution. Scalar arithmetic may allocate separately.
    pub fn substitute_projective_axis(
        &self,
        axis: CurveResultantParameter,
        numerator: &[Real; 2],
        denominator: &[Real; 2],
    ) -> Result<Self, TryReserveError> {
        let width = self.coefficients.iter().map(Vec::len).max().unwrap_or(0);
        let degree = match axis {
            CurveResultantParameter::First => self.coefficients.len(),
            CurveResultantParameter::Second => width,
        }
        .saturating_sub(1);
        let numerators = polynomial_powers(numerator, degree)?;
        let denominators = polynomial_powers(denominator, degree)?;
        let factor =
            |power: usize| power_product(&numerators[power], &denominators[degree - power]);
        let coefficients = match axis {
            CurveResultantParameter::First => {
                let mut grid = zero_grid(degree + 1, width)?;
                for (power, row) in self.coefficients.iter().enumerate() {
                    for (target, scale) in grid.iter_mut().zip(factor(power)?) {
                        for (cell, coefficient) in target.iter_mut().zip(row) {
                            *cell += coefficient * &scale;
                        }
                    }
                }
                grid
            }
            CurveResultantParameter::Second => {
                let mut grid = reserved_row(self.coefficients.len())?;
                for row in &self.coefficients {
                    let mut transformed = zero_power_row(degree + 1)?;
                    for (power, coefficient) in row.iter().enumerate() {
                        for (cell, scale) in transformed.iter_mut().zip(factor(power)?) {
                            *cell += coefficient * scale;
                        }
                    }
                    grid.push(transformed);
                }
                grid
            }
        };
        Ok(Self::new(coefficients))
    }
}

/// Extract the coefficient of the requested second-parameter power
/// as an ascending polynomial in the first. Missing powers give zero
/// for each stored row, even for an out-of-range power. Reserve the
/// full column before cloning any scalar or return the allocation error.
pub fn bivariate_second_parameter_coefficient(
    polynomial: &BivariatePolynomial,
    power: usize,
) -> Result<Vec<Real>, TryReserveError> {
    let mut column = reserved_row(polynomial.coefficients.len())?;
    column.extend(
        polynomial
            .coefficients
            .iter()
            .map(|row| row.get(power).cloned().unwrap_or_else(Real::zero)),
    );
    Ok(column)
}

/// Construct A(s)B(t) directly in row order for scalar projection.
/// Compared with [`bivariate_outer_product`], each row is reserved immediately
/// before its products, without initializing a zero grid. A late
/// refusal drops the preceding rows. Empty inputs preserve both
/// axis lengths wherever the nested representation permits.
pub fn bivariate_tensor_product(
    first: &[Real],
    second: &[Real],
) -> Result<BivariatePolynomial, TryReserveError> {
    let mut rows = reserved_row(first.len())?;
    for a in first {
        let mut row = reserved_row(second.len())?;
        row.extend(second.iter().map(|b| a * b));
        rows.push(row);
    }
    Ok(BivariatePolynomial::new(rows))
}

/// Drop the constant row or the constant entry of each row and scale
/// by the original power on the selected axis. Preserve ragged rows
/// and trailing zeros. Use [`BivariatePolynomial::partial_derivative`]
/// to propagate a refused reservation.
pub fn bivariate_parameter_derivative(
    polynomial: &BivariatePolynomial,
    parameter: CurveResultantParameter,
) -> BivariatePolynomial {
    BivariatePolynomial::new(
        derivative_rows(polynomial, parameter)
            .map(Iterator::collect)
            .collect(),
    )
}

/// Drop the constant row or column and scale by the original power.
/// First-axis differentiation shares one scale per row.
fn derivative_rows(
    polynomial: &BivariatePolynomial,
    parameter: CurveResultantParameter,
) -> impl ExactSizeIterator<Item = impl ExactSizeIterator<Item = Real> + '_> + '_ {
    let first = parameter == CurveResultantParameter::First;
    polynomial
        .coefficients
        .iter()
        .enumerate()
        .skip(usize::from(first))
        .map(move |(i, row)| {
            let scale = first.then(|| Real::from(i as u64));
            row.iter()
                .enumerate()
                .skip(usize::from(!first))
                .map(move |(j, value)| match &scale {
                    Some(scale) => value * scale,
                    None => value * Real::from(j as u64),
                })
        })
}

/// Sum the stored axis degrees, counting padded rows and columns. Empty axes contribute zero.
pub fn bivariate_storage_bidegree_sum(polynomial: &BivariatePolynomial) -> usize {
    polynomial
        .coefficients
        .len()
        .saturating_sub(1)
        .saturating_add(
            polynomial
                .coefficients
                .iter()
                .map(Vec::len)
                .max()
                .unwrap_or_default()
                .saturating_sub(1),
        )
}

/// Return the last row index with a coefficient whose zero status is nonzero or unknown.
/// Empty and structurally zero grids return zero.
pub fn bivariate_first_active_degree(polynomial: &BivariatePolynomial) -> usize {
    polynomial
        .coefficients
        .iter()
        .rposition(|row| {
            row.iter()
                .any(|coefficient| coefficient.zero_status() != ZeroKnowledge::Zero)
        })
        .unwrap_or(0)
}

/// Remove copies of `first_parameter - second_parameter` by exact division.
///
/// Stop at the last proved quotient with a strictly smaller stored
/// bidegree sum. `Decided(None)` means no such step succeeded. A
/// declined division does not establish the absence of another copy.
/// Work exhaustion or refused coefficient storage discards all progress,
/// including when checking whether a further copy divides.
///
/// This coefficient proof needs no local algebraic field for a selected
/// fiber. It makes no claim about contacts remaining on the diagonal.
pub fn deflate_bivariate_parameter_diagonal_exact(
    polynomial: &BivariatePolynomial,
) -> Classification<Option<BivariatePolynomial>> {
    if crate::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    let build = || -> Result<_, TryReserveError> {
        let mut rows = reserved_row(2)?;
        rows.push(copy_row(&[Real::zero(), Real::from(-1_i8)])?);
        rows.push(copy_row(&[Real::one()])?);
        Ok(BivariatePolynomial::new(rows))
    };
    let Ok(diagonal) = build() else {
        return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
    };
    let mut reduced = None;
    loop {
        let current = reduced.as_ref().unwrap_or(polynomial);
        let degree = bivariate_storage_bidegree_sum(current);
        let next = match current.exact_quotient(&diagonal) {
            Classification::Decided(next) => next,
            Classification::Uncertain(UncertaintyReason::Predicate) => break,
            Classification::Uncertain(reason) => return Classification::Uncertain(reason),
        };
        if bivariate_storage_bidegree_sum(&next) >= degree {
            break;
        }
        reduced = Some(next);
    }
    Classification::Decided(reduced)
}

/// Differentiate a row in ascending powers, preserving explicit high zeros.
///
/// Slot `i - 1` receives `i * coefficients[i]` for every positive power.
/// Empty and constant inputs return an empty row, so repeated differentiation
/// stops when no powers remain. No sign decision or trimming is required.
/// Reserve the complete output before arithmetic. A refusal returns the
/// allocation error and leaves the input available for retry. Individual
/// scalars may allocate separately.
pub fn polynomial_derivative(coefficients: &[Real]) -> Result<Vec<Real>, TryReserveError> {
    if coefficients.len() <= 1 {
        return Ok(Vec::new());
    }
    let mut row = reserved_row(coefficients.len() - 1)?;
    for (degree, coefficient) in coefficients.iter().enumerate().skip(1) {
        row.push(coefficient * Real::from(degree as u64));
    }
    Ok(row)
}

/// Form `N′W − NW′` for one coordinate `N/W` in ascending powers.
/// Division by `W²` recovers the derivative only where the original
/// denominator is nonzero. No pole test, cancellation or trimming occurs.
/// The sign gives the direction on each admitted chart, including when
/// `W` is negative. An empty factor gives an empty product and the result
/// retains the longer product's length, even when all terms cancel.
///
/// Finish `N′W` before differentiating `W`. A refused derivative, product
/// or extension of the left row discards the partial result. Scalar
/// expressions retain their own storage requirements.
#[inline]
pub fn polynomial_quotient_derivative_numerator(
    numerator: &[Real],
    weight: &[Real],
) -> Result<Vec<Real>, TryReserveError> {
    let mut left = power_product(&polynomial_derivative(numerator)?, weight)?;
    let right = power_product(numerator, &polynomial_derivative(weight)?)?;
    if right.len() > left.len() {
        left.try_reserve_exact(right.len() - left.len())?;
    }
    Ok(subtract_products(left, right))
}

/// Pair two power rows with the derivative of the rational curve
/// `(X/W, Y/W)`. Return `A (X′W − XW′) + B (Y′W − YW′)` in ascending
/// powers. Divide by `W²` for the dot product where `W ≠ 0`. The caller
/// must check the original denominator and account for any common
/// homogenizing factor in `A` and `B`.
///
/// Differentiate the weight once, then form the x and y terms in order.
/// An empty factor gives an empty product. Keep the longer term's width
/// through cancellation. Return `None` on any row size or reservation
/// failure. Scalar operations can allocate separately.
pub fn polynomial_rational_tangent_dot(
    [a, b]: [&[Real]; 2],
    [x, y, w]: [&[Real]; 3],
) -> Option<Vec<Real>> {
    let dw = polynomial_derivative(w).ok()?;
    let term = |factor: &[Real], numerator: &[Real]| {
        let dn = polynomial_derivative(numerator).ok()?;
        let tangent = polynomial_product_difference(&dn, w, numerator, &dw)?;
        power_product(factor, &tangent).ok()
    };
    reserved_sum(&term(a, x)?, &term(b, y)?).ok()
}

/// Drops structurally zero leading coefficients, keeping the constant term.
/// They carry no value, and the local field's reduced-form invariant and
/// sign cache keys require a canonical degree.
pub(crate) fn trim_structural_leading_zeros(polynomial: &[Real]) -> &[Real] {
    let zeros = polynomial
        .iter()
        .skip(1)
        .rev()
        .take_while(|coefficient| coefficient.zero_status() == ZeroKnowledge::Zero)
        .count();
    &polynomial[..polynomial.len() - zeros]
}

/// Drop structurally zero leading coefficients, keeping the constant term of nonempty input.
pub fn polynomial_trim_structural_zeros(mut coefficients: Vec<Real>) -> Vec<Real> {
    coefficients.truncate(trim_structural_leading_zeros(&coefficients).len());
    coefficients
}

/// Check two candidate factors supplied by exact division. Each must have a
/// proved nonzero coefficient on a positive-degree monomial and a smaller
/// stored bidegree sum than the parent. Obtain the parent measure with [`bivariate_storage_bidegree_sum`].
/// A missing nonconstancy proof declines the split. Callers establish the
/// product identity separately.
pub fn proper_parameter_component_split(
    parent_storage_bidegree_sum: usize,
    factor: &BivariatePolynomial,
    quotient: &BivariatePolynomial,
) -> bool {
    [factor, quotient].into_iter().all(|part| {
        let size = bivariate_storage_bidegree_sum(part);
        if size == 0 || size >= parent_storage_bidegree_sum {
            return false;
        }
        let mut terms = part
            .coefficients
            .iter()
            .enumerate()
            .flat_map(|(first_power, row)| row.iter().skip(usize::from(first_power == 0)));
        terms
            .clone()
            .any(|coefficient| coefficient.zero_status() == ZeroKnowledge::NonZero)
            || terms.any(|coefficient| {
                coefficient.zero_status() == ZeroKnowledge::Unknown
                    && matches!(
                        crate::real_interval::strict_real_sign(coefficient),
                        Some(hyperreal::RealSign::Negative | hyperreal::RealSign::Positive)
                    )
            })
    })
}

/// Strip a common component from both equations as long as both
/// quotients are certified and the combined stored bidegree decreases.
///
/// Return the last proved pair when another division declines. This
/// does not certify coprimality. No successful step, or a step without
/// a strict decrease, gives `Decided(None)`. Work exhaustion or a
/// refused coefficient row in either equation returns uncertainty,
/// even after earlier removals. The input grids are borrowed for the
/// first step. Each division owns its remainder and quotient storage.
pub fn divide_bivariate_system_component(
    equations: &[BivariatePolynomial; 2],
    component: &BivariatePolynomial,
) -> Classification<Option<[BivariatePolynomial; 2]>> {
    let mut residual = None;
    loop {
        let current = residual.as_ref().unwrap_or(equations);
        let first = current[0].exact_quotient(component);
        if let Classification::Uncertain(reason) = first
            && reason.is_resource_failure()
        {
            return Classification::Uncertain(reason);
        }
        // An ordinary decline on the first equation still requires checking
        // the second equation in the established predicate order.
        let next = match first.zip(current[1].exact_quotient(component)) {
            Classification::Decided((first, second)) => [first, second],
            Classification::Uncertain(UncertaintyReason::Predicate) => break,
            Classification::Uncertain(reason) => return Classification::Uncertain(reason),
        };
        if next
            .iter()
            .map(bivariate_storage_bidegree_sum)
            .sum::<usize>()
            >= current
                .iter()
                .map(bivariate_storage_bidegree_sum)
                .sum::<usize>()
        {
            return Classification::Decided(None);
        }
        residual = Some(next);
    }
    Classification::Decided(residual)
}

/// Form the union of zero sets by multiplying supports in slice order.
/// An empty list gives `Ok(None)`. A single grid keeps its ragged rows.
/// A refused copy or convolution discards the entire product. Duplicate
/// factors retain multiplicity, and scalar storage is separate.
pub fn parameter_component_union_support(
    components: &[BivariatePolynomial],
) -> Result<Option<BivariatePolynomial>, TryReserveError> {
    let (mut support, rest) = match components {
        [] => return Ok(None),
        [only] => return Ok(Some(BivariatePolynomial::new(only.copy_coefficients()?))),
        [first, second, rest @ ..] => (first.product(second)?, rest),
    };
    for component in rest {
        support = support.product(component)?;
    }
    Ok(Some(support))
}

/// Substitutes the lifted parameter `numerator(t)/denominator(t)` into a
/// bivariate polynomial on the retained axis `t` and clears denominators,
/// returning the univariate result and the denominator power cleared.
///
/// For a lift `N/D`, the result is `D^d P(t,N/D)` on the first axis
/// or `D^d P(N/D,t)` on the second. The exponent is the stored degree
/// of the eliminated variable, including padding after chart exchange.
/// A caller recovering signs must check the original denominator and
/// account for its sign when `d` is odd. No pole is removed here.
///
/// An unrepresentable or refused transpose, power, product or output
/// row fails the whole substitution. Scalar arithmetic can still allocate.
pub fn bivariate_on_parameter_lift_cleared(
    polynomial: &BivariatePolynomial,
    retained_axis: CurveResultantParameter,
    map: &crate::curve_resultant::CurveIntersectionParameterLiftMap,
) -> Result<(Vec<Real>, usize), TryReserveError> {
    let swapped;
    let polynomial = match retained_axis {
        CurveResultantParameter::First => polynomial,
        CurveResultantParameter::Second => {
            swapped = bivariate_swap_parameters(polynomial)?;
            &swapped
        }
    };
    let lifted_degree = second_storage_degree(polynomial);
    let numerator_powers = polynomial_powers(&map.numerator_coefficients, lifted_degree)?;
    let denominator_powers = polynomial_powers(&map.denominator_coefficients, lifted_degree)?;
    let retained_degree = polynomial.coefficients.len().saturating_sub(1);
    let map_degree = map
        .numerator_coefficients
        .len()
        .max(map.denominator_coefficients.len())
        .saturating_sub(1);
    let width = lifted_degree
        .saturating_mul(map_degree)
        .saturating_add(retained_degree + 1);
    let mut cleared = zero_power_row(width)?;
    for (retained_power, row) in polynomial.coefficients.iter().enumerate() {
        for (lifted_power, coefficient) in row.iter().enumerate() {
            let factor = power_product(
                &numerator_powers[lifted_power],
                &denominator_powers[lifted_degree - lifted_power],
            )?;
            for (power, factor) in factor.iter().enumerate() {
                cleared[retained_power + power] += coefficient * factor;
            }
        }
    }
    Ok((cleared, lifted_degree))
}

#[cfg(test)]
mod tests {
    //! Exact arithmetic, substitution and component progress on small coefficient grids.
    use super::*;

    /// Construct an exact integer coefficient.
    fn r(value: i64) -> Real {
        Real::from(value)
    }

    /// Evaluate the two ascending power axes at the supplied exact scalars.
    fn evaluate(polynomial: &BivariatePolynomial, s: &Real, t: &Real) -> Real {
        Real::eval_poly(&bivariate_specialize_second(polynomial, t).unwrap(), s)
    }

    /// With X=1+t, Y=t² and W=1−t the derivative numerators are
    /// 2 and 2t−t². Check both terms, cancellation at full width,
    /// an absent x term and the sign for a negative constant weight.
    #[test]
    fn rational_tangent_dot_preserves_weight_and_padding() {
        let x = [r(1), r(1)];
        let y = [r(0), r(0), r(1)];
        let w = [r(1), r(-1)];
        let dot =
            |a: &[Real], b: &[Real]| polynomial_rational_tangent_dot([a, b], [&x, &y, &w]).unwrap();
        assert_eq!(dot(&[r(3)], &[r(2)]), [r(6), r(4), r(-2)]);
        // X′W − XW′ stores [2, 0], so the quadratic factor occupies four slots.
        assert_eq!(dot(&[r(0), r(-2), r(1)], &[r(2)]), [r(0), r(0), r(0), r(0)]);
        assert_eq!(
            polynomial_rational_tangent_dot([&[], &[r(1)]], [&[], &y, &[r(-1)]]).unwrap(),
            [r(0), r(-2)]
        );
    }

    /// Preserve the sign of either longer product, even when an empty
    /// factor removes the other one. Structural padding survives subtraction.
    #[test]
    fn product_difference_preserves_orientation_and_width() {
        let linear = [r(1), r(-2)];
        let padded = [r(3), r(0)];
        let unit = [r(1)];
        for short in [&unit[..], &[]] {
            let constant = if short.is_empty() { 3 } else { 2 };
            assert_eq!(
                polynomial_product_difference(&linear, &padded, &unit, short),
                Some(vec![r(constant), r(-6), r(0)])
            );
            assert_eq!(
                polynomial_product_difference(short, &unit, &linear, &padded),
                Some(vec![r(-constant), r(6), r(0)])
            );
        }
        assert_eq!(
            polynomial_product_difference(&[], &unit, &unit, &[]),
            Some(vec![])
        );
    }

    /// Each nonempty convolution starts with one zero. Each missing
    /// coefficient of the shorter product needs its own zero at subtraction.
    /// Equal coefficients also yield a canonical zero.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn product_difference_retains_zero_dispatch_for_unequal_degrees() {
        use hyperreal::dispatch_trace;
        let linear = [r(2), r(6)];
        let quadratic = [r(2), r(3), r(4)];
        for left in 0..=2 {
            for right in 0..=2 {
                dispatch_trace::reset();
                let difference = dispatch_trace::with_recording(|| {
                    polynomial_product_difference(
                        &linear[..left],
                        &quadratic,
                        &quadratic,
                        &linear[..right],
                    )
                });
                let counts = dispatch_trace::snapshot();
                let zeros = counts.iter().find(|row| {
                    row.layer == "real" && row.operation == "constructor" && row.path == "zero"
                });
                let width = [0_usize, 3, 4];
                let missing = width[left].abs_diff(width[right]);
                let cancelled = match (left, right) {
                    (0, _) | (_, 0) => 0,
                    (a, b) if a == b => width[a],
                    _ => 1, // Only the constant terms agree.
                };
                let expected =
                    usize::from(left != 0) + usize::from(right != 0) + missing + cancelled;
                assert_eq!(zeros.map_or(0, |row| row.count), expected as u64);
                assert_eq!(difference.unwrap().len(), width[left].max(width[right]));
            }
        }
    }

    /// Check grid operations against arithmetic on each pair of evaluated inputs.
    #[test]
    fn arithmetic_matches_pointwise_evaluation() {
        // p = 1 + 2s + 3t + 4st, q = s - t^2.
        let p = BivariatePolynomial::new(vec![vec![r(1), r(3)], vec![r(2), r(4)]]);
        let q = BivariatePolynomial::new(vec![vec![r(0), r(0), r(-1)], vec![r(1)]]);
        for (s, t) in [(r(0), r(0)), (r(2), r(-3)), (r(-1), r(5))] {
            let (ps, qs) = (evaluate(&p, &s, &t), evaluate(&q, &s, &t));
            assert_eq!(evaluate(&p.sum(&q).unwrap(), &s, &t), &ps + &qs);
            assert_eq!(evaluate(&p.difference(&q).unwrap(), &s, &t), &ps - &qs);
            assert_eq!(evaluate(&p.product(&q).unwrap(), &s, &t), &ps * &qs);
            assert_eq!(evaluate(&bivariate_add(&p, &q), &s, &t), &ps + &qs);
            assert_eq!(evaluate(&bivariate_subtract(&p, &q), &s, &t), &ps - &qs);
            assert_eq!(evaluate(&bivariate_multiply(&p, &q), &s, &t), &ps * &qs);
            assert_eq!(
                evaluate(&try_bivariate_multiply(&p, &q).unwrap(), &s, &t),
                &ps * &qs
            );
            assert_eq!(
                evaluate(&bivariate_scale(p.clone(), &r(7)), &s, &t),
                &ps * r(7)
            );
            assert_eq!(
                evaluate(&bivariate_scaled_difference(&p, &r(2), &q, &r(3)), &s, &t),
                &ps * r(2) - &qs * r(3)
            );
            assert_eq!(
                evaluate(&bivariate_swap_parameters(&p).unwrap(), &t, &s),
                ps.clone()
            );
            assert_eq!(
                Real::eval_poly(&bivariate_specialize_first(&p, &s).unwrap(), &t),
                ps.clone()
            );
            let factor = [r(1), r(-2)];
            assert_eq!(
                evaluate(
                    &bivariate_multiply_first_parameter(&p, &factor).unwrap(),
                    &s,
                    &t
                ),
                &ps * Real::eval_poly(&factor, &s)
            );
        }
    }

    /// Compare diagonal, complementary and affine substitutions and verify the coefficient products.
    #[test]
    fn substitutions_and_products_are_exact() {
        let p = BivariatePolynomial::new(vec![vec![r(1), r(3)], vec![r(2), r(4)]]);
        let s = r(3);
        let diagonal = bivariate_substitute_second_equal_first(&p).unwrap();
        assert_eq!(Real::eval_poly(&diagonal, &s), evaluate(&p, &s, &s));
        let complement = bivariate_substitute_second_equal_one_minus_first(&p).unwrap();
        assert_eq!(
            Real::eval_poly(&complement, &s),
            evaluate(&p, &s, &(Real::one() - &s))
        );
        let affine = bivariate_substitute_second_equal_affine_first(&p, &r(2), &r(-1)).unwrap();
        assert_eq!(
            Real::eval_poly(&affine, &s),
            evaluate(&p, &s, &(r(2) * &s - r(1)))
        );
        let outer = bivariate_outer_product(&[r(1), r(2)], &[r(3), r(-1)]).unwrap();
        assert_eq!(evaluate(&outer, &r(2), &r(5)), r(5) * r(-2));
        let difference =
            bivariate_parameter_difference(&[r(1), r(1)], &[r(2)], &[r(0), r(2)], &[r(1)]).unwrap();
        assert_eq!(evaluate(&difference, &r(4), &r(9)), r(10) - r(8));
        assert_eq!(
            polynomial_powers(&[r(1), r(1)], 2).unwrap()[2],
            vec![r(1), r(2), r(1)]
        );
        assert_eq!(
            polynomial_multiply(&[r(1), r(1)], &[r(-1), r(1)]),
            vec![r(-1), r(0), r(1)]
        );
    }

    /// Check both symbolic partial derivatives of a bilinear polynomial and its reversed second chart.
    #[test]
    fn derivatives_and_complements_are_exact() {
        // p = 1 + 2s + 3t + 4st.
        let p = BivariatePolynomial::new(vec![vec![r(1), r(3)], vec![r(2), r(4)]]);
        let (s, t) = (r(5), r(-2));
        // d/ds p = 2 + 4t and d/dt p = 3 + 4s.
        let ds = bivariate_parameter_derivative(&p, CurveResultantParameter::First);
        assert_eq!(
            p.partial_derivative(CurveResultantParameter::First)
                .unwrap(),
            ds
        );
        let dt = bivariate_parameter_derivative(&p, CurveResultantParameter::Second);
        assert_eq!(
            p.partial_derivative(CurveResultantParameter::Second)
                .unwrap(),
            dt
        );
        assert_eq!(evaluate(&ds, &s, &t), r(2) + r(4) * &t);
        assert_eq!(evaluate(&dt, &s, &t), r(3) + r(4) * &s);
        let complement = bivariate_complement_second_parameter(&p).unwrap();
        assert_eq!(
            evaluate(&complement, &s, &t),
            evaluate(&p, &s, &(Real::one() - &t))
        );
        assert_eq!(
            polynomial_derivative(&[r(1), r(2), r(3)]).unwrap(),
            vec![r(2), r(6)]
        );
    }
    /// Homogenize the circle to degree two and retain the exact polynomial identity at the pole.
    #[test]
    fn homogeneous_composition_uses_active_total_degree() {
        let circle =
            BivariatePolynomial::new(vec![vec![r(-1), r(0), r(1)], vec![r(0)], vec![r(1)]]);
        assert_eq!(bivariate_active_total_degree(&circle), Some(2));
        assert_eq!(bivariate_storage_bidegree_sum(&circle), 4);
        let x = BivariatePolynomial::new(vec![vec![r(0)], vec![r(1)]]);
        let y = BivariatePolynomial::new(vec![vec![r(0), r(1)]]);
        let w = BivariatePolynomial::new(vec![vec![r(1)], vec![r(1)]]);
        let Classification::Decided(image) = circle.compose_homogeneous(&x, &y, &w, 2) else {
            panic!("degree two covers the circle")
        };
        // u^2+v^2-(1+u)^2 = v^2-1-2u, including at w=0.
        for (u, v) in [(-3, 2), (-1, 7), (0, 0), (1, 2), (2, -3)] {
            assert_eq!(evaluate(&image, &r(u), &r(v)), r(v * v - 1 - 2 * u));
        }
        assert_eq!(
            circle.compose_homogeneous(&x, &y, &w, 1),
            Classification::Uncertain(UncertaintyReason::Unsupported)
        );
        assert_eq!(
            bivariate_active_total_degree(&BivariatePolynomial::new(vec![vec![r(0); 7]; 9])),
            Some(0)
        );
    }

    /// Padding contributes to the storage progress bound, but a constant cannot split a component.
    #[test]
    fn parameter_component_split_requires_nonconstant_factors() {
        let x = BivariatePolynomial::new(vec![vec![], vec![r(1)]]);
        let y = BivariatePolynomial::new(vec![vec![r(0), r(1)]]);
        assert!(proper_parameter_component_split(2, &x, &y));
        let padded_one = BivariatePolynomial::new(vec![vec![r(1), r(0)]]);
        let degree = bivariate_storage_bidegree_sum(&bivariate_multiply(&padded_one, &x));
        assert_eq!(degree, 2);
        for (a, b) in [(&padded_one, &x), (&x, &padded_one)] {
            assert!(!proper_parameter_component_split(degree, a, b));
        }
        let s = Real::e().sin();
        let c = Real::e().cos();
        let zero = &s * &s + &c * &c - Real::one();
        assert_ne!(zero, Real::zero());
        let constant = BivariatePolynomial::new(vec![vec![r(1), zero]]);
        assert!(!proper_parameter_component_split(degree, &constant, &x));
    }

    /// Check the quintic with padded rows and a removable ratio against their cleared polynomial identities.
    #[test]
    fn rational_first_substitution_preserves_degree_and_pole_identity() {
        // F(x,y)=y^5+5y+5-x, with padded zero rows. X=(1+s^2)/(1-s).
        let source = BivariatePolynomial::new(vec![
            vec![r(5), r(5), r(0), r(0), r(0), r(1)],
            vec![r(-1)],
            vec![r(0); 8],
        ]);
        let image =
            bivariate_substitute_first_rational(&source, &[r(1), r(0), r(1)], &[r(1), r(-1)])
                .unwrap();
        // Exactly (1-s)(y^5+5y+5)-1-s^2, without an avoidable (1-s)^4.
        assert_eq!(image.coefficients.len(), 3);
        for (s, t) in [(-2, 3), (0, -1), (1, 5), (3, -2)] {
            assert_eq!(
                evaluate(&image, &r(s), &r(t)),
                r((1 - s) * (t * t * t * t * t + 5 * t + 5) - 1 - s * s)
            );
        }
        // Cancelled coordinate formulas still retain their authored pole factor.
        let graph = BivariatePolynomial::new(vec![vec![r(0), r(1)], vec![r(-1)]]);
        let cancelled =
            bivariate_substitute_first_rational(&graph, &[r(0), r(-1), r(1)], &[r(-1), r(1)])
                .unwrap();
        assert_eq!(evaluate(&cancelled, &r(1), &r(7)), r(0));
        assert_eq!(evaluate(&cancelled, &r(2), &r(7)), r(5));
    }
}
