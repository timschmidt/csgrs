//! Bivariate elimination over a retained exact ordered coefficient field.
//!
//! Coefficients never pass through independent scalar coordinates. The shared
//! pivot-free determinant uses only ring operations and rational scalings.
//! A zero resultant is candidate component evidence, not a selected real arc.
use std::cmp::Ordering;

use hyperreal::Real;

use crate::bareiss::{DeterminantArithmetic, pivot_free_determinant_with};
use crate::integer_interpolation::array_row;
use crate::{CurveResultantParameter, OrderedFieldPolynomialContext};

/// An ordered coefficient field that can retain exact values during elimination.
///
/// Polynomial tails, repeated matrix entries and formal perturbations may
/// need independent storage for a value. Copying must preserve the original
/// selection, scale and denominator guards without arithmetic, validation
/// or new sign decisions. A copy consumes no coefficient operation.
///
/// Shared immutable handles can be cloned directly. For an owned coefficient
/// with nested buffers, propagate reservation failures through the field
/// error before publishing the copy.
pub trait ResultantField<C>: OrderedFieldPolynomialContext<C> {
    /// Retain one coefficient or return the field's error for the failed copy.
    fn copy_coefficient(&mut self, value: &C) -> std::result::Result<C, Self::Error>;
}

/// Failure before a complete exact elimination polynomial is available.
#[derive(Debug)]
pub enum OrderedFieldResultantError<E> {
    /// The caller's arithmetic, embedding or exact-sign authority declined.
    Context(
        /// Original error returned by the coefficient operation.
        E,
    ),
    /// Checked dimensions or a fallible temporary allocation were unavailable.
    /// This is not a configured degree limit or a geometric zero.
    StorageUnavailable,
    /// The shared work scope declined an admission or observed cancellation.
    /// Its receipt distinguishes the reached limit from cancellation.
    BudgetExhausted,
}

impl<E> From<std::collections::TryReserveError> for OrderedFieldResultantError<E> {
    /// Preserve matrix and coefficient reservation failures across field operations.
    fn from(_: std::collections::TryReserveError) -> Self {
        Self::StorageUnavailable
    }
}

/// Result of a working polynomial operation, preserving the original field error type.
type Result<T, E> = std::result::Result<T, OrderedFieldResultantError<E>>;

/// Observe an earlier resource denial or a pending cancellation without charging another promotion.
fn check<E>() -> Result<(), E> {
    if crate::work_budget::exhaustion().is_some() {
        Err(OrderedFieldResultantError::BudgetExhausted)
    } else {
        Ok(())
    }
}

/// Reserve capacity for the requested entries. Return a storage error on a capacity or allocation failure.
fn reserve<T, E>(size: usize) -> Result<Vec<T>, E> {
    Ok(crate::integer_interpolation::reserved_row(size)?)
}

/// Retain a complete ascending row without invoking polynomial arithmetic.
/// Check the work scope between entries even when copying shared handles.
fn copy_polynomial<C, F: ResultantField<C>>(
    values: &[C],
    field: &mut F,
) -> Result<Vec<C>, F::Error> {
    check()?;
    let mut row = reserve(values.len())?;
    for value in values {
        check()?;
        row.push(
            field
                .copy_coefficient(value)
                .map_err(OrderedFieldResultantError::Context)?,
        );
    }
    Ok(row)
}

/// Remove trailing coefficients whose exact sign is zero. A failed sign decision stops the scan.
fn trim<C, F: ResultantField<C>>(values: &mut Vec<C>, field: &mut F) -> Result<(), F::Error> {
    while let Some(value) = values.last() {
        check()?;
        if field
            .sign(value)
            .map_err(OrderedFieldResultantError::Context)?
            != Ordering::Equal
        {
            break;
        }
        values.pop();
    }
    Ok(())
}

/// Ascending eliminated powers, whose entries are retained-axis polynomials.
fn oriented<C: Clone, F: ResultantField<C>>(
    input: &[Vec<C>],
    retained: CurveResultantParameter,
    field: &mut F,
) -> Result<Vec<Vec<C>>, F::Error> {
    let outer = match retained {
        CurveResultantParameter::First => input.iter().map(Vec::len).max().unwrap_or(0),
        CurveResultantParameter::Second => input.len(),
    };
    let mut result = reserve(outer)?;
    result.resize_with(outer, Vec::new);
    for (first, row) in input.iter().enumerate() {
        for (second, value) in row.iter().enumerate() {
            check()?;
            let (power, coefficient) = match retained {
                CurveResultantParameter::First => (second, first),
                CurveResultantParameter::Second => (first, second),
            };
            let polynomial = &mut result[power];
            while polynomial.len() < coefficient {
                check()?;
                polynomial
                    .try_reserve(1)
                    .map_err(|_| OrderedFieldResultantError::StorageUnavailable)?;
                polynomial.push(
                    field
                        .constant(&Real::zero())
                        .map_err(OrderedFieldResultantError::Context)?,
                );
            }
            // Validate every supplied coefficient, including authored zeros.
            polynomial
                .try_reserve(1)
                .map_err(|_| OrderedFieldResultantError::StorageUnavailable)?;
            polynomial.push(
                field
                    .scale(value, &Real::one())
                    .map_err(OrderedFieldResultantError::Context)?,
            );
        }
    }
    for polynomial in &mut result {
        trim(polynomial, field)?;
    }
    while result.last().is_some_and(Vec::is_empty) {
        result.pop();
    }
    Ok(result)
}

/// Ring operations on ascending retained-variable coefficients. An empty vector represents zero.
struct PolynomialArithmetic<'a, F>(
    /// The same base-field authority validates coefficients and performs arithmetic throughout elimination.
    &'a mut F,
);
impl<C: Clone, F: ResultantField<C>> DeterminantArithmetic<Vec<C>> for PolynomialArithmetic<'_, F> {
    /// Propagate coefficient, checked storage and shared work failures through the determinant.
    type Error = OrderedFieldResultantError<F::Error>;
    /// Embed a scalar as a constant polynomial, using the empty representation for known zero.
    fn constant(&mut self, value: &Real) -> Result<Vec<C>, F::Error> {
        check()?;
        if value.definitely_zero() {
            Ok(Vec::new())
        } else {
            Ok(array_row([self
                .0
                .constant(value)
                .map_err(OrderedFieldResultantError::Context)?])?)
        }
    }
    /// Add overlapping coefficients in the field and copy the longer operand’s remaining terms.
    fn add(&mut self, a: &Vec<C>, b: &Vec<C>) -> Result<Vec<C>, F::Error> {
        check()?;
        let mut result = reserve(a.len().max(b.len()))?;
        for i in 0..a.len().max(b.len()) {
            check()?;
            result.push(match (a.get(i), b.get(i)) {
                (Some(a), Some(b)) => self
                    .0
                    .add(a, b)
                    .map_err(OrderedFieldResultantError::Context)?,
                (Some(value), None) | (None, Some(value)) => self
                    .0
                    .copy_coefficient(value)
                    .map_err(OrderedFieldResultantError::Context)?,
                (None, None) => unreachable!("one polynomial has this coefficient"),
            });
        }
        Ok(result)
    }
    /// Convolve ascending coefficients with checked output length and cancellation checks between products.
    fn multiply(&mut self, a: &Vec<C>, b: &Vec<C>) -> Result<Vec<C>, F::Error> {
        check()?;
        if a.is_empty() || b.is_empty() {
            return Ok(Vec::new());
        }
        let size = a
            .len()
            .checked_add(b.len() - 1)
            .ok_or(OrderedFieldResultantError::StorageUnavailable)?;
        let mut result = reserve(size)?;
        // Row zero initializes a contiguous prefix. Each later row
        // contributes to that prefix and appends one new highest power.
        for (i, a) in a.iter().enumerate() {
            check()?;
            for (j, b) in b.iter().enumerate() {
                check()?;
                let value = self
                    .0
                    .multiply(a, b)
                    .map_err(OrderedFieldResultantError::Context)?;
                if let Some(old) = result.get_mut(i + j) {
                    *old = self
                        .0
                        .add(old, &value)
                        .map_err(OrderedFieldResultantError::Context)?;
                } else {
                    result.push(value);
                }
            }
        }
        Ok(result)
    }
    /// Apply the supplied scalar to each coefficient, preserving exact determinant magnitude.
    fn scale(&mut self, value: &Vec<C>, scale: &Real) -> Result<Vec<C>, F::Error> {
        check()?;
        let mut scaled = reserve(value.len())?;
        for coefficient in value {
            check()?;
            scaled.push(
                self.0
                    .scale(coefficient, scale)
                    .map_err(OrderedFieldResultantError::Context)?,
            );
        }
        Ok(scaled)
    }
    /// Negate the polynomial by scaling each coefficient by minus one.
    fn negate(&mut self, value: Vec<C>) -> Result<Vec<C>, F::Error> {
        self.scale(&value, &Real::from(-1))
    }
}

impl<C: Clone, F: ResultantField<C>> crate::resultant::BezoutArithmetic<Vec<C>>
    for PolynomialArithmetic<'_, F>
{
    /// Form the Bézout entry difference by adding the negative of the second polynomial.
    fn subtract(&mut self, a: &Vec<C>, b: &Vec<C>) -> Result<Vec<C>, F::Error> {
        let negative = self.scale(b, &Real::from(-1))?;
        self.add(a, &negative)
    }
    /// Permit skipping a term only when every coefficient has a separated proof of zero.
    fn is_zero(&mut self, values: &Vec<C>) -> Result<bool, F::Error> {
        for value in values {
            check()?;
            if self
                .0
                .sign_if_separated(value)
                .map_err(OrderedFieldResultantError::Context)?
                != Some(Ordering::Equal)
            {
                return Ok(false);
            }
        }
        Ok(true)
    }
}

impl<F> PolynomialArithmetic<'_, F> {
    /// Evaluate a nonempty degree-d polynomial at a projective pair (a,b)
    /// as the sum of cᵢ aⁱ bᵈ⁻ⁱ. Move the leading row into the accumulator.
    fn homogeneous_value<C: Clone>(
        &mut self,
        mut coefficients: Vec<Vec<C>>,
        numerator: Vec<C>,
        denominator: Vec<C>,
    ) -> Result<Vec<C>, F::Error>
    where
        F: ResultantField<C>,
    {
        let mut sum = coefficients.pop().expect("nonzero polynomial");
        let mut weight = self.constant(&Real::one())?;
        for coefficient in coefficients.iter().rev() {
            weight = self.multiply(&weight, &denominator)?;
            let retained = self.multiply(&sum, &numerator)?;
            let added = self.multiply(coefficient, &weight)?;
            sum = self.add(&retained, &added)?;
        }
        Ok(sum)
    }
    /// Raise a retained-variable polynomial to a nonnegative integer power by repeated squaring.
    fn power<C: Clone>(
        &mut self,
        mut value: Vec<C>,
        mut exponent: usize,
    ) -> Result<Vec<C>, F::Error>
    where
        F: ResultantField<C>,
    {
        let mut product = self.constant(&Real::one())?;
        while exponent != 0 {
            if exponent & 1 != 0 {
                product = self.multiply(&product, &value)?;
            }
            exponent >>= 1;
            if exponent != 0 {
                value = self.multiply(&value, &value)?;
            }
        }
        Ok(product)
    }
}

/// Exact resultant of two bivariate polynomials over the caller's field.
///
/// Inputs are ascending `[first_power][second_power]` coefficient grids; missing
/// entries are zero. The output is ascending in `retained`, with its exact
/// magnitude, including original coefficient scales. A zero input returns
/// `[0]`; two nonzero eliminated-degree-zero inputs return `[1]`. A zero
/// resultant does not prove a real common component or exclude isolated events.
/// Consumers must retain and validate the original equations and selections.
///
/// Constant and linear identities and shared Bezout/Sylvester determinants
/// have no finite degree or coefficient-field-degree prerequisite. The shared
/// pivot-free determinant makes no pivot decisions. Every
/// coefficient is checked through the supplied exact context. No primitive
/// element, independent coordinate projection or approximation is introduced.
///
/// One shared promotion unit admits the call. Cancellation is checked between
/// polynomial operations and multiplication rows, including coefficient scans.
/// This does not bound one field operation, coefficient growth, total work,
/// heap, or elapsed time. The solver reserves its rows before filling them.
/// Nested coefficient storage belongs to [`ResultantField::copy_coefficient`].
/// A reported failure discards the entire polynomial.
pub fn ordered_field_resultant_bivariate<C: Clone, F: ResultantField<C>>(
    first: &[Vec<C>],
    second: &[Vec<C>],
    retained: CurveResultantParameter,
    field: &mut F,
) -> Result<Vec<C>, F::Error> {
    crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1)
        .map_err(|_| OrderedFieldResultantError::BudgetExhausted)?;
    let mut first = oriented(first, retained, field)?;
    let mut second = oriented(second, retained, field)?;
    if first.is_empty() || second.is_empty() {
        let zero = field
            .constant(&Real::zero())
            .map_err(OrderedFieldResultantError::Context)?;
        check()?;
        let coefficients = array_row([zero])?;
        check()?;
        return Ok(coefficients);
    }
    let (m, n) = (first.len() - 1, second.len() - 1);
    let mut result = if m == 0 || n == 0 {
        // Res(a(s), G(s,t)) = a(s)^deg_t(G), with the symmetric
        // identity for a constant second operand. No matrix is needed.
        let (value, exponent) = if m == 0 {
            (first.remove(0), n)
        } else {
            (second.remove(0), m)
        };
        PolynomialArithmetic(field).power(value, exponent)?
    } else if n == 1 || m == 1 {
        let (polynomial, mut linear, negate) = if n == 1 {
            (first, second, !m.is_multiple_of(2))
        } else {
            (second, first, false)
        };
        let mut arithmetic = PolynomialArithmetic(field);
        let numerator = arithmetic.negate(linear.remove(0))?;
        let result = arithmetic.homogeneous_value(polynomial, numerator, linear.remove(0))?;
        if negate {
            arithmetic.negate(result)?
        } else {
            result
        }
    } else if m == n {
        let mut arithmetic = PolynomialArithmetic(field);
        let flat =
            crate::resultant::bezout_matrix_with(&first, &second, m, Vec::new(), &mut arithmetic)?
                .ok_or(OrderedFieldResultantError::StorageUnavailable)?;
        let mut flat = flat.into_iter();
        let mut matrix = reserve(m)?;
        for _ in 0..m {
            let mut row = reserve(m)?;
            row.extend(flat.by_ref().take(m));
            matrix.push(row);
        }
        let result = pivot_free_determinant_with(&matrix, &mut arithmetic)?;
        if matches!(m % 4, 2 | 3) {
            arithmetic.negate(result)?
        } else {
            result
        }
    } else {
        let dimension = m
            .checked_add(n)
            .ok_or(OrderedFieldResultantError::StorageUnavailable)?;
        dimension
            .checked_mul(dimension)
            .ok_or(OrderedFieldResultantError::StorageUnavailable)?;
        let mut matrix = reserve(dimension)?;
        for row in 0..dimension {
            check()?;
            let mut entries = reserve(dimension)?;
            entries.resize_with(dimension, Vec::new);
            let (equation, shift) = if row < n {
                (&first, row)
            } else {
                (&second, row - n)
            };
            for (degree, coefficient) in equation.iter().rev().enumerate() {
                entries[shift + degree] = copy_polynomial(coefficient, field)?;
            }
            matrix.push(entries);
        }
        pivot_free_determinant_with(&matrix, &mut PolynomialArithmetic(field))?
    };
    trim(&mut result, field)?;
    if result.is_empty() {
        result.try_reserve_exact(1)?;
        result.push(
            field
                .constant(&Real::zero())
                .map_err(OrderedFieldResultantError::Context)?,
        );
    }
    check()?;
    Ok(result)
}

mod bounded;
/// Reports why elimination stopped before a complete polynomial was available.
///
pub use bounded::BoundedOrderedFieldResultantError;
/// Pairs the exact eliminant with the number of calls to the coefficient field.
///
pub use bounded::OrderedFieldResultant;
/// Caps coefficient calls and the nominal Sylvester matrix size independently.
///
pub use bounded::OrderedFieldResultantConfig;
/// Eliminates the second variable under explicit size and operation limits.
///
pub use bounded::resultant_bivariate_ordered_field;

mod pencil;
/// Identifies the leading nonvanishing term in ascending perturbation order.
///
pub use pencil::OrderedFieldResultantPerturbation;
/// Extracts contact candidates by perturbing the second equation when the resultant vanishes.
///
pub use pencil::resultant_bivariate_perturbation_ordered_field;
