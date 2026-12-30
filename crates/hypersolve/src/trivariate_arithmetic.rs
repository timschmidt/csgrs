//! Exact arithmetic on dense trivariate parameter polynomials.
//!
//! Each stored scalar multiplies one monomial in ascending powers.
//! Missing entries in a ragged plane are zero. The maximum stored
//! extents can exceed the mathematical degrees plus one. In particular,
//! the slice and box operations preserve explicit zero padding.
//!
//! Axis maps returning [`PolynomialProofError`] check shared work before
//! inspecting the axes and before publishing a constructed grid.
//! A declined map gives `Ok(None)`. A stopped operation keeps its work
//! receipt and a refused coefficient buffer reports storage failure.
//! These checks do not bound allocation inside individual scalars.

use hyperreal::{Real, RealSign, ZeroKnowledge};

use crate::DenseTensorPolynomial;
use crate::bivariate_arithmetic::*;
use crate::bivariate_components::parameter_component_bivariate_polynomial_system_complete;
use crate::classification::UncertaintyReason;
use crate::curve_resultant::{
    BivariatePolynomial, BivariatePolynomialAxisFactorStatus, BivariatePolynomialComponentStatus,
    CurveIntersectionResultantConfig, CurveResultantParameter, PolynomialProofError,
    TrivariatePolynomial, divide_bivariate_for_proof, divide_polynomial_for_proof,
    extract_bivariate_polynomial_system_axis_factors, factor_row, zero_grid,
};
use crate::exact_factor::*;
use crate::integer_interpolation::reserved_row;
use crate::real_interval::strict_real_sign;
use crate::root_isolation::{gcd_for_proof, trim_polynomial_slice};
use crate::work_budget::{check_work, exhaustion};
use std::collections::TryReserveError;

/// A balanced product of 24 multi-affine factors occupies 25^3 controls. Keep
/// this split limit for the specialized factor search. Consumers can continue
/// with their general projection when the specialization declines.
pub const MAX_TRIVARIATE_EXACT_FACTOR_SPLITS: usize = 24;
/// Coefficient extent of that bounded factor product along one axis.
pub const MAX_TRIVARIATE_EXACT_FACTOR_COEFFICIENTS: usize = MAX_TRIVARIATE_EXACT_FACTOR_SPLITS + 1;
/// Axis coefficient count up to which multi-affine factors are searched exhaustively.
pub const MAX_EXHAUSTIVE_MULTI_AFFINE_COEFFICIENTS: usize = 9;
/// Maximum bilinear factorizations retained from one bounded search.
pub const MAX_BOUNDED_BILINEAR_FACTORIZATIONS: usize = MAX_TRIVARIATE_EXACT_FACTOR_SPLITS;
/// Factor proposals tried on the first coefficient slice.
pub const MAX_FIRST_BILINEAR_FACTOR_PROPOSALS: usize = 64;
/// Higher-degree slices receive a bounded proposal pass. A proposal can only
/// be accepted by exact division, so exhaustion loses capability rather than
/// exactness.
pub const MAX_BOUNDED_BILINEAR_FACTOR_PROPOSALS: usize = 256;

/// Allocate a rectangular tensor with one exact zero per cell. An overflowing
/// extent product or refused plane, table or coefficient row drops the whole
/// tensor. Allocation inside individual scalars is separate.
pub fn zero_trivariate_coefficients(
    dimensions: [usize; 3],
) -> Result<Vec<Vec<Vec<Real>>>, TryReserveError> {
    let [planes, rows, columns] = dimensions;
    let mut coefficients = reserved_table(planes, &[rows, columns])?;
    for _ in 0..planes {
        coefficients.push(independent_zero_grid(rows, columns)?);
    }
    Ok(coefficients)
}

/// Extend each owned plane to the largest row and column counts before
/// normalization or division. Missing rows get independent zeros. The
/// caller discards the entire tensor if any reservation fails.
fn pad_trivariate_rows(
    coefficients: &mut [Vec<Vec<Real>>],
    second_count: usize,
    third_count: usize,
) -> Result<(), TryReserveError> {
    for rows in coefficients {
        rows.try_reserve(second_count.saturating_sub(rows.len()))?;
        while rows.len() < second_count {
            let mut row = reserved_row(third_count)?;
            row.resize_with(third_count, Real::zero);
            rows.push(row);
        }
        for row in rows {
            row.try_reserve(third_count.saturating_sub(row.len()))?;
            row.resize(third_count, Real::zero());
        }
    }

    Ok(())
}

impl TrivariatePolynomial {
    /// Forms `positive_ab * positive_ac - negative_ab * negative_ac`, where each `ab`
    /// factor is bivariate in the first two axes and each `ac` factor in the first and third.
    /// Retain the nominal product extents, even for a vanishing determinant.
    /// Refused grid storage and stopped work preclude publication.
    pub fn ab_ac_determinant(
        positive_ab: &BivariatePolynomial,
        positive_ac: &BivariatePolynomial,
        negative_ab: &BivariatePolynomial,
        negative_ac: &BivariatePolynomial,
    ) -> Result<Self, UncertaintyReason> {
        check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
        let a_count = [(positive_ab, positive_ac), (negative_ab, negative_ac)]
            .into_iter()
            .map(|(ab, ac)| {
                ab.coefficients
                    .len()
                    .saturating_add(ac.coefficients.len())
                    .saturating_sub(1)
            })
            .max()
            .unwrap_or(0);
        let b_count = positive_ab
            .coefficients
            .iter()
            .chain(&negative_ab.coefficients)
            .map(Vec::len)
            .max()
            .unwrap_or(0);
        let c_count = positive_ac
            .coefficients
            .iter()
            .chain(&negative_ac.coefficients)
            .map(Vec::len)
            .max()
            .unwrap_or(0);
        let mut coefficients = zero_trivariate_coefficients([a_count, b_count, c_count])
            .map_err(|_| UncertaintyReason::StorageUnavailable)?;
        for (ab, ac, sign) in [
            (positive_ab, positive_ac, 1_i8),
            (negative_ab, negative_ac, -1_i8),
        ] {
            let sign = Real::from(sign);
            for (ab_a, row) in ab.coefficients.iter().enumerate() {
                for (b, ab_coefficient) in row.iter().enumerate() {
                    for (ac_a, column) in ac.coefficients.iter().enumerate() {
                        for (c, ac_coefficient) in column.iter().enumerate() {
                            coefficients[ab_a + ac_a][b][c] +=
                                &sign * ab_coefficient * ac_coefficient;
                        }
                    }
                }
            }
        }
        check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
        Ok(Self { coefficients })
    }

    /// Returns the rectangular tensor extents `(first, second, third)`.
    pub fn dimensions(&self) -> (usize, usize, usize) {
        (
            self.coefficients.len(),
            self.coefficients.iter().map(Vec::len).max().unwrap_or(0),
            self.coefficients
                .iter()
                .flat_map(|rows| rows.iter())
                .map(Vec::len)
                .max()
                .unwrap_or(0),
        )
    }

    /// Lifts a nonempty univariate polynomial onto one axis (`0`, `1` or `2`).
    /// Invalid axes and empty input give `Unsupported`. Refused tensor
    /// buffers give `StorageUnavailable` and stopped work gives
    /// `BudgetExhausted`. Scalar payloads may allocate separately.
    pub fn from_axis_polynomial(
        coefficients: &[Real],
        axis: usize,
    ) -> Result<Self, UncertaintyReason> {
        check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
        if axis > 2 || coefficients.is_empty() {
            return Err(UncertaintyReason::Unsupported);
        }
        let dimensions: [usize; 3] =
            std::array::from_fn(|index| if index == axis { coefficients.len() } else { 1 });
        let mut tensor = zero_trivariate_coefficients(dimensions)
            .map_err(|_| UncertaintyReason::StorageUnavailable)?;
        for (power, coefficient) in coefficients.iter().enumerate() {
            let mut index = [0; 3];
            index[axis] = power;
            tensor[index[0]][index[1]][index[2]] = coefficient.clone();
        }
        Self::from_coefficients(tensor)
    }

    /// Lifts a univariate polynomial while preserving the conventional empty
    /// coefficient vector as the exact zero polynomial.
    /// Otherwise has the same domain and failures as [the nonempty lift](Self::from_axis_polynomial).
    pub fn from_axis_polynomial_or_zero(
        coefficients: &[Real],
        axis: usize,
    ) -> Result<Self, UncertaintyReason> {
        if coefficients.is_empty() {
            Self::from_axis_polynomial(&[Real::zero()], axis)
        } else {
            Self::from_axis_polynomial(coefficients, axis)
        }
    }

    /// Builds a rectangular tensor, padding ragged rows with zeros and trimming
    /// trailing structurally zero planes, rows and columns. Missing extents
    /// give `Unsupported`. Refused padding or unrepresentable storage gives
    /// `StorageUnavailable`. Stopped work precludes publication.
    pub fn from_coefficients(
        mut coefficients: Vec<Vec<Vec<Real>>>,
    ) -> Result<Self, UncertaintyReason> {
        check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
        let mut second_count = coefficients.iter().map(Vec::len).max().unwrap_or(0);
        let mut third_count = coefficients
            .iter()
            .flat_map(|rows| rows.iter())
            .map(Vec::len)
            .max()
            .unwrap_or(0);
        if coefficients.is_empty() || second_count == 0 || third_count == 0 {
            return Err(UncertaintyReason::Unsupported);
        }
        pad_trivariate_rows(&mut coefficients, second_count, third_count)
            .map_err(|_| UncertaintyReason::StorageUnavailable)?;
        while coefficients.len() > 1
            && coefficients.last().is_some_and(|rows| {
                rows.iter()
                    .flatten()
                    .all(|coefficient| coefficient.zero_status() == ZeroKnowledge::Zero)
            })
        {
            coefficients.pop();
        }
        while second_count > 1
            && coefficients.iter().all(|rows| {
                rows[second_count - 1]
                    .iter()
                    .all(|coefficient| coefficient.zero_status() == ZeroKnowledge::Zero)
            })
        {
            second_count -= 1;
        }
        while third_count > 1
            && coefficients.iter().all(|rows| {
                rows.iter()
                    .all(|row| row[third_count - 1].zero_status() == ZeroKnowledge::Zero)
            })
        {
            third_count -= 1;
        }
        for rows in &mut coefficients {
            rows.truncate(second_count);
            for row in rows {
                row.truncate(third_count);
            }
        }
        coefficients
            .len()
            .checked_mul(second_count)
            .and_then(|count| count.checked_mul(third_count))
            .ok_or(UncertaintyReason::StorageUnavailable)?;
        check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
        Ok(Self { coefficients })
    }

    /// Returns one stored coefficient, if present.
    pub fn coefficient(&self, first: usize, second: usize, third: usize) -> Option<&Real> {
        self.coefficients
            .get(first)
            .and_then(|rows| rows.get(second))
            .and_then(|row| row.get(third))
    }

    /// Add in common extents with the failure semantics of [Self::combine].
    pub fn add(&self, other: &Self) -> Result<Self, UncertaintyReason> {
        self.combine(other, false)
    }

    /// Subtract in common extents with the failure semantics of [Self::combine].
    pub fn subtract(&self, other: &Self) -> Result<Self, UncertaintyReason> {
        self.combine(other, true)
    }

    /// Returns the exact sum, or difference when `subtract` is set.
    /// Missing output extents, refused storage and stopped work are
    /// distinguished as in [coefficient normalization](Self::from_coefficients).
    pub fn combine(&self, other: &Self, subtract: bool) -> Result<Self, UncertaintyReason> {
        check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
        let first = self.dimensions();
        let second = other.dimensions();
        let dimensions = (
            first.0.max(second.0),
            first.1.max(second.1),
            first.2.max(second.2),
        );
        let mut coefficients =
            zero_trivariate_coefficients([dimensions.0, dimensions.1, dimensions.2])
                .map_err(|_| UncertaintyReason::StorageUnavailable)?;
        for (first_index, rows) in coefficients.iter_mut().enumerate() {
            for (second_index, row) in rows.iter_mut().enumerate() {
                for (third_index, coefficient) in row.iter_mut().enumerate() {
                    if let Some(value) = self.coefficient(first_index, second_index, third_index) {
                        *coefficient += value;
                    }
                    if let Some(value) = other.coefficient(first_index, second_index, third_index) {
                        if subtract {
                            *coefficient -= value;
                        } else {
                            *coefficient += value;
                        }
                    }
                }
            }
        }
        Self::from_coefficients(coefficients)
    }

    /// Multiplies every coefficient by `scale`.
    /// Normalizes the result with [Self::from_coefficients] and propagates
    /// missing extents, refused storage and stopped work.
    pub fn scale(&self, scale: &Real) -> Result<Self, UncertaintyReason> {
        check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
        let dimensions = self.dimensions();
        let mut coefficients =
            zero_trivariate_coefficients([dimensions.0, dimensions.1, dimensions.2])
                .map_err(|_| UncertaintyReason::StorageUnavailable)?;
        for (target_rows, source_rows) in coefficients.iter_mut().zip(&self.coefficients) {
            for (target_row, source_row) in target_rows.iter_mut().zip(source_rows) {
                for (target, source) in target_row.iter_mut().zip(source_row) {
                    *target = source * scale;
                }
            }
        }
        Self::from_coefficients(coefficients)
    }

    /// Forms an exact weighted sum with one rectangular tensor allocation.
    ///
    /// Predicate replay frequently needs a short affine combination of the
    /// retained contact polynomials.  Building each scaled term and then
    /// combining them materializes several dense temporary tensors; direct
    /// accumulation keeps the same coefficient arithmetic while
    /// allocating only the result.
    /// Empty terms or missing common extents give `Unsupported`. Refused
    /// storage and stopped work give the same failures as [Self::combine].
    pub fn linear_combination(terms: &[(&Self, &Real)]) -> Result<Self, UncertaintyReason> {
        check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
        let dimensions = terms.iter().fold((0, 0, 0), |dimensions, (term, _)| {
            let term = term.dimensions();
            (
                dimensions.0.max(term.0),
                dimensions.1.max(term.1),
                dimensions.2.max(term.2),
            )
        });
        if dimensions.0 == 0 || dimensions.1 == 0 || dimensions.2 == 0 {
            return Err(UncertaintyReason::Unsupported);
        }
        let mut coefficients =
            zero_trivariate_coefficients([dimensions.0, dimensions.1, dimensions.2])
                .map_err(|_| UncertaintyReason::StorageUnavailable)?;
        for (term, scale) in terms {
            if scale.zero_status() == ZeroKnowledge::Zero {
                continue;
            }
            for (first, rows) in term.coefficients.iter().enumerate() {
                for (second, row) in rows.iter().enumerate() {
                    for (third, coefficient) in row.iter().enumerate() {
                        coefficients[first][second][third] += coefficient * *scale;
                    }
                }
            }
        }
        Self::from_coefficients(coefficients)
    }

    /// Convolve two tensors with the checks and normalization of [Self::sum_products].
    pub fn multiply(&self, other: &Self) -> Result<Self, UncertaintyReason> {
        Self::sum_products(&[(self, other, false)])
    }

    /// Forms a signed sum of polynomial products in one result tensor.
    /// Exact convolution order within each product is unchanged; only the
    /// dense product and subsequent add/subtract temporaries are elided.
    /// An empty batch or any factor without a stored scalar gives
    /// `Unsupported`, even if another product fills all axes. Represent
    /// a zero factor with at least one zero coefficient. Overflow and
    /// refused grids give `StorageUnavailable`. Check work between left
    /// planes and before publication. This does not bound scalar memory.
    pub fn sum_products(terms: &[(&Self, &Self, bool)]) -> Result<Self, UncertaintyReason> {
        check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
        let mut dimensions = [0; 3];
        for (left, right, _) in terms {
            let (x, y, z) = left.dimensions();
            let (u, v, w) = right.dimensions();
            if z == 0 || w == 0 {
                // A nonempty innermost row also witnesses both outer axes.
                return Err(UncertaintyReason::Unsupported);
            }
            for ((extent, a), b) in dimensions.iter_mut().zip([x, y, z]).zip([u, v, w]) {
                let count = a
                    .checked_add(b)
                    .ok_or(UncertaintyReason::StorageUnavailable)?
                    - 1;
                *extent = (*extent).max(count);
            }
        }
        if dimensions.contains(&0) {
            return Err(UncertaintyReason::Unsupported);
        }
        let mut coefficients = zero_trivariate_coefficients(dimensions)
            .map_err(|_| UncertaintyReason::StorageUnavailable)?;
        for (first, second, subtract) in terms {
            for (first_a, first_rows) in first.coefficients.iter().enumerate() {
                check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
                for (second_a, first_row) in first_rows.iter().enumerate() {
                    for (third_a, first_coefficient) in first_row.iter().enumerate() {
                        for (first_b, second_rows) in second.coefficients.iter().enumerate() {
                            for (second_b, second_row) in second_rows.iter().enumerate() {
                                for (third_b, second_coefficient) in second_row.iter().enumerate() {
                                    let target = &mut coefficients[first_a + first_b]
                                        [second_a + second_b][third_a + third_b];
                                    if *subtract {
                                        *target -= first_coefficient * second_coefficient;
                                    } else {
                                        *target += first_coefficient * second_coefficient;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        Self::from_coefficients(coefficients)
    }

    /// Pad ragged coefficient rows with exact zeros in ascending power
    /// order, with the third parameter varying fastest. Preserve explicit
    /// trailing zeros. A missing axis gives [`UncertaintyReason::Unsupported`].
    /// An unrepresentable grid or refused coefficient or shape row gives
    /// [`UncertaintyReason::StorageUnavailable`]. Scalar payloads can
    /// allocate separately. Stopped work gives
    /// [`UncertaintyReason::BudgetExhausted`] before any result escapes.
    pub fn to_dense_polynomial(&self) -> Result<DenseTensorPolynomial, UncertaintyReason> {
        use UncertaintyReason::{BudgetExhausted, StorageUnavailable, Unsupported};
        check_work().map_err(|_| BudgetExhausted)?;
        let dimensions = self.dimensions();
        let counts = [dimensions.0, dimensions.1, dimensions.2];
        if counts.contains(&0) {
            return Err(Unsupported);
        }
        let coefficient_count = counts
            .into_iter()
            .try_fold(1_usize, usize::checked_mul)
            .ok_or(StorageUnavailable)?;
        let mut coefficients = reserved_row(coefficient_count).map_err(|_| StorageUnavailable)?;
        for first in 0..counts[0] {
            check_work().map_err(|_| BudgetExhausted)?;
            for second in 0..counts[1] {
                for third in 0..counts[2] {
                    coefficients.push(
                        self.coefficient(first, second, third)
                            .cloned()
                            .unwrap_or_else(Real::zero),
                    );
                }
            }
        }
        let mut shape = reserved_row(counts.len()).map_err(|_| StorageUnavailable)?;
        shape.extend_from_slice(&counts);
        check_work().map_err(|_| BudgetExhausted)?;
        Ok(DenseTensorPolynomial::try_new(shape, coefficients)
            .expect("the three positive extents cover every padded row"))
    }
}

/// Eliminate high powers of `axis` modulo a nonconstant equation
/// in ascending powers. At each root the remainder agrees with the
/// input for every choice of the other coordinates. The caller retains
/// the root selection. A nonzero remainder can vanish at one such root.
///
/// This step requires an occupied extent above the equation degree.
/// An invalid axis, empty tensor, constant or missing equation, or
/// no high powers to eliminate gives [`UncertaintyReason::Unsupported`].
/// A zero leading coefficient gives [`UncertaintyReason::Boundary`],
/// an unresolved divisor gives [`UncertaintyReason::RealSign`].
/// Check the relation row and all ragged padding before descending
/// through the powers. Refused storage or stopped work publishes no
/// partial tensor. Scalar payloads can allocate separately.
pub fn trivariate_reduce_axis_mod_defining(
    mut polynomial: TrivariatePolynomial,
    axis: usize,
    defining: &[Real],
) -> Result<TrivariatePolynomial, UncertaintyReason> {
    use UncertaintyReason::{BudgetExhausted, StorageUnavailable, Unsupported};
    check_work().map_err(|_| BudgetExhausted)?;
    let (leading, lower) = defining.split_last().ok_or(Unsupported)?;
    let degree = lower.len();
    if axis >= 3 || degree == 0 {
        return Err(Unsupported);
    }
    let (first_count, second_count, third_count) = polynomial.dimensions();
    let counts = [first_count, second_count, third_count];
    if counts.contains(&0) || counts[axis] <= degree {
        return Err(Unsupported);
    }

    let mut relation = reserved_row(degree).map_err(|_| StorageUnavailable)?;
    for coefficient in lower {
        relation.push(
            ((-coefficient.clone()) / leading.clone())
                .map_err(UncertaintyReason::from_real_division)?,
        );
    }
    pad_trivariate_rows(&mut polynomial.coefficients, second_count, third_count)
        .map_err(|_| StorageUnavailable)?;

    match axis {
        0 => {
            for power in (degree..first_count).rev() {
                let source = std::mem::take(&mut polynomial.coefficients[power]);
                for (second, row) in source.into_iter().enumerate() {
                    for (third, coefficient) in row.into_iter().enumerate() {
                        for (offset, factor) in relation.iter().enumerate() {
                            polynomial.coefficients[power - degree + offset][second][third] +=
                                &coefficient * factor;
                        }
                    }
                }
            }
            polynomial.coefficients.truncate(degree);
        }
        1 => {
            for rows in &mut polynomial.coefficients {
                for power in (degree..second_count).rev() {
                    let source = std::mem::take(&mut rows[power]);
                    for (third, coefficient) in source.into_iter().enumerate() {
                        for (offset, factor) in relation.iter().enumerate() {
                            rows[power - degree + offset][third] += &coefficient * factor;
                        }
                    }
                }
                rows.truncate(degree);
            }
        }
        2 => {
            for rows in &mut polynomial.coefficients {
                for row in rows {
                    for power in (degree..third_count).rev() {
                        let coefficient = std::mem::replace(&mut row[power], Real::zero());
                        for (offset, factor) in relation.iter().enumerate() {
                            row[power - degree + offset] += &coefficient * factor;
                        }
                    }
                    row.truncate(degree);
                }
            }
        }
        _ => unreachable!(),
    }
    check_work().map_err(|_| BudgetExhausted)?;
    Ok(polynomial)
}

/// Extract one ascending fiber at two fixed powers. The caller
/// supplies the axis length and a valid axis permutation. Pad ragged
/// holes with zero and discard only certified high zeros. An empty
/// result is a zero fiber. A refused row stops the entire tensor proof.
fn trivariate_axis_fiber(
    polynomial: &TrivariatePolynomial,
    axis: usize,
    count: usize,
    remaining: [usize; 2],
    fixed: [usize; 2],
) -> Result<Vec<Real>, PolynomialProofError> {
    check_work()?;
    let mut fiber = reserved_row(count)?;
    let mut exponents = [0, 0, 0];
    exponents[remaining[0]] = fixed[0];
    exponents[remaining[1]] = fixed[1];
    for power in 0..count {
        exponents[axis] = power;
        fiber.push(
            polynomial
                .coefficients
                .get(exponents[0])
                .and_then(|rows| rows.get(exponents[1]))
                .and_then(|row| row.get(exponents[2]))
                .cloned()
                .unwrap_or_else(Real::zero),
        );
    }
    while fiber
        .last()
        .is_some_and(|coefficient| strict_real_sign(coefficient) == Some(RealSign::Zero))
    {
        fiber.pop();
    }
    check_work()?;
    Ok(fiber)
}

/// Find a nonconstant univariate divisor shared by all nonzero fibers
/// along `axis`. A single fiber retains its scale. Require a certified
/// nonzero positive-power coefficient. An invalid axis, constant
/// content, a zero tensor or an inconclusive search gives `Ok(None)`.
/// Refused fiber or GCD storage and denied work stop the search.
pub fn trivariate_axis_content(
    polynomial: &TrivariatePolynomial,
    axis: usize,
) -> Result<Option<Vec<Real>>, PolynomialProofError> {
    check_work()?;
    let dimensions = polynomial.dimensions();
    let counts = [dimensions.0, dimensions.1, dimensions.2];
    let Some(remaining) = other_tensor_axes(axis) else {
        return Ok(None);
    };
    let mut content: Option<Vec<Real>> = None;
    for first in 0..counts[remaining[0]] {
        for second in 0..counts[remaining[1]] {
            let fiber =
                trivariate_axis_fiber(polynomial, axis, counts[axis], remaining, [first, second])?;
            if fiber.is_empty() {
                continue;
            }
            content = match content {
                None => Some(fiber),
                Some(previous) => factor_row(gcd_for_proof(
                    previous,
                    fiber,
                    hyperlimit::PredicatePolicy::STRICT,
                ))?,
            };
            if content.as_ref().is_none_or(|content| content.len() <= 1) {
                return Ok(None);
            }
        }
    }
    let result = content.filter(|content| {
        content.iter().skip(1).rev().any(|coefficient| {
            matches!(
                strict_real_sign(coefficient),
                Some(RealSign::Positive | RealSign::Negative)
            )
        })
    });
    check_work()?;
    Ok(result)
}

/// Divide all fibers along `axis` by one certified nonconstant polynomial.
/// Trailing zero coefficients on the divisor do not affect its degree.
/// A stored zero tensor has a zero quotient for every admitted divisor.
/// Invalid axes, empty extents or a failed degree or divisibility proof
/// give `Ok(None)`. Denied work or a refused grid, fiber or quotient
/// row discards every completed fiber.
pub fn trivariate_divide_axis_content(
    polynomial: &TrivariatePolynomial,
    axis: usize,
    content: &[Real],
) -> Result<Option<TrivariatePolynomial>, PolynomialProofError> {
    check_work()?;
    let dimensions = polynomial.dimensions();
    let mut counts = [dimensions.0, dimensions.1, dimensions.2];
    let Some(remaining) = other_tensor_axes(axis) else {
        return Ok(None);
    };
    if counts.contains(&0) {
        return Ok(None);
    }
    let trimmed = trim_polynomial_slice(content, hyperlimit::PredicatePolicy::STRICT);
    check_work()?;
    let Some(content) = trimmed.filter(|row| row.len() > 1) else {
        return Ok(None);
    };
    // A zero fiber still contributes a scalar zero when the divisor is longer.
    let count = counts[axis];
    counts[axis] = count.saturating_sub(content.len() - 1).max(1);
    let mut coefficients = zero_trivariate_coefficients(counts)?;
    for first in 0..counts[remaining[0]] {
        for second in 0..counts[remaining[1]] {
            let fiber = trivariate_axis_fiber(polynomial, axis, count, remaining, [first, second])?;
            if fiber.is_empty() {
                continue;
            }
            let Some(quotient) = factor_row(divide_polynomial_for_proof(fiber, content))? else {
                return Ok(None);
            };
            if quotient.len() > counts[axis] {
                return Ok(None);
            }
            let mut exponents = [0, 0, 0];
            exponents[remaining[0]] = first;
            exponents[remaining[1]] = second;
            for (power, coefficient) in quotient.into_iter().enumerate() {
                exponents[axis] = power;
                coefficients[exponents[0]][exponents[1]][exponents[2]] = coefficient;
            }
        }
    }
    check_work()?;
    Ok(Some(TrivariatePolynomial { coefficients }))
}

/// Return the two remaining indices in storage order for a valid tensor axis.
fn other_tensor_axes(axis: usize) -> Option<[usize; 2]> {
    match axis {
        0 => Some([1, 2]),
        1 => Some([0, 2]),
        2 => Some([0, 1]),
        _ => None,
    }
}

/// Substitute `sum = left + right` in a trivariate polynomial.
/// The result has ascending powers of `left` in rows and `right` in
/// columns. Preserve stored degrees, including explicit high zeros.
/// An empty extent or axes other than a permutation of 0, 1, 2 gives
/// `Ok(None)`. Refused Pascal rows or grid storage and stopped work
/// return a proof error. Scalar payloads can allocate separately.
pub fn trivariate_substitute_sum_axis(
    polynomial: &TrivariatePolynomial,
    left_axis: usize,
    right_axis: usize,
    sum_axis: usize,
) -> Result<Option<BivariatePolynomial>, PolynomialProofError> {
    check_work()?;
    let mut axes = [left_axis, right_axis, sum_axis];
    axes.sort_unstable();
    if axes != [0, 1, 2] {
        return Ok(None);
    }
    let dimensions = polynomial.dimensions();
    let counts = [dimensions.0, dimensions.1, dimensions.2];
    let left_count = counts[left_axis];
    let right_count = counts[right_axis];
    let sum_count = counts[sum_axis];
    if left_count == 0 || right_count == 0 || sum_count == 0 {
        return Ok(None);
    }
    // Each extent is bounded by a live vector of nonzero-sized elements.
    let first_count = left_count + sum_count - 1;
    let second_count = right_count + sum_count - 1;
    let mut binomials: Vec<Vec<Real>> = reserved_row(sum_count)?;
    for power in 0..sum_count {
        let mut row = reserved_row(power + 1)?;
        row.resize(power + 1, Real::one());
        for index in 1..power {
            let previous = &binomials[power - 1];
            row[index] = &previous[index - 1] + &previous[index];
        }
        binomials.push(row);
    }
    let mut reduced = independent_zero_grid(first_count, second_count)?;
    for (first, rows) in polynomial.coefficients.iter().enumerate() {
        for (second, row) in rows.iter().enumerate() {
            for (third, coefficient) in row.iter().enumerate() {
                let exponents = [first, second, third];
                let sum_power = exponents[sum_axis];
                for (right_power, binomial) in binomials[sum_power].iter().enumerate() {
                    reduced[exponents[left_axis] + sum_power - right_power]
                        [exponents[right_axis] + right_power] += coefficient * binomial;
                }
            }
        }
    }
    check_work()?;
    Ok(Some(BivariatePolynomial::new(reduced)))
}

/// Substitute `product = left * right` in a trivariate polynomial.
/// The result has ascending powers of `left` in rows and `right` in
/// columns. Preserve stored degrees, including explicit high zeros.
/// An empty extent or axes other than a permutation of 0, 1, 2 gives
/// `Ok(None)`. Refused grid storage and stopped work
/// return a proof error. Scalar payloads can allocate separately.
pub fn trivariate_substitute_product_axis(
    polynomial: &TrivariatePolynomial,
    left_axis: usize,
    right_axis: usize,
    product_axis: usize,
) -> Result<Option<BivariatePolynomial>, PolynomialProofError> {
    check_work()?;
    let mut axes = [left_axis, right_axis, product_axis];
    axes.sort_unstable();
    if axes != [0, 1, 2] {
        return Ok(None);
    }
    let dimensions = polynomial.dimensions();
    let counts = [dimensions.0, dimensions.1, dimensions.2];
    let left_count = counts[left_axis];
    let right_count = counts[right_axis];
    let product_count = counts[product_axis];
    if left_count == 0 || right_count == 0 || product_count == 0 {
        return Ok(None);
    }
    // Each extent is bounded by a live vector of nonzero-sized elements.
    let first_count = left_count + product_count - 1;
    let second_count = right_count + product_count - 1;
    let mut reduced = independent_zero_grid(first_count, second_count)?;
    for (first, rows) in polynomial.coefficients.iter().enumerate() {
        for (second, row) in rows.iter().enumerate() {
            for (third, coefficient) in row.iter().enumerate() {
                let exponents = [first, second, third];
                let product_power = exponents[product_axis];
                reduced[exponents[left_axis] + product_power]
                    [exponents[right_axis] + product_power] += coefficient;
            }
        }
    }
    check_work()?;
    Ok(Some(BivariatePolynomial::new(reduced)))
}

/// Substitutes `substituted = scale * retained + offset`, returning a bivariate polynomial in the retained and remaining axes.
/// Invalid or repeated axes and empty coefficient extents give `Ok(None)`.
/// A refused power table or output grid and stopped work are distinct
/// [`PolynomialProofError`] outcomes, as for sum and product substitution.
/// The resulting rows include the full stored degree of the affine expansion.
pub fn trivariate_substitute_affine_axis(
    polynomial: &TrivariatePolynomial,
    retained_axis: usize,
    substituted_axis: usize,
    scale: &Real,
    offset: &Real,
) -> Result<Option<BivariatePolynomial>, PolynomialProofError> {
    check_work()?;
    if retained_axis >= 3 || substituted_axis >= 3 || retained_axis == substituted_axis {
        return Ok(None);
    }
    let remaining_axis = 3 - retained_axis - substituted_axis;
    let dimensions = polynomial.dimensions();
    let counts = [dimensions.0, dimensions.1, dimensions.2];
    let retained_count = counts[retained_axis];
    let substituted_count = counts[substituted_axis];
    let remaining_count = counts[remaining_axis];
    if retained_count == 0 || substituted_count == 0 || remaining_count == 0 {
        return Ok(None);
    }
    // Both counts are positive lengths of live vectors of nonzero-sized elements.
    let combined_count = retained_count + substituted_count - 1;
    let affine_powers = polynomial_powers(&[offset.clone(), scale.clone()], substituted_count - 1)?;
    let mut reduced = independent_zero_grid(combined_count, remaining_count)?;
    for (first, rows) in polynomial.coefficients.iter().enumerate() {
        check_work()?;
        for (second, row) in rows.iter().enumerate() {
            for (third, coefficient) in row.iter().enumerate() {
                let exponents = [first, second, third];
                for (power, factor) in affine_powers[exponents[substituted_axis]]
                    .iter()
                    .enumerate()
                {
                    reduced[exponents[retained_axis] + power][exponents[remaining_axis]] +=
                        coefficient * factor;
                }
            }
        }
    }
    check_work()?;
    Ok(Some(BivariatePolynomial::new(reduced)))
}

/// Ascending coefficient grids for one tensor axis paired with the
/// original axis indices of their rows and columns, in that order.
pub type TrivariateAxisSlices = (Vec<BivariatePolynomial>, [usize; 2]);

/// Split ascending powers of `axis` into rectangular bivariate grids.
/// Preserve stored extents, fill ragged gaps with zero and return the other
/// axes in ascending order. An invalid axis or empty extent gives `Ok(None)`.
/// A refused table or row and stopped work return distinct errors
/// without partial slices.
pub fn trivariate_axis_bivariate_coefficients(
    polynomial: &TrivariatePolynomial,
    axis: usize,
) -> Result<Option<TrivariateAxisSlices>, PolynomialProofError> {
    trivariate_axis_slices_in_range(polynomial, axis, 1..=usize::MAX)
}

/// Check the requested axis extent before allocating or filling any bivariate
/// coefficient grids. The range applies to the stored power count on that axis.
fn trivariate_axis_slices_in_range(
    polynomial: &TrivariatePolynomial,
    axis: usize,
    admitted_counts: std::ops::RangeInclusive<usize>,
) -> Result<Option<TrivariateAxisSlices>, PolynomialProofError> {
    check_work()?;
    let Some(remaining) = other_tensor_axes(axis) else {
        return Ok(None);
    };
    let dimensions = polynomial.dimensions();
    let counts = [dimensions.0, dimensions.1, dimensions.2];
    if !admitted_counts.contains(&counts[axis]) {
        return Ok(None);
    }
    let first_count = counts[remaining[0]];
    let second_count = counts[remaining[1]];
    if first_count == 0 || second_count == 0 {
        return Ok(None);
    }
    let mut coefficients = reserved_row(counts[axis])?;
    for _ in 0..counts[axis] {
        coefficients.push(BivariatePolynomial::new(independent_zero_grid(
            first_count,
            second_count,
        )?));
    }
    for (first, rows) in polynomial.coefficients.iter().enumerate() {
        check_work()?;
        for (second, row) in rows.iter().enumerate() {
            for (third, coefficient) in row.iter().enumerate() {
                let exponents = [first, second, third];
                coefficients[exponents[axis]].coefficients[exponents[remaining[0]]]
                    [exponents[remaining[1]]] += coefficient;
            }
        }
    }
    check_work()?;
    Ok(Some((coefficients, remaining)))
}

/// Evaluate ascending slices by Horner's rule, returning the other axes
/// in ascending order. An invalid axis or empty extent gives `Ok(None)`.
/// A refused slice, a failed sum allocation or stopped work blocks evaluation.
pub fn trivariate_specialize_axis_bivariate(
    polynomial: &TrivariatePolynomial,
    axis: usize,
    parameter: &Real,
) -> Result<Option<(BivariatePolynomial, [usize; 2])>, PolynomialProofError> {
    let Some((coefficients, remaining)) = trivariate_axis_bivariate_coefficients(polynomial, axis)?
    else {
        return Ok(None);
    };
    let mut value = BivariatePolynomial::new(zero_grid(1, 1)?);
    for coefficient in coefficients.into_iter().rev() {
        check_work()?;
        value = bivariate_scale(value, parameter).sum(&coefficient)?;
    }
    check_work()?;
    Ok(Some((value, remaining)))
}

/// Split exactly two stored powers into a constant and a possibly zero
/// slope with the remaining axes in ascending order. Invalid axes, empty
/// extents and other stored power counts give `Ok(None)` before allocation.
/// Refused storage or stopped work blocks both outputs.
pub fn trivariate_linear_axis_coefficients(
    polynomial: &TrivariatePolynomial,
    axis: usize,
) -> Result<Option<(BivariatePolynomial, BivariatePolynomial, [usize; 2])>, PolynomialProofError> {
    let Some((coefficients, remaining)) = trivariate_axis_slices_in_range(polynomial, axis, 2..=2)?
    else {
        return Ok(None);
    };
    let [constant, linear]: [BivariatePolynomial; 2] =
        coefficients.try_into().expect("exactly two stored powers");
    check_work()?;
    Ok(Some((constant, linear, remaining)))
}

/// Embeds a bivariate polynomial on two distinct axes in 0..3. Empty
/// input represents zero. Invalid axes give `Unsupported`. As with
/// [axis lifts](TrivariatePolynomial::from_axis_polynomial), a refused
/// tensor or stopped work returns its own reason.
#[cold]
#[inline(never)]
pub fn trivariate_from_bivariate_axes(
    polynomial: &BivariatePolynomial,
    axes: [usize; 2],
) -> Result<TrivariatePolynomial, UncertaintyReason> {
    check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
    if axes[0] >= 3 || axes[1] >= 3 || axes[0] == axes[1] {
        return Err(UncertaintyReason::Unsupported);
    }
    let first_count = polynomial.coefficients.len().max(1);
    let second_count = polynomial
        .coefficients
        .iter()
        .map(Vec::len)
        .max()
        .unwrap_or(1)
        .max(1);
    let mut dimensions = [1; 3];
    dimensions[axes[0]] = first_count;
    dimensions[axes[1]] = second_count;
    let mut coefficients = zero_trivariate_coefficients(dimensions)
        .map_err(|_| UncertaintyReason::StorageUnavailable)?;
    for (first, row) in polynomial.coefficients.iter().enumerate() {
        for (second, value) in row.iter().enumerate() {
            let mut exponents = [0; 3];
            exponents[axes[0]] = first;
            exponents[axes[1]] = second;
            coefficients[exponents[0]][exponents[1]][exponents[2]] = value.clone();
        }
    }
    TrivariatePolynomial::from_coefficients(coefficients)
}

/// Assemble ascending `axis` powers in the supplied axis permutation. Empty
/// slices contribute zero if at least one slice has a stored scalar. An invalid
/// permutation or no stored scalar gives `Ok(None)`. A refused tensor or
/// stopped work returns an error before any partial result can escape.
#[cold]
#[inline(never)]
pub fn trivariate_from_axis_bivariate_coefficients(
    coefficients: &[BivariatePolynomial],
    axis: usize,
    remaining: [usize; 2],
) -> Result<Option<TrivariatePolynomial>, PolynomialProofError> {
    check_work()?;
    let mut axes = [axis, remaining[0], remaining[1]];
    axes.sort_unstable();
    if coefficients.is_empty() || axes != [0, 1, 2] {
        return Ok(None);
    }
    let first_count = coefficients
        .iter()
        .map(|coefficient| coefficient.coefficients.len())
        .max()
        .unwrap_or_default();
    let second_count = coefficients
        .iter()
        .flat_map(|coefficient| &coefficient.coefficients)
        .map(Vec::len)
        .max()
        .unwrap_or_default();
    if second_count == 0 {
        return Ok(None);
    }
    let mut counts = [0; 3];
    counts[axis] = coefficients.len();
    counts[remaining[0]] = first_count;
    counts[remaining[1]] = second_count;
    let mut result = zero_trivariate_coefficients(counts)?;
    for (power, coefficient) in coefficients.iter().enumerate() {
        check_work()?;
        for (first, row) in coefficient.coefficients.iter().enumerate() {
            for (second, value) in row.iter().enumerate() {
                let mut exponents = [0; 3];
                exponents[axis] = power;
                exponents[remaining[0]] = first;
                exponents[remaining[1]] = second;
                result[exponents[0]][exponents[1]][exponents[2]] = value.clone();
            }
        }
    }
    check_work()?;
    Ok(Some(TrivariatePolynomial {
        coefficients: result,
    }))
}

/// Prove divisibility by `factor[0] + factor[1] * axis` by descending
/// coefficient division and a final zero remainder. Reassemble the exact
/// quotient in the original axis order. Invalid axes, fewer than two stored
/// powers, zero slope, inexact division and unresolved signs give `Ok(None)`.
/// This decline does not prove irreducibility. A refused coefficient buffer
/// or exhausted work scope stops the proof without a partial quotient.
#[cold]
#[inline(never)]
pub fn trivariate_divide_linear_axis_factor(
    polynomial: &TrivariatePolynomial,
    axis: usize,
    factor: &[BivariatePolynomial; 2],
) -> Result<Option<TrivariatePolynomial>, PolynomialProofError> {
    if let Some(exceeded) = exhaustion() {
        return Err(PolynomialProofError::BudgetExceeded(exceeded));
    }
    let Some((coefficients, remaining)) = trivariate_axis_bivariate_coefficients(polynomial, axis)?
    else {
        return Ok(None);
    };
    let degree = coefficients.len() - 1;
    let usable =
        degree != 0 && matches!(bivariate_exact_nonzero_metadata(&factor[1]), Some(Some(_)));
    if let Some(exceeded) = exhaustion() {
        return Err(PolynomialProofError::BudgetExceeded(exceeded));
    }
    if !usable {
        return Ok(None);
    }
    let mut quotient = reserved_row(degree)?;
    let zero = BivariatePolynomial::new(zero_grid(1, 1)?);
    for _ in 1..degree {
        quotient.push(BivariatePolynomial::new(zero.copy_coefficients()?));
    }
    quotient.push(zero);
    let subtract_product = |slice: &BivariatePolynomial, term: &BivariatePolynomial| {
        let product = try_bivariate_multiply(&factor[0], term)
            .ok_or(PolynomialProofError::StorageUnavailable)?;
        slice
            .difference(&product)
            .map_err(PolynomialProofError::from)
    };
    for power in (1..=degree).rev() {
        let difference;
        let numerator = if power == degree {
            &coefficients[power]
        } else {
            difference = subtract_product(&coefficients[power], &quotient[power])?;
            &difference
        };
        let term = divide_bivariate_for_proof(numerator, &factor[1])?;
        if let Some(exceeded) = exhaustion() {
            return Err(PolynomialProofError::BudgetExceeded(exceeded));
        }
        let Some(term) = term else {
            return Ok(None);
        };
        quotient[power - 1] = term;
    }
    let remainder = subtract_product(&coefficients[0], &quotient[0])?;
    let exact = matches!(bivariate_exact_nonzero_metadata(&remainder), Some(None));
    if let Some(exceeded) = exhaustion() {
        return Err(PolynomialProofError::BudgetExceeded(exceeded));
    }
    if !exact {
        return Ok(None);
    }
    trivariate_from_axis_bivariate_coefficients(&quotient, axis, remaining)
}

/// Substitute `lower + (upper - lower) * t` independently on each axis. Zero
/// padding supplies missing ragged coefficients. Equal endpoints specialize
/// that coordinate, and descending endpoints reverse its traversal.
///
/// Preserve the maximum extents, even for a collapsed axis. Check the
/// rectangular size, each table and row, and one reusable column before
/// publishing a result. A stopped scope keeps its work receipt even
/// for a constant map. Scalar allocations are outside this guarantee.
pub fn trivariate_restrict_to_box_bounds(
    polynomial: &TrivariatePolynomial,
    bounds: [(&Real, &Real); 3],
) -> Result<TrivariatePolynomial, PolynomialProofError> {
    check_work()?;
    let (planes, rows, columns) = polynomial.dimensions();
    let mut restricted = reserved_table(planes, &[rows, columns])?;
    for source in &polynomial.coefficients {
        check_work()?;
        let mut plane = reserved_row(rows)?;
        for coefficients in source {
            let mut row = reserved_row(columns)?;
            row.extend_from_slice(coefficients);
            row.resize(columns, Real::zero());
            plane.push(row);
        }
        let zero = Real::zero();
        for _ in source.len()..rows {
            let mut row = reserved_row(columns)?;
            row.resize(columns, zero.clone());
            plane.push(row);
        }
        restricted.push(plane);
    }
    if columns != 0 {
        let mut column = reserved_row(rows.max(planes))?;
        for row in restricted.iter_mut().flatten() {
            restrict_power_row(row, bounds[2].0, bounds[2].1);
        }
        for plane in &mut restricted {
            check_work()?;
            for c in 0..columns {
                column.extend(plane.iter().map(|row| row[c].clone()));
                restrict_power_row(&mut column, bounds[1].0, bounds[1].1);
                for (row, coefficient) in plane.iter_mut().zip(column.drain(..)) {
                    row[c] = coefficient;
                }
            }
        }
        for b in 0..rows {
            check_work()?;
            for c in 0..columns {
                column.extend(restricted.iter().map(|plane| plane[b][c].clone()));
                restrict_power_row(&mut column, bounds[0].0, bounds[0].1);
                for (plane, coefficient) in restricted.iter_mut().zip(column.drain(..)) {
                    plane[b][c] = coefficient;
                }
            }
        }
    }
    check_work()?;
    Ok(TrivariatePolynomial {
        coefficients: restricted,
    })
}

/// Reduce shared axis factors, then accept common-component quotients while their total storage bidegree decreases.
/// A shared budget denial stops the search. The caller verifies the proposed factor by tensor division.
#[cold]
#[inline(never)]
fn bivariate_remove_common_factors(
    mut equations: [BivariatePolynomial; 2],
    config: CurveIntersectionResultantConfig,
) -> Result<[BivariatePolynomial; 2], PolynomialProofError> {
    let axis_report =
        extract_bivariate_polynomial_system_axis_factors(&equations[0], &equations[1]);
    if let Some(exceeded) = exhaustion() {
        return Err(PolynomialProofError::BudgetExceeded(exceeded));
    }
    if axis_report.status == BivariatePolynomialAxisFactorStatus::StorageUnavailable {
        return Err(PolynomialProofError::StorageUnavailable);
    }
    if axis_report.status == BivariatePolynomialAxisFactorStatus::Reduced
        && let Some(reduced) = axis_report.reduced_equations
    {
        equations = reduced;
    }
    loop {
        let degree = bivariate_storage_bidegree_sum(&equations[0])
            .saturating_add(bivariate_storage_bidegree_sum(&equations[1]));
        let mut next = None;
        for retained in [
            CurveResultantParameter::First,
            CurveResultantParameter::Second,
        ] {
            let report = parameter_component_bivariate_polynomial_system_complete(
                &equations[0],
                &equations[1],
                retained,
                config,
            );
            if let Some(exceeded) = exhaustion() {
                return Err(PolynomialProofError::BudgetExceeded(exceeded));
            }
            if report.status == BivariatePolynomialComponentStatus::StorageUnavailable {
                return Err(PolynomialProofError::StorageUnavailable);
            }
            if !matches!(
                report.status,
                BivariatePolynomialComponentStatus::Rational
                    | BivariatePolynomialComponentStatus::Implicit
            ) {
                continue;
            }
            let Some(candidate) = report.reduced_equations else {
                continue;
            };
            let candidate_degree = bivariate_storage_bidegree_sum(&candidate[0])
                .saturating_add(bivariate_storage_bidegree_sum(&candidate[1]));
            if candidate_degree < degree {
                next = Some(candidate);
                break;
            }
        }
        let Some(reduced) = next else {
            return Ok(equations);
        };
        equations = reduced;
    }
}

/// Removes coefficient content only when the raw rational-function factor is
/// not already an exact polynomial divisor. Whole-tensor division remains the
/// authority in either case.
/// Only an ordinary decline permits normalization. A storage or work
/// failure in either proof returns [`PolynomialProofError`] immediately, so
/// resource pressure cannot move content between factor and quotient.
#[cold]
#[inline(never)]
pub fn trivariate_normalize_and_divide_linear_axis_factor(
    polynomial: &TrivariatePolynomial,
    axis: usize,
    raw: [BivariatePolynomial; 2],
    config: CurveIntersectionResultantConfig,
) -> Result<Option<([BivariatePolynomial; 2], TrivariatePolynomial)>, PolynomialProofError> {
    if let Some(quotient) = trivariate_divide_linear_axis_factor(polynomial, axis, &raw)? {
        return Ok(Some((raw, quotient)));
    }
    let primitive = bivariate_remove_common_factors(raw, config)?;
    Ok(
        trivariate_divide_linear_axis_factor(polynomial, axis, &primitive)?
            .map(|quotient| (primitive, quotient)),
    )
}

/// Lift two bivariate slices at the proposed scale, assemble a linear-axis factor and return it with its verified tensor quotient.
/// An unusable lift or failed divisibility gives no proposal. A budget failure propagates.
#[allow(clippy::too_many_arguments)]
fn trivariate_rational_multi_affine_factor_from_scale(
    polynomial: &TrivariatePolynomial,
    axis: usize,
    remaining: [usize; 2],
    anchor_factor: &BivariatePolynomial,
    top_factor: &BivariatePolynomial,
    scale: &Real,
    anchor: &Real,
    lift_coordinate: usize,
    config: CurveIntersectionResultantConfig,
) -> Result<Option<(TrivariatePolynomial, TrivariatePolynomial)>, PolynomialProofError> {
    let Some(raw) = rational_multi_affine_lift_factor_coefficients(
        anchor_factor,
        top_factor,
        scale,
        anchor,
        lift_coordinate,
    )?
    else {
        return Ok(None);
    };
    let Some((factor_coefficients, quotient)) =
        trivariate_normalize_and_divide_linear_axis_factor(polynomial, axis, raw, config)?
    else {
        return Ok(None);
    };
    Ok(
        trivariate_from_axis_bivariate_coefficients(&factor_coefficients, axis, remaining)?
            .map(|factor| (factor, quotient)),
    )
}

/// Splits a quadratic tensor axis when its bivariate discriminant is an exact
/// square, then verifies each recovered factor by exact tensor division.
/// A declined discriminant or factor proof yields no split. Refusing a
/// checked grid or result table discards all candidates. Denied work
/// retains its receipt in [`PolynomialProofError`].
#[cold]
#[inline(never)]
pub fn trivariate_quadratic_axis_factorizations(
    polynomial: &TrivariatePolynomial,
    axis: usize,
    config: CurveIntersectionResultantConfig,
) -> Result<Option<Vec<(TrivariatePolynomial, TrivariatePolynomial)>>, PolynomialProofError> {
    if let Some(exceeded) = exhaustion() {
        return Err(PolynomialProofError::BudgetExceeded(exceeded));
    }
    let Some((coefficients, remaining)) = trivariate_axis_slices_in_range(polynomial, axis, 3..=3)?
    else {
        return Ok(None);
    };
    let Ok([constant, linear, quadratic]): Result<[BivariatePolynomial; 3], _> =
        coefficients.try_into()
    else {
        return Ok(None);
    };
    let linear_square =
        try_bivariate_multiply(&linear, &linear).ok_or(PolynomialProofError::StorageUnavailable)?;
    let constant_quadratic = try_bivariate_multiply(&constant, &quadratic)
        .ok_or(PolynomialProofError::StorageUnavailable)?;
    let discriminant =
        linear_square.difference(&bivariate_scale(constant_quadratic, &Real::from(4_i8)))?;
    let square_root = bivariate_exact_square_root(&discriminant)?;
    if let Some(exceeded) = exhaustion() {
        return Err(PolynomialProofError::BudgetExceeded(exceeded));
    }
    let Some(square_root) = square_root else {
        return Ok(None);
    };
    let doubled_quadratic = bivariate_scale(quadratic, &Real::from(2_i8));
    let mut factorizations: Vec<(TrivariatePolynomial, TrivariatePolynomial)> = reserved_row(2)?;
    for constant in [linear.sum(&square_root)?, linear.difference(&square_root)?] {
        let raw = [
            constant,
            BivariatePolynomial::new(doubled_quadratic.copy_coefficients()?),
        ];
        let Some((factor_coefficients, quotient)) =
            trivariate_normalize_and_divide_linear_axis_factor(polynomial, axis, raw, config)?
        else {
            continue;
        };
        let Some(factor) =
            trivariate_from_axis_bivariate_coefficients(&factor_coefficients, axis, remaining)?
        else {
            return Ok(None);
        };
        if factorizations.iter().any(|(existing, _)| {
            existing.coefficients == factor.coefficients
                || existing.coefficients == quotient.coefficients
        }) {
            continue;
        }
        factorizations.push((factor, quotient));
    }
    Ok((!factorizations.is_empty()).then_some(factorizations))
}

/// Search for one exact rational multi-affine factor in a tensor with 4 through
/// 25 stored powers on `axis`. The axis limit is checked before forming slices.
/// It does not bound the two retained extents or total memory. Specializations
/// propose bilinear slice factors.
/// Hypersolve exact division proves each slice, derives the inter-slice scale
/// from the translated first-order coefficient or an exact two-anchor
/// projective alignment for repeated factors, and finally proves the complete
/// trivariate factor. Cubic through octic tensors enumerate proposals from
/// the recovered slice roots. Higher degrees receive capped first-factor passes. Unsupported
/// coefficient towers, exhausted proposal budgets, or degenerate slices make
/// no claim. Exhausting the shared operation budget during normalization is
/// returned separately from those mathematical and scheduling limitations.
/// A refused proposal, slice, division or reconstruction buffer returns
/// [`PolynomialProofError::StorageUnavailable`]. The search discards previous
/// progress on resource failure. Scalar arithmetic has its own costs.
#[cold]
#[inline(never)]
pub fn trivariate_rational_multi_affine_axis_factorizations(
    polynomial: &TrivariatePolynomial,
    axis: usize,
    config: CurveIntersectionResultantConfig,
) -> Result<Option<Vec<(TrivariatePolynomial, TrivariatePolynomial)>>, PolynomialProofError> {
    if let Some(exceeded) = exhaustion() {
        return Err(PolynomialProofError::BudgetExceeded(exceeded));
    }
    let Some((coefficients, remaining)) = trivariate_axis_slices_in_range(
        polynomial,
        axis,
        4..=MAX_TRIVARIATE_EXACT_FACTOR_COEFFICIENTS,
    )?
    else {
        return Ok(None);
    };
    let single_split = |factorization| {
        if let Some(exceeded) = exhaustion() {
            return Err(PolynomialProofError::BudgetExceeded(exceeded));
        }
        let mut result = reserved_row(1)?;
        result.push(factorization);
        Ok(Some(result))
    };
    let exhaustive = coefficients.len() <= MAX_EXHAUSTIVE_MULTI_AFFINE_COEFFICIENTS;
    // Try the first proved slice factors before enumerating every divisor. The
    // exhaustive pass remains authoritative in its measured-safe envelope.
    // Higher degrees get a capped first-Taylor pass and, when needed, a capped
    // repeated-factor alignment pass.
    for (maximum_factorizations, maximum_proposals, align_anchors, enabled) in [
        (1, MAX_FIRST_BILINEAR_FACTOR_PROPOSALS, false, true),
        (
            MAX_BOUNDED_BILINEAR_FACTORIZATIONS,
            MAX_BOUNDED_BILINEAR_FACTOR_PROPOSALS,
            false,
            !exhaustive,
        ),
        (usize::MAX, usize::MAX, false, exhaustive),
        (
            MAX_BOUNDED_BILINEAR_FACTORIZATIONS,
            MAX_BOUNDED_BILINEAR_FACTOR_PROPOSALS,
            true,
            !exhaustive,
        ),
        (usize::MAX, usize::MAX, true, exhaustive),
    ] {
        if !enabled {
            continue;
        }
        for lift_coordinate in 0..2 {
            let Some(lift_degree) = trivariate_axis_lift_degree(&coefficients, lift_coordinate)?
            else {
                return Ok(None);
            };
            if lift_degree == 0 {
                continue;
            }
            let Some(top_slice) =
                trivariate_axis_lift_power_slice(&coefficients, lift_coordinate, lift_degree)?
            else {
                return Ok(None);
            };
            let top_factorizations = bivariate_bilinear_factorizations_bounded(
                &top_slice,
                maximum_factorizations,
                maximum_proposals,
            )?;
            if top_factorizations.is_empty() {
                continue;
            }
            for anchor in [1_i8, 0, -1, 2].map(Real::from) {
                let Some(anchor_slice) = trivariate_axis_lift_taylor_slice(
                    &coefficients,
                    lift_coordinate,
                    &anchor,
                    false,
                )?
                else {
                    return Ok(None);
                };
                let Some(first_taylor_slice) = trivariate_axis_lift_taylor_slice(
                    &coefficients,
                    lift_coordinate,
                    &anchor,
                    true,
                )?
                else {
                    return Ok(None);
                };
                for (anchor_factor, anchor_quotient) in bivariate_bilinear_factorizations_bounded(
                    &anchor_slice,
                    maximum_factorizations,
                    maximum_proposals,
                )? {
                    for (top_factor, _) in &top_factorizations {
                        if !align_anchors {
                            if let Some(scale) = rational_multi_affine_lift_scale(
                                &first_taylor_slice,
                                &anchor_factor,
                                top_factor,
                                &anchor_quotient,
                            )? && let Some(factorization) =
                                trivariate_rational_multi_affine_factor_from_scale(
                                    polynomial,
                                    axis,
                                    remaining,
                                    &anchor_factor,
                                    top_factor,
                                    &scale,
                                    &anchor,
                                    lift_coordinate,
                                    config,
                                )?
                            {
                                return single_split(factorization);
                            }
                            continue;
                        }
                        for other_anchor in [1_i8, 0, -1, 2].map(Real::from) {
                            if other_anchor == anchor {
                                continue;
                            }
                            let Some(other_slice) = trivariate_axis_lift_taylor_slice(
                                &coefficients,
                                lift_coordinate,
                                &other_anchor,
                                false,
                            )?
                            else {
                                return Ok(None);
                            };
                            let anchor_delta = &other_anchor - &anchor;
                            for (other_factor, _) in bivariate_bilinear_factorizations_bounded(
                                &other_slice,
                                maximum_factorizations,
                                maximum_proposals,
                            )? {
                                let Some(scale) = rational_multi_affine_lift_scale_from_anchor_pair(
                                    &anchor_factor,
                                    &other_factor,
                                    top_factor,
                                    &anchor_delta,
                                ) else {
                                    continue;
                                };
                                let Some(factorization) =
                                    trivariate_rational_multi_affine_factor_from_scale(
                                        polynomial,
                                        axis,
                                        remaining,
                                        &anchor_factor,
                                        top_factor,
                                        &scale,
                                        &anchor,
                                        lift_coordinate,
                                        config,
                                    )?
                                else {
                                    continue;
                                };
                                return single_split(factorization);
                            }
                        }
                    }
                }
            }
        }
    }
    if let Some(exceeded) = exhaustion() {
        return Err(PolynomialProofError::BudgetExceeded(exceeded));
    }
    Ok(None)
}
