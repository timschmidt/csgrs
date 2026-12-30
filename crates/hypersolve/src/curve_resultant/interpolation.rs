//! Exact Newton interpolation for individual fibers and retained tensor
//! axes. Preserve ordinate scale, omitted degree-drop nodes and zero
//! coefficients. A storage failure or stopped scope leaves no partial row.
use super::*;

/// Why a coefficient grid could not be prepared or interpolated.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum InterpolationFailure {
    /// The work scope stopped before the row was complete.
    BudgetExhausted,
    /// A sample or coefficient row could not be reserved.
    StorageUnavailable,
    /// A divided difference had no exact quotient.
    Division,
    /// The interpolant exists, but a trailing coefficient's zero status is
    /// undecided, so its degree cannot be certified.
    UndecidedCoefficient,
}

/// Poll shared work between rows, Newton orders and result publication.
/// The scope keeps the first denial. No promotion is charged here.
pub(super) fn check_grid_work() -> Result<(), InterpolationFailure> {
    crate::work_budget::check_work().map_err(|_| InterpolationFailure::BudgetExhausted)
}

/// Preserve the distinction between an unavailable divided difference and an undecidable
/// leading coefficient in the tensor report.
pub(super) const fn trivariate_interpolation_status(
    failure: InterpolationFailure,
) -> TrivariateConstraintResultantStatus {
    match failure {
        InterpolationFailure::BudgetExhausted => {
            TrivariateConstraintResultantStatus::BudgetExhausted
        }
        InterpolationFailure::StorageUnavailable => {
            TrivariateConstraintResultantStatus::StorageUnavailable
        }
        InterpolationFailure::Division => {
            TrivariateConstraintResultantStatus::InterpolationDivisionFailed
        }
        InterpolationFailure::UndecidedCoefficient => {
            TrivariateConstraintResultantStatus::UndecidedCoefficient
        }
    }
}

/// Map a failed coefficient grid onto a constrained-axis minor report.
pub(super) const fn constrained_minor_status(
    failure: InterpolationFailure,
) -> TrivariateConstraintSubresultantStatus {
    use TrivariateConstraintSubresultantStatus as Status;
    match failure {
        InterpolationFailure::StorageUnavailable => Status::StorageUnavailable,
        InterpolationFailure::BudgetExhausted => Status::BudgetExhausted,
        InterpolationFailure::Division => Status::InterpolationDivisionFailed,
        InterpolationFailure::UndecidedCoefficient => Status::UndecidedCoefficient,
    }
}

/// Map a failed coefficient grid onto a two-polynomial minor report.
pub(super) const fn system_minor_status(
    failure: InterpolationFailure,
) -> TrivariatePolynomialSystemSubresultantStatus {
    use TrivariatePolynomialSystemSubresultantStatus as Status;
    match failure {
        InterpolationFailure::StorageUnavailable => Status::StorageUnavailable,
        InterpolationFailure::BudgetExhausted => Status::BudgetExhausted,
        InterpolationFailure::Division => Status::InterpolationDivisionFailed,
        InterpolationFailure::UndecidedCoefficient => Status::UndecidedCoefficient,
    }
}

/// Recover ascending coefficients from distinct nodes, then certify the interpolation
/// degree by trimming only proved leading zeros.
pub(super) fn interpolate_samples(
    samples: &[PolynomialSample],
    min_precision: i32,
) -> Result<Vec<Real>, InterpolationFailure> {
    let full = interpolate_samples_untrimmed(samples)?;
    if full.is_empty() {
        return Ok(crate::root_isolation::copy_row(&[Real::zero()])?);
    }
    let row = trim_trailing_zeroes(full, min_precision)
        .map_err(|_| InterpolationFailure::UndecidedCoefficient)?;
    // A degree drop must not pin a full sampling row in the result.
    if row.len() < row.capacity() {
        return Ok(crate::root_isolation::copy_row(&row)?);
    }
    Ok(row)
}

impl From<TryReserveError> for InterpolationFailure {
    /// Retain allocation failure independently of divided differences.
    fn from(_: TryReserveError) -> Self {
        Self::StorageUnavailable
    }
}

/// Reserve the table before evaluating its first row. Check work
/// between rows and discard all earlier rows on failure. This covers
/// sampled grids, terminal coefficient copies and interpolation.
pub(super) fn grid_rows<T>(
    values: impl ExactSizeIterator<Item = Result<T, InterpolationFailure>>,
) -> Result<Vec<T>, InterpolationFailure> {
    check_grid_work()?;
    let mut rows = reserved_row(values.len())?;
    check_grid_work()?;
    for value in values {
        rows.push(value?);
        check_grid_work()?;
    }
    Ok(rows)
}

/// Pair each admitted node with its ordinate in order. Different
/// lengths cannot define divided differences.
pub(super) fn interpolate_parameter_values(
    parameters: &[Real],
    values: &[Real],
    min_precision: i32,
) -> Result<Vec<Real>, InterpolationFailure> {
    if parameters.len() != values.len() {
        return Err(InterpolationFailure::Division);
    }
    let samples = collect_row(
        parameters
            .iter()
            .zip(values)
            .map(|(x, y)| PolynomialSample {
                parameter_value: x.clone(),
                value: y.clone(),
            }),
    )?;
    interpolate_samples(&samples, min_precision)
}

/// Use Newton divided differences on the supplied nodes and restore rational ordinate
/// content after conversion to powers. Retain trailing zeros and propagate any failed
/// division.
pub(super) fn interpolate_samples_untrimmed(
    samples: &[PolynomialSample],
) -> Result<Vec<Real>, InterpolationFailure> {
    // Divided differences retain the exact sampled polynomial on arbitrary
    // distinct nodes, including grids with omitted degree-drop fibers. Unlike
    // rebuilding every Lagrange basis, construction takes quadratic work and
    // linear live storage. Coefficients remain arbitrary exact Real values.
    // Interpolation is linear in its ordinates. Remove their common rational
    // content once instead of carrying it through every divided difference;
    // restore its signed value only after reconstruction. Arbitrary exact
    // ordinates retain the same general coefficient-field path.
    check_grid_work()?;
    let mut differences = reserved_row(samples.len())?;
    let mut rational_values = reserved_row(samples.len())?;
    for sample in samples {
        let Some(value) = sample.value.exact_rational_ref() else {
            break;
        };
        rational_values.push(value);
    }
    let scale = if rational_values.len() == samples.len() {
        let mut integers = Vec::new();
        Rational::write_primitive_bigint_ratio(&rational_values, &mut integers)?;
        let scale = rational_values
            .iter()
            .zip(&integers)
            .find(|(value, _)| !value.is_zero())
            .map(|(value, integer)| Real::from(*value / Rational::from_bigint(integer.clone())));
        differences.extend(
            integers
                .into_iter()
                .map(|value| Real::from(Rational::from_bigint(value))),
        );
        scale
    } else {
        differences.extend(samples.iter().map(|sample| sample.value.clone()));
        None
    };
    drop(rational_values);
    for order in 1..samples.len() {
        check_grid_work()?;
        for index in (order..samples.len()).rev() {
            differences[index] = ((&differences[index] - &differences[index - 1])
                / (&samples[index].parameter_value - &samples[index - order].parameter_value))
                .map_err(|_| InterpolationFailure::Division)?;
        }
    }
    let mut result = reserved_row(samples.len())?;
    for (sample, coefficient) in samples.iter().zip(differences).rev() {
        check_grid_work()?;
        multiply_by_linear_factor(&mut result, -sample.parameter_value.clone());
        result[0] += coefficient;
    }
    if let Some(scale) = scale {
        for coefficient in &mut result {
            *coefficient *= &scale;
        }
    }
    check_grid_work()?;
    Ok(result)
}

/// Multiply by x plus the supplied constant in ascending order. Carry
/// each coefficient into the next slot before overwriting its source.
/// The caller reserves one slot per node before the Newton recurrence.
pub(crate) fn multiply_by_linear_factor(polynomial: &mut Vec<Real>, constant: Real) {
    let zero = Real::zero();
    let mut carry = zero.clone();
    for slot in polynomial.iter_mut() {
        let coefficient = std::mem::replace(slot, carry);
        *slot += coefficient.clone() * constant.clone();
        carry = zero.clone();
        carry += coefficient;
    }
    polynomial.push(carry);
}

/// Reconstruct a nonempty rectangular grid on consecutive integer
/// nodes. Interpolate rows first, then columns. A missing high term
/// contributes zero to the column at that power.
pub(super) fn interpolate_rectangular_tensor_grid(
    samples: &[Vec<Real>],
    min_precision: i32,
) -> Result<BivariatePolynomial, InterpolationFailure> {
    let second_count = samples.first().ok_or(InterpolationFailure::Division)?.len();
    if second_count == 0 || samples.iter().any(|row| row.len() != second_count) {
        return Err(InterpolationFailure::Division);
    }
    let second_polynomials = grid_rows(samples.iter().map(|row| {
        let nodes = collect_row(row.iter().enumerate().map(|(i, value)| PolynomialSample {
            parameter_value: Real::from(i as u64),
            value: value.clone(),
        }))?;
        interpolate_samples(&nodes, min_precision)
    }))?;
    interpolate_columns(&second_polynomials, second_count, min_precision)
}

/// Reassemble a first-by-second axis grid from the second-axis
/// polynomials at successive first-axis sample indices.
pub(super) fn interpolate_columns(
    rows: &[Vec<Real>],
    width: usize,
    min_precision: i32,
) -> Result<BivariatePolynomial, InterpolationFailure> {
    let columns = grid_rows((0..width).map(|power| {
        let samples = collect_row(rows.iter().enumerate().map(|(i, row)| PolynomialSample {
            parameter_value: Real::from(i as u64),
            value: row.get(power).cloned().unwrap_or_else(Real::zero),
        }))?;
        interpolate_samples(&samples, min_precision)
    }))?;
    let mut coefficients = zero_grid(rows.len(), width)?;
    for (power, column) in columns.into_iter().enumerate() {
        for (row, value) in coefficients.iter_mut().zip(column) {
            row[power] = value;
        }
    }
    let result = finish_bivariate(coefficients)?;
    check_grid_work()?;
    Ok(result)
}

/// Interpolate each trailing plane and then its coefficients along
/// the first axis. Every plane must have the same nonempty shape.
pub(super) fn interpolate_rectangular_tensor_cube(
    samples: &[Vec<Vec<Real>>],
    min_precision: i32,
) -> Result<TrivariatePolynomial, InterpolationFailure> {
    let plane = samples.first().ok_or(InterpolationFailure::Division)?;
    let width = plane.first().ok_or(InterpolationFailure::Division)?.len();
    if width == 0
        || samples
            .iter()
            .any(|p| p.len() != plane.len() || p.iter().any(|r| r.len() != width))
    {
        return Err(InterpolationFailure::Division);
    }
    let trailing = grid_rows(
        samples
            .iter()
            .map(|p| interpolate_rectangular_tensor_grid(p, min_precision)),
    )?;
    let mut coefficients = zero_cube(samples.len(), plane.len(), width)?;
    for (second, row) in plane.iter().enumerate() {
        for (third, _) in row.iter().enumerate() {
            let nodes = collect_row(trailing.iter().enumerate().map(|(i, p)| {
                PolynomialSample {
                    parameter_value: Real::from(i as u64),
                    value: p
                        .coefficients
                        .get(second)
                        .and_then(|r| r.get(third))
                        .cloned()
                        .unwrap_or_else(Real::zero),
                }
            }))?;
            for (first, value) in interpolate_samples(&nodes, min_precision)?
                .into_iter()
                .enumerate()
            {
                coefficients[first][second][third] = value;
            }
        }
    }
    finish_trivariate(coefficients)
}

/// Trim proved zero tails and preserve one stored zero for a vanishing
/// tensor, including terminal coefficients extracted from a ragged input.
pub(super) fn finish_trivariate(
    mut coefficients: Vec<Vec<Vec<Real>>>,
) -> Result<TrivariatePolynomial, InterpolationFailure> {
    trim_trivariate_planes(&mut coefficients);
    if coefficients.is_empty() {
        coefficients.try_reserve_exact(1)?;
        coefficients.push(zero_grid(1, 1)?);
    }
    check_grid_work()?;
    Ok(TrivariatePolynomial::new(coefficients))
}

/// Clone a single scalar zero throughout a dense cube after checking
/// the table, planes and rows independently.
pub(super) fn zero_cube(
    depth: usize,
    height: usize,
    width: usize,
) -> Result<Vec<Vec<Vec<Real>>>, InterpolationFailure> {
    check_grid_work()?;
    let zero = Real::zero();
    let mut cube = reserved_row(depth)?;
    for _ in 0..depth {
        check_grid_work()?;
        let mut plane = reserved_row(height)?;
        for _ in 0..height {
            check_grid_work()?;
            let mut row = reserved_row(width)?;
            row.resize(width, zero.clone());
            plane.push(row);
        }
        cube.push(plane);
    }
    Ok(cube)
}
