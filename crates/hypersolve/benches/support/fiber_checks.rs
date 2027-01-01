//! Validate the fixed algebraic fiber workloads before recording their checksums.
//! These checks rely on the planted factors and their rational coefficients.
//! They do not attempt general factorization or real branch selection.

use hyperreal::Real;
use hypersolve::{
    AlgebraicFiberPolynomialImageProjectionReport, AlgebraicFiberPolynomialImageProjectionStatus,
    AlgebraicFiberRootCountReport, AlgebraicFiberRootCountStatus, BivariatePolynomial,
    BivariatePolynomialComponentReport, BivariatePolynomialComponentStatus,
    CurveResultantParameter, PredicateCertainty,
    bivariate_arithmetic::{bivariate_multiply, bivariate_scaled_difference, bivariate_subtract},
    bivariate_components::rational_parameter_component_support,
};

/// Require the distinct count for this particular open interval. A missing
/// count cannot certify zero. Accumulate in 64 bits even on 32-bit targets.
pub fn checked_count(
    report: &AlgebraicFiberRootCountReport,
    expected: usize,
) -> Result<u64, &'static str> {
    let count = report.distinct_root_count.ok_or("missing fiber count")?;
    if report.status != AlgebraicFiberRootCountStatus::Counted
        || report.certainty == PredicateCertainty::Approximate
        || report.message.is_some()
        || count != expected
    {
        return Err("wrong or uncertified distinct count for the fiber interval");
    }
    Ok(count as u64)
}

/// The source sets u = t at the positive cubic root. Removing the nonzero
/// content 1 + t leaves 1 + z both locally and globally, with no lost factor.
pub fn checked_image(
    report: &AlgebraicFiberPolynomialImageProjectionReport,
) -> Result<u64, &'static str> {
    let expected = [Real::one(), Real::one()];
    if report.status != AlgebraicFiberPolynomialImageProjectionStatus::Constructed
        || report.certainty == PredicateCertainty::Approximate
        || report.fiber_degree != 1
        || report.image_degree_bound != 1
        || report.identically_zero_fiber_factor.is_some()
        || report.coefficients != expected
        || !report.retained_relation.as_ref().is_some_and(
            |relation| matches!(relation.coefficients.as_slice(), [row] if *row == expected),
        )
    {
        return Err("wrong or uncertified primitive linear image");
    }
    Ok(report.coefficients.len() as u64)
}

/// Compare every power, including stored padding. The fixtures have rational
/// coefficients, so any nonzero or unproved difference rejects the report.
fn all_coefficients_zero(polynomial: BivariatePolynomial) -> bool {
    polynomial
        .coefficients
        .iter()
        .flatten()
        .all(Real::definitely_zero)
}

/// Multiply each quotient by the actual published support. This checks its
/// scale, equation order and multiplicity through the last division as well.
fn check_division(
    report: &BivariatePolynomialComponentReport,
    axis: CurveResultantParameter,
    support: &BivariatePolynomial,
    inputs: [&BivariatePolynomial; 2],
) -> Result<(), &'static str> {
    if report.retained_parameter != axis
        || report.lifted_parameter == axis
        || report.determinant_error.is_some()
    {
        return Err("invalid component axes or determinant failure");
    }
    let residuals = report
        .reduced_equations
        .as_ref()
        .ok_or("missing residual equations")?;
    for (input, residual) in inputs.into_iter().zip(residuals) {
        let product = bivariate_multiply(support, residual);
        if !all_coefficients_zero(bivariate_subtract(&product, input)) {
            return Err("component and residual do not reconstruct the source equation");
        }
    }
    Ok(())
}

/// The only common lines are y = x and y = 1 − x. Accept either order
/// and any nonzero rational scale. Both maps require a constant denominator.
pub fn checked_line(
    report: &BivariatePolynomialComponentReport,
    inputs: [&BivariatePolynomial; 2],
) -> Result<u64, &'static str> {
    let numerator = &report.numerator_coefficients;
    let denominator = &report.denominator_coefficients;
    let ([a, b], [d]) = (numerator.as_slice(), denominator.as_slice()) else {
        return Err("expected a linear numerator and a constant denominator");
    };
    if report.status != BivariatePolynomialComponentStatus::Rational
        || report.implicit_component.is_some()
        || !d.is_rational()
        || d.definitely_zero()
    {
        return Err("missing rational line or invalid denominator");
    }
    if !((a.definitely_zero() && b == d) || (a == d && *b == -d)) {
        return Err("unexpected rational line");
    }
    let axis = CurveResultantParameter::First;
    let support = rational_parameter_component_support(axis, numerator, denominator)
        .map_err(|_| "could not reserve rational support")?
        .ok_or("missing rational support")?;
    check_division(report, axis, &support, inputs)?;
    Ok(numerator.len() as u64)
}

/// Use the same nonzero rational pivot on the fixture and the reported factor.
fn mixed_term(polynomial: &BivariatePolynomial) -> Result<&Real, &'static str> {
    polynomial
        .coefficients
        .get(1)
        .and_then(|row| row.get(1))
        .filter(|c| c.is_rational() && !c.definitely_zero())
        .ok_or("missing nonzero mixed term")
}

/// Both planted quadratics have a nonzero xy coefficient. Cross-multiply
/// by that coefficient to compare their entire supports up to scale, then
/// check both quotients with the reported scale before counting stored slots.
pub fn checked_quadratic(
    report: &BivariatePolynomialComponentReport,
    axis: CurveResultantParameter,
    expected: &BivariatePolynomial,
    inputs: [&BivariatePolynomial; 2],
) -> Result<u64, &'static str> {
    if report.status != BivariatePolynomialComponentStatus::Implicit
        || !report.numerator_coefficients.is_empty()
        || !report.denominator_coefficients.is_empty()
    {
        return Err("expected an implicit component only");
    }
    let support = report
        .implicit_component
        .as_ref()
        .ok_or("missing implicit support")?;
    if !all_coefficients_zero(bivariate_scaled_difference(
        support,
        mixed_term(expected)?,
        expected,
        mixed_term(support)?,
    )) {
        return Err("unexpected implicit quadratic");
    }
    check_division(report, axis, support, inputs)?;
    Ok(support
        .coefficients
        .iter()
        .map(|row| row.len() as u64)
        .sum())
}
