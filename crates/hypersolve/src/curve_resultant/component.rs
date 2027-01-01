//! Recover generic linear factors and implicit components from fiber
//! coefficients. Require an exact residual for each original equation.
//! A declined factor can leave another candidate. A storage refusal
//! ends the search, including a refusal during optional normalization.
use super::*;
use crate::root_isolation::copy_row;

/// Keep a storage refusal distinct from the stage's arithmetic failure.
pub(super) fn component_failure(
    error: SturmError,
    ordinary: BivariatePolynomialComponentStatus,
) -> BivariatePolynomialComponentStatus {
    match error {
        SturmError::StorageUnavailable => BivariatePolynomialComponentStatus::StorageUnavailable,
        _ => ordinary,
    }
}

/// Convert an unproved factor or a refused row into its component status.
fn division_failure(error: SturmError) -> BivariatePolynomialComponentStatus {
    component_failure(error, BivariatePolynomialComponentStatus::DivisionFailed)
}

/// Remove a common retained factor of the first subresultant.
/// An inconclusive GCD leaves the input pair intact. Once a nonunit
/// is established both exact quotients are required.
pub(super) fn remove_linear_content(
    constant: Vec<Real>,
    linear: Vec<Real>,
) -> Result<(Vec<Real>, Vec<Real>), SturmError> {
    let content = match exact_polynomial_gcd(&constant, &linear) {
        Ok(content) => content,
        Err(SturmError::StorageUnavailable) => return Err(SturmError::StorageUnavailable),
        Err(_) => return Ok((constant, linear)),
    };
    if exact_unit_polynomial(&content) || exact_polynomial_is_zero(&content) {
        return Ok((constant, linear));
    }
    let a = divide_polynomial_for_proof(constant, &content);
    if matches!(a, Err(SturmError::StorageUnavailable)) {
        return Err(SturmError::StorageUnavailable);
    }
    let b = divide_polynomial_for_proof(linear, &content);
    if matches!(b, Err(SturmError::StorageUnavailable)) {
        return Err(SturmError::StorageUnavailable);
    }
    Ok((a?, b?))
}

/// Test rational factors of the supplied fiber polynomial before attempting its primitive
/// implicit factor. Accept either representation only after exact division of both
/// equations.
pub(super) fn common_fiber_component_report_from_coefficients(
    first_equation: &BivariatePolynomial,
    second_equation: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    lifted_parameter: CurveResultantParameter,
    degree_bound: usize,
    mut coefficients: Vec<Vec<Real>>,
) -> Result<Option<BivariatePolynomialComponentReport>, BivariatePolynomialComponentStatus> {
    while coefficients
        .last()
        .is_some_and(|coefficient| exact_polynomial_is_zero(coefficient))
    {
        coefficients.pop();
    }
    if coefficients.is_empty() {
        return Ok(None);
    }

    let maps = rational_maps(&coefficients)
        .map_err(|_| BivariatePolynomialComponentStatus::StorageUnavailable)?;
    for (numerator, denominator) in maps {
        let (numerator, denominator) =
            primitive_rational_map(numerator, denominator).map_err(division_failure)?;
        let reduced_equations = match divide_rational_component(
            [first_equation, second_equation],
            &numerator,
            &denominator,
            retained_parameter,
        ) {
            Ok(reduced) => reduced,
            Err(BivariatePolynomialComponentStatus::DivisionFailed) => continue,
            Err(status) => return Err(status),
        };
        return Ok(Some(component_report(
            BivariatePolynomialComponentStatus::Rational,
            retained_parameter,
            lifted_parameter,
            degree_bound,
            numerator,
            denominator,
            Some(reduced_equations),
            None,
        )));
    }

    let component = primitive_common_fiber_component(coefficients, retained_parameter)
        .map_err(|error| match error {
            PolynomialProofError::StorageUnavailable => {
                BivariatePolynomialComponentStatus::StorageUnavailable
            }
            PolynomialProofError::BudgetExceeded(_) => {
                BivariatePolynomialComponentStatus::BudgetExhausted
            }
        })?
        .ok_or(BivariatePolynomialComponentStatus::DivisionFailed)?;
    let (first_reduced, second_reduced) = (
        divide_bivariate_for_proof(first_equation, &component)
            .map_err(|_| BivariatePolynomialComponentStatus::StorageUnavailable)?
            .ok_or(BivariatePolynomialComponentStatus::DivisionFailed)?,
        divide_bivariate_for_proof(second_equation, &component)
            .map_err(|_| BivariatePolynomialComponentStatus::StorageUnavailable)?
            .ok_or(BivariatePolynomialComponentStatus::DivisionFailed)?,
    );
    Ok(Some(implicit_component_report(
        retained_parameter,
        lifted_parameter,
        degree_bound,
        component,
        [first_reduced, second_reduced],
    )))
}

/// The numerator and denominator of a proposed lifted parameter.
type RationalMap = (Vec<Real>, Vec<Real>);

/// Linear fibers give one map. Higher degrees use only certified
/// quadratic roots and repeated cubic roots. A missing candidate
/// still allows the full implicit component.
fn rational_maps(coefficients: &[Vec<Real>]) -> Result<Vec<RationalMap>, TryReserveError> {
    match coefficients {
        [constant, linear] => {
            let mut maps = reserved_row(1)?;
            maps.push((
                scale_exact_polynomial(constant, &Real::from(-1_i8))?,
                copy_row(linear)?,
            ));
            Ok(maps)
        }
        [a, b, c] => quadratic_rational_maps(a, b, c),
        [a, b, c, d] => repeated_cubic_rational_maps(a, b, c, d),
        _ => Ok(Vec::new()),
    }
}

/// Generate the two quadratic-formula numerator/denominator pairs when the discriminant
/// has a verified polynomial square root. Subsequent division tests their common-factor
/// status.
fn quadratic_rational_maps(
    constant: &[Real],
    linear: &[Real],
    quadratic: &[Real],
) -> Result<Vec<RationalMap>, TryReserveError> {
    let discriminant = subtract_exact_polynomials(
        &multiply_exact_polynomials(linear, linear)?,
        &scale_exact_polynomial(
            &multiply_exact_polynomials(constant, quadratic)?,
            &Real::from(4_i8),
        )?,
    )?;
    let Some(root) = exact_polynomial_square_root(discriminant)? else {
        return Ok(Vec::new());
    };
    let negative_linear = scale_exact_polynomial(linear, &Real::from(-1_i8))?;
    let denominator = scale_exact_polynomial(quadratic, &Real::from(2_i8))?;
    let mut maps = reserved_row(2)?;
    maps.push((
        add_exact_polynomials(&negative_linear, &root)?,
        copy_row(&denominator)?,
    ));
    maps.push((
        subtract_exact_polynomials(&negative_linear, &root)?,
        denominator,
    ));
    Ok(maps)
}

/// Generate a repeated-root map for a cubic with certified zero discriminant, using the
/// triple-root formula when the quadratic invariant also vanishes.
fn repeated_cubic_rational_maps(
    constant: &[Real],
    linear: &[Real],
    quadratic: &[Real],
    cubic: &[Real],
) -> Result<Vec<RationalMap>, TryReserveError> {
    if exact_polynomial_is_zero(cubic) {
        return Ok(Vec::new());
    }
    let quadratic_squared = multiply_exact_polynomials(quadratic, quadratic)?;
    let linear_squared = multiply_exact_polynomials(linear, linear)?;
    let discriminant = subtract_exact_polynomials(
        &add_exact_polynomials(
            &subtract_exact_polynomials(
                &scale_exact_polynomial(
                    &multiply_exact_polynomials(
                        &multiply_exact_polynomials(cubic, quadratic)?,
                        &multiply_exact_polynomials(linear, constant)?,
                    )?,
                    &Real::from(18_i8),
                )?,
                &scale_exact_polynomial(
                    &multiply_exact_polynomials(
                        &multiply_exact_polynomials(&quadratic_squared, quadratic)?,
                        constant,
                    )?,
                    &Real::from(4_i8),
                )?,
            )?,
            &multiply_exact_polynomials(&quadratic_squared, &linear_squared)?,
        )?,
        &add_exact_polynomials(
            &scale_exact_polynomial(
                &multiply_exact_polynomials(
                    cubic,
                    &multiply_exact_polynomials(&linear_squared, linear)?,
                )?,
                &Real::from(4_i8),
            )?,
            &scale_exact_polynomial(
                &multiply_exact_polynomials(
                    &multiply_exact_polynomials(cubic, cubic)?,
                    &multiply_exact_polynomials(constant, constant)?,
                )?,
                &Real::from(27_i8),
            )?,
        )?,
    )?;
    if !exact_polynomial_is_zero(&discriminant) {
        return Ok(Vec::new());
    }
    let delta = subtract_exact_polynomials(
        &quadratic_squared,
        &scale_exact_polynomial(
            &multiply_exact_polynomials(cubic, linear)?,
            &Real::from(3_i8),
        )?,
    )?;
    let repeated_numerator = subtract_exact_polynomials(
        &scale_exact_polynomial(
            &multiply_exact_polynomials(cubic, constant)?,
            &Real::from(9_i8),
        )?,
        &multiply_exact_polynomials(quadratic, linear)?,
    )?;
    let mut maps = reserved_row(1)?;
    maps.push(if exact_polynomial_is_zero(&delta) {
        (
            scale_exact_polynomial(quadratic, &Real::from(-1_i8))?,
            scale_exact_polynomial(cubic, &Real::from(3_i8))?,
        )
    } else {
        (
            repeated_numerator,
            scale_exact_polynomial(&delta, &Real::from(2_i8))?,
        )
    });
    Ok(maps)
}

/// Normalize a candidate when its monic content and both quotients
/// can be proved. Keep the original map after an arithmetic decline.
/// Unlike the first subresultant, this candidate is still tentative.
fn primitive_rational_map(
    numerator: Vec<Real>,
    denominator: Vec<Real>,
) -> Result<RationalMap, SturmError> {
    let content = match gcd_for_proof(
        copy_row(&numerator)?,
        copy_row(&denominator)?,
        hyperlimit::PredicatePolicy::STRICT,
    ) {
        Ok(c) => c,
        Err(SturmError::StorageUnavailable) => return Err(SturmError::StorageUnavailable),
        Err(_) => return Ok((numerator, denominator)),
    };
    if exact_unit_polynomial(&content) || exact_polynomial_is_zero(&content) {
        return Ok((numerator, denominator));
    }
    let n = divide_polynomial_for_proof(copy_row(&numerator)?, &content);
    if matches!(n, Err(SturmError::StorageUnavailable)) {
        return Err(SturmError::StorageUnavailable);
    }
    match (
        n,
        divide_polynomial_for_proof(copy_row(&denominator)?, &content),
    ) {
        (Ok(n), Ok(d)) => Ok((n, d)),
        (_, Err(SturmError::StorageUnavailable)) => Err(SturmError::StorageUnavailable),
        _ => Ok((numerator, denominator)),
    }
}

/// Recover a candidate square root from leading powers downward, then verify its full
/// square coefficient by coefficient. Return None when division or verification is
/// inconclusive.
fn exact_polynomial_square_root(
    mut polynomial: Vec<Real>,
) -> Result<Option<Vec<Real>>, TryReserveError> {
    while polynomial.len() > 1 && polynomial.last().is_some_and(exact_real_is_zero) {
        polynomial.pop();
    }
    if exact_polynomial_is_zero(&polynomial) {
        return copy_row(&[Real::zero()]).map(Some);
    }
    let degree = polynomial.len() - 1;
    if !degree.is_multiple_of(2) {
        return Ok(None);
    }
    let root_degree = degree / 2;
    let Ok(leading) = polynomial[degree].clone().sqrt() else {
        return Ok(None);
    };
    if exact_real_is_zero(&leading) {
        return Ok(None);
    }
    let twice_leading = Real::from(2_i8) * &leading;
    let Some(twice_leading_reciprocal) = strict_reciprocal(&twice_leading) else {
        return Ok(None);
    };
    let mut root = reserved_row(root_degree + 1)?;
    root.resize(root_degree + 1, Real::zero());
    root[root_degree] = leading;
    for power in (0..root_degree).rev() {
        let product = multiply_exact_polynomials(&root, &root)?;
        let known = product
            .get(root_degree + power)
            .cloned()
            .unwrap_or_else(Real::zero);
        root[power] = (polynomial[root_degree + power].clone() - known) * &twice_leading_reciprocal;
    }
    Ok(exact_polynomial_is_zero(&subtract_exact_polynomials(
        &multiply_exact_polynomials(&root, &root)?,
        &polynomial,
    )?)
    .then_some(root))
}

/// Check both authored equations against D(r)·l − N(r). An inexact
/// quotient rejects this candidate. A refused fiber row stops the search.
pub(super) fn divide_rational_component(
    [first, second]: [&BivariatePolynomial; 2],
    numerator: &[Real],
    denominator: &[Real],
    retained_parameter: CurveResultantParameter,
) -> Result<[BivariatePolynomial; 2], BivariatePolynomialComponentStatus> {
    let divide = |polynomial| {
        let fibers = fiber_coefficient_polynomials(polynomial, retained_parameter)?;
        divide_bivariate_by_rational_component(fibers, numerator, denominator, retained_parameter)
    };
    let first = divide(first);
    if matches!(first, Err(SturmError::StorageUnavailable)) {
        return Err(BivariatePolynomialComponentStatus::StorageUnavailable);
    }
    let second = divide(second).map_err(division_failure)?;
    Ok([first.map_err(division_failure)?, second])
}

/// Divide in descending lifted powers by D(r)·l − N(r). Each quotient must exist in the
/// retained polynomial ring and the constant remainder must vanish.
fn divide_bivariate_by_rational_component(
    mut fibers: Vec<Vec<Real>>,
    numerator: &[Real],
    denominator: &[Real],
    retained_parameter: CurveResultantParameter,
) -> Result<BivariatePolynomial, SturmError> {
    while fibers
        .last()
        .is_some_and(|fiber| exact_polynomial_is_zero(fiber))
    {
        fibers.pop();
    }
    if fibers.is_empty() {
        return Ok(finish_bivariate(Vec::new())?);
    }
    if fibers.len() < 2 || exact_polynomial_is_zero(denominator) {
        return Err(SturmError::Undecided);
    }

    // For C(r,l)=D(r)l-N(r) and E=CQ, coefficient comparison gives
    // E_m=D Q_(m-1), E_k=D Q_(k-1)-N Q_k, and E_0=-N Q_0.
    // Descending recurrence avoids fraction-field arithmetic: every division
    // is exact in the retained-parameter polynomial ring or the report fails.
    let quotient_degree = fibers.len() - 2;
    let mut quotient = reserved_row(quotient_degree + 1)?;
    quotient.push(copy_row(&[Real::zero()])?);
    quotient.resize_with(quotient_degree + 1, Vec::new);
    quotient[quotient_degree] =
        divide_polynomial_for_proof(fibers.pop().expect("positive lifted degree"), denominator)?;
    for lifted_power in (1..=quotient_degree).rev() {
        let dividend = add_exact_polynomials(
            &fibers[lifted_power],
            &multiply_exact_polynomials(numerator, &quotient[lifted_power])?,
        )?;
        quotient[lifted_power - 1] = divide_polynomial_for_proof(dividend, denominator)?;
    }
    let remainder = add_exact_polynomials(
        &fibers[0],
        &multiply_exact_polynomials(numerator, &quotient[0])?,
    )?;
    if !exact_polynomial_is_zero(&remainder) {
        return Err(SturmError::Undecided);
    }
    Ok(bivariate_from_fiber_coefficients(
        quotient,
        retained_parameter,
    )?)
}

/// Restore a canonical first-by-second coefficient grid from polynomial coefficients
/// indexed by lifted power.
fn bivariate_from_fiber_coefficients(
    fibers: Vec<Vec<Real>>,
    retained_parameter: CurveResultantParameter,
) -> Result<BivariatePolynomial, TryReserveError> {
    let rows = match retained_parameter {
        CurveResultantParameter::Second => fibers,
        CurveResultantParameter::First => {
            let retained_count = fibers.iter().map(Vec::len).max().unwrap_or(0);
            let mut coefficients = zero_grid(retained_count, fibers.len())?;
            for (lifted_power, fiber) in fibers.into_iter().enumerate() {
                for (retained_power, coefficient) in fiber.into_iter().enumerate() {
                    coefficients[retained_power][lifted_power] = coefficient;
                }
            }
            coefficients
        }
    };
    finish_bivariate(rows)
}

/// Divide lifted coefficients by their strict retained-variable GCD.
/// A missing pivot or an unproved row leaves the candidate open. Poll
/// after regrouping and before handing the normalized grid to a caller,
/// including callers that already own the coefficients.
pub(crate) fn primitive_common_fiber_component(
    mut fibers: Vec<Vec<Real>>,
    retained_parameter: CurveResultantParameter,
) -> Result<Option<BivariatePolynomial>, PolynomialProofError> {
    checked_polynomial_proof(|| {
        for fiber in &mut fibers {
            while fiber.len() > 1 && fiber.last().is_some_and(exact_real_is_zero) {
                fiber.pop();
            }
        }
        let mut nonzero = fibers
            .iter()
            .filter(|fiber| !exact_polynomial_is_zero(fiber));
        let Some(first) = nonzero.next() else {
            return Ok(None);
        };
        let mut content = copy_row(first)?;
        for fiber in nonzero {
            crate::work_budget::check_work()?;
            let Some(gcd) = factor_row(gcd_for_proof(
                content,
                copy_row(fiber)?,
                hyperlimit::PredicatePolicy::STRICT,
            ))?
            else {
                return Ok(None);
            };
            content = gcd;
            if exact_unit_polynomial(&content) {
                break;
            }
        }
        if !exact_unit_polynomial(&content) && !exact_polynomial_is_zero(&content) {
            for fiber in &mut fibers {
                if !exact_polynomial_is_zero(fiber) {
                    crate::work_budget::check_work()?;
                    let Some(row) =
                        factor_row(divide_polynomial_for_proof(std::mem::take(fiber), &content))?
                    else {
                        return Ok(None);
                    };
                    *fiber = row;
                }
            }
        }
        let mut component = bivariate_from_fiber_coefficients(fibers, retained_parameter)?;
        crate::work_budget::check_work()?;
        let Some((_, _, leading)) = leading_bivariate_term(&component.coefficients) else {
            return Ok(None);
        };
        if leading != Real::one() {
            let Some(reciprocal) = strict_reciprocal(&leading) else {
                return Ok(None);
            };
            for coefficient in component.coefficients.iter_mut().flatten() {
                *coefficient *= &reciprocal;
            }
        }
        Ok((!exact_bivariate_is_zero(&component)).then_some(component))
    })
}
