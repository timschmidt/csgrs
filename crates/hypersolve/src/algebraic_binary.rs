//! Binary algebraic-number construction for represented real roots.
//!
//! This module constructs the first bounded independent-root arithmetic
//! package for `hypersolve`: `gamma = alpha + beta`, `alpha - beta`,
//! `alpha * beta`, and guarded `alpha / beta` for two represented real
//! algebraic roots.  It uses exact
//! resultants to eliminate one source variable, then asks the existing Sturm
//! refinement package to certify that the exact image interval contains one
//! distinct real root of the resultant. That last step is the important
//! boundary: the resultant defines candidate algebraic values, while the
//! isolating interval is accepted only after exact replay, not after primitive
//! sampling.
//!
//! The construction combines a Sylvester resultant, Sturm root counting, the
//! standard real-root isolation model, and exact replay.

use std::borrow::Cow;
use std::cmp::Ordering;

use hyperlimit::{PredicatePolicy, compare_reals};

use crate::RealInterval;

use crate::algebraic::sort_reals_with_policy;
use hyperreal::Real;

use crate::algebraic::{
    AlgebraicRootArithmeticOp, AlgebraicRootRepresentation, AlgebraicRootValidationReport,
    AlgebraicRootValidationStatus, transform_input_failure, validate_algebraic_root_representation,
};
use crate::integer_interpolation::{
    array_row, interpolate_integer_samples_up_to_scale, reserved_row, sturm_primitive_row,
};
use crate::resultant::resultant_exact_rational_polynomials_value;
use crate::root_isolation::{
    IsolatedRootInterval, IsolatedRootRefinementStatus, RootIsolationConfig, SturmError,
    refine_isolated_univariate_polynomial_interval, square_free_part,
};

/// Maximum degree product used for the bounded interpolation of an independent binary image.
const MAX_BINARY_RESULTANT_DEGREE: usize = 9;

/// Status for constructing a binary arithmetic image of two algebraic roots.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AlgebraicRootBinaryTransformStatus {
    /// The arithmetic image has exact polynomial and isolating-interval
    /// evidence.
    Transformed,
    /// One or both source roots failed structural validation.
    InvalidEvidence,
    /// This bounded package does not support the requested arithmetic
    /// operation.
    UnsupportedOperation,
    /// Division was requested, but the divisor interval was not certified
    /// away from zero.
    DenominatorMayContainZero,
    /// The source coefficients are not exact rationals.
    UnsupportedCoefficient,
    /// The resultant degree exceeds the configured bounded exact package.
    UnsupportedDegree,
    /// The exact image interval did not certify exactly one resultant root.
    NonIsolatingImageInterval,
    /// The resultant polynomial or certified interval failed representation
    /// validation.
    InvalidTransformedEvidence,
    /// Exact comparisons, resultant construction, or interpolation did not
    /// decide.
    Undecided,
    /// The enclosing operation declined required promotion or refinement work.
    BudgetExhausted,
    /// A source, elimination, interpolation or selected interval proof row was refused.
    StorageUnavailable,
}

/// Report for independent-root arithmetic construction.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicRootBinaryTransformReport {
    /// Requested arithmetic operation.
    pub operation: AlgebraicRootArithmeticOp,
    /// Final construction status.
    pub status: AlgebraicRootBinaryTransformStatus,
    /// Resulting represented root when construction succeeds or failed
    /// validation has useful evidence to inspect.
    pub representation: Option<AlgebraicRootRepresentation>,
    /// Compact diagnostic reason.
    pub message: Option<String>,
}

/// Construct `alpha (+|-|*|/) beta` as a represented algebraic root.
///
/// The supported operations are addition, subtraction, multiplication, and
/// denominator-certified division.  The defining polynomial is obtained by
/// exact univariate resultants:
///
/// - `alpha + beta`: `Res_x(P(x), Q(y - x))`
/// - `alpha - beta`: `Res_x(P(x), Q(x - y))`
/// - `alpha * beta`: `Res_x(P(x), x^m Q(y / x))`, where `m = deg(Q)`
/// - `alpha / beta`: `Res_x(P(x), y^m Q(x / y))`, after proving `beta != 0`
///
/// The resultant is sampled at exact integer `y` values and interpolated
/// exactly.  This keeps the multivariate polynomial machinery bounded while
/// preserving a replayable elimination certificate.  Quotient construction is
/// still not a total field API: it refuses divisors whose isolating interval
/// may contain zero.
/// If the input degree product exceeds nine, remove repeated factors
/// under `STRICT` before applying the limit again. Equal carriers share
/// a reduced row while retaining independent isolators. A refused copy
/// or reduction row stops construction with no image.
/// After this reduction, division may
/// remove an exact factor `x^k` from `Q` when the divisor interval excludes zero
/// under STRICT. This preserves the selected divisor and avoids an identically
/// zero resultant caused by an unused zero root in both carriers. For an
/// already nonzero resultant its signed primitive orientation is preserved.
pub fn transform_algebraic_roots_binary(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
    operation: AlgebraicRootArithmeticOp,
    policy: PredicatePolicy,
) -> AlgebraicRootBinaryTransformReport {
    let policy = policy.certified_only();
    if let Some(error) = crate::work_budget::exhaustion() {
        return binary_report(
            operation,
            AlgebraicRootBinaryTransformStatus::BudgetExhausted,
            None,
            Some(error.to_string()),
        );
    }
    if let Some(status) = transform_input_failure(
        &[left, right],
        AlgebraicRootBinaryTransformStatus::InvalidEvidence,
        AlgebraicRootBinaryTransformStatus::Undecided,
    ) {
        return binary_report(
            operation,
            status,
            None,
            Some("binary algebraic construction requires valid represented roots".to_owned()),
        );
    }
    if !matches!(
        operation,
        AlgebraicRootArithmeticOp::Add
            | AlgebraicRootArithmeticOp::Subtract
            | AlgebraicRootArithmeticOp::Multiply
            | AlgebraicRootArithmeticOp::Divide
    ) {
        return binary_report(
            operation,
            AlgebraicRootBinaryTransformStatus::UnsupportedOperation,
            None,
            Some(
                "bounded independent-root construction supports add/subtract/multiply/divide"
                    .to_owned(),
            ),
        );
    }
    if operation == AlgebraicRootArithmeticOp::Divide
        && interval_contains_zero(&right.interval, policy).unwrap_or(true)
    {
        return binary_report(
            operation,
            AlgebraicRootBinaryTransformStatus::DenominatorMayContainZero,
            None,
            Some(
                "independent division requires divisor interval evidence away from zero".to_owned(),
            ),
        );
    }
    if !has_exact_coefficients(&left.polynomial_coefficients)
        || !has_exact_coefficients(&right.polynomial_coefficients)
    {
        return binary_report(
            operation,
            AlgebraicRootBinaryTransformStatus::UnsupportedCoefficient,
            None,
            Some("binary algebraic construction requires exact-rational coefficients".to_owned()),
        );
    }

    let mut left_polynomial: Cow<'_, [Real]> = Cow::Borrowed(&left.polynomial_coefficients);
    let mut right_polynomial: Cow<'_, [Real]> = Cow::Borrowed(&right.polynomial_coefficients);
    let left_degree = left_polynomial.len() - 1;
    let right_degree = right_polynomial.len() - 1;
    if left_degree
        .checked_mul(right_degree)
        .is_none_or(|degree| degree > MAX_BINARY_RESULTANT_DEGREE)
    {
        let reduce = |coefficients: &[Real]| {
            let row = crate::root_isolation::copy_row(coefficients)?;
            square_free_part(row, PredicatePolicy::STRICT)
        };
        let failed = |error| {
            let (status, message) = match error {
                crate::root_isolation::SturmError::StorageUnavailable => (
                    AlgebraicRootBinaryTransformStatus::StorageUnavailable,
                    "could not reserve an oversized binary source row",
                ),
                _ => (
                    AlgebraicRootBinaryTransformStatus::Undecided,
                    "could not square-free oversized binary source carriers",
                ),
            };
            binary_report(operation, status, None, Some(message.to_owned()))
        };
        let shared = left.polynomial_coefficients == right.polynomial_coefficients;
        let reduced_left = reduce(&left_polynomial);
        if let Err(error @ crate::root_isolation::SturmError::StorageUnavailable) = reduced_left {
            return failed(error);
        }
        // An ordinary decline still permits the independent second proof.
        // Equal carriers share one reduction, even for distinct isolators.
        let reduced_right = if shared {
            None
        } else {
            match reduce(&right_polynomial) {
                Ok(row) => Some(row),
                Err(error) => return failed(error),
            }
        };
        left_polynomial = match reduced_left {
            Ok(row) => Cow::Owned(row),
            Err(error) => return failed(error),
        };
        right_polynomial = match reduced_right {
            Some(row) => Cow::Owned(row),
            None => Cow::Borrowed(&left_polynomial),
        };
    }
    let removed_zero_factors = if operation == AlgebraicRootArithmeticOp::Divide {
        remove_certified_divisor_zero_factors(&mut right_polynomial, &right.interval)
    } else {
        0
    };
    let Some(resultant_degree) =
        (left_polynomial.len() - 1).checked_mul(right_polynomial.len() - 1)
    else {
        return binary_report(
            operation,
            AlgebraicRootBinaryTransformStatus::UnsupportedDegree,
            None,
            Some("binary algebraic resultant degree overflowed the bounded package".to_owned()),
        );
    };
    if resultant_degree == 0 || resultant_degree > MAX_BINARY_RESULTANT_DEGREE {
        return binary_report(
            operation,
            AlgebraicRootBinaryTransformStatus::UnsupportedDegree,
            None,
            Some("binary algebraic resultant degree is outside the bounded package".to_owned()),
        );
    }

    if let Err(error) =
        crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1)
    {
        return binary_report(
            operation,
            AlgebraicRootBinaryTransformStatus::BudgetExhausted,
            None,
            Some(error.to_string()),
        );
    }
    let mut polynomial_coefficients = match resultant_polynomial_for_binary_image(
        &left_polynomial,
        &right_polynomial,
        operation,
        resultant_degree,
    ) {
        Ok(row) => row,
        Err(SturmError::StorageUnavailable) => {
            return binary_report(
                operation,
                AlgebraicRootBinaryTransformStatus::StorageUnavailable,
                None,
                Some("could not reserve binary image workspace".to_owned()),
            );
        }
        Err(_) => {
            return binary_report(
                operation,
                AlgebraicRootBinaryTransformStatus::Undecided,
                None,
                Some("could not construct binary resultant polynomial exactly".to_owned()),
            );
        }
    };
    // Res(P, x^k S) = ((-1)^deg(P) P(0))^k Res(P, S). Positive content
    // normalization removes the magnitude, not this sign. If P(0) = 0 the
    // old resultant vanished identically and had no orientation to preserve.
    if removed_zero_factors % 2 == 1
        && let Some(constant) = left_polynomial[0].exact_rational_ref()
        && !constant.is_zero()
        && (constant.is_negative() != ((left_polynomial.len() - 1) % 2 == 1))
    {
        for coefficient in &mut polynomial_coefficients {
            *coefficient = -coefficient.clone();
        }
    }
    let Some(mut image_interval) =
        binary_image_interval(&left.interval, &right.interval, operation, policy)
    else {
        return binary_report(
            operation,
            AlgebraicRootBinaryTransformStatus::Undecided,
            None,
            Some("could not construct exact binary image interval".to_owned()),
        );
    };
    let refine = |interval: &IsolatedRootInterval| {
        refine_isolated_univariate_polynomial_interval(
            &polynomial_coefficients,
            interval,
            RootIsolationConfig {
                policy,
                max_interval_width: None,
                max_refinement_steps: 2,
            },
        )
    };
    let refinement = refine(&image_interval);
    // Ordinary/nonpoint refinement needs no extra strict endpoint probe. A
    // collapsed image is rejected as InvalidInterval when its witness is
    // missing; recover only after that typed gate, without matching a message.
    let refinement = if refinement.status == IsolatedRootRefinementStatus::InvalidInterval
        && let Some(witness) = certified_binary_point_witness(
            &left.interval,
            &right.interval,
            &image_interval,
            operation,
            policy,
        ) {
        image_interval.exact_root = Some(witness);
        // Do not retain the rejected report while replaying all the original
        // containment, polynomial-vanishing and uniqueness obligations.
        drop(refinement);
        refine(&image_interval)
    } else {
        refinement
    };
    let Some(interval) = refinement.refined_interval else {
        return binary_report(
            operation,
            match refinement.status {
                IsolatedRootRefinementStatus::BudgetExhausted => {
                    AlgebraicRootBinaryTransformStatus::BudgetExhausted
                }
                IsolatedRootRefinementStatus::StorageUnavailable => {
                    AlgebraicRootBinaryTransformStatus::StorageUnavailable
                }
                IsolatedRootRefinementStatus::NonUnitIsolation => {
                    AlgebraicRootBinaryTransformStatus::NonIsolatingImageInterval
                }
                IsolatedRootRefinementStatus::InvalidPolynomial
                | IsolatedRootRefinementStatus::InvalidInterval => {
                    AlgebraicRootBinaryTransformStatus::InvalidTransformedEvidence
                }
                IsolatedRootRefinementStatus::Undecided
                | IsolatedRootRefinementStatus::Refined
                | IsolatedRootRefinementStatus::ExactRoot => {
                    AlgebraicRootBinaryTransformStatus::Undecided
                }
            },
            None,
            refinement.message,
        );
    };

    let mut representation = AlgebraicRootRepresentation {
        constraint_index: left.constraint_index,
        symbol: left.symbol,
        interval_index: left.interval_index,
        polynomial_coefficients,
        interval,
        validation: AlgebraicRootValidationReport {
            status: AlgebraicRootValidationStatus::Valid,
            message: None,
        },
    };
    representation.validation = validate_algebraic_root_representation(&representation, policy);
    if !representation.is_valid() {
        return binary_report(
            operation,
            AlgebraicRootBinaryTransformStatus::InvalidTransformedEvidence,
            Some(representation),
            Some("binary algebraic result evidence did not validate".to_owned()),
        );
    }

    binary_report(
        operation,
        AlgebraicRootBinaryTransformStatus::Transformed,
        Some(representation),
        None,
    )
}

/// Interpolate the eliminant from exact integer samples of the operation-specific resultant and discard a constant carrier.
/// Refused relation, Sylvester or interpolation rows stop the proof
/// before root selection. Equal source polynomials share one cleared row.
fn resultant_polynomial_for_binary_image(
    left_polynomial: &[Real],
    right_polynomial: &[Real],
    operation: AlgebraicRootArithmeticOp,
    resultant_degree: usize,
) -> Result<Vec<Real>, SturmError> {
    let shared_polynomial = left_polynomial == right_polynomial;
    let left_polynomial = sturm_primitive_row(left_polynomial)?.ok_or(SturmError::Undecided)?;
    let right_polynomial: Cow<'_, [Real]> = if shared_polynomial {
        Cow::Borrowed(&left_polynomial)
    } else {
        Cow::Owned(sturm_primitive_row(right_polynomial)?.ok_or(SturmError::Undecided)?)
    };
    let mut samples = reserved_row(resultant_degree + 1)?;
    for sample in 0..=resultant_degree {
        let y = Real::from(sample as i64);
        let right_in_x = match operation {
            AlgebraicRootArithmeticOp::Add => {
                compose_with_signed_unit_linear(&right_polynomial, y, true)
            }
            AlgebraicRootArithmeticOp::Subtract => {
                compose_with_signed_unit_linear(&right_polynomial, -y, false)
            }
            AlgebraicRootArithmeticOp::Multiply => {
                reciprocal_product_polynomial(&right_polynomial, &y)
            }
            AlgebraicRootArithmeticOp::Divide => quotient_product_polynomial(&right_polynomial, &y),
            AlgebraicRootArithmeticOp::Negate => return Err(SturmError::Undecided),
        }?;
        let resultant =
            resultant_exact_rational_polynomials_value(&left_polynomial, &right_in_x, -64)
                .map_err(crate::UnivariateResultantError::image_error)?;
        samples.push(resultant);
    }
    let polynomial =
        interpolate_integer_samples_up_to_scale(&samples)?.ok_or(SturmError::Undecided)?;
    trim_exact_rational_polynomial(polynomial).ok_or(SturmError::Undecided)
}

/// Enclose the binary operation on two operand boxes, using the supplied policy to select product or quotient extrema.
fn binary_image_interval(
    left: &IsolatedRootInterval,
    right: &IsolatedRootInterval,
    operation: AlgebraicRootArithmeticOp,
    policy: PredicatePolicy,
) -> Option<IsolatedRootInterval> {
    let value = match operation {
        AlgebraicRootArithmeticOp::Add => RealInterval {
            lower: left.lower.clone() + right.lower.clone(),
            upper: left.upper.clone() + right.upper.clone(),
        },
        AlgebraicRootArithmeticOp::Subtract => RealInterval {
            lower: left.lower.clone() - right.upper.clone(),
            upper: left.upper.clone() - right.lower.clone(),
        },
        AlgebraicRootArithmeticOp::Multiply => interval_mul(
            &RealInterval {
                lower: left.lower.clone(),
                upper: left.upper.clone(),
            },
            &RealInterval {
                lower: right.lower.clone(),
                upper: right.upper.clone(),
            },
            policy,
        )?,
        AlgebraicRootArithmeticOp::Divide => interval_div(
            &RealInterval {
                lower: left.lower.clone(),
                upper: left.upper.clone(),
            },
            &RealInterval {
                lower: right.lower.clone(),
                upper: right.upper.clone(),
            },
            policy,
        )?,
        AlgebraicRootArithmeticOp::Negate => return None,
    };
    Some(IsolatedRootInterval {
        lower: value.lower,
        upper: value.upper,
        exact_root: None,
        distinct_root_count: 1,
    })
}

/// Promote a singleton range to a point only after strict equality and, when needed, replay of the extrema.
fn certified_binary_point_witness(
    left: &IsolatedRootInterval,
    right: &IsolatedRootInterval,
    image: &IsolatedRootInterval,
    operation: AlgebraicRootArithmeticOp,
    policy: PredicatePolicy,
) -> Option<Real> {
    // An approximate endpoint equality is never sufficient for a witness.
    if compare_reals(&image.lower, &image.upper, PredicatePolicy::STRICT).value()
        != Some(Ordering::Equal)
    {
        return None;
    }
    // Approximate multiplication/division may have selected extrema without
    // certifying the entire image. Replay their construction under STRICT.
    if policy != PredicatePolicy::STRICT
        && matches!(
            operation,
            AlgebraicRootArithmeticOp::Multiply | AlgebraicRootArithmeticOp::Divide
        )
    {
        let strict = binary_image_interval(left, right, operation, PredicatePolicy::STRICT)?;
        (compare_reals(&strict.lower, &strict.upper, PredicatePolicy::STRICT).value()
            == Some(Ordering::Equal))
        .then_some(strict.lower)
    } else {
        Some(image.lower.clone())
    }
}

/// Write xⁿQ(y/x) as ascending coefficients in x for a sampled product image y.
fn reciprocal_product_polynomial(
    right_polynomial: &[Real],
    y: &Real,
) -> Result<Vec<Real>, std::collections::TryReserveError> {
    reversed_ascending_power_products(right_polynomial.iter(), y)
}

/// Write the cross-multiplied relation for x/y as an ascending polynomial in x, up to the common y scale.
fn quotient_product_polynomial(
    right_polynomial: &[Real],
    y: &Real,
) -> Result<Vec<Real>, std::collections::TryReserveError> {
    reversed_ascending_power_products(right_polynomial.iter().rev(), y)
}

/// Multiply successive coefficients by ascending powers of y, then reverse into elimination-variable order.
fn reversed_ascending_power_products<'a>(
    coefficients: impl ExactSizeIterator<Item = &'a Real>,
    y: &Real,
) -> Result<Vec<Real>, std::collections::TryReserveError> {
    let mut result = reserved_row(coefficients.len())?;
    let mut y_power = Real::one();
    for (power, coefficient) in coefficients.enumerate() {
        if power == 0 {
            result.push(coefficient.clone());
        } else {
            y_power *= y.clone();
            result.push(coefficient.clone() * y_power.clone());
        }
    }
    result.reverse();
    Ok(result)
}

/// Substitute c+x or c−x by Horner composition with the indicated linear sign.
fn compose_with_signed_unit_linear(
    polynomial: &[Real],
    constant: Real,
    negative_linear: bool,
) -> Result<Vec<Real>, std::collections::TryReserveError> {
    let Some((leading, lower_coefficients)) = polynomial.split_last() else {
        return Ok(Vec::new());
    };
    let mut result = array_row([leading.clone()])?;
    for coefficient in lower_coefficients.iter().rev() {
        result = multiply_by_signed_unit_linear_factor(&result, constant.clone(), negative_linear)?;
        result[0] = result[0].clone() + coefficient.clone();
    }
    Ok(result)
}

/// Convolve one coefficient row with c+x or c−x for the next Horner step.
fn multiply_by_signed_unit_linear_factor(
    polynomial: &[Real],
    constant: Real,
    negative_linear: bool,
) -> Result<Vec<Real>, std::collections::TryReserveError> {
    let Some((first, coefficients)) = polynomial.split_first() else {
        return Ok(Vec::new());
    };
    let mut result = reserved_row(polynomial.len() + 1)?;
    result.push(first.clone() * constant.clone());
    let mut previous = first;
    for coefficient in coefficients {
        let signed_previous = if negative_linear {
            -previous.clone()
        } else {
            previous.clone()
        };
        result.push(signed_previous + coefficient.clone() * constant.clone());
        previous = coefficient;
    }
    result.push(if negative_linear {
        -previous.clone()
    } else {
        previous.clone()
    });
    Ok(result)
}

/// Order the four exact endpoint products under the caller’s policy to bound all products.
fn interval_mul(
    left: &RealInterval,
    right: &RealInterval,
    policy: PredicatePolicy,
) -> Option<RealInterval> {
    let mut products = [
        left.lower.clone() * right.lower.clone(),
        left.lower.clone() * right.upper.clone(),
        left.upper.clone() * right.lower.clone(),
        left.upper.clone() * right.upper.clone(),
    ];
    sort_reals_with_policy(&mut products, policy)?;
    Some(RealInterval {
        lower: products[0].clone(),
        upper: products[3].clone(),
    })
}

/// Require a divisor enclosure strictly on one side of zero, invert its endpoints and enclose the product.
fn interval_div(
    left: &RealInterval,
    right: &RealInterval,
    policy: PredicatePolicy,
) -> Option<RealInterval> {
    let lower_order = compare_reals(&right.lower, &Real::zero(), policy).value()?;
    let upper_order = compare_reals(&right.upper, &Real::zero(), policy).value()?;
    if lower_order != Ordering::Greater && upper_order != Ordering::Less {
        return None;
    }
    let lower_reciprocal =
        crate::policy_division::reciprocal_after_certified_nonzero(&right.lower).ok()?;
    let upper_reciprocal =
        crate::policy_division::reciprocal_after_certified_nonzero(&right.upper).ok()?;
    let mut reciprocal = [lower_reciprocal, upper_reciprocal];
    sort_reals_with_policy(&mut reciprocal, policy)?;
    interval_mul(
        left,
        &RealInterval {
            lower: reciprocal[0].clone(),
            upper: reciprocal[1].clone(),
        },
        policy,
    )
}

/// Remove powers of the variable from a divisor carrier only when its selected interval excludes zero.
fn remove_certified_divisor_zero_factors(
    polynomial: &mut Cow<'_, [Real]>,
    interval: &IsolatedRootInterval,
) -> usize {
    let count = polynomial
        .iter()
        .take_while(|coefficient| {
            coefficient
                .exact_rational_ref()
                .is_some_and(|q| q.is_zero())
        })
        .count();
    if count == 0
        || count + 1 >= polynomial.len()
        || interval_contains_zero(interval, PredicatePolicy::STRICT) != Some(false)
    {
        return 0;
    }
    // Borrow a suffix for the ordinary path; reuse square-free storage on the
    // oversized path. Original source evidence and interval stay untouched.
    match polynomial {
        Cow::Borrowed(coefficients) => *coefficients = &coefficients[count..],
        Cow::Owned(coefficients) => {
            coefficients.drain(..count);
        }
    }
    count
}

/// Test whether zero lies within both closed interval bounds. An unresolved comparison declines the test.
fn interval_contains_zero(
    interval: &IsolatedRootInterval,
    policy: PredicatePolicy,
) -> Option<bool> {
    let lower = compare_reals(&interval.lower, &Real::zero(), policy).value()?;
    let upper = compare_reals(&interval.upper, &Real::zero(), policy).value()?;
    Some(lower != Ordering::Greater && upper != Ordering::Less)
}

/// Remove high rational zeros and require a nonconstant survivor for the resultant carrier.
fn trim_exact_rational_polynomial(mut polynomial: Vec<Real>) -> Option<Vec<Real>> {
    while polynomial.len() > 1 {
        if polynomial.last()?.exact_rational_ref()?.is_zero() {
            polynomial.pop();
        } else {
            break;
        }
    }
    (polynomial.len() > 1).then_some(polynomial)
}

/// Require at least two power coefficients with rational payloads before independent elimination.
fn has_exact_coefficients(polynomial: &[Real]) -> bool {
    polynomial.len() > 1
        && polynomial
            .iter()
            .all(|coefficient| coefficient.exact_rational_ref().is_some())
}

/// Retain the operation and selected output unless the enclosing work scope stopped publication.
fn binary_report(
    operation: AlgebraicRootArithmeticOp,
    mut status: AlgebraicRootBinaryTransformStatus,
    mut representation: Option<AlgebraicRootRepresentation>,
    mut message: Option<String>,
) -> AlgebraicRootBinaryTransformReport {
    if let Some(error) = crate::work_budget::exhaustion() {
        status = AlgebraicRootBinaryTransformStatus::BudgetExhausted;
        representation = None;
        message = Some(error.to_string());
    }
    AlgebraicRootBinaryTransformReport {
        operation,
        status,
        representation,
        message,
    }
}

#[cfg(test)]
#[path = "algebraic_binary/zero_factor_tests.rs"]
mod zero_factor_tests;

#[cfg(test)]
mod tests;
