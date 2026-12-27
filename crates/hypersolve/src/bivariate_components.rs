//! Exact common components of two-equation bivariate systems.
//!
//! Discovery proposes common factors. Exact division removes accepted
//! factors from both equations. Consumers receive their supports and the
//! residual equations for further solving.

use hyperreal::Real;
use std::collections::TryReserveError;

use crate::integer_interpolation::reserved_row;
use crate::root_isolation::{SturmError, copy_row, square_free_for_proof};

use crate::bivariate_arithmetic::{
    bivariate_outer_product, bivariate_storage_bidegree_sum, divide_bivariate_system_component,
};
use crate::classification::{Classification, UncertaintyReason};
use crate::curve_resultant::*;

/// Common components of a two-equation bivariate system and its residual.
pub struct BivariateSystemComponents {
    /// Product of the extracted support equations, if any. Factors can retain multiplicity.
    pub support: Option<BivariatePolynomial>,
    /// The system after exact division by every extracted component.
    pub residual_equations: [BivariatePolynomial; 2],
}

/// The bivariate support `denominator(t)*u - numerator(t)` of a rational
/// component `u = numerator(t)/denominator(t)` on the retained parameter `t`.
/// An empty coefficient slice gives `Ok(None)`. With the first parameter
/// retained, pad unequal powers with zeros. With the second retained,
/// preserve both row lengths. A refused table or row returns an error.
/// The caller must still enforce the denominator and domain guards.
pub fn rational_parameter_component_support(
    retained_parameter: CurveResultantParameter,
    numerator: &[Real],
    denominator: &[Real],
) -> Result<Option<BivariatePolynomial>, TryReserveError> {
    if numerator.is_empty() || denominator.is_empty() {
        return Ok(None);
    }
    let support = match retained_parameter {
        CurveResultantParameter::First => {
            let count = numerator.len().max(denominator.len());
            let mut rows = reserved_row(count)?;
            for power in 0..count {
                let mut row = reserved_row(2)?;
                row.push(-numerator.get(power).cloned().unwrap_or_else(Real::zero));
                row.push(denominator.get(power).cloned().unwrap_or_else(Real::zero));
                rows.push(row);
            }
            rows
        }
        CurveResultantParameter::Second => {
            let mut rows = reserved_row(2)?;
            let mut constant = reserved_row(numerator.len())?;
            constant.extend(numerator.iter().map(|coefficient| -coefficient));
            rows.push(constant);
            rows.push(copy_row(denominator)?);
            rows
        }
    };
    Ok(Some(BivariatePolynomial::new(support)))
}

/// Common components fixed on one parameter axis.
pub struct BivariateAxisComponents {
    /// One support equation per extracted axis. Keep the full factor when square-free reduction declines.
    pub supports: Vec<BivariatePolynomial>,
    /// The system after exact division by those fibers.
    pub residual_equations: [BivariatePolynomial; 2],
}

/// Extracts exact common fibers before the generic component solver.
///
/// A component fixed on one parameter axis is not finite over that axis, so a
/// lifted subresultant need not publish it. Hypersolve's axis-content report
/// discovers those factors; exact division here remains the authorization for
/// saturation. Square-free reduction keeps one copy of each geometric fiber
/// whenever strict exact arithmetic can prove it. An ordinary decline
/// retains the full factor. Storage refusal during reduction, lifting
/// or division and exhausted work stop before publishing any support.
pub fn extract_bivariate_axis_components(
    equations: &[BivariatePolynomial; 2],
) -> Classification<Option<BivariateAxisComponents>> {
    let report = extract_bivariate_polynomial_system_axis_factors(&equations[0], &equations[1]);
    if report.status != BivariatePolynomialAxisFactorStatus::Reduced {
        return match report.status {
            BivariatePolynomialAxisFactorStatus::StorageUnavailable => {
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            }
            BivariatePolynomialAxisFactorStatus::BudgetExhausted => {
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            }
            BivariatePolynomialAxisFactorStatus::ZeroSystem => {
                Classification::Uncertain(UncertaintyReason::Boundary)
            }
            BivariatePolynomialAxisFactorStatus::Primitive
            | BivariatePolynomialAxisFactorStatus::UnsupportedCoefficient
            | BivariatePolynomialAxisFactorStatus::DivisionFailed => Classification::Decided(None),
            BivariatePolynomialAxisFactorStatus::Reduced => unreachable!(),
        };
    }

    let mut residual = None;
    let Ok(mut supports) = reserved_row(2) else {
        return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
    };
    for (factor, axis) in [
        (
            report.first_parameter_factor,
            CurveResultantParameter::First,
        ),
        (
            report.second_parameter_factor,
            CurveResultantParameter::Second,
        ),
    ] {
        if factor.len() <= 1 {
            continue;
        }
        let Ok(input) = copy_row(&factor) else {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        };
        let square_free = square_free_for_proof(input, crate::PredicatePolicy::STRICT);
        if crate::work_budget::exhaustion().is_some() {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        if matches!(square_free, Err(SturmError::StorageUnavailable)) {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        }
        let lift = |coefficients: &[Real]| match axis {
            CurveResultantParameter::First => bivariate_outer_product(coefficients, &[Real::one()]),
            CurveResultantParameter::Second => {
                bivariate_outer_product(&[Real::one()], coefficients)
            }
        };
        let Ok(support) = lift(square_free.as_deref().unwrap_or(&factor)) else {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        };
        let Ok(division_support) = lift(&factor) else {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        };
        let Some(reduced) = crate::decided!(divide_bivariate_system_component(
            residual.as_ref().unwrap_or(equations),
            &division_support
        )) else {
            return Classification::Uncertain(UncertaintyReason::Boundary);
        };
        supports.push(support);
        residual = Some(reduced);
    }
    let Some(residual_equations) = residual else {
        return Classification::Uncertain(UncertaintyReason::Boundary);
    };
    Classification::Decided(Some(BivariateAxisComponents {
        supports,
        residual_equations,
    }))
}

/// Remove common axis fibers first, then try both retained axes for a
/// rational or implicit component. Each accepted generic factor must divide
/// both equations exactly and lower the combined stored bidegree. Accumulate
/// the removed supports so the consumer can replay them alongside the residual.
/// Discovery can stop with a partial factorization. In particular, once a
/// support is retained, a declined further extraction can leave an unresolved
/// component in the residual. A successful report alone does not certify that
/// the residual has dimension zero or that the support product is square-free.
/// A refused support, quotient or product grid returns storage uncertainty
/// even if earlier factors were removed. Work exhaustion also stops extraction.
pub fn extract_bivariate_system_components(
    mut residual_equations: [BivariatePolynomial; 2],
    config: CurveIntersectionResultantConfig,
) -> Classification<BivariateSystemComponents> {
    let mut support: Option<BivariatePolynomial> = None;
    loop {
        match extract_bivariate_axis_components(&residual_equations) {
            Classification::Decided(Some(axis)) => {
                for component in axis.supports {
                    let Ok(merged) = merge_parameter_component_support(support, Some(component))
                    else {
                        return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
                    };
                    support = merged;
                }
                residual_equations = axis.residual_equations;
                continue;
            }
            Classification::Decided(None) => {}
            Classification::Uncertain(reason) => {
                return Classification::Uncertain(reason);
            }
        }
        let previous_degree = residual_equations
            .iter()
            .map(bivariate_storage_bidegree_sum)
            .sum::<usize>();
        let mut next = None;
        let mut blocker = None;
        for retained_parameter in [
            CurveResultantParameter::First,
            CurveResultantParameter::Second,
        ] {
            let report = parameter_component_bivariate_polynomial_system_complete(
                &residual_equations[0],
                &residual_equations[1],
                retained_parameter,
                config,
            );
            let component = match report.status {
                BivariatePolynomialComponentStatus::StorageUnavailable => {
                    return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
                }
                BivariatePolynomialComponentStatus::BudgetExhausted => {
                    return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
                }
                BivariatePolynomialComponentStatus::Rational => {
                    let Ok(component) = rational_parameter_component_support(
                        retained_parameter,
                        &report.numerator_coefficients,
                        &report.denominator_coefficients,
                    ) else {
                        return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
                    };
                    component
                }
                BivariatePolynomialComponentStatus::Implicit => report.implicit_component,
                BivariatePolynomialComponentStatus::UndecidedCoefficient => {
                    if support.is_none() {
                        blocker = Some(UncertaintyReason::RealSign);
                    }
                    continue;
                }
                BivariatePolynomialComponentStatus::EmptyEquation
                | BivariatePolynomialComponentStatus::UnsupportedLiftedDegree
                | BivariatePolynomialComponentStatus::DegreeBoundExceeded
                | BivariatePolynomialComponentStatus::DeterminantError
                | BivariatePolynomialComponentStatus::InterpolationFailed => {
                    if support.is_none() {
                        blocker = Some(UncertaintyReason::Boundary);
                    }
                    continue;
                }
                BivariatePolynomialComponentStatus::NoSupportedComponent
                | BivariatePolynomialComponentStatus::DivisionFailed => continue,
            };
            let Some(component) = component else {
                if support.is_none() {
                    blocker = Some(UncertaintyReason::Boundary);
                }
                continue;
            };
            let Some(reduced) = crate::decided!(divide_bivariate_system_component(
                &residual_equations,
                &component
            )) else {
                if support.is_none() {
                    blocker = Some(UncertaintyReason::Boundary);
                }
                continue;
            };
            next = Some((component, reduced));
            break;
        }
        let Some((component, reduced)) = next else {
            return if let Some(reason) = blocker {
                Classification::Uncertain(reason)
            } else {
                Classification::Decided(BivariateSystemComponents {
                    support,
                    residual_equations,
                })
            };
        };
        let next_degree = reduced
            .iter()
            .map(bivariate_storage_bidegree_sum)
            .sum::<usize>();
        if next_degree >= previous_degree {
            return Classification::Uncertain(UncertaintyReason::Boundary);
        }
        let Ok(merged) = merge_parameter_component_support(support, Some(component)) else {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        };
        support = merged;
        residual_equations = reduced;
    }
}

/// Form an equation for the union of the two zero sets. Multiplying both
/// equations preserves their factors, including duplicates. A missing input
/// contributes no component. Move a lone support without copying.
/// A refused product grid returns an error instead of either input.
pub fn merge_parameter_component_support(
    first: Option<BivariatePolynomial>,
    second: Option<BivariatePolynomial>,
) -> Result<Option<BivariatePolynomial>, TryReserveError> {
    match (first, second) {
        (Some(first), Some(second)) => first.product(&second).map(Some),
        (Some(support), None) | (None, Some(support)) => Ok(Some(support)),
        (None, None) => Ok(None),
    }
}

/// Keeps the configured component extractor as the hot schedule without
/// allowing its degree budget to discard an exact positive-dimensional path.
#[inline]
pub fn parameter_component_bivariate_polynomial_system_complete(
    first_equation: &BivariatePolynomial,
    second_equation: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    config: CurveIntersectionResultantConfig,
) -> BivariatePolynomialComponentReport {
    let report = parameter_component_bivariate_polynomial_system(
        first_equation,
        second_equation,
        retained_parameter,
        config,
    );
    if report.status != BivariatePolynomialComponentStatus::DegreeBoundExceeded
        || config.max_resultant_degree == usize::MAX
    {
        return report;
    }
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::record(
        "hypersolve",
        "bivariate-component",
        "unbounded-cold-continuation",
    );
    parameter_component_bivariate_polynomial_system(
        first_equation,
        second_equation,
        retained_parameter,
        CurveIntersectionResultantConfig {
            max_resultant_degree: usize::MAX,
            ..config
        },
    )
}
