//! Exact common components of two-equation bivariate systems.
//!
//! Discovery proposes common factors. Exact division removes accepted
//! factors from both equations. Consumers receive their supports and the
//! residual equations for further solving.

use hyperreal::Real;

use crate::bivariate_arithmetic::{
    bivariate_multiply, bivariate_outer_product, bivariate_storage_bidegree_sum,
    divide_bivariate_system_component,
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
/// Both coefficient slices must be nonempty. The resulting equation does not
/// enforce a nonzero denominator or a parameter domain. The caller retains those guards.
pub fn rational_parameter_component_support(
    retained_parameter: CurveResultantParameter,
    numerator: &[Real],
    denominator: &[Real],
) -> Option<BivariatePolynomial> {
    if numerator.is_empty() || denominator.is_empty() {
        return None;
    }
    let support = match retained_parameter {
        // lifted = numerator(retained) / denominator(retained)
        CurveResultantParameter::First => {
            let count = numerator.len().max(denominator.len());
            (0..count)
                .map(|power| {
                    vec![
                        -numerator.get(power).cloned().unwrap_or_else(Real::zero),
                        denominator.get(power).cloned().unwrap_or_else(Real::zero),
                    ]
                })
                .collect()
        }
        CurveResultantParameter::Second => vec![
            numerator.iter().map(|coefficient| -coefficient).collect(),
            denominator.to_vec(),
        ],
    };
    Some(BivariatePolynomial::new(support))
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
/// whenever strict exact arithmetic can prove it. A refused grid
/// for either the support or the full divisor returns storage
/// uncertainty before attempting division.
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

    let mut residual = equations.clone();
    let mut supports = Vec::with_capacity(2);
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
        let square_free = crate::square_free_part(factor.clone(), crate::PredicatePolicy::STRICT)
            .unwrap_or_else(|| factor.clone());
        let lift = |coefficients: &[Real]| match axis {
            CurveResultantParameter::First => bivariate_outer_product(coefficients, &[Real::one()]),
            CurveResultantParameter::Second => {
                bivariate_outer_product(&[Real::one()], coefficients)
            }
        };
        let Ok(support) = lift(&square_free) else {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        };
        let Ok(division_support) = lift(&factor) else {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        };
        let Some(reduced) = divide_bivariate_system_component(&residual, &division_support) else {
            return Classification::Uncertain(UncertaintyReason::Boundary);
        };
        supports.push(support);
        residual = reduced;
    }
    if supports.is_empty() {
        return Classification::Uncertain(UncertaintyReason::Boundary);
    }
    Classification::Decided(Some(BivariateAxisComponents {
        supports,
        residual_equations: residual,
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
pub fn extract_bivariate_system_components(
    mut residual_equations: [BivariatePolynomial; 2],
    config: CurveIntersectionResultantConfig,
) -> Classification<BivariateSystemComponents> {
    let mut support: Option<BivariatePolynomial> = None;
    loop {
        match extract_bivariate_axis_components(&residual_equations) {
            Classification::Decided(Some(axis)) => {
                for component in axis.supports {
                    support = Some(match support {
                        Some(support) => bivariate_multiply(&support, &component),
                        None => component,
                    });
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
                    rational_parameter_component_support(
                        retained_parameter,
                        &report.numerator_coefficients,
                        &report.denominator_coefficients,
                    )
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
            let Some(reduced) = divide_bivariate_system_component(&residual_equations, &component)
            else {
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
        support = Some(match support {
            Some(support) => bivariate_multiply(&support, &component),
            None => component,
        });
        residual_equations = reduced;
    }
}

/// Form an equation for the union of the two zero sets. Multiplying both
/// equations preserves their factors, including duplicates. A missing input
/// contributes no component.
pub fn merge_parameter_component_support(
    first: Option<BivariatePolynomial>,
    second: Option<BivariatePolynomial>,
) -> Option<BivariatePolynomial> {
    match (first, second) {
        (Some(first), Some(second)) => Some(bivariate_multiply(&first, &second)),
        (Some(support), None) | (None, Some(support)) => Some(support),
        (None, None) => None,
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
