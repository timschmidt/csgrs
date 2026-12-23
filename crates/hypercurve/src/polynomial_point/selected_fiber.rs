//! Fibers over retained query parameters share the selected-field solver.

use super::*;
use crate::selected_field::{self as field, FieldError, Value};
use hypersolve::OrderedFieldRootIsolationStatus;
use hypersolve::selected_polynomial_field::SelectedPolynomialContext;

/// Runs a selected-field operation with the supplied geometric operation in its diagnostics.
/// Shared exhaustion takes precedence when the field call returns. Invalid inputs are
/// attributed to the implicit polynomial family and undecided results retain their reason.
pub(super) fn resolve<T>(
    kind: CurveOperation2,
    operation: impl FnOnce() -> field::Result<T>,
) -> ExactCurveResult<T> {
    ExactCurveError::decided(
        kind,
        field::finish(operation).map_err(|cause| {
            ExactCurveError::invalid(kind, crate::CurveFamily2::ImplicitPolynomial, cause)
        })?,
    )
}

/// Evaluates the original abscissa recipe, including its pole guard, in its selected field.
/// Returns that abscissa and the coefficients of the ordinate polynomial in ascending order.
/// A parameter without a polynomial query cannot be specialized through this route.
pub(super) fn coefficients(
    equation: &BivariatePolynomial,
    parameter: &CurveParameter2,
    policy: &CurveContext,
) -> field::Result<(Value, Vec<Value>)> {
    let query = field::decided(field::available(parameter.as_polynomial_query())?.checked_query())?;
    // Re-evaluate the original recipe, including its denominator. The stored
    // enclosure and a serialized singleton flag are not selection evidence.
    let x = crate::bezier_offset::selected_field_query(&query, policy)?;
    let degree = equation
        .coefficients
        .iter()
        .map(Vec::len)
        .max()
        .unwrap_or(0);
    let coefficients = (0..degree)
        .map(|power| {
            let coefficients = equation
                .coefficients
                .iter()
                .map(|row| row.get(power).cloned().unwrap_or_else(Real::zero))
                .collect::<Vec<_>>();
            field::polynomial(&coefficients, &x)
        })
        .collect::<field::Result<Vec<_>>>()?;
    Ok((x, coefficients))
}

impl PolynomialPoint2 {
    /// Isolates the distinct ordinates over one selected query in a closed, increasing range.
    /// Strict decisions preserve the abscissa field across Sturm counting. The supplied limits
    /// govern subdivision depth and refinement. A zero fiber or invalid selector is invalid
    /// for this finite root list. A declined solver route and exhaustion retain distinct reasons.
    pub(crate) fn query_fiber_roots(
        equation: &BivariatePolynomial,
        parameter: &CurveParameter2,
        domain: &[Real; 2],
        config: hypersolve::AlgebraicFiberRootIsolationConfig,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<IsolatedRootInterval>> {
        let strict = policy.strict_counterpart();
        resolve(CurveOperation2::Evaluation, || {
            let (x, coefficients) = coefficients(equation, parameter, &strict)?;
            let mut context = SelectedPolynomialContext {
                field: x.field().clone(),
                policy: &strict,
            };
            let report = hypersolve::isolate_ordered_field_polynomial_roots_complete_with_config(
                coefficients,
                &domain[0],
                &domain[1],
                hypersolve::OrderedFieldRootIsolationConfig {
                    max_subdivision_depth: config.max_subdivision_depth,
                    refinement_steps: config.refinement_steps,
                },
                &mut context,
            )?;
            match report.status {
                OrderedFieldRootIsolationStatus::Isolated => Ok(report.intervals),
                OrderedFieldRootIsolationStatus::BudgetExhausted => {
                    Err(FieldError::Uncertain(UncertaintyReason::BudgetExhausted))
                }
                OrderedFieldRootIsolationStatus::InvalidInterval => {
                    Err(FieldError::InvalidSelector)
                }
                OrderedFieldRootIsolationStatus::IdenticallyZero => Err(FieldError::ZeroPolynomial),
                OrderedFieldRootIsolationStatus::CompleteFallbackRequired => {
                    Err(FieldError::Uncertain(UncertaintyReason::Unsupported))
                }
            }
        })
    }

    /// Reconstructs each requested fiber point with its original equation and base parameter.
    /// Bézier parameters use native fiber construction. Over a selected query, exact ordinates
    /// must equal both bounds and satisfy the specialized nonzero equation. Other selectors
    /// must isolate one distinct root, which is adjoined to the abscissa field. The supplied
    /// count flag does not certify either case. Any failure aborts the entire list.
    pub(crate) fn from_parameter_fiber(
        equation: BivariatePolynomial,
        parameter: CurveParameter2,
        roots: &[IsolatedRootInterval],
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<CurvePoint2>> {
        if let Some(base) = parameter.as_bezier_parameter() {
            return Self::from_fiber(equation, base.clone(), roots);
        }
        let strict = policy.strict_counterpart();
        resolve(CurveOperation2::Construction, || {
            let (x, coefficients) = coefficients(&equation, &parameter, &strict)?;
            let parent = x.field();
            // A zero fiber is not a singleton even with a claimed exact root.
            let mut nonzero = false;
            for coefficient in &coefficients {
                nonzero |= field::decided(coefficient.sign(&strict)?)? != hyperreal::RealSign::Zero;
            }
            if !nonzero {
                return Err(FieldError::ZeroPolynomial);
            }
            roots
                .iter()
                .map(|root| {
                    let values = if let Some(exact) = &root.exact_root {
                        for endpoint in [&root.lower, &root.upper] {
                            match crate::classify::compare_reals(endpoint, exact, &strict) {
                                Some(Ordering::Equal) => {}
                                Some(_) => return Err(FieldError::InvalidSelector),
                                None => {
                                    return Err(FieldError::Uncertain(
                                        UncertaintyReason::Predicate,
                                    ));
                                }
                            }
                        }
                        let y = parent.constant(exact.clone())?;
                        let point = [x.clone(), y];
                        if field::decided(field::bivariate(&equation, &point)?.sign(&strict)?)?
                            != hyperreal::RealSign::Zero
                        {
                            return Err(FieldError::NoRoot);
                        }
                        point
                    } else {
                        let selected = field::decided(parent.select(
                            coefficients.clone(),
                            root.lower.clone(),
                            root.upper.clone(),
                            &strict,
                        )?)?;
                        [selected.lift(&x)?, selected.generator()?]
                    };
                    Ok(Self::from_joint_values(
                        crate::CurvePointDefinition2::PolynomialFiber {
                            equation: equation.clone(),
                            parameter: parameter.clone(),
                            root: IsolatedRootInterval {
                                distinct_root_count: 1,
                                ..root.clone()
                            },
                        },
                        values,
                    ))
                })
                .collect()
        })
    }
}
