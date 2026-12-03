//! Selected roots retain every coefficient's original point query.

use super::*;
use crate::bezier_offset::PointFormSource2;
use crate::selected_field::{self as field, FieldError, Value};
use crate::{CurvePointDefinition2, CurvePointRationalForm2};

/// Evaluate every coefficient query in source order, including trailing zeros,
/// and embed all values in a common selected field. An empty equation cannot
/// define a point. Original denominator guards are checked before selection.
fn coefficient_values(
    coefficients: &[CurvePointRationalForm2],
    policy: &CurveContext,
) -> field::Result<Vec<Value>> {
    let mut values: Vec<Value> = Vec::new();
    for coefficient in coefficients {
        // Even a zero or trailing coefficient retains its original pole guard.
        let value = crate::bezier_offset::selected_field_query(
            &PointFormSource2::new(
                coefficient.source().clone(),
                coefficient.numerator().clone(),
                coefficient.denominator().clone(),
            ),
            policy,
        )?;
        if let Some(first) = values.first() {
            let join = field::decided(first.field().joined_with(value.field(), policy)?)?;
            values = values
                .iter()
                .map(|value| join.embed(value))
                .collect::<Result<_, _>>()?;
            values.push(join.embed(&value)?);
        } else {
            values.push(value);
        }
    }
    if values.is_empty() {
        return Err(FieldError::ZeroPolynomial);
    }
    Ok(values)
}

/// Select a zero of a nonempty, aligned coefficient vector. An interval requires
/// one distinct interior root. A supplied exact scalar must equal both bounds
/// and satisfy the nonzero polynomial in the common field.
fn selected_root(
    coefficients: Vec<Value>,
    root: &IsolatedRootInterval,
    policy: &CurveContext,
) -> field::Result<Value> {
    let parent = coefficients[0].field().clone();
    let Some(exact) = &root.exact_root else {
        let selected = field::decided(parent.select(
            coefficients,
            root.lower.clone(),
            root.upper.clone(),
            policy,
        )?)?;
        return Ok(selected.generator()?);
    };
    for boundary in [&root.lower, &root.upper] {
        match crate::classify::compare_reals(boundary, exact, policy) {
            Some(Ordering::Equal) => {}
            Some(_) => return Err(FieldError::InvalidSelector),
            None => return Err(FieldError::Uncertain(UncertaintyReason::Ordering)),
        }
    }
    let mut nonzero = false;
    for coefficient in &coefficients {
        nonzero |= field::decided(coefficient.sign(policy)?)? != hyperreal::RealSign::Zero;
    }
    if !nonzero {
        return Err(FieldError::ZeroPolynomial);
    }
    if field::decided(
        parent
            .evaluate_polynomial(&coefficients, exact)?
            .sign(policy)?,
    )? != hyperreal::RealSign::Zero
    {
        return Err(FieldError::NoRoot);
    }
    Ok(parent.constant(exact.clone())?)
}

impl PolynomialPoint2 {
    /// Construct (z, 0) using strict coefficient and selector decisions. Store the
    /// original equations and a checked singleton count for replay. Construction
    /// reports invalid selectors separately from undecided or exhausted field operations.
    pub(crate) fn from_selected_root(
        coefficients: Vec<CurvePointRationalForm2>,
        root: IsolatedRootInterval,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurvePoint2> {
        let strict = policy.strict_counterpart();
        let result = field::finish(|| {
            let value = selected_root(coefficient_values(&coefficients, &strict)?, &root, &strict)?;
            let zero = value.field().constant(Real::zero())?;
            Ok(Self::from_joint_values(
                CurvePointDefinition2::SelectedPolynomialRoot {
                    coefficients,
                    root: IsolatedRootInterval {
                        distinct_root_count: 1,
                        ..root
                    },
                },
                [value, zero],
            ))
        });
        ExactCurveError::decided(
            CurveOperation2::Construction,
            result.map_err(|cause| {
                ExactCurveError::invalid(
                    CurveOperation2::Construction,
                    crate::CurveFamily2::ImplicitPolynomial,
                    cause,
                )
            })?,
        )
    }
}

impl PolynomialPoint2 {
    /// Isolate distinct roots on an increasing closed chart. An identically
    /// zero substitution returns `None` for the incidence owner to handle as
    /// a component. A valid chart with no roots returns an empty point list.
    /// Depth or shared work exhaustion propagates before publishing candidates.
    pub(crate) fn selected_root_candidates(
        coefficients: Vec<CurvePointRationalForm2>,
        domain: [Real; 2],
        config: hypersolve::AlgebraicFiberRootIsolationConfig,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<Vec<CurvePoint2>>> {
        let strict = policy.strict_counterpart();
        let result = field::finish(|| {
            let values = if coefficients.is_empty() {
                // An empty substitution is the zero polynomial. Its domain
                // must pass the same isolator check as an explicit zero.
                vec![crate::bezier_offset::selected_field_bezier(
                    &BezierParameter2::Exact(Real::zero()),
                    &strict,
                )?]
            } else {
                coefficient_values(&coefficients, &strict)?
            };
            let mut context = hypersolve::selected_polynomial_field::SelectedPolynomialContext {
                field: values[0].field().clone(),
                policy: &strict,
            };
            let report = hypersolve::isolate_ordered_field_polynomial_roots_complete_with_config(
                values.clone(),
                &domain[0],
                &domain[1],
                hypersolve::OrderedFieldRootIsolationConfig {
                    max_subdivision_depth: config.max_subdivision_depth,
                    refinement_steps: config.refinement_steps,
                },
                &mut context,
            )?;
            use hypersolve::OrderedFieldRootIsolationStatus as Status;
            match report.status {
                Status::Isolated => {}
                Status::IdenticallyZero => return Ok(None),
                Status::BudgetExhausted => {
                    return Err(FieldError::Uncertain(UncertaintyReason::BudgetExhausted));
                }
                Status::InvalidInterval => return Err(FieldError::InvalidSelector),
                Status::CompleteFallbackRequired => {
                    return Err(FieldError::Uncertain(UncertaintyReason::Unsupported));
                }
            }
            let points = report
                .intervals
                .into_iter()
                .map(|root| {
                    let value = selected_root(values.clone(), &root, &strict)?;
                    let zero = value.field().constant(Real::zero())?;
                    Ok(Self::from_joint_values(
                        CurvePointDefinition2::SelectedPolynomialRoot {
                            coefficients: coefficients.clone(),
                            root,
                        },
                        [value, zero],
                    ))
                })
                .collect::<field::Result<Vec<_>>>()?;
            Ok(Some(points))
        });
        ExactCurveError::decided(
            CurveOperation2::Intersection,
            result.map_err(|cause| {
                ExactCurveError::invalid(
                    CurveOperation2::Intersection,
                    crate::CurveFamily2::ImplicitPolynomial,
                    cause,
                )
            })?,
        )
    }
}

/// Admission of zero equations as incidence components on finite charts.
#[cfg(test)]
mod tests {
    use super::*;

    /// Both encodings of the zero equation describe the whole chart only
    /// after its bounds have passed the ordered-field isolator's domain check.
    #[test]
    fn zero_substitutions_require_an_ordered_chart() {
        let point: CurvePoint2 = Point2::new(Real::zero(), Real::zero()).into();
        let zero = point
            .rational_form(
                BivariatePolynomial::new(vec![vec![Real::zero()]]),
                BivariatePolynomial::new(vec![vec![Real::one()]]),
            )
            .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for coefficients in [vec![zero.clone()], vec![]] {
                let roots = |bounds: [i32; 2]| {
                    PolynomialPoint2::selected_root_candidates(
                        coefficients.clone(),
                        bounds.map(Real::from),
                        Default::default(),
                        &policy,
                    )
                };
                assert!(roots([0, 1]).unwrap().is_none());
                for bounds in [[1, 0], [1, 1]] {
                    assert!(
                        matches!(
                            roots(bounds),
                            Err(ExactCurveError::Invalid {
                                operation: CurveOperation2::Intersection,
                                cause: CurveError::InvalidBezierAlgebraicParameter,
                                ..
                            })
                        ),
                        "bounds {bounds:?}, coefficient count {}",
                        coefficients.len()
                    );
                }
            }
        }
    }
}
