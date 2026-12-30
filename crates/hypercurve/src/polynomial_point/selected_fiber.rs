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
    let coefficients = field::fiber_coefficients(equation, &x)?;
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
    /// Native Bézier parameters require a count of one before the refiner
    /// checks each selector. Over a selected query, exact ordinates
    /// must equal both bounds and satisfy the specialized nonzero equation. Other selectors
    /// must have increasing nonroot bounds around one distinct root,
    /// which is adjoined to the abscissa field. A query ignores the supplied
    /// count. Any failure aborts the entire list,
    /// including a refused output row, selector polynomial or retained equation.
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
            field::decided(crate::storage::collect_exact(roots.iter().map(
                |root| -> field::Result<_> {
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
                            field::decided(crate::storage::copy(&coefficients))?,
                            root.lower.clone(),
                            root.upper.clone(),
                            &strict,
                        )?)?;
                        [selected.lift(&x)?, selected.generator()?]
                    };
                    Self::from_joint_values(
                        crate::CurvePointDefinition2::PolynomialFiber {
                            equation: field::decided(crate::storage::copy_bivariate(&equation))?,
                            parameter: parameter.clone(),
                            root: IsolatedRootInterval {
                                distinct_root_count: 1,
                                ..root.clone()
                            },
                        },
                        values,
                    )
                },
            ))?)
        })
    }
}

/// Test retained selected abscissas independently of the native Bézier path.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::storage::{interrupt_workspace_for as interrupt, refuse_workspace_for as refuse};
    use crate::test_support::{
        assert_same_point, assert_storage_blocker, bivariate as p, check_rational_dispatch, point,
        ratio,
    };

    /// The ragged equation y²−2x specializes at x = 1/2 to y²−1.
    /// Select −1 by interval and +1 by value. Neither supplied count
    /// is evidence, and losing the second equation must drop both points.
    #[test]
    fn selected_fiber_candidate_rows() {
        let base: CurvePoint2 = point(1, 2).into();
        let parameter = base
            .rational_form(p(&[&[1]]), p(&[&[2]]))
            .unwrap()
            .parameter()
            .unwrap();
        assert!(parameter.as_polynomial_query().is_some());
        let eq = p(&[&[0, 0, 1, 0], &[-2], &[], &[], &[]]);
        let selectors = [
            IsolatedRootInterval {
                lower: (-2).into(),
                upper: 0.into(),
                exact_root: None,
                distinct_root_count: 7,
            },
            IsolatedRootInterval {
                lower: 1.into(),
                upper: 1.into(),
                exact_root: Some(1.into()),
                distinct_root_count: 9,
            },
        ];
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let run = || {
                PolynomialPoint2::from_parameter_fiber(
                    eq.clone(),
                    parameter.clone(),
                    &selectors,
                    &policy,
                )
            };
            let denied = |result| assert_storage_blocker(result, CurveOperation2::Construction);
            denied(refuse::<Real, _>(5, run));
            denied(refuse::<CurvePoint2, _>(2, run));
            for skip in 0..2 {
                denied(interrupt::<Value, _>(4, skip, None, run));
                denied(interrupt::<Vec<Real>, _>(5, skip, None, run));
            }
            let roots = || {
                PolynomialPoint2::query_fiber_roots(
                    &eq,
                    &parameter,
                    &[(-2).into(), 2.into()],
                    Default::default(),
                    &policy,
                )
            };
            assert_storage_blocker(refuse::<Value, _>(4, roots), CurveOperation2::Evaluation);
            assert_eq!(roots().unwrap().len(), 2);
            let points = check_rational_dispatch((15, 15), || {
                crate::evaluate_under(policy.predicate_policy(), run)
            })
            .certified()
            .unwrap()
            .unwrap();
            assert_eq!(points.len(), 2);
            for (value, y) in points.iter().zip([-1, 1]) {
                let expected = Point2::new(ratio(1, 2), y.into()).into();
                assert_same_point(value, &expected, &policy);
                let definition = value.definition().unwrap();
                let crate::CurvePointDefinition2::PolynomialFiber { equation, root, .. } =
                    &definition
                else {
                    unreachable!()
                };
                assert_eq!(equation, &eq);
                assert_eq!(root.distinct_root_count, 1);
                assert_same_point(&definition.into_point().unwrap(), &expected, &policy);
            }
            let mut wrong = selectors.clone();
            wrong[1].lower = Real::zero();
            assert!(matches!(
                PolynomialPoint2::from_parameter_fiber(
                    eq.clone(),
                    parameter.clone(),
                    &wrong,
                    &policy
                ),
                Err(ExactCurveError::Invalid {
                    operation: CurveOperation2::Construction,
                    cause: CurveError::InvalidBezierAlgebraicParameter,
                    ..
                })
            ));
        }
    }

    /// For y(y−1) at x = 2 the interval (−1, 1) isolates zero in
    /// its interior but has a root at its upper bound. Neither base
    /// admits it. On (−1, 1/2) only the native selector requires its
    /// supplied count to agree with the independently checked singleton.
    #[test]
    fn fiber_selector_counts_and_boundary_roots() {
        use crate::CurvePointDefinition2::PolynomialFiber;
        let base: CurvePoint2 = point(2, 3).into();
        let query = base
            .rational_form(p(&[&[], &[1]]), p(&[&[1]]))
            .unwrap()
            .parameter()
            .unwrap();
        assert!(query.as_polynomial_query().is_some());
        for parameter in [CurveParameter2::from(Real::from(2)), query] {
            let native = parameter.as_bezier_parameter().is_some();
            let replay = |upper, count| {
                PolynomialFiber {
                    equation: p(&[&[0, -1, 1]]),
                    parameter: parameter.clone(),
                    root: IsolatedRootInterval {
                        lower: (-1).into(),
                        upper,
                        exact_root: None,
                        distinct_root_count: count,
                    },
                }
                .into_point()
            };
            let invalid = |result| {
                assert!(matches!(
                    result,
                    Err(ExactCurveError::Invalid {
                        operation: CurveOperation2::Construction,
                        cause: CurveError::InvalidBezierAlgebraicParameter,
                        ..
                    })
                ))
            };
            invalid(replay(Real::one(), 1));
            invalid(replay(Real::from(2), 1));
            let wrong = replay(ratio(1, 2), 2);
            let point_on_fiber = if native {
                invalid(wrong);
                replay(ratio(1, 2), 1).unwrap()
            } else {
                wrong.unwrap()
            };
            let expected = point(2, 0).into();
            assert_same_point(&point_on_fiber, &expected, &CurveContext::STRICT);
            let definition = point_on_fiber.definition().unwrap();
            let PolynomialFiber { root, .. } = &definition else {
                panic!("fiber recipe lost")
            };
            assert_eq!(root.distinct_root_count, 1);
            assert_same_point(
                &definition.into_point().unwrap(),
                &expected,
                &CurveContext::STRICT,
            );
        }
    }

    /// The native import of y³ = x at x = 1/2 shares the specialization
    /// with query-based fibers. Both rows must be retryable while cold,
    /// then a warm lookup must respect stopped work.
    #[test]
    fn native_fiber_candidate_rows() {
        use crate::test_support::{after_denial, cube_root_half_point};
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let CurvePointData2::Polynomial(point) = cube_root_half_point().0 else {
                unreachable!()
            };
            let PolynomialPointAuthority2::Fiber { fiber, .. } = &point.authority else {
                unreachable!()
            };
            let run = || crate::bezier_offset::selected_field_fiber(fiber, &policy);
            // The first two-scalar row transfers the base equation.
            // Its curve error and the subsequent field refusals must all
            // remain storage blockers at the construction boundary.
            let construct = || resolve(CurveOperation2::Construction, run);
            assert!(matches!(
                refuse::<Real, _>(2, run),
                Err(FieldError::Context(CurveError::StorageUnavailable))
            ));
            for skip in 0..=1 {
                assert_storage_blocker(
                    interrupt::<Real, _>(2, skip, None, construct),
                    CurveOperation2::Construction,
                );
            }
            for result in [
                refuse::<Value, _>(4, run),
                interrupt::<Real, _>(2, 1, None, run),
            ] {
                assert!(matches!(
                    result,
                    Err(FieldError::Uncertain(UncertaintyReason::StorageUnavailable))
                ));
            }
            for _ in 0..2 {
                after_denial(|| {
                    assert!(matches!(
                        run(),
                        Err(FieldError::Uncertain(UncertaintyReason::BudgetExhausted))
                    ))
                });
                let values = run().unwrap();
                let sign = |g| {
                    field::decided(
                        field::bivariate(&g, &values)
                            .unwrap()
                            .sign(&policy)
                            .unwrap(),
                    )
                    .unwrap()
                };
                assert_eq!(sign(p(&[&[-1], &[2]])), hyperreal::RealSign::Zero);
                assert_eq!(sign(p(&[&[0, 0, 0, 1], &[-1]])), hyperreal::RealSign::Zero);
                assert_eq!(sign(p(&[&[0, 1]])), hyperreal::RealSign::Positive);
            }
        }
    }
}
