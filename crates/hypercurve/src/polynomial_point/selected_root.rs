//! Selected roots retain every coefficient's original point query.

use super::selected_fiber::resolve;
use super::*;
use crate::selected_field::{self as field, FieldError, Value};
use crate::storage;
use crate::{CurvePointDefinition2, CurvePointRationalForm2};
use std::borrow::Cow;

/// Evaluate every coefficient query in source order, including trailing zeros,
/// and embed all values in a common selected field. An empty equation cannot
/// define a point. Original denominator guards are checked before selection.
/// Reserve the entire aligned row before evaluating the first query.
fn coefficient_values(
    coefficients: &[CurvePointRationalForm2],
    policy: &CurveContext,
) -> field::Result<Vec<Value>> {
    let mut values: Vec<Value> = field::decided(storage::workspace(coefficients.len()))?;
    for coefficient in coefficients {
        // Even a zero or trailing coefficient retains its original pole guard.
        let value = crate::bezier_offset::selected_field_query(coefficient.recipe(), policy)?;
        values.push(value);
        field::join_last(&mut values, policy)?;
    }
    if values.is_empty() {
        return Err(FieldError::ZeroPolynomial);
    }
    Ok(values)
}

/// Select a zero of a nonempty, aligned coefficient vector. An interval requires
/// increasing nonroot bounds and one distinct interior root. A supplied
/// exact scalar must equal both bounds
/// and satisfy the nonzero polynomial in the common field.
fn selected_root(
    coefficients: Cow<'_, [Value]>,
    root: &IsolatedRootInterval,
    policy: &CurveContext,
) -> field::Result<Value> {
    let parent = coefficients[0].field().clone();
    let Some(exact) = &root.exact_root else {
        // Replay already owns the row. Candidates only need a private
        // copy when adjoining a root to the common field.
        let coefficients = match coefficients {
            Cow::Owned(row) => row,
            Cow::Borrowed(row) => field::decided(storage::copy(row))?,
        };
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
    for coefficient in coefficients.iter() {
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
        resolve(CurveOperation2::Construction, || {
            let value = selected_root(
                Cow::Owned(coefficient_values(&coefficients, &strict)?),
                &root,
                &strict,
            )?;
            let zero = value.field().constant(Real::zero())?;
            Self::from_joint_values(
                CurvePointDefinition2::SelectedPolynomialRoot {
                    coefficients,
                    root: IsolatedRootInterval {
                        distinct_root_count: 1,
                        ..root
                    },
                },
                [value, zero],
            )
        })
    }

    /// Isolate distinct roots on an increasing closed chart. An identically
    /// zero substitution returns `None` for the incidence owner to handle as
    /// a component. A valid chart with no roots returns an empty point list.
    /// Depth or shared work exhaustion propagates before publishing candidates.
    /// A refused coefficient, output or recipe buffer blocks the whole
    /// result, including points already selected on this chart.
    pub(crate) fn selected_root_candidates(
        coefficients: Vec<CurvePointRationalForm2>,
        domain: [Real; 2],
        config: hypersolve::AlgebraicFiberRootIsolationConfig,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<Vec<CurvePoint2>>> {
        let strict = policy.strict_counterpart();
        resolve(CurveOperation2::Intersection, || {
            let values = if coefficients.is_empty() {
                // An empty substitution is the zero polynomial. Its domain
                // must pass the same isolator check as an explicit zero.
                field::decided(storage::singleton(
                    crate::bezier_offset::selected_field_bezier(
                        &BezierParameter2::Exact(Real::zero()),
                        &strict,
                    )?,
                ))?
            } else {
                coefficient_values(&coefficients, &strict)?
            };
            let mut context = hypersolve::selected_polynomial_field::SelectedPolynomialContext {
                field: values[0].field().clone(),
                policy: &strict,
            };
            let report = hypersolve::isolate_ordered_field_polynomial_roots_complete_with_config(
                field::decided(storage::copy(&values))?,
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
            let points = storage::collect_exact(report.intervals.into_iter().map(
                |root| -> field::Result<_> {
                    let value = selected_root(Cow::Borrowed(&values), &root, &strict)?;
                    let zero = value.field().constant(Real::zero())?;
                    let coefficients =
                        field::decided(CurvePointRationalForm2::copy_coefficients(&coefficients))?;
                    Self::from_joint_values(
                        CurvePointDefinition2::SelectedPolynomialRoot { coefficients, root },
                        [value, zero],
                    )
                },
            ))?;
            Ok(Some(field::decided(points)?))
        })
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

    /// The padded equation (3t²−3)/y retains all seven queries on
    /// (2,3). Refusing the second retained row used to abort after the
    /// first point was built. Neither point can escape a failed list.
    #[test]
    fn selected_root_candidate_rows() {
        use crate::storage::{
            interrupt_workspace_for as interrupt, refuse_workspace_for as refuse,
        };
        use crate::test_support::{
            assert_same_point, assert_storage_blocker, bivariate as p, point,
        };
        use hypersolve::work_budget::{
            CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
        };
        let source: CurvePoint2 = point(2, 3).into();
        let row = [-3, 0, 3, 0, 0, 0, 0]
            .map(|n| source.rational_form(p(&[&[n]]), p(&[&[0, 1]])).unwrap());
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let run = || {
                PolynomialPoint2::selected_root_candidates(
                    row.to_vec(),
                    [(-2).into(), 2.into()],
                    Default::default(),
                    &policy,
                )
            };
            let denied = |result| assert_storage_blocker(result, CurveOperation2::Intersection);
            for skip in 0..2 {
                denied(interrupt::<Value, _>(7, skip, None, run));
                denied(interrupt::<CurvePointRationalForm2, _>(7, skip, None, run));
            }
            denied(refuse::<CurvePoint2, _>(2, run));
            let token = CancellationToken::new();
            let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                let result =
                    interrupt::<CurvePointRationalForm2, _>(7, 1, Some(token.clone()), run);
                let Err(ExactCurveError::Blocked(blocker)) = result else {
                    panic!("cancellation must block the entire candidate list")
                };
                assert_eq!(blocker.reason(), UncertaintyReason::BudgetExhausted);
                assert_eq!(blocker.operation(), CurveOperation2::Intersection);
            });
            assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
            let points = crate::test_support::check_rational_dispatch((26, 95), || {
                crate::evaluate_under(policy.predicate_policy(), run)
            })
            .certified()
            .unwrap()
            .unwrap()
            .unwrap();
            assert_eq!(points.len(), 2);
            for (root, x) in points.iter().zip([-1, 1]) {
                let expected = point(x, 0).into();
                assert_same_point(root, &expected, &policy);
                let definition = root.definition().unwrap();
                let CurvePointDefinition2::SelectedPolynomialRoot {
                    coefficients,
                    root: selector,
                } = &definition
                else {
                    panic!("missing retained row")
                };
                assert_eq!(selector.distinct_root_count, 1);
                assert_eq!(coefficients.len(), row.len());
                for (stored, original) in coefficients.iter().zip(&row) {
                    assert_eq!(stored.source(), original.source());
                    assert_eq!(stored.numerator(), original.numerator());
                    assert_eq!(stored.denominator(), original.denominator());
                }
                assert_storage_blocker(
                    refuse::<Value, _>(7, || definition.clone().into_point()),
                    CurveOperation2::Construction,
                );
                assert_same_point(&definition.into_point().unwrap(), &expected, &policy);
            }
        }
    }

    /// Adjoining a non-rational root needs its own equation. Preserve
    /// the source's binary guard history on a successful retry.
    #[test]
    fn selected_root_generator_row() {
        use crate::test_support::{assert_storage_blocker, bivariate as p, point};
        let source: CurvePoint2 = point(2, 1).into();
        let one = source.rational_form(p(&[&[1]]), p(&[&[0, 1]])).unwrap();
        let zero = one.subtract(&one).unwrap();
        let row = [one.scaled(&(-2).into()).unwrap(), zero, one];
        let run = || {
            PolynomialPoint2::selected_root_candidates(
                row.to_vec(),
                [0.into(), 2.into()],
                Default::default(),
                &CurveContext::STRICT,
            )
        };
        assert_storage_blocker(
            storage::interrupt_workspace_for::<Value, _>(3, 2, None, run),
            CurveOperation2::Intersection,
        );
        let points = run().unwrap().unwrap();
        assert_eq!(points.len(), 1);
        let point = &points[0];
        let sign = |poly| {
            point
                .rational_form(poly, p(&[&[1]]))
                .unwrap()
                .compare_to_real(&Real::zero())
                .unwrap()
        };
        assert_eq!(sign(p(&[&[-2], &[], &[1]])), Ordering::Equal);
        assert_eq!(sign(p(&[&[], &[1]])), Ordering::Greater);
        let CurvePointDefinition2::SelectedPolynomialRoot { coefficients, .. } =
            point.definition().unwrap()
        else {
            unreachable!()
        };
        let (a, b) = row[1].operands().unwrap();
        let (u, v) = coefficients[1].operands().unwrap();
        assert!(std::ptr::eq(a, u) && std::ptr::eq(b, v));
    }

    /// The last zero coefficient has a pole at x = 2. Even though the
    /// constant and linear terms alone select 1, an unchecked input
    /// recipe must be rejected before isolation or exact replay.
    #[test]
    fn selected_root_trailing_pole() {
        use crate::bezier_offset::PointFormSource2;
        use crate::test_support::{bivariate as p, point};
        let source: CurvePoint2 = point(2, 3).into();
        let row = || {
            vec![
                source.rational_form(p(&[&[-1]]), p(&[&[1]])).unwrap(),
                source.rational_form(p(&[&[1]]), p(&[&[1]])).unwrap(),
                CurvePointRationalForm2::retained_query(PointFormSource2::new(
                    source.clone(),
                    p(&[&[0]]),
                    p(&[&[-2], &[1]]),
                )),
            ]
        };
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let candidates = PolynomialPoint2::selected_root_candidates(
                row(),
                [0.into(), 2.into()],
                Default::default(),
                &policy,
            );
            let replay = PolynomialPoint2::from_selected_root(
                row(),
                IsolatedRootInterval {
                    lower: 1.into(),
                    upper: 1.into(),
                    exact_root: Some(1.into()),
                    distinct_root_count: 1,
                },
                &policy,
            );
            for (error, expected) in [
                (candidates.unwrap_err(), CurveOperation2::Intersection),
                (replay.unwrap_err(), CurveOperation2::Construction),
            ] {
                assert!(
                    matches!(error,ExactCurveError::Invalid{operation,cause:CurveError::ZeroRationalPointDenominator,..} if operation==expected),
                    "{error:?}"
                );
            }
        }
    }
}
