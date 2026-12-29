//! Lossless imports of admitted native authorities into selected polynomial fields.

use super::*;
use crate::selected_field::{self as field, Field, Value};
use crate::selected_scalar::SelectedScalar2;

/// Embed an exact value as a constant or import the axis of a certified native
/// base root. The latter keeps the polynomial and its root selection together.
/// Failure to transfer the selected equation reaches the field caller as
/// a curve context error before any new field is constructed.
pub(crate) fn selected_field_bezier(
    parameter: &BezierParameter2,
    policy: &CurveContext,
) -> field::Result<Value> {
    let sources = match parameter {
        BezierParameter2::Exact(_) => Vec::new(),
        BezierParameter2::Algebraic(root) => field::decided(crate::storage::singleton(
            certified_parameter_representation(root, policy).map_err(field::FieldError::Context)?,
        ))?,
    };
    let native = field::available(field::decided(recursive_rational_base(sources))?)?;
    match parameter {
        BezierParameter2::Exact(value) => {
            Ok(Field::from_recursive(native).constant(value.clone())?)
        }
        BezierParameter2::Algebraic(_) => import_native_root(native),
    }
}

/// Embed t from a single certified root in its native field. The axis
/// has rank one and two powers, so only a storage refusal can prevent
/// constructing its tensor. Propagate any subsequent reduction failure.
fn import_native_root(native: RecursiveQuadraticField) -> field::Result<Value> {
    let field = Field::from_recursive(native.clone());
    let RecursiveQuadraticField::Base(base) = native else {
        unreachable!("native base")
    };
    let axis = DenseTensorPolynomial::from_axis_polynomial(1, 0, &[Real::zero(), Real::one()])
        .ok_or(field::FieldError::Uncertain(
            UncertaintyReason::StorageUnavailable,
        ))?;
    let value =
        recursive_quadratic_rational_value(&base, axis).map_err(field::FieldError::Uncertain)?;
    Ok(field.import_recursive(&value)?)
}

/// Import both coordinates of a selected fiber into one field. Validate the
/// source policy before reusing the shared pair. A failed cold import leaves
/// the slot available for retry, and concurrent successful imports share its winner.
pub(crate) fn selected_field_fiber(
    parameter: &BezierAlgebraicSelectedFiberParameter2,
    policy: &CurveContext,
) -> field::Result<[Value; 2]> {
    parameter
        .validate_policy(policy)
        .map_err(field::FieldError::Context)?;
    if hypersolve::work_budget::exhaustion().is_some() {
        return Err(field::FieldError::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    let retained = &parameter.data.representations.selected_polynomial;
    if let Some(values) = retained.get() {
        return Ok(values.clone());
    }
    let values = import_selected_field_fiber(parameter, policy)?;
    if hypersolve::work_budget::exhaustion().is_some() {
        return Err(field::FieldError::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    // All racing consumers use the retained winner. Failed or exhausted
    // attempts never populate this representation; policy is checked above.
    let _ = retained.set(values);
    Ok(retained
        .get()
        .expect("successful import is retained")
        .clone())
}

/// Specialize the defining equation at the selected base root. A known fiber
/// coordinate is constant over that base. Otherwise select the fiber generator
/// in its open isolating interval and lift the base coordinate alongside it.
fn import_selected_field_fiber(
    parameter: &BezierAlgebraicSelectedFiberParameter2,
    policy: &CurveContext,
) -> field::Result<[Value; 2]> {
    let (equation, base) = parameter.defining_fiber();
    let x = selected_field_bezier(&BezierParameter2::Algebraic(base.clone()), policy)?;
    let parent = x.field();
    let root = parameter.root();
    if let Some(value) = &root.exact_root {
        return Ok([x.clone(), parent.constant(value.clone())?]);
    }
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
    // Non-point fiber selectors are admitted endpoint-free open intervals.
    // Native base roots retain their own endpoint ownership in the native field.
    let selected = field::decided(parent.select(
        coefficients,
        root.lower.clone(),
        root.upper.clone(),
        policy,
    )?)?;
    Ok([selected.lift(&x)?, selected.generator()?])
}

/// Import a scalar under the strict counterpart of the requested policy.
/// Keep the selected fiber dependency or check the projective division in its
/// field. A projective parameter without a quotient requires native promotion.
pub(crate) fn selected_field_scalar(
    parameter: &SelectedScalar2,
    policy: &CurveContext,
) -> field::Result<Value> {
    let strict = policy.strict_counterpart();
    let policy = &strict;
    match parameter {
        SelectedScalar2::Bezier(value) => selected_field_bezier(value, policy),
        SelectedScalar2::SelectedFiber(value) => {
            Ok(selected_field_fiber(value, policy)?[1].clone())
        }
        SelectedScalar2::Polynomial(value) => value.value(),
        SelectedScalar2::RecursiveProjective(value) => {
            value
                .validate_policy(policy)
                .map_err(field::FieldError::Context)?;
            if let Some(value) = value.projective_scalar() {
                let field = Field::from_recursive(value.numerator.field());
                let numerator = field.import_recursive(&value.numerator)?;
                let denominator = field.import_recursive(&value.denominator)?;
                field::decided(numerator.divide(&denominator, policy)?)
            } else {
                let native = field::curve(value.promoted_bezier_parameter_complete(policy))?;
                selected_field_bezier(&native, policy)
            }
        }
    }
}

/// Pull the rational form back to its source point. Evaluate polynomial points
/// in their field and selected chord displacements at their retained coordinates.
/// Selected chord pairs first try the recursive quotient before importing coordinates.
pub(crate) fn selected_field_query(
    query: &PointFormSource2,
    policy: &CurveContext,
) -> field::Result<Value> {
    let pulled = field::curve(point_form_source(
        &query.source,
        &query.numerator,
        &query.denominator,
        policy,
    ))?;
    if let CurvePointData2::Polynomial(point) = &pulled.source.0 {
        return point.field_query(&pulled.numerator, &pulled.denominator, policy);
    }
    if let CurvePointData2::AlgebraicChordPair(point) = &pulled.source.0
        && point.uses_selected_field()
    {
        if let Some(value) = optional_recursive_value(recursive_field_query(&pulled, policy))? {
            return Ok(value);
        }
        return field::query(
            [&pulled.numerator, &pulled.denominator],
            &point.selected_field_values(policy)?,
            policy,
        );
    }
    if let CurvePointData2::AlgebraicChordParallel(point) = &pulled.source.0
        && point.uses_selected_field()
    {
        return field::query(
            [&pulled.numerator, &pulled.denominator],
            &point.selected_field_values(policy)?,
            policy,
        );
    }
    recursive_field_query(&pulled, policy)
}

/// Retry with selected endpoint coordinates after an ordinary recursive decline.
/// Preserve resource refusals and domain errors before attempting that construction.
fn optional_recursive_value(result: field::Result<Value>) -> field::Result<Option<Value>> {
    let outcome = match result {
        Ok(value) => Classification::Decided(Some(value)),
        Err(field::FieldError::Uncertain(reason)) => Classification::Uncertain(reason),
        Err(error) => return Err(error),
    };
    field::decided(crate::policy::optional_specialization(outcome))
}

/// Import the numerator and denominator of a recursive projective form into
/// the numerator’s field and require a decided quotient. Missing recursive
/// evidence reports an unsupported representation.
fn recursive_field_query(pulled: &PointFormSource2, policy: &CurveContext) -> field::Result<Value> {
    let value = field::available(field::curve(
        super::rational_form::recursive_rational_value(
            &pulled.source,
            &pulled.numerator,
            &pulled.denominator,
            policy,
        ),
    )?)?;
    let field = Field::from_recursive(value.numerator.field());
    field::decided(
        field
            .import_recursive(&value.numerator)?
            .divide(&field.import_recursive(&value.denominator)?, policy)?,
    )
}

/// Exercise the boundary between recursive projective evaluation and selected coordinate construction.
#[cfg(test)]
mod tests {
    use super::*;
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};

    /// A storage refusal must leave the chord-pair query retryable. An ordinary decline
    /// still permits coordinate construction and a zero denominator retains its domain error.
    #[test]
    fn recursive_query_storage_refusal_preserves_the_reason() {
        for reason in [
            UncertaintyReason::StorageUnavailable,
            UncertaintyReason::BudgetExhausted,
        ] {
            let result = optional_recursive_value(Err(field::FieldError::Uncertain(reason)));
            assert!(matches!(result, Err(field::FieldError::Uncertain(r)) if r == reason));
        }
        assert!(
            optional_recursive_value(Err(field::FieldError::Uncertain(
                UncertaintyReason::Unsupported
            )))
            .unwrap()
            .is_none()
        );
        assert!(matches!(
            optional_recursive_value(Err(field::FieldError::ZeroDenominator)),
            Err(field::FieldError::ZeroDenominator)
        ));
    }

    /// A reached work limit stops dispatch even when the recursive calculation can return
    /// a retained exact value. The value remains available after the exhausted scope ends.
    #[test]
    fn recursive_query_cannot_publish_a_cached_value_after_exhaustion() {
        let policy = CurveContext::STRICT;
        let value = selected_field_bezier(&BezierParameter2::Exact(Real::one()), &policy).unwrap();
        let stopped = with_budget(WorkBudget::ZERO, || {
            let denial = consume(WorkKind::RootRefinement, 1).unwrap_err();
            assert_eq!(denial.limit(), 0);
            for attempt in [
                Ok(value.clone()),
                Err(field::FieldError::Uncertain(UncertaintyReason::Unsupported)),
            ] {
                assert!(matches!(
                    optional_recursive_value(attempt),
                    Err(field::FieldError::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ));
            }
        });
        assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let retained = optional_recursive_value(Ok(value)).unwrap().unwrap();
        assert_eq!(
            field::decided(retained.sign(&policy).unwrap()).unwrap(),
            RealSign::Positive
        );
    }

    /// Refuse both buffers after selecting the positive solution of
    /// 2t² = 1. Check the uncertainty through the curve boundary and
    /// verify the equation and sheet when importing the same root again.
    #[test]
    fn selected_axis_import_refusal() {
        use crate::bezier_offset::refuse_matching_row;
        use crate::test_support::{after_denial, sqrt_half_parameter};

        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let root = sqrt_half_parameter();
            let source = certified_parameter_representation(&root, &policy).unwrap();
            let native = field::decided(recursive_rational_base(vec![source]))
                .unwrap()
                .unwrap();
            let import = || field::finish(|| import_native_root(native.clone())).unwrap();
            for attempt in [
                refuse_matching_row::<usize, _>(1, 0, import),
                refuse_matching_row::<Real, _>(2, 0, import),
            ] {
                assert!(
                    matches!(
                        attempt,
                        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                    ),
                    "{attempt:?}"
                );
            }
            after_denial(|| {
                assert!(matches!(
                    import(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ));
            });
            let parameter = BezierParameter2::Algebraic(root);
            for value in [
                field::decided(import()).unwrap(),
                selected_field_bezier(&parameter, &policy).unwrap(),
            ] {
                let residual =
                    field::polynomial(&[(-1).into(), Real::zero(), 2.into()], &value).unwrap();
                assert_eq!(
                    field::decided(residual.sign(&policy).unwrap()).unwrap(),
                    RealSign::Zero
                );
                assert_eq!(
                    field::decided(value.sign(&policy).unwrap()).unwrap(),
                    RealSign::Positive
                );
            }
        }
    }
}
