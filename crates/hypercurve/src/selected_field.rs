//! Adapters to Hypersolve's selected-field authority; no coordinate projection.

use crate::{Classification, CurveContext, CurveError, CurveResult, Real, UncertaintyReason};
pub(crate) use hypersolve::selected_polynomial_field::{
    SelectedPolynomialEnclosure as Enclosure, SelectedPolynomialError as FieldError,
    SelectedPolynomialField as Field, SelectedPolynomialValue as Value,
};
use hypersolve::{BivariatePolynomial, RealInterval};

/// Intermediate field operation outcome, retaining the caller’s curve error as the context error.
pub(crate) type Result<T> = std::result::Result<T, FieldError<CurveError>>;

/// Turn a declined classification into a field uncertainty that the geometry boundary can propagate.
pub(crate) fn decided<T>(result: Classification<T>) -> Result<T> {
    match result {
        Classification::Decided(value) => Ok(value),
        Classification::Uncertain(reason) => Err(FieldError::Uncertain(reason)),
    }
}

/// Pass a curve failure through the field context or extract its decided value.
pub(crate) fn curve<T>(result: CurveResult<Classification<T>>) -> Result<T> {
    decided(result.map_err(FieldError::Context)?)
}

/// Run a field operation and translate its outcome to the curve API. A reached shared budget
/// takes precedence. The solver converts a refused convolution buffer into
/// storage uncertainty before this boundary. Other arithmetic construction
/// failures become unsupported predicates. A zero divisor is invalid, and
/// invalid selections or enclosures become parameter errors.
pub(crate) fn finish<T>(operation: impl FnOnce() -> Result<T>) -> CurveResult<Classification<T>> {
    let result = operation();
    if hypersolve::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    match result {
        Ok(value) => Ok(Classification::Decided(value)),
        Err(FieldError::Context(error)) => Err(error),
        Err(FieldError::Uncertain(reason)) => Ok(Classification::Uncertain(reason)),
        Err(FieldError::Arithmetic(_)) => {
            Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
        }
        Err(FieldError::ZeroDenominator) => Err(CurveError::ZeroRationalPointDenominator),
        Err(
            FieldError::InvalidSelector
            | FieldError::InvalidEnclosure
            | FieldError::ZeroPolynomial
            | FieldError::NoRoot
            | FieldError::MultipleRoots(_),
        ) => Err(CurveError::InvalidBezierAlgebraicParameter),
    }
}

/// Report a missing construction as unsupported to the calling geometric predicate.
pub(crate) fn available<T>(value: Option<T>) -> Result<T> {
    value.ok_or(FieldError::Uncertain(UncertaintyReason::Unsupported))
}

/// Evaluate ascending scalar coefficients by Horner steps, starting at zero in the selected field.
pub(crate) fn polynomial(coefficients: &[Real], value: &Value) -> Result<Value> {
    let field = value.field();
    let mut sum = field.constant(Real::zero())?;
    for coefficient in coefficients.iter().rev() {
        sum = sum
            .multiply(value)?
            .add(&field.constant(coefficient.clone())?)?;
    }
    Ok(sum)
}

/// Specialize a ragged equation at x in its selected field. Store one
/// coefficient per represented power of y, including trailing zeros.
/// Reuse a single zero-padded column in ascending x order. A refused
/// column or result row drops the partial specialization.
pub(crate) fn fiber_coefficients(equation: &BivariatePolynomial, x: &Value) -> Result<Vec<Value>> {
    let rows = &equation.coefficients;
    let width = rows.iter().map(Vec::len).max().unwrap_or(0);
    if width == 0 {
        return Ok(Vec::new());
    }
    let mut coefficients = decided(crate::storage::workspace(width))?;
    let mut column = decided(crate::storage::workspace(rows.len()))?;
    for power in 0..width {
        column.clear();
        column.extend(
            rows.iter()
                .map(|row| row.get(power).cloned().unwrap_or_else(Real::zero)),
        );
        coefficients.push(polynomial(&column, x)?);
    }
    Ok(coefficients)
}

/// Transport a private row in source order. On failure the unchanged
/// suffix may belong to a different field. Discard the whole row.
pub(crate) fn embed_row(
    join: &hypersolve::selected_polynomial_field::SelectedPolynomialJoin,
    row: &mut [Value],
) -> Result<()> {
    for value in row {
        *value = join.embed(value)?;
    }
    Ok(())
}

/// Join the next value to an already aligned prefix. A singleton
/// needs no join. Keep the embedding order and discard the entire
/// working row if any embedding fails.
pub(crate) fn join_last(row: &mut [Value], policy: &CurveContext) -> Result<()> {
    if let [first, .., last] = row {
        let join = decided(first.field().joined_with(last.field(), policy)?)?;
        embed_row(&join, row)?;
    }
    Ok(())
}

/// Evaluate each row in the second coordinate and combine the rows in the first. Callers
/// provide coordinates with compatible field embeddings.
pub(crate) fn bivariate(polynomial: &BivariatePolynomial, point: &[Value; 2]) -> Result<Value> {
    let mut sum = point[0].field().constant(Real::zero())?;
    for row in polynomial.coefficients.iter().rev() {
        sum = sum
            .multiply(&point[0])?
            .add(&self::polynomial(row, &point[1])?)?;
    }
    Ok(sum)
}

/// Evaluate the original denominator and numerator on the selected point, then require a
/// decided division.
pub(crate) fn query(
    polynomials: [&BivariatePolynomial; 2],
    point: &[Value; 2],
    policy: &CurveContext,
) -> Result<Value> {
    let denominator = bivariate(polynomials[1], point)?;
    // Division checks the original denominator even when the numerator is zero.
    decided(bivariate(polynomials[0], point)?.divide(&denominator, policy)?)
}

/// Transport two values through a certified field join, preserving operand order and selected
/// denominators.
pub(crate) fn joined(first: &Value, second: &Value, policy: &CurveContext) -> Result<[Value; 2]> {
    let join = decided(first.field().joined_with(second.field(), policy)?)?;
    Ok([join.embed(first)?, join.embed(second)?])
}

/// Discover a certified scalar enclosure, refine it for the requested number of steps, and
/// return its closed interval.
pub(crate) fn bounds(value: &Value, steps: usize, policy: &CurveContext) -> Result<RealInterval> {
    Ok(
        decided(decided(value.enclosed(policy)?)?.refined(steps, policy)?)?
            .interval()
            .clone(),
    )
}

/// A selected coefficient buffer refusal is retryable at the curve boundary.
/// A reached shared work limit still takes precedence over the field outcome.
#[test]
fn selected_convolution_refusal_reaches_the_curve_boundary() {
    use hypersolve::selected_polynomial_field::SelectedPolynomialArithmeticError;
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};

    let refused = || {
        finish::<()>(|| {
            Err(
                SelectedPolynomialArithmeticError::Uncertain(UncertaintyReason::StorageUnavailable)
                    .into(),
            )
        })
    };
    assert_eq!(
        refused().unwrap(),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    let attempt = with_budget(WorkBudget::ZERO, || {
        consume(WorkKind::RootRefinement, 1).unwrap_err();
        assert_eq!(
            refused().unwrap(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::RootRefinement);
    assert_eq!(
        refused().unwrap(),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
}
