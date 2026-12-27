//! Enclose rational functions over selected real roots to prove a nonzero sign.
//!
//! At the top level, the stored positive denominator reduces the sign query
//! to its numerator. Coefficients from ancestor fields still require enclosures
//! of their full quotients. An inconclusive enclosure leaves the selected-root
//! sign procedure available. Each attempt owns its memo tables. Refused
//! tables, source copies and work charges stop before a second proof.

use super::*;
use crate::RealInterval;
use std::collections::HashMap;

/// Enclosures from the original selectors, keyed by live value allocation for one query.
type Memo = HashMap<*const ValueData, RealInterval>;

/// Evaluate ascending-power coefficients by interval Horner evaluation. The
/// empty polynomial encloses zero. Propagate any unavailable coefficient or product.
fn polynomial(
    coefficients: &[SelectedPolynomialValue],
    argument: &RealInterval,
    memo: &mut Memo,
) -> Result<RealInterval, UncertaintyReason> {
    let mut value = RealInterval {
        lower: Real::zero(),
        upper: Real::zero(),
    };
    for coefficient in coefficients.iter().rev() {
        value = value
            .multiply(argument)
            .ok_or(UncertaintyReason::Unsupported)?
            .add(&enclose(coefficient, memo)?);
    }
    Ok(value)
}

/// Bound a recursive scalar with zero refinement steps, or evaluate both
/// polynomials of a quotient over the original selector. Division needs an
/// interval separated from zero. Shared coefficient nodes reuse the same bounds.
fn enclose(
    value: &SelectedPolynomialValue,
    memo: &mut Memo,
) -> Result<RealInterval, UncertaintyReason> {
    let key = Arc::as_ptr(&value.0);
    if let Some(bounds) = memo.get(&key) {
        return Ok(bounds.clone());
    }
    let bounds = match (value.field().0.as_ref(), &value.0.coordinates) {
        (_, Coordinates::Recursive(scalar)) => scalar.interval(0)?,
        (
            FieldData::Extension { interval, .. },
            Coordinates::Extension {
                numerator,
                denominator,
            },
        ) => {
            let argument = RealInterval {
                lower: interval.lower.clone(),
                upper: interval.upper.clone(),
            };
            polynomial(numerator, &argument, memo)?
                .divide(&polynomial(denominator, &argument, memo)?)
                .ok_or(UncertaintyReason::Unsupported)?
        }
        _ => return Err(UncertaintyReason::Unsupported),
    };
    memo.try_reserve(1)
        .map_err(|_| UncertaintyReason::StorageUnavailable)?;
    memo.insert(key, bounds.clone());
    Ok(bounds)
}

impl SelectedPolynomialValue {
    /// Check whether every defining and numerator coefficient has a represented
    /// exact rational witness. This lets strict sign replay skip speculative refinement.
    pub(super) fn has_rational_sign_coefficients(&self) -> bool {
        let (FieldData::Extension { defining, .. }, Coordinates::Extension { numerator, .. }) =
            (self.field().0.as_ref(), &self.0.coordinates)
        else {
            return false;
        };
        // The existing exact remainder chain already decides rational data
        // without root refinement. Preserve that path and its resource cost,
        // including coefficients lifted through otherwise selected fields.
        defining.iter().chain(numerator).all(|coefficient| {
            witness::represented(coefficient)
                .is_some_and(|value| value.exact_rational_ref().is_some())
        })
    }

    /// Return a strict sign when the numerator enclosure over the original
    /// selector lies wholly on one side of zero. Return no sign on an
    /// unavailable bound and propagate allocation and work refusals.
    pub(super) fn sign_from_selection_bounds(&self) -> Result<Option<RealSign>, UncertaintyReason> {
        let (FieldData::Extension { interval, .. }, Coordinates::Extension { numerator, .. }) =
            (self.field().0.as_ref(), &self.0.coordinates)
        else {
            return Ok(None);
        };
        // The top denominator is already certified positive. Parent values
        // still need full quotient bounds; a denominator box crossing zero
        // makes the filter unavailable rather than erasing a guard.
        let argument = RealInterval {
            lower: interval.lower.clone(),
            upper: interval.upper.clone(),
        };
        // Every key borrows the unchanged graph owned by self for this call.
        // Allocation identity only reuses an enclosure of that same value.
        separated_sign(polynomial(numerator, &argument, &mut Memo::new()))
    }
}

/// A missing enclosure or a box touching zero permits an independent
/// proof. A failed reservation or work charge must reach the sign caller.
fn separated_sign(
    bounds: Result<RealInterval, UncertaintyReason>,
) -> Result<Option<RealSign>, UncertaintyReason> {
    match bounds {
        Ok(bounds) => Ok(bounds.strict_nonzero_sign()),
        Err(UncertaintyReason::Unsupported) => Ok(None),
        Err(reason) => Err(reason),
    }
}

/// Memo tables for a single refinement attempt. Keys combine the allocation
/// kept alive by the input graph with the requested step count. Dropping this
/// filter discards the attempt's intermediate enclosures.
#[derive(Default)]
struct RefinedFilter {
    /// Enclosures of complete value quotients or recursive scalars at a given depth of refinement.
    values: HashMap<(*const ValueData, usize), RealInterval>,
    /// Generator intervals obtained for a field selection and step count.
    fields: HashMap<(*const FieldData, usize), RealInterval>,
}

/// Enclose a polynomial from already bounded coefficients by Horner evaluation
/// on the argument interval. An unavailable product stops the filter.
fn interval_polynomial(
    coefficients: &[RealInterval],
    argument: &RealInterval,
) -> Result<RealInterval, UncertaintyReason> {
    let mut result = RealInterval {
        lower: Real::zero(),
        upper: Real::zero(),
    };
    for coefficient in coefficients.iter().rev() {
        result = result
            .multiply(argument)
            .ok_or(UncertaintyReason::Unsupported)?
            .add(coefficient);
    }
    Ok(result)
}

impl RefinedFilter {
    /// Collect enclosures in ascending-power order, stopping at the first unavailable value.
    fn coefficients(
        &mut self,
        values: &[SelectedPolynomialValue],
        steps: usize,
    ) -> Result<Vec<RealInterval>, UncertaintyReason> {
        let mut bounds = crate::integer_interpolation::reserved_row(values.len())
            .map_err(|_| UncertaintyReason::StorageUnavailable)?;
        for value in values {
            bounds.push(self.value(value, steps)?);
        }
        Ok(bounds)
    }

    /// Enclose the selected generator. A monic linear relation uses the negated
    /// constant enclosure. For higher degrees, bisect only a certified sign
    /// bracket, consuming one root-refinement work unit per attempted midpoint.
    /// An undecided midpoint retains the bracket. Coefficients use at most 256
    /// parent steps, doubling the requested count up to that cap.
    fn field(
        &mut self,
        field: &SelectedPolynomialField,
        steps: usize,
    ) -> Result<RealInterval, UncertaintyReason> {
        let key = (Arc::as_ptr(&field.0), steps);
        if let Some(bounds) = self.fields.get(&key) {
            return Ok(bounds.clone());
        }
        let FieldData::Extension {
            monic, interval, ..
        } = field.0.as_ref()
        else {
            return Err(UncertaintyReason::Unsupported);
        };
        let mut bounds = RealInterval {
            lower: interval.lower.clone(),
            upper: interval.upper.clone(),
        };
        let parent_steps = steps.saturating_mul(2).min(256);
        let coefficients = self.coefficients(monic, parent_steps)?;
        if let [constant, _] = coefficients.as_slice() {
            // The private monic relation is proved at the original selection.
            // A parent image can bound its generator without materializing it.
            bounds = RealInterval {
                lower: -constant.upper.clone(),
                upper: -constant.lower.clone(),
            };
        } else {
            let point = |value: &Real| RealInterval {
                lower: value.clone(),
                upper: value.clone(),
            };
            let lower_sign =
                interval_polynomial(&coefficients, &point(&bounds.lower))?.strict_nonzero_sign();
            let upper_sign =
                interval_polynomial(&coefficients, &point(&bounds.upper))?.strict_nonzero_sign();
            if matches!(
                (lower_sign, upper_sign),
                (Some(RealSign::Negative), Some(RealSign::Positive))
                    | (Some(RealSign::Positive), Some(RealSign::Negative))
            ) {
                for _ in 0..steps {
                    crate::work_budget::consume(crate::work_budget::WorkKind::RootRefinement, 1)
                        .map_err(|_| UncertaintyReason::BudgetExhausted)?;
                    let middle = Real::average_pair(&bounds.lower, &bounds.upper);
                    let value = interval_polynomial(&coefficients, &point(&middle))?;
                    if value.lower.definitely_zero() && value.upper.definitely_zero() {
                        bounds = point(&middle);
                        break;
                    }
                    match value.strict_nonzero_sign() {
                        Some(sign) if Some(sign) == lower_sign => bounds.lower = middle,
                        Some(sign) if Some(sign) == upper_sign => bounds.upper = middle,
                        _ => break,
                    }
                }
            }
        }
        self.fields
            .try_reserve(1)
            .map_err(|_| UncertaintyReason::StorageUnavailable)?;
        self.fields.insert(key, bounds.clone());
        Ok(bounds)
    }

    /// Enclose a recursive scalar or evaluate the extension quotient using the
    /// refined generator and coefficient enclosures. Division can remain unavailable
    /// even when the denominator is known to be positive at the selected point.
    fn value(
        &mut self,
        value: &SelectedPolynomialValue,
        steps: usize,
    ) -> Result<RealInterval, UncertaintyReason> {
        let key = (Arc::as_ptr(&value.0), steps);
        if let Some(bounds) = self.values.get(&key) {
            return Ok(bounds.clone());
        }
        let bounds = match &value.0.coordinates {
            Coordinates::Recursive(scalar) => scalar.interval(steps)?,
            Coordinates::Extension {
                numerator,
                denominator,
            } => {
                let argument = self.field(value.field(), steps)?;
                let parent_steps = steps.saturating_mul(2).min(256);
                interval_polynomial(&self.coefficients(numerator, parent_steps)?, &argument)?
                    .divide(&interval_polynomial(
                        &self.coefficients(denominator, parent_steps)?,
                        &argument,
                    )?)
                    .ok_or(UncertaintyReason::Unsupported)?
            }
        };
        self.values
            .try_reserve(1)
            .map_err(|_| UncertaintyReason::StorageUnavailable)?;
        self.values.insert(key, bounds.clone());
        Ok(bounds)
    }
}

impl SelectedPolynomialValue {
    /// Attempt to separate the numerator from zero using a fresh refined generator
    /// enclosure. The strict sign caller checks the shared work budget after the attempt.
    pub(super) fn sign_from_refined_selection_bounds(
        &self,
        steps: usize,
    ) -> Result<Option<RealSign>, UncertaintyReason> {
        let Coordinates::Extension { numerator, .. } = &self.0.coordinates else {
            return Ok(None);
        };
        let mut filter = RefinedFilter::default();
        separated_sign((|| {
            let argument = filter.field(self.field(), steps)?;
            let coefficients = filter.coefficients(numerator, steps.saturating_mul(2).min(256))?;
            // Only a definite nonzero sign is consumed. Exact zeros and failed
            // separation retain the complete selected-root sign algorithm.
            interval_polynomial(&coefficients, &argument)
        })())
    }
}
