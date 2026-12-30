//! Resource admission around the shared exact resultant implementation.

use super::{OrderedFieldResultantError, ordered_field_resultant_bivariate};
use crate::{CurveResultantParameter, OrderedFieldPolynomialContext};
use hyperreal::Real;
use std::cmp::Ordering;

/// Resource units of one resultant attempt; neither unit bounds heap bytes or
/// the cost of a single coefficient operation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct OrderedFieldResultantConfig {
    /// Limit on embeddings, sums, products, scalings and sign probes.
    /// An inconclusive separated-sign probe also costs one operation.
    /// Storage-only copies can fail without consuming this allowance.
    pub max_coefficient_operations: usize,
    /// Admission bound on the square Sylvester problem size `(m + n)^2`.
    /// The second-variable degrees use the field's exact signs. If either
    /// polynomial is zero there is no degree pair and this check is skipped.
    /// Otherwise it applies even to constant, linear and Bézout shortcuts.
    /// A perturbation uses the degrees after adding the formal variable.
    /// This limit does not measure allocated matrix entries.
    pub max_matrix_entries: usize,
}

impl Default for OrderedFieldResultantConfig {
    /// Allow one million coefficient calls and 262,144 Sylvester matrix entries.
    fn default() -> Self {
        Self {
            max_coefficient_operations: 1_000_000,
            max_matrix_entries: 262_144,
        }
    }
}

/// A stopped bounded attempt never publishes a partial polynomial.
#[derive(Debug)]
pub enum BoundedOrderedFieldResultantError<E> {
    /// The caller's exact coefficient authority declined.
    Coefficient(
        /// Unmodified error from the supplied coefficient field.
        E,
    ),
    /// The configured coefficient-context call allowance was reached.
    OperationLimit {
        /// Configured allowance.
        limit: usize,
    },
    /// The Sylvester problem exceeds its declared admission allowance.
    MatrixLimit {
        /// Required problem-size units.
        required: usize,
        /// Configured allowance.
        limit: usize,
    },
    /// Problem-size arithmetic exceeds addressable machine dimensions.
    SizeOverflow,
    /// Checked storage dimensions or a fallible reservation were unavailable.
    /// No configured operation allowance is asserted to have been reached.
    StorageUnavailable,
    /// The shared work scope declined admission or observed cancellation.
    BudgetExhausted,
}

/// A completed exact polynomial and its charged coefficient operations.
#[derive(Clone, Debug)]
pub struct OrderedFieldResultant<C> {
    /// Ascending powers of the retained first variable.
    pub coefficients: Vec<C>,
    /// Operations charged against [`OrderedFieldResultantConfig::max_coefficient_operations`],
    /// including admission scans and excluding storage-only copies.
    pub coefficient_operations: usize,
}

/// Bounded elimination failure with the original coefficient error as its payload.
type Error<E> = BoundedOrderedFieldResultantError<E>;

/// Charge calls to a shared coefficient authority across admission, elimination and output scans.
pub(super) struct Counted<'a, F> {
    /// Borrow the caller’s field so intermediate coefficients retain their original dependencies.
    pub(super) field: &'a mut F,
    /// Maximum permitted coefficient callbacks for this attempt.
    pub(super) limit: usize,
    /// Callback slots consumed, including the current call if its arithmetic fails.
    pub(super) calls: usize,
}

impl<F> Counted<'_, F> {
    /// Check shared exhaustion and the local call limit before incrementing the callback count.
    fn tick<E>(&mut self) -> Result<(), Error<E>> {
        if crate::work_budget::exhaustion().is_some() {
            return Err(Error::BudgetExhausted);
        }
        if self.calls == self.limit {
            return Err(Error::OperationLimit { limit: self.limit });
        }
        self.calls += 1;
        Ok(())
    }
}

impl<C, F: OrderedFieldPolynomialContext<C>> OrderedFieldPolynomialContext<C> for Counted<'_, F> {
    /// Distinguish callback refusal from either the local cap or the enclosing work scope.
    type Error = Error<F::Error>;
    /// A denied workspace consumes no coefficient operation.
    fn storage_error(_: std::collections::TryReserveError) -> Self::Error {
        Self::Error::StorageUnavailable
    }
    /// A stopped work scope supplies no coefficient proof.
    fn work_error(_: crate::work_budget::BudgetExceeded) -> Self::Error {
        Self::Error::BudgetExhausted
    }
    /// Copy without charging arithmetic. Preserve the field's storage diagnostic.
    fn copy_coefficient(&mut self, value: &C) -> Result<C, Self::Error> {
        self.field
            .copy_coefficient(value)
            .map_err(Error::Coefficient)
    }

    /// Charge one callback to embed an exact scalar.
    fn constant(&mut self, value: &Real) -> Result<C, Self::Error> {
        self.tick()?;
        self.field.constant(value).map_err(Error::Coefficient)
    }
    /// Charge one callback to add coefficients in their source field.
    fn add(&mut self, a: &C, b: &C) -> Result<C, Self::Error> {
        self.tick()?;
        self.field.add(a, b).map_err(Error::Coefficient)
    }
    /// Charge one callback to multiply coefficients in their source field.
    fn multiply(&mut self, a: &C, b: &C) -> Result<C, Self::Error> {
        self.tick()?;
        self.field.multiply(a, b).map_err(Error::Coefficient)
    }
    /// Charge one callback to apply an exact real scale.
    fn scale(&mut self, value: &C, scale: &Real) -> Result<C, Self::Error> {
        self.tick()?;
        self.field.scale(value, scale).map_err(Error::Coefficient)
    }
    /// Charge one callback for the authoritative sign of a coefficient.
    fn sign(&mut self, value: &C) -> Result<Ordering, Self::Error> {
        self.tick()?;
        self.field.sign(value).map_err(Error::Coefficient)
    }
    /// Charge the separated-sign probe even if it returns no decision.
    fn sign_if_separated(&mut self, value: &C) -> Result<Option<Ordering>, Self::Error> {
        self.tick()?;
        self.field
            .sign_if_separated(value)
            .map_err(Error::Coefficient)
    }
    /// Forward projective normalization if requested. Resultant evaluation preserves the original scale and never invokes this hook.
    fn normalize_positive_scale(&mut self, values: &mut [C]) -> Result<(), Self::Error> {
        // Resultants preserve actual values. The shared engine never calls
        // projective normalization; the retained context's contract is intact.
        self.field
            .normalize_positive_scale(values)
            .map_err(Error::Coefficient)
    }
    /// Expose the underlying replay limit without consuming a coefficient operation.
    fn remainder_elimination_budget(&self) -> Option<usize> {
        self.field.remainder_elimination_budget()
    }
}

/// Eliminates the second variable over the original coefficient field, with
/// explicit admission and coefficient-call limits. Coefficients use ascending
/// `[first_power][second_power]` grids. The shared engine owns all resultant
/// formulas, shortcuts and determinants; no independent elimination path,
/// coordinate projection or normalization is introduced here.
///
/// Both grids are scanned for degree before matrix admission. With a zero
/// operand the result is `[0]` even when the matrix allowance is zero, provided
/// all required operations succeed. Two nonzero inputs independent of the
/// eliminated variable give `[1]`. A zero polynomial alone cannot distinguish
/// a shared real branch from an equation with no real roots.
///
/// The call counter does not bound a field operation, coefficient growth,
/// retained or temporary heap bytes, or cancellation latency inside the field.
/// After the degree scan, observed cancellation or a prior shared denial takes
/// precedence over the matrix-size check. Local counters are fresh on retry.
pub fn resultant_bivariate_ordered_field<C: Clone, F: OrderedFieldPolynomialContext<C>>(
    first: &[Vec<C>],
    second: &[Vec<C>],
    config: OrderedFieldResultantConfig,
    field: &mut F,
) -> Result<OrderedFieldResultant<C>, Error<F::Error>> {
    let mut counted = Counted {
        field,
        limit: config.max_coefficient_operations,
        calls: 0,
    };
    let mut degrees = [None, None];
    for (index, polynomial) in [first, second].into_iter().enumerate() {
        for row in polynomial {
            for (power, coefficient) in row.iter().enumerate() {
                if counted.sign(coefficient)? != Ordering::Equal {
                    degrees[index] = Some(degrees[index].map_or(power, |d: usize| d.max(power)));
                }
            }
        }
    }
    // The final sign callback can cancel after its entry check.
    if crate::work_budget::exhaustion().is_some() {
        return Err(Error::BudgetExhausted);
    }
    if let [Some(m), Some(n)] = degrees {
        let dimension = m.checked_add(n).ok_or(Error::SizeOverflow)?;
        let required = dimension
            .checked_mul(dimension)
            .ok_or(Error::SizeOverflow)?;
        if required > config.max_matrix_entries {
            return Err(Error::MatrixLimit {
                required,
                limit: config.max_matrix_entries,
            });
        }
    }
    let coefficients = ordered_field_resultant_bivariate(
        first,
        second,
        CurveResultantParameter::First,
        &mut counted,
    )
    .map_err(|error| match error {
        OrderedFieldResultantError::Context(error) => error,
        OrderedFieldResultantError::StorageUnavailable => Error::StorageUnavailable,
        OrderedFieldResultantError::BudgetExhausted => Error::BudgetExhausted,
    })?;
    Ok(OrderedFieldResultant {
        coefficients,
        coefficient_operations: counted.calls,
    })
}
