//! Compute the full quotient norm of one bivariate equation after strict source admission.

use hyperreal::Real;

use super::{LocalFieldError, replay_local_algebraic_field_selection};
use crate::algebraic::AlgebraicRootRepresentation;
use crate::bivariate_arithmetic::zero_power_row;
use crate::curve_resultant::{
    BivariatePolynomial, CurveResultantParameter, bivariate_polynomial_is_empty,
    fiber_coefficient_polynomials,
};
use crate::resultant::{FiberNormScale, quotient_ring_fiber_resultant_polynomial};

/// Outcome of a bivariate quotient norm or a tagged tensor projection.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AlgebraicFiberProjectionStatus {
    /// A candidate polynomial was constructed. The bivariate norm can be identically zero.
    Constructed,
    /// A supplied selector failed replay or a tagged tensor has the wrong number of axes.
    InvalidEvidence,
    /// A tagged source constraint could not be made square-free or reduced on a tensor axis.
    UnsupportedCoefficient,
    /// The retained polynomial requires a larger quotient matrix than the caller admitted.
    DegreeLimitExceeded {
        /// Degree of the supplied defining polynomial after selection validation.
        degree: usize,
        /// Largest admitted quotient matrix dimension.
        limit: usize,
    },
    /// Selection, elimination or a required coefficient proof was inconclusive.
    Undecided,
    /// The enclosing operation declined this algebraic projection.
    BudgetExhausted,
    /// A proof row, tensor row or quotient matrix could not be reserved. No
    /// coefficients are published. The original inputs remain reusable.
    StorageUnavailable,
}

/// Projection over the input coefficient domain. Interpret the candidate
/// roots using the source selections and the construction that produced it.
/// A tagged projection can remove repeated carrier factors.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicFiberProjectionReport {
    /// Final construction status.
    pub status: AlgebraicFiberProjectionStatus,
    /// Ascending powers of the remaining parameter. Failure leaves this
    /// vector empty. The constant row `[0]` denotes the zero polynomial.
    pub coefficients: Vec<Real>,
}

/// Projects one bivariate fiber through a degree-bounded algebraic quotient ring.
///
/// For a positive-degree carrier `P(x)` and equation `F(x, y)`, return
/// the determinant of multiplication by `F` modulo `P`, up to nonzero
/// constant scale. The retained axis is `x` in this notation. Its other
/// roots also contribute, with multiplicity. Even when the selected
/// specialization is nonzero, an identically zero specialization at
/// another root can make the entire norm zero. Replay candidates against
/// the selected source before drawing conclusions about that fiber.
///
/// Missing coefficients are zero. A grid without entries gives `[0]`
/// after the same promotion, strict selection replay and degree check as
/// a nonempty grid. An explicit point must satisfy `P(x) = 0`.
/// An interval without a point must isolate a single distinct root,
/// counting a proper interval as `(lower, upper]`.
///
/// `max_source_degree` bounds the matrix dimension. Rational inputs
/// use a fraction-free integer determinant. Other supported exact
/// coefficients can require exponentially many subset states. The
/// dimension limit does not bound entry degrees, scalar sizes or total
/// work. For a grid with entries, retaining the first axis transposes the rows.
/// Retaining the second borrows the original rows.
///
/// One promotion is charged before replay. An exhausted norm returns
/// `BudgetExhausted`. A checked reservation failure during replay, input
/// transposition, elimination or output allocation gives `StorageUnavailable`.
pub fn project_bivariate_fiber_at_algebraic_parameter(
    polynomial: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    retained_root: &AlgebraicRootRepresentation,
    max_source_degree: usize,
) -> AlgebraicFiberProjectionReport {
    if crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1).is_err() {
        return AlgebraicFiberProjectionReport {
            status: AlgebraicFiberProjectionStatus::BudgetExhausted,
            coefficients: Vec::new(),
        };
    }
    // This quotient-ring norm needs only the immutable defining polynomial.
    // Share the exact LocalAlgebraicField admission boundary, then avoid
    // cloning the complete refinable root and constructing an unused cache.
    if let Err(error) = replay_local_algebraic_field_selection(retained_root) {
        return AlgebraicFiberProjectionReport {
            status: match error {
                LocalFieldError::InvalidEvidence => AlgebraicFiberProjectionStatus::InvalidEvidence,
                LocalFieldError::StorageUnavailable => {
                    AlgebraicFiberProjectionStatus::StorageUnavailable
                }
                LocalFieldError::BudgetExhausted => AlgebraicFiberProjectionStatus::BudgetExhausted,
                _ => AlgebraicFiberProjectionStatus::Undecided,
            },
            coefficients: Vec::new(),
        };
    }
    let degree = retained_root.polynomial_coefficients.len() - 1;
    if degree > max_source_degree {
        return AlgebraicFiberProjectionReport {
            status: AlgebraicFiberProjectionStatus::DegreeLimitExceeded {
                degree,
                limit: max_source_degree,
            },
            coefficients: Vec::new(),
        };
    }
    let project = |rows: &[Vec<Real>]| {
        quotient_ring_fiber_resultant_polynomial(
            &retained_root.polynomial_coefficients,
            rows,
            max_source_degree,
            FiberNormScale::RootPolynomial,
        )
    };
    let coefficients = if bivariate_polynomial_is_empty(polynomial) {
        // Every column of multiplication by zero vanishes. The generic
        // determinant needs at least one fiber coefficient row.
        zero_power_row(1).map(Some)
    } else {
        match retained_parameter {
            CurveResultantParameter::First => {
                fiber_coefficient_polynomials(polynomial, retained_parameter)
                    .and_then(|rows| project(&rows))
            }
            CurveResultantParameter::Second => project(&polynomial.coefficients),
        }
    };
    if crate::work_budget::exhaustion().is_some() {
        return AlgebraicFiberProjectionReport {
            status: AlgebraicFiberProjectionStatus::BudgetExhausted,
            coefficients: Vec::new(),
        };
    }
    match coefficients {
        Ok(Some(coefficients)) => AlgebraicFiberProjectionReport {
            status: AlgebraicFiberProjectionStatus::Constructed,
            coefficients,
        },
        failure => AlgebraicFiberProjectionReport {
            status: if failure.is_err() {
                AlgebraicFiberProjectionStatus::StorageUnavailable
            } else {
                AlgebraicFiberProjectionStatus::Undecided
            },
            coefficients: Vec::new(),
        },
    }
}

#[cfg(test)]
mod tests;
