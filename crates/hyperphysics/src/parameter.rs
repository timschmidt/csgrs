//! Admission of physical parameters by strict scalar predicates.

use hyperlimit::{PredicateOutcome, Sign};
use hyperreal::Real;

use crate::{PhysicsError, PhysicsResult, STRICT_PREDICATE_POLICY};

/// Extract a strict decision, preserving the parameter and the native request
/// for further refinement if neither sign nor order was established.
pub(crate) fn decided_parameter<T>(
    parameter: &'static str,
    outcome: PredicateOutcome<T>,
) -> PhysicsResult<T> {
    match outcome {
        PredicateOutcome::Decided { value, .. } => Ok(value),
        PredicateOutcome::Unknown { needed, stage } => Err(PhysicsError::UndecidedParameter {
            parameter,
            needed,
            stage,
        }),
    }
}

/// Admit a strictly positive value. Only proved zero or negative values return
/// the caller's domain error.
pub(crate) fn require_positive(
    parameter: &'static str,
    value: &Real,
    invalid: PhysicsError,
) -> PhysicsResult<()> {
    match decided_parameter(
        parameter,
        hyperlimit::classify_real_sign(value, STRICT_PREDICATE_POLICY),
    )? {
        Sign::Positive => Ok(()),
        Sign::Zero | Sign::Negative => Err(invalid),
    }
}

/// Admit either positive sign or exact zero, returning the domain error only
/// for a proved negative value.
pub(crate) fn require_nonnegative(
    parameter: &'static str,
    value: &Real,
    invalid: PhysicsError,
) -> PhysicsResult<()> {
    match decided_parameter(
        parameter,
        hyperlimit::classify_real_sign(value, STRICT_PREDICATE_POLICY),
    )? {
        Sign::Positive | Sign::Zero => Ok(()),
        Sign::Negative => Err(invalid),
    }
}
