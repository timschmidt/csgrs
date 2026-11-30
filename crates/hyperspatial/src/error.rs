//! Typed failures surfaced by exact coordinate construction and transformation.

use hyperlimit::{Escalation, RefinementNeed};
use hyperreal::Problem;

/// A failed transformation or construction; never a successful zero coordinate.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum Error {
    /// Input violates a stated domain precondition.
    InvalidInput(
        /// Domain constraint violated by this input.
        &'static str,
    ),
    /// A native scalar operation failed.
    Scalar(
        /// Original Hyperreal failure, also exposed as the error source.
        Problem,
    ),
    /// A domain/branch decision could not be established under the policy.
    Unknown {
        /// The unresolved domain claim.
        claim: &'static str,
        /// Required additional predicate capability.
        needed: RefinementNeed,
        /// Stage at which the predicate stopped.
        stage: Escalation,
    },
    /// A spatial resource limit was reached or the batch output could not be reserved.
    ResourceExhausted(
        /// Name of the exhausted limit or failed batch allocation.
        &'static str,
    ),
    /// Cooperative cancellation was requested.
    Cancelled,
    /// Coordinates and operation use different reference frames or epochs.
    ReferenceMismatch,
    /// Local coordinates belong to a different prepared anchor.
    LocalFrameMismatch,
    /// Geodetic input and operation use different reference surfaces.
    EllipsoidMismatch,
    /// Projected coordinates belong to another prepared projection.
    ProjectionMismatch,
    /// The projection has no finite value at this location.
    ProjectionSingularity(
        /// Projection condition that prevents a finite result.
        &'static str,
    ),
    /// The selected inverse has multiple solutions or needs a pole convention.
    AmbiguousInverse(
        /// Degenerate locus or missing selection convention.
        &'static str,
    ),
}

impl From<Problem> for Error {
    /// Wrap a scalar failure while retaining its concrete cause.
    fn from(value: Problem) -> Self {
        Self::Scalar(value)
    }
}

impl std::fmt::Display for Error {
    /// Display the variant and diagnostic fields using their debug representation.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{self:?}")
    }
}

impl std::error::Error for Error {
    /// Expose the underlying Hyperreal problem for scalar failures.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Scalar(problem) => Some(problem),
            _ => None,
        }
    }
}

/// Fallible native operation result.
pub type Result<T> = std::result::Result<T, Error>;
