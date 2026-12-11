//! Typed input, predicate and construction failures shared by triangulation entry points.

use std::fmt;

/// Result returned by fallible triangulation operations.
pub type Result<T> = std::result::Result<T, Error>;

/// Errors returned by triangulation APIs.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum Error {
    /// Exact coordinate construction failed in the scalar kernel.
    Scalar(
        /// Original scalar-domain, certification or resource diagnostic.
        hyperreal::Problem,
    ),
    /// The requested policy left a decision unresolved. The error records the
    /// consuming predicate name, without the lower-level refinement history.
    PredicateUndecided {
        /// Predicate or Real decision that failed.
        predicate: &'static str,
    },
    /// Input data violates the API contract.
    InvalidInput {
        /// Human-readable reason.
        reason: &'static str,
    },
    /// Ear selection or a cavity triangulation failed to produce a complete triangulation.
    NoEarFound,
    /// Ear clipping would exceed the representable 64-bit cumulative work count.
    EarcutCounterOverflow,
    /// A compiled algorithm is unavailable or a construction needs an unsupported recovery step.
    UnsupportedFeature {
        /// Feature that is not available in the current build or policy.
        feature: &'static str,
    },
}

impl fmt::Display for Error {
    /// Include the failed predicate, input condition or unavailable feature in the message.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Scalar(problem) => write!(f, "coordinate construction failed: {problem}"),
            Self::PredicateUndecided { predicate } => {
                write!(f, "predicate could not be decided: {predicate}")
            }
            Self::InvalidInput { reason } => write!(f, "invalid input: {reason}"),
            Self::EarcutCounterOverflow => write!(f, "earcut diagnostic count exceeds u64"),
            Self::NoEarFound => write!(f, "no valid polygon ear could be found"),
            Self::UnsupportedFeature { feature } => write!(f, "unsupported feature: {feature}"),
        }
    }
}

impl std::error::Error for Error {
    /// Expose the original scalar failure for a failed coordinate construction.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Scalar(problem) => Some(problem),
            _ => None,
        }
    }
}
