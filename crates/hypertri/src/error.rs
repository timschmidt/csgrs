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
    /// Adding another line of three or more distinct indices would exceed the 32-bit line count.
    CollinearLineCountOverflow,
    /// A collection could not reserve its backing storage.
    ReservationFailed {
        /// Construction that requested the storage.
        operation: &'static str,
        /// Reservation failure reported by the collection, including size or allocator refusal.
        source: std::collections::TryReserveError,
    },
    /// A compiled algorithm is unavailable or a construction needs an unsupported recovery step.
    UnsupportedFeature {
        /// Feature that is not available in the current build or policy.
        feature: &'static str,
    },
}

impl fmt::Display for Error {
    /// Describe the failed input, decision, construction or resource request.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Scalar(problem) => write!(f, "coordinate construction failed: {problem}"),
            Self::PredicateUndecided { predicate } => {
                write!(f, "predicate could not be decided: {predicate}")
            }
            Self::InvalidInput { reason } => write!(f, "invalid input: {reason}"),
            Self::EarcutCounterOverflow => write!(f, "earcut diagnostic count exceeds u64"),
            Self::ReservationFailed { operation, source } => {
                write!(f, "{operation} could not reserve storage: {source}")
            }
            Self::CollinearLineCountOverflow => write!(f, "collinear line count exceeds u32"),
            Self::NoEarFound => write!(f, "no valid polygon ear could be found"),
            Self::UnsupportedFeature { feature } => write!(f, "unsupported feature: {feature}"),
        }
    }
}

impl std::error::Error for Error {
    /// Expose the original scalar or collection reservation failure when available.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Scalar(problem) => Some(problem),
            Self::ReservationFailed { source, .. } => Some(source),
            _ => None,
        }
    }
}
