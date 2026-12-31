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
    /// The selected policy could not settle a required decision.
    PredicateUndecided {
        /// Predicate or construction whose result the operation required.
        predicate: &'static str,
        /// One unresolved Hyperlimit request, if available. A composite
        /// decision can lack a single request, for example when a qualified
        /// zero cannot justify division. A ring product buffer refusal keeps
        /// [`hyperlimit::RefinementNeed::StorageUnavailable`] here. The request
        /// carries no work budget.
        refinement: Option<hyperlimit::PredicateRefinement>,
    },
    /// An indexed ring references a missing point. Validation stops before
    /// area or containment predicates can consume the invalid traversal.
    InvalidRingIndex(
        /// First bad position, supplied index and size of the source table.
        hyperlimit::error::RingIndexError,
    ),
    /// A simplex has the wrong arity or its coordinate rows cannot form
    /// the required determinant. Affine dependence is a separate decision.
    InvalidSimplex(
        /// Shape diagnostic in the order of the gathered simplex vertices.
        hyperlimit::error::SimplexError,
    ),
    /// Another input precondition failed, such as unsorted hole offsets.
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

#[cfg(any(feature = "cdt", feature = "nd"))]
/// Retain the first missing predicate proof while looking for a decisive
/// alternative. A storage refusal or any other error stops the search.
/// Callers must propagate the saved error if the search is inconclusive.
pub(crate) fn candidate_decision<T>(
    result: Result<T>,
    undecided: &mut Option<Error>,
) -> Result<Option<T>> {
    match result {
        Ok(value) => Ok(Some(value)),
        Err(error) if error.is_deferrable_predicate() => {
            undecided.get_or_insert(error);
            Ok(None)
        }
        Err(error) => Err(error),
    }
}

#[cfg(any(feature = "earcut", feature = "cdt", feature = "nd"))]
impl Error {
    /// An independent witness may replace an unresolved optional predicate.
    /// A failed reservation must reach the caller even during a search.
    pub(crate) fn is_deferrable_predicate(&self) -> bool {
        use hyperlimit::{PredicateRefinement, RefinementNeed};
        matches!(
            self,
            Self::PredicateUndecided {
                refinement: None
                    | Some(PredicateRefinement {
                        needed: RefinementNeed::RealRefinement
                            | RefinementNeed::ExactArithmetic
                            | RefinementNeed::Unsupported,
                        ..
                    }),
                ..
            }
        )
    }
}

impl fmt::Display for Error {
    /// Describe the failed input, decision, construction or resource request.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Scalar(problem) => write!(f, "coordinate construction failed: {problem}"),
            Self::PredicateUndecided {
                predicate,
                refinement,
            } => {
                write!(f, "predicate could not be decided: {predicate}")?;
                if let Some(request) = refinement {
                    write!(f, " ({request})")?;
                }
                Ok(())
            }
            Self::InvalidRingIndex(source) => write!(f, "invalid ring index: {source}"),
            Self::InvalidSimplex(source) => write!(f, "invalid simplex: {source}"),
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
    /// Expose the original scalar, predicate, shape or collection reservation diagnostic.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Scalar(problem) => Some(problem),
            Self::InvalidRingIndex(source) => Some(source),
            Self::InvalidSimplex(source) => Some(source),
            Self::PredicateUndecided {
                refinement: Some(request),
                ..
            } => Some(request),
            Self::ReservationFailed { source, .. } => Some(source),
            _ => None,
        }
    }
}
