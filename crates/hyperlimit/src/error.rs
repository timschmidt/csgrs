//! Error types for predicate evaluation.
//!
//! A proved domain error can prevent a predicate from running. For example,
//! [`crate::classify_ball3_intersection`] rejects a negative radius but
//! returns an unresolved sign through [`crate::PredicateOutcome::Unknown`].
//! The static capability and scalar messages carry no underlying source.

use core::fmt;

/// Public result alias for operations using the predicate error vocabulary.
pub type Result<T> = core::result::Result<T, PredicateError>;

/// Errors that can occur while evaluating a predicate.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum PredicateError {
    /// The supplied squared radius cannot describe a real circle.
    NegativeRadiusSquared,
    /// A closed ball requires a nonnegative radius.
    NegativeRadius {
        /// Zero-based position of the first rejected ball in argument order.
        operand: usize,
    },
    /// Strict predicate escalation requires a Real predicate capability that is unavailable.
    CapabilityUnavailable(
        /// Name or explanation of the missing capability, supplied by the producer.
        &'static str,
    ),
    /// Real refinement or exact evaluation failed.
    Real(
        /// Static scalar diagnostic; no underlying error object is retained.
        &'static str,
    ),
}

impl fmt::Display for PredicateError {
    /// Identify the invalid operand or prefix the capability or scalar diagnostic.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NegativeRadiusSquared => f.write_str("circle has a negative squared radius"),
            Self::NegativeRadius { operand } => {
                write!(f, "ball operand {operand} has a negative radius")
            }
            Self::CapabilityUnavailable(capability) => {
                write!(f, "predicate capability unavailable: {capability}")
            }
            Self::Real(message) => write!(f, "predicate Real error: {message}"),
        }
    }
}

#[cfg(feature = "std")]
/// Integrate with standard errors without an underlying source or backtrace payload.
impl std::error::Error for PredicateError {}
