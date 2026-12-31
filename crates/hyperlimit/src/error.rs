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

/// A shape defect that prevents forming a simplex determinant.
///
/// Dimension comes from the first vertex. Validation checks the vertex
/// count before checking further rows in order, then checks the query.
/// Coincidence and affine dependence are valid determinant inputs.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SimplexError {
    /// No first vertex from which to infer dimension.
    Empty,
    /// The first vertex has no coordinates.
    ZeroDimension,
    /// The number of vertices differs from the dimension plus one.
    VertexCount {
        /// Required number of vertices.
        expected: usize,
        /// Supplied number of vertices, excluding any query.
        actual: usize,
    },
    /// A subsequent vertex differs in width from the first.
    VertexDimension {
        /// Zero-based index of the first mismatched vertex.
        vertex: usize,
        /// Coordinate count of the first vertex.
        expected: usize,
        /// Coordinate count of the mismatched vertex.
        actual: usize,
    },
    /// The sphere query lies in a different ambient dimension.
    QueryDimension {
        /// Coordinate count of each simplex vertex.
        expected: usize,
        /// Coordinate count of the query.
        actual: usize,
    },
}

impl fmt::Display for SimplexError {
    /// Identify the failed shape requirement and, when known, both counts.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Empty => f.write_str("simplex has no vertices"),
            Self::ZeroDimension => f.write_str("simplex dimension must be positive"),
            Self::VertexCount { expected, actual } => {
                write!(f, "simplex has {actual} vertices, expected {expected}")
            }
            Self::VertexDimension {
                vertex,
                expected,
                actual,
            } => write!(
                f,
                "simplex vertex {vertex} has dimension {actual}, expected {expected}"
            ),
            Self::QueryDimension { expected, actual } => write!(
                f,
                "sphere query has dimension {actual}, expected {expected}"
            ),
        }
    }
}

/// Shape validation uses only slice lengths and has no underlying error.
#[cfg(feature = "std")]
impl std::error::Error for SimplexError {}

/// First invalid vertex reference in an indexed [`crate::RingView`].
///
/// The traversal cannot be evaluated until the index or point table changes.
/// Even short walks and unvisited suffixes must have valid references.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct RingIndexError {
    /// Zero-based position in the supplied traversal.
    pub position: usize,
    /// Point-table index stored at that position.
    pub index: usize,
    /// Number of entries in the supplied point table.
    pub vertex_count: usize,
}

impl fmt::Display for RingIndexError {
    /// Identify the offending position, reference and available table size.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "ring position {} references vertex {} in a table of {} vertices",
            self.position, self.index, self.vertex_count
        )
    }
}

/// Index validation reads only the traversal and table length and has no cause.
#[cfg(feature = "std")]
impl std::error::Error for RingIndexError {}
