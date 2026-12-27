//! Shared definitions of selected fields and values, without live proof caches.

mod encode;
mod replay;

use super::{SelectedPolynomialError, SelectedPolynomialValue};
use crate::radical_expression::TwoSquareRootExpression;
use crate::{DenseTensorPolynomial, SymbolId};
use hyperreal::Real;

/// A selected native root's original data, with no trusted validation flags.
/// Positive-width native intervals own `(lower, upper]`; an exact point witness
/// retains the native root admission contract even in a wider interval.
#[derive(Clone, Debug)]
pub struct SelectedPolynomialRootDefinition {
    /// Constraint identity carried back into the native root representation.
    pub constraint_index: usize,
    /// Symbol that labels this root in the source system.
    pub symbol: SymbolId,
    /// Index identifying this isolating interval in the source constraint.
    pub interval_index: usize,
    /// Original univariate coefficients in ascending powers, rechecked on admission.
    pub polynomial: Vec<Real>,
    /// Lower selection bound for the native root.
    pub lower: Real,
    /// Upper selection bound for the native root.
    pub upper: Real,
    /// Optional exact coordinate witness, checked against the equation and the interval.
    pub exact_root: Option<Real>,
}

/// One definition record. Every index references an earlier record of the
/// required type. Native base expressions retain both nonnegative square roots;
/// polynomial values retain rational functions in their selected generator.
#[derive(Clone, Debug)]
pub enum SelectedPolynomialDefinitionNode {
    /// Construct a native field over selected roots with two nonnegative speed squares.
    NativeBase {
        /// Ordered roots defining the axes of each tensor.
        sources: Vec<SelectedPolynomialRootDefinition>,
        /// Squared speed defining the first nonnegative radical.
        first_speed_squared: DenseTensorPolynomial,
        /// Squared speed defining the second nonnegative radical.
        second_speed_squared: DenseTensorPolynomial,
    },
    /// Adjoin the positive square root of a strictly positive parent-field value.
    NativeExtension {
        /// Earlier native field to extend.
        parent: usize,
        /// Earlier native value in the parent, checked for strict positivity.
        radicand: usize,
    },
    /// Evaluate four tensor coefficients in the native basis of two radicals and their product.
    NativeBaseValue {
        /// Earlier native base whose roots give the tensor axes.
        field: usize,
        /// Coefficients of one, each radical and their product, with one tensor axis per base root.
        expression: TwoSquareRootExpression<DenseTensorPolynomial>,
    },
    /// Combine two parent-field values as retained + radical × √radicand.
    NativeExtensionValue {
        /// Earlier native extension that supplies the square root.
        field: usize,
        /// Parent-field coefficient of one.
        retained: usize,
        /// Parent-field multiplier of the new radical.
        radical: usize,
    },
    /// Expose a recursive quadratic field as the base of a selected polynomial tower.
    NativeField {
        /// Earlier native base or extension record.
        native: usize,
    },
    /// Select the unique distinct real root inside the open interval. A root at either bound invalidates the selector.
    PolynomialField {
        /// Earlier selected field containing the coefficients.
        parent: usize,
        /// Ordered value references for ascending powers of the generator.
        coefficients: Vec<usize>,
        /// Strict lower bound for the selected generator.
        lower: Real,
        /// Strict upper bound for the selected generator.
        upper: Real,
    },
    /// Replays a common-field construction, including its original selected
    /// generator correspondences. Both references name earlier field records.
    /// This is an operation recipe, not a trusted equality assertion.
    JoinedField {
        /// Earlier selected field used as the first join operand.
        first: usize,
        /// Earlier selected field whose generator correspondence the join must reconstruct.
        second: usize,
    },
    /// Represent a quotient in a selected field backed by a recursive quadratic field.
    NativeValue {
        /// Earlier selected field wrapping the native coefficient field.
        field: usize,
        /// Earlier native value supplying the dividend.
        numerator: usize,
        /// Earlier native divisor, checked for nonzero sign before normalization.
        denominator: usize,
    },
    /// Represent a rational function of the chosen generator over its parent field.
    PolynomialValue {
        /// Earlier selected extension providing the generator.
        field: usize,
        /// Value references for ascending numerator coefficients in its parent field.
        numerator: Vec<usize>,
        /// Value references for ascending denominator coefficients, checked at the selected root.
        denominator: Vec<usize>,
    },
}

/// A finite, shared definition graph, suitable for a format owner to encode.
///
/// This is a scalar definition, not a curve's source/incidence provenance.
/// `Real` payloads must use validated exact scalar interchange at a byte
/// boundary. No wire format or geometric replay is implied by this type.
#[derive(Clone, Debug)]
pub struct SelectedPolynomialDefinition {
    /// Construction records in dependency order, including any records unused by the outputs.
    pub nodes: Vec<SelectedPolynomialDefinitionNode>,
    /// Output value indices, preserving order and repeated outputs.
    pub roots: Vec<usize>,
}

/// The graph needs more records than the inclusive limit permits. Export and replay discard partial results.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct SelectedPolynomialNodeLimit {
    /// Maximum number of construction records permitted by the caller.
    pub limit: usize,
}

/// Export stops before publishing any records or output indices.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SelectedPolynomialExportError {
    /// Another distinct construction record would exceed the caller's allowance.
    NodeLimit(
        /// Inclusive upper bound on the number of records.
        SelectedPolynomialNodeLimit,
    ),
    /// A traversal table, output list or retained coefficient buffer could
    /// not be reserved. Retry with the same values when storage is available.
    StorageUnavailable,
}

impl From<std::collections::TryReserveError> for SelectedPolynomialExportError {
    /// Preserve reservation failure independently of the record count.
    fn from(_: std::collections::TryReserveError) -> Self {
        Self::StorageUnavailable
    }
}

/// Replay failure before any output is published.
#[derive(Debug)]
pub enum SelectedPolynomialReplayError<E> {
    /// A forward, absent, or wrongly typed reference. For roots, `node` equals
    /// the number of graph records.
    InvalidReference {
        /// Record being read, or the graph length when reading the outputs.
        node: usize,
        /// Requested index that is absent, forward or of the wrong kind.
        reference: usize,
    },
    /// Native root data failed the original algebraic field admission.
    InvalidNativeRoot {
        /// Index of the native base record.
        node: usize,
        /// Position of the rejected selection in that base’s ordered roots.
        source: usize,
    },
    /// A native base square is negative, or an extension square is not positive.
    InvalidRadicand {
        /// Index of the base or extension that supplied the invalid square.
        node: usize,
    },
    /// A value has the wrong native variant, tensor rank, or coefficient field.
    InvalidCoordinates {
        /// Index of the record whose coefficient field, tensor rank or native kind was incompatible.
        node: usize,
    },
    /// The input has more construction records than the supplied limit.
    NodeLimit(
        /// Caller’s record bound.
        SelectedPolynomialNodeLimit,
    ),
    /// Original selection, arithmetic, denominator, or context error.
    Field(
        /// Error propagated from the underlying field operation.
        SelectedPolynomialError<E>,
    ),
}

impl<E> From<SelectedPolynomialError<E>> for SelectedPolynomialReplayError<E> {
    /// Preserve the original field error on the replay boundary.
    fn from(error: SelectedPolynomialError<E>) -> Self {
        Self::Field(error)
    }
}

impl<E> From<super::SelectedPolynomialArithmeticError> for SelectedPolynomialReplayError<E> {
    /// Apply the same field error conversion as live arithmetic so replay
    /// preserves retryable coefficient storage failures.
    fn from(error: super::SelectedPolynomialArithmeticError) -> Self {
        Self::Field(error.into())
    }
}

impl SelectedPolynomialDefinition {
    /// Export the reachable definitions in dependency order. Each shared
    /// allocation has one record. Repeated outputs keep their positions and
    /// point to that record. Distinct allocations can represent equal values.
    /// No address, proof cache or scalar approximation is exported as evidence.
    ///
    /// `node_limit` bounds the number of distinct records, including fields.
    /// An empty slice needs no records. Exceeding the inclusive bound gives
    /// [`SelectedPolynomialExportError::NodeLimit`]. Refused graph and coefficient
    /// buffers give [`SelectedPolynomialExportError::StorageUnavailable`].
    /// Neither failure publishes a partial graph. The limit does not bound
    /// output multiplicity, coefficient size, total memory, work or cancellation.
    /// Scalar copies retain their own allocation behavior.
    pub fn from_values(
        values: &[SelectedPolynomialValue],
        node_limit: usize,
    ) -> Result<Self, SelectedPolynomialExportError> {
        encode::encode(values, node_limit)
    }
}
