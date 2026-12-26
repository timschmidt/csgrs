//! Fixed-size matrix support.
//!
//! The performance-sensitive implementation is kept in [`core`]. The sibling
//! modules document the semantic areas of that implementation so the matrix
//! directory remains navigable without moving hot kernels across more module
//! boundaries than necessary.

/// Matrix storage, structural facts, arithmetic, and transform implementation.
mod core;

/// Navigation notes for immediate batch operations implemented in `core`.
mod batch;
/// Navigation notes for determinant kernels implemented in `core`.
mod determinant;
/// Navigation notes for inverse kernels implemented in `core`.
mod inverse;
/// Navigation notes for matrix operators implemented in `core`.
mod ops;
/// Navigation notes for matrix-vector transforms implemented in `core`.
mod transform;
/// Navigation notes for row-major matrix types implemented in `core`.
mod types;

/// Stores nine editable real expressions in row-major order.
pub use core::Matrix3;
/// Retains three-lane row and column masks for sparse arithmetic.
pub use core::Matrix3StructuralFacts;
/// Uses the last row and linear block to recognize affine specializations.
pub use core::Matrix3TransformKind;
/// Stores sixteen editable real expressions in row-major order.
pub use core::Matrix4;
/// Combines row and column support with recognized scalar and shape facts.
pub use core::Matrix4StructuralFacts;
/// Distinguishes signed permutations and affine specializations when recognized.
pub use core::Matrix4TransformKind;
/// Selects candidate arithmetic paths from known matrix sparsity and shape.
pub use core::MatrixDeterminantScheduleHint;
/// Encodes a single row choice for signed permutations of homogeneous coordinates.
pub use core::SignedAxis4;
/// Retains four signed coordinate choices whose input indices are distinct.
pub use core::SignedPermutation4;
