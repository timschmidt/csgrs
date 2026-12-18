//! Predicate-facing point aliases.
//!
//! Point storage and structural point facts live in `hyperlattice`. This module
//! keeps the existing `hyperlimit::geometry` API as the predicate-facing import
//! point while avoiding a second owner for shared-scale and sparse point facts.

/// Hyperlattice supplies both scalar components without a predicate-specific conversion.
///
pub use hyperlattice::Point2;
/// Zero support and symbolic dependencies can guide planar filters.
///
pub use hyperlattice::Point2Facts;
/// Hyperlattice supplies all three spatial components without rounding.
///
pub use hyperlattice::Point3;
/// Coordinate structure guides fixed-input scheduling for spatial predicates.
///
pub use hyperlattice::Point3Facts;
/// The borrowed representation preserves the scalar inputs for other arithmetic paths.
///
pub use hyperlattice::PointSharedScaleView;
