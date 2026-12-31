//! Unvalidated axis-aligned box bounds stored as exact Point3 corners.
//!
//! Ordering, emptiness conventions, containment, and boundary semantics belong to
//! consumers. This carrier performs no comparisons or rounding and has no policy or
//! certainty receipt. Public corner mutation can invalidate a consumer's bounds facts.

use crate::{Point3, Real};

/// Raw 3D minimum/maximum corner carrier, without a validated ordering or fill contract.
///
/// Derived equality compares stored coordinates; it does not compare represented
/// sets under a consumer's corner-normalization or empty-box conventions.
#[derive(Clone, Debug, PartialEq)]
pub struct Aabb {
    /// Intended lower corner; componentwise ordering against maxs is not enforced.
    pub mins: Point3,
    /// Intended upper corner; it may equal or precede mins in the supplied coordinates.
    pub maxs: Point3,
}

impl Aabb {
    /// Store the corners in the supplied order, including inverted bounds.
    ///
    /// A consumer that requires ordered bounds must establish
    /// `mins[i] <= maxs[i]` on every axis under its comparison policy.
    /// Structural equality alone cannot decide the order of distinct expressions.
    #[inline]
    pub const fn new(mins: Point3, maxs: Point3) -> Self {
        Self { mins, maxs }
    }

    /// Construct coincident zero corners at the origin.
    ///
    /// Use a separate absence state such as `Option<Aabb>` when an empty
    /// collection has no extrema. A single point can have these bounds.
    #[inline]
    pub fn origin() -> Self {
        let zero = Real::zero();
        Self::new(
            Point3::new(zero.clone(), zero.clone(), zero.clone()),
            Point3::new(zero.clone(), zero.clone(), zero),
        )
    }
}
