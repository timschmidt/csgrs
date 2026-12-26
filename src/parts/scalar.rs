//! Strict comparisons for assembly frames and drawings.
//!
//! Direction and dimension admission preserve predicate failures in [`crate::Error`].
//! Optional drawing comparisons still return `None` when the ordering is unknown.

use std::cmp::Ordering;

use hyperlattice::{Matrix4, Point3, Real, Vector3};

use crate::context::GeometryDecisions;
use crate::{Error, GeometryContext};

/// Decide whether the squared length is zero under the strict modeling policy.
/// The predicate label accompanies any undecided sign or storage refusal.
pub(super) fn vector_is_zero(
    vector: &Vector3,
    predicate: &'static str,
) -> Result<bool, Error> {
    let length_squared = vector.dot(vector);
    let sign =
        GeometryDecisions::new(GeometryContext::STRICT).sign(&length_squared, predicate)?;
    Ok(sign == hyperreal::RealSign::Zero)
}

/// Require a nonzero direction without normalizing it. Only a proved zero
/// becomes a parameter error. Sign admission alone supplies no unit vector.
pub(super) fn require_direction(vector: &Vector3, name: &'static str) -> Result<(), Error> {
    if vector_is_zero(vector, name)? {
        return Err(Error::ZeroParameter { name });
    }
    Ok(())
}

/// Compares scalar values strictly, returning absence rather than a guessed ordering on uncertainty.
pub(super) fn real_cmp(lhs: &Real, rhs: &Real) -> Option<Ordering> {
    hyperlimit::compare_reals(lhs, rhs, crate::PREDICATE_POLICY).value()
}

/// Tests strictly decided value equality, not structural identity; uncertainty stays absent.
pub(super) fn real_eq(lhs: &Real, rhs: &Real) -> Option<bool> {
    real_cmp(lhs, rhs).map(|ordering| ordering == Ordering::Equal)
}

/// Tests strictly decided less-than, preserving an unresolved comparison as absence.
pub(super) fn real_lt(lhs: &Real, rhs: &Real) -> Option<bool> {
    real_cmp(lhs, rhs).map(|ordering| ordering == Ordering::Less)
}

/// Tests strictly decided less-than-or-equal, preserving unresolved comparison as absence.
pub(super) fn real_le(lhs: &Real, rhs: &Real) -> Option<bool> {
    real_cmp(lhs, rhs).map(|ordering| ordering != Ordering::Greater)
}

/// Tests strictly decided greater-than, preserving an unresolved comparison as absence.
pub(super) fn real_gt(lhs: &Real, rhs: &Real) -> Option<bool> {
    real_cmp(lhs, rhs).map(|ordering| ordering == Ordering::Greater)
}

/// Tests strictly decided greater-than-or-equal, preserving unresolved comparison as absence.
pub(super) fn real_ge(lhs: &Real, rhs: &Real) -> Option<bool> {
    real_cmp(lhs, rhs).map(|ordering| ordering != Ordering::Less)
}

/// Builds a native affine translation from cloned exact offset components, without projection.
pub(super) fn translation(offset: &Vector3) -> Matrix4 {
    Matrix4::affine_translation([
        offset.0[0].clone(),
        offset.0[1].clone(),
        offset.0[2].clone(),
    ])
}

/// Evaluates `start + parameter * (end - start)` in native scalars on each axis.
/// Does not constrain the parameter to the unit interval; extrapolation is allowed.
pub(super) fn lerp_point(start: &Point3, end: &Point3, parameter: &Real) -> Point3 {
    Point3::new(
        &start.x + (&end.x - &start.x) * parameter,
        &start.y + (&end.y - &start.y) * parameter,
        &start.z + (&end.z - &start.z) * parameter,
    )
}
