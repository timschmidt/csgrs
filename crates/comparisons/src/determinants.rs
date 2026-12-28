//! Orientation, signed determinants and the oriented circle test.
//!
//! Supply signed integer coordinates in point order. CORE constructs
//! expressions from the integers before evaluating any differences.
//! The sign queries return native observations in −1..=1. They carry
//! no Hyperlimit certainty receipt. The determinant queries convert
//! only the final expression to binary64 and can lose low bits.
//!
//! Native statuses distinguish malformed arguments (−2), a degenerate
//! defining circle (−3), caught exceptions (−4), caught allocation
//! failures (−5) and nonfinite projections (−7). No work or memory
//! budget is imposed. Native aborts remain possible. Run serially.

use crate::{OracleError, finish, signed_result};
use std::ffi::c_int;

unsafe extern "C" {
    /// Read three XY pairs and return their turn or a negative error below −1.
    fn ec_orientation2(count: usize, coordinates: *const i64) -> c_int;
    /// Write the finite projection of the planar determinant on success.
    fn ec_determinant2_projection(count: usize, coordinates: *const i64, out: *mut f64) -> c_int;
    /// Check the defining triple before testing the fourth XY pair.
    fn ec_incircle2(count: usize, coordinates: *const i64) -> c_int;
    /// Read four XYZ triples and report the sign of the translated determinant.
    fn ec_orientation3(count: usize, coordinates: *const i64) -> c_int;
    /// Write the finite projection of the spatial determinant on success.
    fn ec_determinant3_projection(count: usize, coordinates: *const i64, out: *mut f64) -> c_int;
}

/// Return +1 for a counterclockwise turn ABC, −1 for clockwise
/// and zero for collinear points, including repetitions.
pub fn orientation2(coordinates: [i64; 6]) -> Result<i32, OracleError> {
    // SAFETY: the array supplies all three XY pairs through the call.
    signed_result("orientation2", unsafe {
        ec_orientation2(coordinates.len(), coordinates.as_ptr())
    })
}

/// Project det(B−A, C−A), twice the signed triangle area. With A
/// at the origin this is the wedge of B and C. For the sign alone
/// use [`orientation2`].
pub fn determinant2_projection(coordinates: [i64; 6]) -> Result<f64, OracleError> {
    let mut out = 0.;
    // SAFETY: three complete XY pairs and a disjoint writable scalar.
    let status =
        unsafe { ec_determinant2_projection(coordinates.len(), coordinates.as_ptr(), &mut out) };
    finish("determinant2_projection", status, out)
}

/// Test D against the oriented circle ABC. For counterclockwise ABC,
/// +1 is inside and −1 outside. Reversing the winding negates the
/// answer. A point on the circle gives zero. Collinear or repeated
/// defining points give −3 before CORE can terminate the process.
pub fn incircle2(coordinates: [i64; 8]) -> Result<i32, OracleError> {
    // SAFETY: the three defining pairs and query remain live.
    signed_result("incircle2", unsafe {
        ec_incircle2(coordinates.len(), coordinates.as_ptr())
    })
}

/// Return the sign of det(A−D, B−D, C−D). Coplanar input gives zero.
/// For the origin followed by the positive X, Y and Z unit points
/// in that order the sign is −1.
pub fn orientation3(coordinates: [i64; 12]) -> Result<i32, OracleError> {
    // SAFETY: four complete XYZ triples remain live.
    signed_result("orientation3", unsafe {
        ec_orientation3(coordinates.len(), coordinates.as_ptr())
    })
}

/// Project det(A−D, B−D, C−D), six times the signed tetrahedral
/// volume. The native signed determinant uses the same order as
/// [`orientation3`], including a zero result for coplanar points.
pub fn determinant3_projection(coordinates: [i64; 12]) -> Result<f64, OracleError> {
    let mut out = 0.;
    // SAFETY: four complete XYZ triples and a disjoint writable scalar.
    let status =
        unsafe { ec_determinant3_projection(coordinates.len(), coordinates.as_ptr(), &mut out) };
    finish("determinant3_projection", status, out)
}

#[cfg(test)]
mod tests {
    //! Exercise invalid C arguments that safe array callers cannot supply.
    use super::*;

    /// Reject null, short and surplus ranges before reading any point.
    /// Projected outputs must retain their original contents.
    #[test]
    fn malformed_determinants_do_not_publish_results() {
        let coords = [1_i64; 13];
        let mut out = 17.;
        // SAFETY: invalid pointers and counts must fail before access.
        // All nonnull inputs have space for the supplied count.
        unsafe {
            for (query, n) in [
                (
                    ec_orientation2 as unsafe extern "C" fn(usize, *const i64) -> c_int,
                    6,
                ),
                (ec_orientation3, 12),
                (ec_incircle2, 8),
            ] {
                assert_eq!(query(n, std::ptr::null()), -2);
                for count in [0, n - 1, n + 1] {
                    assert_eq!(query(count, coords.as_ptr()), -2);
                }
            }
            for (query, n) in [
                (
                    ec_determinant2_projection
                        as unsafe extern "C" fn(usize, *const i64, *mut f64) -> c_int,
                    6,
                ),
                (ec_determinant3_projection, 12),
            ] {
                assert_eq!(query(n, std::ptr::null(), &mut out), -2);
                assert_eq!(query(n, coords.as_ptr(), std::ptr::null_mut()), -2);
                for count in [0, n - 1, n + 1] {
                    assert_eq!(query(count, coords.as_ptr(), &mut out), -2);
                }
            }
        }
        assert_eq!(out, 17.);
    }
}
