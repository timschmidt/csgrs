//! Planar line and closed segment observations from the pinned CORE oracle.
//!
//! Supply consecutive integer XY pairs A, B, C and D in argument order.
//! Each predicate sends only the points it needs. Lines and segment
//! parallelism require distinct endpoints. Other segment queries expose
//! CORE's behavior even for singletons. Run small fixtures serially.
//!
//! [`OracleError::status`] preserves invalid arguments (−2), missing
//! directions (−3), native exceptions or unexpected geometry (−4),
//! caught allocation failure (−5), nonfinite projection (−7) and a
//! coordinate interval still ambiguous about zero (−8).
//! A successful report can reproduce a native defect. Arithmetic cost
//! and native process aborts remain outside the adapter's control.

use super::OracleError;
use std::ffi::c_int;

unsafe extern "C" {
    /// Test strict betweenness using three consecutive points.
    fn ec_between2(count: usize, coordinates: *const i64) -> c_int;
    /// Read 4, 6 or 8 integers according to the line predicate.
    fn ec_line2_relation(operation: c_int, count: usize, coordinates: *const i64) -> c_int;
    /// Read 6 or 8 integers according to the closed segment predicate.
    fn ec_segment2_relation(operation: c_int, count: usize, coordinates: *const i64) -> c_int;
    /// Write a finite XY pair only on status zero. Status 1 means distinct
    /// parallels and status 2 means the whole supporting line.
    fn ec_line2_intersection_projection(
        count: usize,
        coordinates: *const i64,
        output: *mut f64,
    ) -> c_int;
}

/// A supporting-line intersection with only the point coordinates
/// projected to binary64. Topology comes from the native object type.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Line2IntersectionProjection {
    /// Proper parallel lines with no common point.
    Parallel,
    /// The entire line AB, regardless of direction or endpoint spacing.
    Coincident,
    /// One common point. Each coordinate can lose low bits.
    Point(
        /// The finite x and y observations in that order.
        [f64; 2],
    ),
}

/// Accept only native Boolean reports, preserving all unexpected codes.
fn boolean_result(operation: &'static str, status: i32) -> Result<bool, OracleError> {
    match status {
        0 => Ok(false),
        1 => Ok(true),
        _ => Err(OracleError { status, operation }),
    }
}

/// For orientations and dimensions, −1 is a geometric observation.
fn signed_result(operation: &'static str, status: i32) -> Result<i32, OracleError> {
    match status {
        -1..=1 => Ok(status),
        _ => Err(OracleError { status, operation }),
    }
}

/// Whether B lies strictly between A and C. CORE requires collinearity
/// and a negative dot product of BA and BC. Equal endpoints give false.
pub fn between2(coordinates: [i64; 6]) -> Result<bool, OracleError> {
    // SAFETY: all three points remain live through return.
    let status = unsafe { ec_between2(coordinates.len(), coordinates.as_ptr()) };
    boolean_result("ec_between2", status)
}

/// Report the member orientation of C relative to AB. CORE uses −1 on the
/// left, 0 on the line and 1 on the right, opposite to the free turn test.
pub fn line2_orientation(coordinates: [i64; 6]) -> Result<i32, OracleError> {
    // SAFETY: selector 0 borrows exactly 6 coordinates through return.
    let status = unsafe { ec_line2_relation(0, coordinates.len(), coordinates.as_ptr()) };
    signed_result("line2_orientation", status)
}

/// Whether C lies on the infinite line through A and B.
pub fn line2_contains(coordinates: [i64; 6]) -> Result<bool, OracleError> {
    // SAFETY: selector 1 borrows exactly 6 coordinates through return.
    let status = unsafe { ec_line2_relation(1, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("line2_contains", status)
}

/// Whether AB and CD have parallel directions, including coincident lines.
pub fn line2_parallel(coordinates: [i64; 8]) -> Result<bool, OracleError> {
    // SAFETY: selector 2 borrows exactly 8 coordinates through return.
    let status = unsafe { ec_line2_relation(2, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("line2_parallel", status)
}

/// Observe the native dimension code for AB and CD. CORE checks parallelism
/// first and reports −1 for both coincident and distinct parallel lines.
/// A crossing gives 0. Use [`line2_intersection_projection`] to distinguish
/// the two parallel cases.
pub fn line2_reported_dimension(coordinates: [i64; 8]) -> Result<i32, OracleError> {
    // SAFETY: selector 3 borrows exactly 8 coordinates through return.
    let status = unsafe { ec_line2_relation(3, coordinates.len(), coordinates.as_ptr()) };
    signed_result("line2_reported_dimension", status)
}

/// Whether both endpoints C and D lie on the supporting line AB.
pub fn line2_coincident(coordinates: [i64; 8]) -> Result<bool, OracleError> {
    // SAFETY: selector 4 borrows exactly 8 coordinates through return.
    let status = unsafe { ec_line2_relation(4, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("line2_coincident", status)
}

/// Whether the two distinct endpoints of AB have equal x coordinates.
pub fn line2_vertical(coordinates: [i64; 4]) -> Result<bool, OracleError> {
    // SAFETY: selector 5 borrows exactly 4 coordinates through return.
    let status = unsafe { ec_line2_relation(5, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("line2_vertical", status)
}

/// Whether the two distinct endpoints of AB have equal y coordinates.
pub fn line2_horizontal(coordinates: [i64; 4]) -> Result<bool, OracleError> {
    // SAFETY: selector 6 borrows exactly 4 coordinates through return.
    let status = unsafe { ec_line2_relation(6, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("line2_horizontal", status)
}

/// Whether C belongs to the closed segment AB, including a singleton AB.
pub fn segment2_contains(coordinates: [i64; 6]) -> Result<bool, OracleError> {
    // SAFETY: selector 0 borrows exactly 6 coordinates through return.
    let status = unsafe { ec_segment2_relation(0, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("segment2_contains", status)
}

/// Observe the closed segment intersection code for AB and CD. With
/// nonzero lengths, −1 means disjoint, 0 a single point and 1 a positive
/// overlap. CORE accepts collapsed segments and can report 1 for a single
/// point. This query preserves that defect for differential tests.
pub fn segment2_reported_dimension(coordinates: [i64; 8]) -> Result<i32, OracleError> {
    // SAFETY: selector 1 borrows exactly 8 coordinates through return.
    let status = unsafe { ec_segment2_relation(1, coordinates.len(), coordinates.as_ptr()) };
    signed_result("segment2_reported_dimension", status)
}

/// Compare the complete closed segments AB and CD in either endpoint
/// order. Two singletons agree exactly when their points coincide.
pub fn segment2_coincident(coordinates: [i64; 8]) -> Result<bool, OracleError> {
    // SAFETY: selector 2 borrows exactly 8 coordinates through return.
    let status = unsafe { ec_segment2_relation(2, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("segment2_coincident", status)
}

/// Whether the nonzero segments AB and CD have parallel directions.
pub fn segment2_parallel(coordinates: [i64; 8]) -> Result<bool, OracleError> {
    // SAFETY: selector 3 borrows exactly 8 coordinates through return.
    let status = unsafe { ec_segment2_relation(3, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("segment2_parallel", status)
}

/// Intersect the infinite lines AB and CD. CORE constructs the exact
/// intersection before projecting a unique point. Never use the rounded
/// pair as evidence of incidence, equality or segment membership.
/// If a relative enclosure straddles zero, the adapter requests 192
/// bits of absolute precision. An interval strictly inside ±2⁻¹²⁹ proves
/// zero by the integer determinant bound. An unresolved sign fails.
pub fn line2_intersection_projection(
    coordinates: [i64; 8],
) -> Result<Line2IntersectionProjection, OracleError> {
    let mut output = [0.0; 2];
    // SAFETY: the call borrows four points and two disjoint writable doubles.
    let status = unsafe {
        ec_line2_intersection_projection(
            coordinates.len(),
            coordinates.as_ptr(),
            output.as_mut_ptr(),
        )
    };
    match status {
        0 => Ok(Line2IntersectionProjection::Point(output)),
        1 => Ok(Line2IntersectionProjection::Parallel),
        2 => Ok(Line2IntersectionProjection::Coincident),
        _ => Err(OracleError {
            operation: "line2_intersection_projection",
            status,
        }),
    }
}

#[cfg(test)]
mod tests {
    //! Native shape, status, and publication contracts.
    use super::*;

    /// Preserve exceptions and invalid positive statuses separately from false.
    #[test]
    fn between_status_distinguishes_failure_from_false() {
        assert_eq!(boolean_result("ec_between2", 0), Ok(false));
        assert_eq!(boolean_result("ec_between2", 1), Ok(true));
        for status in [-2, -1, 2] {
            assert_eq!(
                boolean_result("ec_between2", status),
                Err(OracleError {
                    status,
                    operation: "ec_between2"
                })
            );
        }
    }

    /// The negative orientation and disjoint codes must survive alongside invalid
    /// inputs and caught exceptions. No unexpected code becomes a sign.
    #[test]
    fn signed_status_preserves_failures_and_negative_answers() {
        for status in -1..=1 {
            assert_eq!(signed_result("query", status), Ok(status));
        }
        for status in [-7, -5, -4, -3, -2, 2] {
            assert_eq!(
                signed_result("query", status),
                Err(OracleError {
                    status,
                    operation: "query"
                })
            );
        }
    }

    /// Exercise every selector with wrong arities. Positive lengths must
    /// never admit null. Rejection precedes reading any unused suffix.
    #[test]
    fn native_predicates_check_exact_extents() {
        let p = [0, 0, 3, 0, 2, 0, 5, 0, 7];
        let null = std::ptr::null();
        // SAFETY: valid ranges fit p. Invalid shapes and null are rejected before access.
        unsafe {
            for (query, counts) in [
                (
                    ec_line2_relation as unsafe extern "C" fn(i32, usize, *const i64) -> i32,
                    &[6, 6, 8, 8, 8, 4, 4][..],
                ),
                (ec_segment2_relation, &[6, 8, 8, 8][..]),
            ] {
                for (op, &n) in counts.iter().enumerate() {
                    assert_eq!(query(op as i32, n, null), -2);
                    for count in [0, n - 1, n + 1, usize::MAX] {
                        assert_eq!(query(op as i32, count, p.as_ptr()), -2);
                    }
                }
                for op in [-1, counts.len() as i32, i32::MAX] {
                    for count in [0, 4, 6, 8] {
                        assert_eq!(query(op, count, p.as_ptr()), -2);
                    }
                }
            }
            assert_eq!(ec_between2(6, null), -2);
            for n in [0, 5, 7] {
                assert_eq!(ec_between2(n, p.as_ptr()), -2);
            }
        }
    }

    /// Neither a failed query nor a non-point intersection writes a coordinate.
    #[test]
    fn only_a_unique_point_changes_the_output() {
        let mut out = [17., 19.];
        let parallel = [0, 0, 3, 0, 0, 1, 1, 1];
        let same = [0, 0, 3, 0, 5, 0, 4, 0];
        let invalid = [0, 0, 3, 0, 1, 0, 1, 0];
        // SAFETY: each valid input has four points. The destination is disjoint.
        // The native checks reject null and short ranges before reading or writing.
        unsafe {
            assert_eq!(
                ec_line2_intersection_projection(8, parallel.as_ptr(), std::ptr::null_mut()),
                -2
            );
            for (n, p, status) in [
                (8, std::ptr::null(), -2),
                (7, parallel.as_ptr(), -2),
                (8, invalid.as_ptr(), -3),
                (8, parallel.as_ptr(), 1),
                (8, same.as_ptr(), 2),
            ] {
                assert_eq!(
                    ec_line2_intersection_projection(n, p, out.as_mut_ptr()),
                    status
                );
                assert_eq!(out, [17., 19.]);
            }
        }
    }

    /// Check both operand orders. Retained fixtures must reject missing
    /// directions too, even when the caller expects a disjoint answer.
    #[test]
    fn a_collapsed_support_is_never_a_parallel_line() {
        assert_eq!(line2_vertical([1, 0, 1, 0]).unwrap_err().status, -3);
        assert_eq!(line2_horizontal([1, 0, 1, 0]).unwrap_err().status, -3);
        assert_eq!(
            line2_orientation([1, 0, 1, 0, 4, 0]).unwrap_err().status,
            -3
        );
        assert_eq!(line2_contains([1, 0, 1, 0, 4, 0]).unwrap_err().status, -3);
        for p in [
            [1, 0, 1, 0, 0, 0, 3, 0],
            [0, 0, 3, 0, 1, 0, 1, 0],
            [1, 0, 1, 0, 1, 0, 1, 0],
        ] {
            assert_eq!(line2_parallel(p).unwrap_err().status, -3);
            assert_eq!(line2_coincident(p).unwrap_err().status, -3);
            assert_eq!(line2_reported_dimension(p).unwrap_err().status, -3);
            assert_eq!(line2_intersection_projection(p).unwrap_err().status, -3);
            assert_eq!(segment2_parallel(p).unwrap_err().status, -3);
            for family in [1, 2] {
                // SAFETY: the constructor borrows all eight entries and rejects
                // the missing direction before allocating a retained object.
                let f =
                    unsafe { crate::ec_benchmark_relation_new(family, 3, p.as_ptr(), p.len(), -1) };
                assert!(f.is_null());
            }
        }
    }
}
