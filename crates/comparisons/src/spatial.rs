//! Native incidence and dimension observations for small integer XYZ fixtures.
//!
//! Pack points A through F in order, three coordinates per point. A line
//! needs distinct points and a plane needs three noncollinear points.
//! Closed segments may collapse. Dimension queries preserve known CORE
//! discrepancies so differential tests can detect a change in either library.
//!
//! [`OracleError::status`] carries invalid native arguments (−2), a missing
//! direction or normal (−3), a caught exception (−4) or a caught allocation
//! failure (−5). Run serially. No work bound or recovery from native process
//! termination is provided.

use super::{OracleError, boolean_result, signed_result};
use std::ffi::c_int;

unsafe extern "C" {
    /// Test AB against C (0) or CD (1–4), rejecting zero directions.
    fn ec_line3_relation(operation: c_int, count: usize, coordinates: *const i64) -> c_int;
    /// Test AB against C (0) or CD (1–3), allowing singleton segments.
    fn ec_segment3_relation(operation: c_int, count: usize, coordinates: *const i64) -> c_int;
    /// Test ABC against D (0–1), DE (2–5) or DEF (6–7), validating each normal.
    fn ec_plane3_relation(operation: c_int, count: usize, coordinates: *const i64) -> c_int;
}

/// Whether C lies on the infinite line AB, including points beyond either endpoint.
pub fn line3_contains(coordinates: [i64; 9]) -> Result<bool, OracleError> {
    // SAFETY: selector 0 reads exactly 9 live coordinates.
    let status = unsafe { ec_line3_relation(0, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("line3_contains", status)
}

/// Whether lines AB and CD have parallel directions, including coincident lines.
pub fn line3_parallel(coordinates: [i64; 12]) -> Result<bool, OracleError> {
    // SAFETY: selector 1 reads exactly 12 live coordinates.
    let status = unsafe { ec_line3_relation(1, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("line3_parallel", status)
}

/// Whether lines AB and CD are noncoplanar. Parallel disjoint lines give false.
pub fn line3_skew(coordinates: [i64; 12]) -> Result<bool, OracleError> {
    // SAFETY: selector 2 reads exactly 12 live coordinates.
    let status = unsafe { ec_line3_relation(2, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("line3_skew", status)
}

/// CORE intersection dimension for lines AB and CD. Skew or distinct parallel lines
/// give −1, a crossing gives 0 and coincidence gives 1.
pub fn line3_reported_dimension(coordinates: [i64; 12]) -> Result<i32, OracleError> {
    // SAFETY: selector 3 reads exactly 12 live coordinates.
    let status = unsafe { ec_line3_relation(3, coordinates.len(), coordinates.as_ptr()) };
    signed_result("line3_reported_dimension", status)
}

/// Whether lines AB and CD have the same image, independent of direction.
pub fn line3_coincident(coordinates: [i64; 12]) -> Result<bool, OracleError> {
    // SAFETY: selector 4 reads exactly 12 live coordinates.
    let status = unsafe { ec_line3_relation(4, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("line3_coincident", status)
}

/// Whether C lies on closed segment AB. Equal endpoints admit only A.
pub fn segment3_contains(coordinates: [i64; 9]) -> Result<bool, OracleError> {
    // SAFETY: selector 0 reads exactly 9 live coordinates.
    let status = unsafe { ec_segment3_relation(0, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("segment3_contains", status)
}

/// CORE intersection dimension for closed segments AB and CD. The intended codes are
/// −1 for disjoint, 0 for a point and 1 for positive length. CORE also reports 1 for
/// a singleton inside a segment and for equal singletons. A singleton
/// off the line can give 1 in one operand order and −1 in the other.
pub fn segment3_reported_dimension(coordinates: [i64; 12]) -> Result<i32, OracleError> {
    // SAFETY: selector 1 reads exactly 12 live coordinates.
    let status = unsafe { ec_segment3_relation(1, coordinates.len(), coordinates.as_ptr()) };
    signed_result("segment3_reported_dimension", status)
}

/// Whether AB and CD have the same pair of endpoints in either order.
pub fn segment3_coincident(coordinates: [i64; 12]) -> Result<bool, OracleError> {
    // SAFETY: selector 2 reads exactly 12 live coordinates.
    let status = unsafe { ec_segment3_relation(2, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("segment3_coincident", status)
}

/// Whether A, B, C and D are coplanar. A singleton segment always gives true.
pub fn segment3_coplanar(coordinates: [i64; 12]) -> Result<bool, OracleError> {
    // SAFETY: selector 3 reads exactly 12 live coordinates.
    let status = unsafe { ec_segment3_relation(3, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("segment3_coplanar", status)
}

/// Whether D lies in the plane through ABC, including outside the triangle.
pub fn plane3_contains_point(coordinates: [i64; 12]) -> Result<bool, OracleError> {
    // SAFETY: selector 0 reads exactly 12 live coordinates.
    let status = unsafe { ec_plane3_relation(0, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("plane3_contains_point", status)
}

/// Sign of ((B − A) × (C − A)) · (D − A). Zero means incidence. Swapping B and C
/// reverses the nonzero signs.
pub fn plane3_side(coordinates: [i64; 12]) -> Result<i32, OracleError> {
    // SAFETY: selector 1 reads exactly 12 live coordinates.
    let status = unsafe { ec_plane3_relation(1, coordinates.len(), coordinates.as_ptr()) };
    signed_result("plane3_side", status)
}

/// Whether the entire infinite line DE lies in plane ABC.
pub fn plane3_contains_line(coordinates: [i64; 15]) -> Result<bool, OracleError> {
    // SAFETY: selector 2 reads exactly 15 live coordinates.
    let status = unsafe { ec_plane3_relation(2, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("plane3_contains_line", status)
}

/// CORE intersection dimension for plane ABC and line DE. Parallel separation gives
/// −1, a crossing gives 0 and containment gives 1.
pub fn plane3_line_reported_dimension(coordinates: [i64; 15]) -> Result<i32, OracleError> {
    // SAFETY: selector 3 reads exactly 15 live coordinates.
    let status = unsafe { ec_plane3_relation(3, coordinates.len(), coordinates.as_ptr()) };
    signed_result("plane3_line_reported_dimension", status)
}

/// Whether both endpoints of closed segment DE lie in plane ABC. D may equal E.
pub fn plane3_contains_segment(coordinates: [i64; 15]) -> Result<bool, OracleError> {
    // SAFETY: selector 4 reads exactly 15 live coordinates.
    let status = unsafe { ec_plane3_relation(4, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("plane3_contains_segment", status)
}

/// CORE intersection dimension for plane ABC and segment DE. Disjoint gives −1, a
/// crossing or isolated endpoint touch gives 0 and containment gives 1. CORE
/// includes a singleton on the plane in the last case even though its dimension is
/// zero.
pub fn plane3_segment_reported_dimension(coordinates: [i64; 15]) -> Result<i32, OracleError> {
    // SAFETY: selector 5 reads exactly 15 live coordinates.
    let status = unsafe { ec_plane3_relation(5, coordinates.len(), coordinates.as_ptr()) };
    signed_result("plane3_segment_reported_dimension", status)
}

/// Whether planes ABC and DEF have parallel normals, including opposite
/// orientations.
pub fn plane3_parallel(coordinates: [i64; 18]) -> Result<bool, OracleError> {
    // SAFETY: selector 6 reads exactly 18 live coordinates.
    let status = unsafe { ec_plane3_relation(6, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("plane3_parallel", status)
}

/// CORE reports −1 for separation, 1 for a line and 2 for coincidence of ABC and
/// DEF. Its coincidence test is defective. Identical planes can give −1 and
/// transverse planes through the origin can give 2.
pub fn plane3_reported_dimension(coordinates: [i64; 18]) -> Result<i32, OracleError> {
    // SAFETY: selector 7 reads exactly 18 live coordinates.
    let status = unsafe { ec_plane3_relation(7, coordinates.len(), coordinates.as_ptr()) };
    match status {
        -1 | 1 | 2 => Ok(status),
        _ => Err(OracleError {
            operation: "plane3_reported_dimension",
            status,
        }),
    }
}

#[cfg(test)]
mod tests {
    //! Exercise the ABI before the fixed-size Rust facade can constrain it.
    use super::*;

    /// Excess triples could hide a wrong selector. Reject padding just as
    /// strictly as truncation, including in the retained benchmark builder.
    #[test]
    fn spatial_queries_reject_wrong_shapes_and_unknown_selectors() {
        let points = [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 1, 0, 1, 0, 1, 1];
        let p = points.as_ptr();
        // SAFETY: storage covers 18 coordinates. Invalid shapes and
        // null inputs must be rejected before any read.
        unsafe {
            for (family, query, expected, invalid) in [
                (
                    3,
                    ec_line3_relation as unsafe extern "C" fn(i32, usize, *const i64) -> i32,
                    9,
                    5,
                ),
                (4, ec_segment3_relation, 9, 4),
                (5, ec_plane3_relation, 12, 8),
            ] {
                assert_eq!(query(0, expected, std::ptr::null()), -2);
                for (op, count) in [
                    (0, expected - 1),
                    (0, expected + 3),
                    (invalid, expected),
                    (-1, 0),
                ] {
                    assert_eq!(query(op, count, p), -2);
                    assert!(crate::ec_benchmark_relation_new(family, op, p, count, 0).is_null());
                }
            }
        }
    }

    /// Valid lengths cannot make collapsed lines or collinear planes
    /// suitable operands for retained native queries.
    #[test]
    fn retained_relations_require_each_direction_and_normal() {
        let points = [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 2, 0];
        for (family, op, count, offset) in [
            (3, 0, 9, 6),
            (3, 1, 12, 0),
            (5, 0, 12, 6),
            (5, 3, 15, 0),
            (5, 7, 18, 0),
        ] {
            let inputs = &points[offset..][..count];
            // SAFETY: inputs covers the requested count for this call.
            let fixture =
                unsafe { crate::ec_benchmark_relation_new(family, op, inputs.as_ptr(), count, 0) };
            assert!(fixture.is_null());
        }
    }
}
