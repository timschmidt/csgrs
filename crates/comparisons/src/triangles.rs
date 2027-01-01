//! Boolean observations from the external CORE spatial triangle predicates.
//!
//! Supply integer XYZ triples A through F in order. Each triangle requires
//! three noncollinear points. These queries preserve known native errors
//! for differential tests. Use independent exact predicates for decisions.
//!
//! [`OracleError::status`] distinguishes malformed ABI arguments (−2),
//! invalid geometry or a failed precondition (−3), caught native exceptions
//! (−4), caught allocation failures (−5) and unsafe clipping (−9).
//! Run small fixtures serially. There is no native work or memory bound
//! and process termination cannot be caught here.

use super::{OracleError, boolean_result};
use std::ffi::c_int;

unsafe extern "C" {
    /// Read exactly 12, 15 or 18 integers for a point, linear operand
    /// or second triangle. Return the native Boolean or a negative status.
    fn ec_triangle3_relation(operation: c_int, count: usize, coordinates: *const i64) -> c_int;
}

/// Whether D lies in the plane of ABC, including beyond all edges.
pub fn coplanar(coordinates: [i64; 12]) -> Result<bool, OracleError> {
    // SAFETY: selector 0 reads exactly 12 live coordinates.
    let status = unsafe { ec_triangle3_relation(0, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("triangle3_coplanar", status)
}

/// CORE’s closed containment report for D. It can accept off-plane points and
/// points beyond the ends of an edge. The report remains observable even for an
/// off-plane D. Check coplanarity separately.
pub fn reports_containment(coordinates: [i64; 12]) -> Result<bool, OracleError> {
    // SAFETY: selector 1 reads exactly 12 live coordinates.
    let status = unsafe { ec_triangle3_relation(1, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("triangle3_reports_containment", status)
}

/// Whether D lies on one of the three closed, finite edges of ABC. Vertices count.
pub fn on_edge(coordinates: [i64; 12]) -> Result<bool, OracleError> {
    // SAFETY: selector 2 reads exactly 12 live coordinates.
    let status = unsafe { ec_triangle3_relation(2, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("triangle3_on_edge", status)
}

/// CORE’s strict interior report for D. Off-plane D gives −3 before the native
/// assertion. CORE uses the normal vector as a viewpoint from the origin. When that
/// point lies in the triangle plane even exterior points can pass.
pub fn reports_interior(coordinates: [i64; 12]) -> Result<bool, OracleError> {
    // SAFETY: selector 3 reads exactly 12 live coordinates.
    let status = unsafe { ec_triangle3_relation(3, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("triangle3_reports_interior", status)
}

/// CORE’s intersection report for closed segment DE, allowing a singleton. Coplanar
/// disjoint segments and transverse hits on edge extensions can give true.
/// A coplanar segment crossing a vertex and the opposite edge can give false.
pub fn reports_segment_hit(coordinates: [i64; 15]) -> Result<bool, OracleError> {
    // SAFETY: selector 4 reads exactly 15 live coordinates.
    let status = unsafe { ec_triangle3_relation(4, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("triangle3_reports_segment_hit", status)
}

/// CORE’s intersection report for the entire line DE. Equal endpoints give −3.
/// A line parallel to an edge in a separate plane can give true, as can an
/// edge-extension hit. Coplanar queries can both invent and miss contacts.
pub fn reports_line_hit(coordinates: [i64; 15]) -> Result<bool, OracleError> {
    // SAFETY: selector 5 reads exactly 15 live coordinates.
    let status = unsafe { ec_triangle3_relation(5, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("triangle3_reports_line_hit", status)
}

/// CORE’s intersection report for triangles ABC and DEF. An edge of ABC in the
/// plane of DEF gives −9 even if the third vertex lies off that plane. This guard
/// is directional because CORE tests edges of the first operand only. Disjoint
/// triangles can return true because CORE treats dimension −1 as a Boolean. A
/// dimension of zero can likewise hide a real contact, so reversing the operands
/// can change the result. Native intersection objects can leak on this path.
pub fn reports_triangle_hit(coordinates: [i64; 18]) -> Result<bool, OracleError> {
    // SAFETY: selector 6 reads exactly 18 live coordinates.
    let status = unsafe { ec_triangle3_relation(6, coordinates.len(), coordinates.as_ptr()) };
    boolean_result("triangle3_reports_triangle_hit", status)
}

#[cfg(test)]
mod tests {
    //! Call both C entry points directly so invalid shapes cannot hide
    //! behind the fixed Rust arrays.
    use super::*;
    use crate::ec_benchmark_triangle_new;

    /// Rejection before a read also prevents padded point or segment
    /// operands from being silently interpreted as other fixtures.
    #[test]
    fn both_paths_require_exact_counts_and_live_operands() {
        let points = [0, 0, 0, 6, 0, 0, 0, 6, 0, 1, 1, 0, 1, 1, 2, 4, 1, 0];
        let p = points.as_ptr();
        for (op, n) in [
            (0, 12),
            (1, 12),
            (2, 12),
            (3, 12),
            (4, 15),
            (5, 15),
            (6, 18),
        ] {
            // SAFETY: these malformed shapes must be rejected before access.
            for (count, input) in [
                (n, std::ptr::null()),
                (n - 1, p),
                (n + 1, p),
                (usize::MAX, p),
            ] {
                unsafe {
                    assert_eq!(ec_triangle3_relation(op, count, input), -2);
                    assert!(ec_benchmark_triangle_new(op, input, count, 1).is_null());
                }
            }
        }
        // SAFETY: the array spans the supplied length and stays live.
        unsafe {
            for op in [-1, 7] {
                assert_eq!(ec_triangle3_relation(op, 18, p), -2);
                assert!(ec_benchmark_triangle_new(op, p, 18, 1).is_null());
            }
            assert!(ec_benchmark_triangle_new(1, p, 12, 2).is_null());
        }
    }

    /// Guard each edge of ABC, even on transverse planes. CORE would
    /// otherwise attempt clipping into storage owned by a temporary.
    #[test]
    fn any_edge_in_the_other_plane_blocks_both_paths() {
        for abc in [
            [0, 0, 0, 1, 0, 0, 0, 1, 0],
            [0, 1, 0, 0, 0, 0, 1, 0, 0],
            [1, 0, 0, 0, 1, 0, 0, 0, 0],
        ] {
            let mut pair = [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
            pair[..9].copy_from_slice(&abc);
            assert_eq!(reports_triangle_hit(pair).unwrap_err().status, -9);
            // SAFETY: two complete triangles live through construction.
            unsafe {
                assert!(ec_benchmark_triangle_new(6, pair.as_ptr(), pair.len(), 1).is_null());
            }
        }
    }

    /// Invalid supports and the native interior precondition apply
    /// during fixture setup, before an iteration can observe a Boolean.
    #[test]
    fn retained_predicates_reject_invalid_geometry() {
        let collinear = [0, 0, 0, 1, 2, 3, 2, 4, 6, 1, 1, 2, 1, 1, 2, 3, 2, 1];
        let bad = [0, 0, 0, 1, 0, 0, 0, 1, 0, 2, 2, 1, 2, 2, 1, 3, 1, 2];
        for (op, n, p) in [
            (0, 12, &collinear),
            (3, 12, &bad),
            (5, 15, &bad),
            (6, 18, &bad),
        ] {
            // SAFETY: each case supplies at least n integers.
            unsafe {
                assert!(ec_benchmark_triangle_new(op, p.as_ptr(), n, 0).is_null());
            }
        }
    }
}
