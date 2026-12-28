//! Distances and radial excesses in the CORE oracle.
//!
//! Supply integer XY pairs or XYZ triples in point order.
//! Planar radii are ordinary nonnegative lengths. A zero radius
//! represents a single point. Signs come from native expressions before
//! conversion. Projections expose finite binary64 samples and can lose
//! low bits. Both endpoints must round to the same nearest-even value
//! unless an exact sign proves zero. A disagreement after 64 relative
//! bits prompts a zero test and up to 256 bits of absolute refinement.
//! Never use projected values to certify contact.
//!
//! [`OracleError::status`] distinguishes malformed native arguments (−2),
//! a negative radius, zero direction or zero plane normal (−3), native exception (−4),
//! caught allocation failure (−5), nonfinite projection (−7) and
//! unresolved rounding (−8).
//! Run small fixtures serially. These guards impose no arithmetic work
//! limit and cannot recover from native process aborts.

use super::{OracleError, finish, signed_result};
use std::ffi::c_int;

unsafe extern "C" {
    /// Reject a zero ABC normal before writing the unsigned distance to D.
    fn ec_plane3_point_distance_projection(
        count: usize,
        coordinates: *const i64,
        out: *mut f64,
    ) -> c_int;
    /// Write the distance from C to closed AB, using A alone if A equals B.
    fn ec_segment3_point_distance_projection(
        count: usize,
        coordinates: *const i64,
        out: *mut f64,
    ) -> c_int;
    /// Reject equal A and B before projecting C onto the infinite line.
    fn ec_line3_point_distance_projection(
        count: usize,
        coordinates: *const i64,
        out: *mut f64,
    ) -> c_int;
    /// Write the Euclidean distance between two live XYZ triples on success.
    fn ec_point3_distance_projection(count: usize, coordinates: *const i64, out: *mut f64)
    -> c_int;
    /// Read center and line endpoints, returning the sign of the clamped gap.
    fn ec_disk2_line_gap_sign(radius: i64, count: usize, coordinates: *const i64) -> c_int;
    /// Read center and segment endpoints, preserving negative geometric signs.
    fn ec_circle2_segment_excess_sign(radius: i64, count: usize, coordinates: *const i64) -> c_int;
    /// Project center-to-point distance minus radius into one double on success.
    fn ec_circle2_point_excess_projection(
        radius: i64,
        count: usize,
        coordinates: *const i64,
        out: *mut f64,
    ) -> c_int;
    /// Read two centers and write one finite closed-disk gap on success.
    fn ec_disk2_gap_projection(
        first_radius: i64,
        second_radius: i64,
        count: usize,
        coordinates: *const i64,
        out: *mut f64,
    ) -> c_int;
    /// Read two points and write one finite distance on success.
    fn ec_point2_distance_projection(count: usize, coordinates: *const i64, out: *mut f64)
    -> c_int;
    /// Read line endpoints then query, rejecting collapse before division.
    fn ec_line2_point_distance_projection(
        count: usize,
        coordinates: *const i64,
        out: *mut f64,
    ) -> c_int;
    /// Read segment endpoints then query, reducing a singleton to its endpoint.
    fn ec_segment2_point_distance_projection(
        count: usize,
        coordinates: *const i64,
        out: *mut f64,
    ) -> c_int;
}

/// Sign of the closed disk's gap to an infinite line. Supply center, A
/// and B with A distinct from B. CORE clamps negative excess to zero.
/// Both crossing and tangency give 0. Strict separation gives 1.
pub fn disk2_line_gap_sign(radius: i64, coordinates: [i64; 6]) -> Result<i32, OracleError> {
    // SAFETY: three complete pairs stay live through the call.
    let sign = unsafe { ec_disk2_line_gap_sign(radius, coordinates.len(), coordinates.as_ptr()) };
    signed_result("disk2_line_gap_sign", sign)
}

/// Compare the minimum distance from the center to closed segment AB
/// with the radius. Supply center, A and B. Equal endpoints use their
/// sole point. A result of −1 means some point lies strictly inside
/// the disk, 0 means the closest point lies on the boundary and 1
/// means disjoint. A negative sign allows zero, one or two boundary hits.
pub fn circle2_segment_excess_sign(radius: i64, coordinates: [i64; 6]) -> Result<i32, OracleError> {
    // SAFETY: three complete pairs stay live through the call.
    let sign =
        unsafe { ec_circle2_segment_excess_sign(radius, coordinates.len(), coordinates.as_ptr()) };
    signed_result("circle2_segment_excess_sign", sign)
}

/// Project the distance from the first pair (center) to the second
/// (point) minus the radius. Interior points have negative excess.
pub fn circle2_point_excess_projection(
    radius: i64,
    coordinates: [i64; 4],
) -> Result<f64, OracleError> {
    let mut out = 0.0;
    // SAFETY: two live pairs and a separate writable scalar.
    let status = unsafe {
        ec_circle2_point_excess_projection(
            radius,
            coordinates.len(),
            coordinates.as_ptr(),
            &mut out,
        )
    };
    finish("circle2_point_excess_projection", status, out)
}

/// Project the distance between two closed disks. Center pairs follow
/// the radius argument order. CORE subtracts both radii and clamps at
/// zero, merging containment, tangency and overlap.
pub fn disk2_gap_projection(
    first_radius: i64,
    second_radius: i64,
    coordinates: [i64; 4],
) -> Result<f64, OracleError> {
    let mut out = 0.0;
    // SAFETY: two live pairs and a separate writable scalar.
    let status = unsafe {
        ec_disk2_gap_projection(
            first_radius,
            second_radius,
            coordinates.len(),
            coordinates.as_ptr(),
            &mut out,
        )
    };
    finish("disk2_gap_projection", status, out)
}

/// Project the Euclidean distance between two points, including coincident pairs.
pub fn point2_distance_projection(coordinates: [i64; 4]) -> Result<f64, OracleError> {
    let mut out = 0.0;
    // SAFETY: two live pairs and a separate writable scalar.
    let status =
        unsafe { ec_point2_distance_projection(coordinates.len(), coordinates.as_ptr(), &mut out) };
    finish("point2_distance_projection", status, out)
}

/// Project the perpendicular distance of the third point to the
/// infinite line through the first two. Coincident endpoints give −3.
pub fn line2_point_distance_projection(coordinates: [i64; 6]) -> Result<f64, OracleError> {
    let mut out = 0.0;
    // SAFETY: three live pairs and a separate writable scalar.
    let status = unsafe {
        ec_line2_point_distance_projection(coordinates.len(), coordinates.as_ptr(), &mut out)
    };
    finish("line2_point_distance_projection", status, out)
}

/// Project the minimum distance of the third point to the closed
/// segment between the first two. A singleton uses point distance.
pub fn segment2_point_distance_projection(coordinates: [i64; 6]) -> Result<f64, OracleError> {
    let mut out = 0.0;
    // SAFETY: three live pairs and a separate writable scalar.
    let status = unsafe {
        ec_segment2_point_distance_projection(coordinates.len(), coordinates.as_ptr(), &mut out)
    };
    finish("segment2_point_distance_projection", status, out)
}

/// Project the Euclidean distance between two XYZ triples, including coincidence.
pub fn point3_distance_projection(coordinates: [i64; 6]) -> Result<f64, OracleError> {
    let mut out = 0.0;
    // SAFETY: 2 live triples and a separate writable scalar.
    let status =
        unsafe { ec_point3_distance_projection(coordinates.len(), coordinates.as_ptr(), &mut out) };
    finish("point3_distance_projection", status, out)
}

/// Project the distance from C to infinite line AB. Equal endpoints give −3.
pub fn line3_point_distance_projection(coordinates: [i64; 9]) -> Result<f64, OracleError> {
    let mut out = 0.0;
    // SAFETY: 3 live triples and a separate writable scalar.
    let status = unsafe {
        ec_line3_point_distance_projection(coordinates.len(), coordinates.as_ptr(), &mut out)
    };
    finish("line3_point_distance_projection", status, out)
}

/// Project the minimum distance from C to closed segment AB. Equal endpoints reduce
/// to a point query before native projection onto a line.
pub fn segment3_point_distance_projection(coordinates: [i64; 9]) -> Result<f64, OracleError> {
    let mut out = 0.0;
    // SAFETY: 3 live triples and a separate writable scalar.
    let status = unsafe {
        ec_segment3_point_distance_projection(coordinates.len(), coordinates.as_ptr(), &mut out)
    };
    finish("segment3_point_distance_projection", status, out)
}

/// Project the unsigned perpendicular distance from D to plane ABC. Collinear or
/// repeated defining points give −3.
pub fn plane3_point_distance_projection(coordinates: [i64; 12]) -> Result<f64, OracleError> {
    let mut out = 0.0;
    // SAFETY: 4 live triples and a separate writable scalar.
    let status = unsafe {
        ec_plane3_point_distance_projection(coordinates.len(), coordinates.as_ptr(), &mut out)
    };
    finish("plane3_point_distance_projection", status, out)
}

#[cfg(test)]
mod tests {
    //! Malformed ABI inputs can bypass Rust's fixed-size arrays.
    use super::*;

    /// Reject missing storage and incorrect scalar counts before reading
    /// any coordinates. No failure may overwrite the output sentinel.
    #[test]
    fn malformed_metrics_never_publish_a_value() {
        let coordinates = [0_i64; 12];
        let p = coordinates.as_ptr();
        let mut out = 17.0;
        // SAFETY: p covers twelve elements. The ABI rejects null and wrong
        // lengths before access and borrows the output only for each call.
        unsafe {
            assert_eq!(
                ec_point3_distance_projection(6, p, std::ptr::null_mut()),
                -2
            );
            assert_eq!(
                ec_line3_point_distance_projection(9, std::ptr::null(), &mut out),
                -2
            );
            assert_eq!(ec_line3_point_distance_projection(9, p, &mut out), -3);
            assert_eq!(ec_segment3_point_distance_projection(8, p, &mut out), -2);
            assert_eq!(
                ec_plane3_point_distance_projection(usize::MAX, p, &mut out),
                -2
            );
            assert_eq!(ec_plane3_point_distance_projection(12, p, &mut out), -3);
            assert_eq!(ec_disk2_line_gap_sign(1, 6, std::ptr::null()), -2);
            assert_eq!(ec_disk2_line_gap_sign(1, 5, p), -2);
            assert_eq!(ec_circle2_segment_excess_sign(1, usize::MAX, p), -2);
            assert_eq!(ec_circle2_segment_excess_sign(1, 6, std::ptr::null()), -2);
            assert_eq!(ec_circle2_point_excess_projection(1, 3, p, &mut out), -2);
            assert_eq!(
                ec_disk2_gap_projection(1, 2, 4, p, std::ptr::null_mut()),
                -2
            );
            assert_eq!(
                ec_point2_distance_projection(4, std::ptr::null(), &mut out),
                -2
            );
            assert_eq!(ec_line2_point_distance_projection(6, p, &mut out), -3);
            assert_eq!(ec_segment2_point_distance_projection(4, p, &mut out), -2);
            assert_eq!(ec_circle2_point_excess_projection(-1, 4, p, &mut out), -3);
            assert_eq!(ec_disk2_gap_projection(1, -1, 4, p, &mut out), -3);
        }
        assert_eq!(out, 17.0);
    }
}
