//! Shared integer-coordinate source geometry for the Boolean measurement binaries.

use hypermesh::{Point3, Real, Triangle, TriangleMesh};

/// Build the eight corners and twelve outward triangles of `[min, max]³` for
/// `min < max`. The integer endpoints enter the real coordinates exactly.
/// The fixture supplies ordered bounds and performs no validation here.
pub(crate) fn cube(min: i32, max: i32) -> TriangleMesh {
    let point = |x, y, z| Point3::new(Real::from(x), Real::from(y), Real::from(z));
    TriangleMesh::new(
        vec![
            point(min, min, min),
            point(max, min, min),
            point(max, max, min),
            point(min, max, min),
            point(min, min, max),
            point(max, min, max),
            point(max, max, max),
            point(min, max, max),
        ],
        vec![
            Triangle::new(4, 5, 6),
            Triangle::new(4, 6, 7),
            Triangle::new(0, 3, 2),
            Triangle::new(0, 2, 1),
            Triangle::new(1, 2, 6),
            Triangle::new(1, 6, 5),
            Triangle::new(0, 4, 7),
            Triangle::new(0, 7, 3),
            Triangle::new(3, 7, 6),
            Triangle::new(3, 6, 2),
            Triangle::new(0, 1, 5),
            Triangle::new(0, 5, 4),
        ],
    )
}
