//! Exact Cartesian fixtures shared by mass integration and cache tests.

use hyperphysics::{ClosedTriangleMesh3, Triangle3, Vector3};

/// Construct a Cartesian vector with exact integer components.
pub(super) fn v(x: i32, y: i32, z: i32) -> Vector3 {
    Vector3::new([x.into(), y.into(), z.into()])
}

/// Four outward-oriented faces of an axis tetrahedron for positive scale.
pub(super) fn tetra_mesh(scale: i32) -> ClosedTriangleMesh3 {
    let o = v(0, 0, 0);
    let x = v(scale, 0, 0);
    let y = v(0, scale, 0);
    let z = v(0, 0, scale);
    ClosedTriangleMesh3::new(vec![
        Triangle3::new([o.clone(), z.clone(), y.clone()]),
        Triangle3::new([o.clone(), x.clone(), z.clone()]),
        Triangle3::new([o, y.clone(), x.clone()]),
        Triangle3::new([x, y, z]),
    ])
    .unwrap()
}
