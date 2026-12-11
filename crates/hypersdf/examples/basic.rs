//! Classify three exact points against an offset intersection of a sphere and a slab.
use hyperlimit::{Plane3, Point3};
use hyperreal::Real;
use hypersdf::{Sdf, SdfExpr, SdfPointLocation};

/// Lift a signed integer to its exact scalar value.
fn r(value: i32) -> Real {
    Real::from(value)
}

/// Construct a query point or plane normal from three integer coordinates.
fn p(x: i32, y: i32, z: i32) -> Point3 {
    Point3::new(r(x), r(y), r(z))
}

/// Intersect the radius-five sphere with the slab |z| ≤ 3 and subtract one
/// from the resulting field. Check an interior point, the new axial boundary
/// and an exterior point using the retained field's point classification.
fn main() {
    let sphere = SdfExpr::sphere(p(0, 0, 0), r(25));
    let slab = SdfExpr::slab(Plane3::new(p(0, 0, 1), r(0)), r(3));
    let field = Sdf::new(sphere.intersection(slab).offset(r(1)));

    assert_eq!(
        field.classify_point(&p(0, 0, 0)).location,
        SdfPointLocation::Inside
    );
    assert_eq!(
        field.classify_point(&p(0, 0, 4)).location,
        SdfPointLocation::Boundary
    );
    assert_eq!(
        field.classify_point(&p(8, 0, 0)).location,
        SdfPointLocation::Outside
    );
}
