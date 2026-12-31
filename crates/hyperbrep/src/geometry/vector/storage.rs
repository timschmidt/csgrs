//! Refusal, retry and ownership of exact derivatives and products.

use super::*;
use crate::geometry::{
    selected_pcurves::selected,
    tests::{exhausted, paraboloid},
};

/// A clone must hold the original immutable definition without rebuilding
/// a planar differential, a native recipe, a form grid or a divisor.
fn check_shared(vector: &GeometricVector3) {
    let copy = vector.clone();
    assert!(match (&vector.data, &copy.data) {
        (VectorData3::Planar(a), VectorData3::Planar(b)) => Arc::ptr_eq(a, b),
        (VectorData3::NativeDerivative(a), VectorData3::NativeDerivative(b)) => Arc::ptr_eq(a, b),
        (VectorData3::Joint(a), VectorData3::Joint(b)) => Arc::ptr_eq(a, b),
        (VectorData3::RootScaled(a), VectorData3::RootScaled(b)) => Arc::ptr_eq(a, b),
        _ => false,
    });
}

/// Native and lifted versions of (2t, 2t(1−t), 0) have dx/dt = 2
/// and dy/dt < 0 at the selected t > 3/4. Translation changes neither.
#[test]
fn derivative_owner_retry() {
    let t = Parameter::from(selected());
    let native = Curve3::rational_bezier(
        vec![
            Point3::origin(),
            Point3::new(1.into(), 1.into(), 0.into()),
            Point3::new(2.into(), 0.into(), 0.into()),
        ],
        vec![Real::one(); 3],
    )
    .unwrap();
    let planar = Curve3::planar_image(
        hypercurve::QuadraticBezier2::new(
            CurvePoint2::from_values(0, 0),
            CurvePoint2::from_values(1, 1),
            CurvePoint2::from_values(2, 0),
        )
        .try_into()
        .unwrap(),
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
    )
    .unwrap();
    check_derivative::<NativeDerivative3>(native, &t);
    check_derivative::<PlanarVector3>(planar, &t);
}

/// Reject the definition for both evaluation and affine transport.
/// A retry must remain queryable without the caller's original handles.
fn check_derivative<T>(curve: Curve3, t: &Parameter) {
    let shift = Matrix4::affine_translation([1, 2, 3].map(Real::from));
    let derivative = || curve.derivative_at(t, 1);
    exhausted::<T, _>(0, derivative);
    let value = derivative().unwrap();
    check_shared(&value);
    let transform = || value.affine_image(&shift);
    exhausted::<T, _>(0, transform);
    let result = transform().unwrap();
    drop((curve, value));
    assert_eq!(
        result.compare_coordinate(Axis::X, &2.into()),
        Ok(Ordering::Equal)
    );
    assert_eq!(result.coordinate_sign(Axis::Y), Ok(RealSign::Negative));
}

/// Refuse either partial of (x,y,x²+y²), then each new numerator
/// and quotient. The oriented cross product of the unit u direction
/// and the v partial must still have a strictly positive z component.
#[test]
fn partial_and_quotient_owner_retry() {
    let uv = selected()
        .affine_point(1.into(), 0.into(), 0.into(), 0.into())
        .unwrap();
    let surface = paraboloid();
    let partials = || surface.partials_at(&uv);
    for skip in 0..2 {
        exhausted::<JointVector3, _>(skip, partials);
    }
    let pair = partials().unwrap();
    check_shared(pair.u());
    exhausted::<RootScaledVector3, _>(0, || pair.u().normalized());
    let unit = pair.u().normalized().unwrap();
    check_shared(&unit);
    let VectorData3::RootScaled(image) = &unit.data else {
        unreachable!()
    };
    let (VectorData3::Joint(source), VectorData3::Joint(original)) =
        (&image.source.data, &pair.u().data)
    else {
        unreachable!()
    };
    assert!(Arc::ptr_eq(source, original));
    let shift = Matrix4::affine_translation([1, 2, 3].map(Real::from));
    let transform = || unit.affine_image(&shift);
    exhausted::<JointVector3, _>(0, transform);
    exhausted::<RootScaledVector3, _>(0, transform);
    let moved = transform().unwrap();
    drop(unit);
    assert_eq!(
        moved.compare_squared_length(&Real::one()),
        Ok(Ordering::Equal)
    );
    let cross = || moved.cross(pair.v());
    exhausted::<JointVector3, _>(0, cross);
    exhausted::<RootScaledVector3, _>(0, cross);
    let normal = cross().unwrap();
    drop((pair, moved, surface, uv));
    assert_eq!(normal.coordinate_sign(Axis::Z), Ok(RealSign::Positive));
}

/// At u = 0 and distance √2 t on a cone of semi-angle π/4,
/// the angular partial is exactly (0,t,0). Refuse its owner and
/// the normal divisor independently, then reuse the original UV.
#[test]
fn cone_ruling_partial_retry() {
    let t = selected();
    let uv = t
        .affine_point(0.into(), 0.into(), Real::from(2).sqrt().unwrap(), 0.into())
        .unwrap();
    let cone = Surface::cone(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        Vector3::z(),
        (Real::pi() / Real::from(4)).unwrap(),
    )
    .unwrap();
    exhausted::<JointVector3, _>(0, || cone.partials_at(&uv));
    let pair = cone.partials_at(&uv).unwrap();
    check_shared(pair.u());
    let expected = t
        .affine_point(0.into(), 0.into(), 1.into(), 0.into())
        .unwrap();
    let direction =
        GeometricVector3::from_uv_basis(&expected, &Vector3::x(), &Vector3::y()).unwrap();
    assert!(pair.u().equals(&direction).unwrap());
    exhausted::<RootScaledVector3, _>(0, || cone.normal_at(&uv));
    let normal = cone.normal_at(&uv).unwrap();
    check_shared(&normal);
    assert_eq!(normal.compare_dot(pair.u(), &0.into()), Ok(Ordering::Equal));
    assert_eq!(normal.compare_dot(pair.v(), &0.into()), Ok(Ordering::Equal));
    assert_eq!(
        normal.compare_squared_length(&1.into()),
        Ok(Ordering::Equal)
    );
}
