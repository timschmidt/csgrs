//! Storage refusals in inverse queries must leave the original chart
//! reusable, including every visit to a seam or a constant span.

use super::*;
use crate::reservation::with_refused_reservation;

/// An integer fixture on the x axis.
fn x(n: i32) -> Point3 {
    Point3::new(n.into(), 0.into(), 0.into())
}

/// Interrupt one array at a specified growth step. Verify the error
/// before any successful retry on the same curve.
fn refused<T>(curve: &Curve3, point: &GeometricPoint3, skip: usize) {
    assert!(matches!(
        with_refused_reservation::<T, _>(skip, || curve.parameters_of(point)),
        Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
    ));
}

/// Check each expected isolated visit in order and evaluate its original
/// spatial image. Equality of points alone cannot distinguish seam ends.
fn visits(curve: &Curve3, point: GeometricPoint3, expected: &[Real]) {
    refused::<Parameter>(curve, &point, 0);
    let CurveParameterLocation::Parameters(found) = curve.parameters_of(&point).unwrap() else {
        panic!("expected isolated visits")
    };
    assert_eq!(found.len(), expected.len());
    for (parameter, value) in found.iter().zip(expected) {
        assert_eq!(
            parameter.compare(&value.clone().into()).unwrap(),
            Ordering::Equal
        );
        assert!(
            curve
                .point_at(parameter)
                .unwrap()
                .coincides_with(&point)
                .unwrap()
        );
    }
}

/// A straight sweep and a native line both reach x = 1 halfway through.
#[test]
fn linear_visit_storage_retry() {
    let line = Curve3::line(x(0), x(2)).unwrap();
    let translation = Curve3::translation(x(0).into(), Vector3::x() * Real::from(2)).unwrap();
    for curve in [line, translation] {
        visits(
            &curve,
            x(1).into(),
            &[(Real::one() / Real::from(2)).unwrap()],
        );
    }
}

/// Recover a selected root on the line without converting it to a scalar.
#[test]
fn selected_line_visit_storage_retry() {
    let polynomial = hypercurve::BezierParameterPolynomial::try_new_power_basis(
        [-1, 1, 0, 0, 0, 1].map(Real::from).to_vec(),
    )
    .unwrap();
    let roots = polynomial.isolate_unit_interval_roots().unwrap();
    let parameter = Parameter::from_curve(&roots[0].clone().into()).unwrap();
    let curve = Curve3::line(x(0), x(2)).unwrap();
    let point = curve.point_at(&parameter).unwrap();
    assert!(point.try_coordinates().is_none());
    refused::<Parameter>(&curve, &point, 0);
    let CurveParameterLocation::Parameters(found) = curve.parameters_of(&point).unwrap() else {
        panic!("selected line visit")
    };
    assert_eq!(found.len(), 1);
    assert!(found[0].try_real().is_none());
    assert_eq!(found[0].compare(&parameter).unwrap(), Ordering::Equal);
}

/// Full conics and a retained orbit have two seam visits and one
/// antipode, even after traversal reversal.
#[test]
fn angular_visit_storage_retry() {
    let circle = Curve3::circle_arc(
        x(0),
        Vector3::x(),
        Vector3::y(),
        2.into(),
        Real::zero(),
        Real::tau(),
    )
    .unwrap();
    let ellipse = Curve3::ellipse_arc(
        x(0),
        Vector3::x(),
        Vector3::y(),
        2.into(),
        1.into(),
        Real::zero(),
        Real::tau(),
    )
    .unwrap();
    let rotation =
        Curve3::rotation(x(2).into(), x(0), Vector3::z(), Real::zero(), Real::tau()).unwrap();
    for source in [circle, ellipse, rotation] {
        for curve in [source.clone(), source.reversed().unwrap()] {
            visits(&curve, x(2).into(), &[Real::zero(), Real::tau()]);
            visits(&curve, x(-2).into(), &[Real::pi()]);
        }
    }
}

/// A quadratic arch has exactly one point over x = 1. Refuse each
/// projection buffer and the accepted spatial parameter.
#[test]
fn projected_visit_storage_retry() {
    let curve = Curve3::rational_bezier(
        vec![x(0), Point3::new(1.into(), 2.into(), 0.into()), x(2)],
        vec![Real::one(); 3],
    )
    .unwrap();
    let point = Point3::new(1.into(), 1.into(), 0.into()).into();
    #[cfg(feature = "dispatch-trace")]
    check_dispatch(&curve, &point, 18);
    refused::<CurvePoint2>(&curve, &point, 0);
    refused::<Real>(&curve, &point, 0);
    visits(&curve, point, &[(Real::one() / Real::from(2)).unwrap()]);
}

/// Keep a constant knot interval and both isolated visits in the
/// adjacent nonconstant spans, including the shared endpoint at 5.
#[test]
fn mixed_visit_storage_retry() {
    let curve = Curve3::nurbs(
        1,
        [0, 0, 1, 0].map(x).to_vec(),
        vec![Real::one(); 4],
        [2, 2, 5, 8, 11, 11].map(Real::from).to_vec(),
    )
    .unwrap();
    let point = x(0).into();
    #[cfg(feature = "dispatch-trace")]
    check_dispatch(&curve, &point, 65);
    refused::<usize>(&curve, &point, 0);
    refused::<Parameter>(&curve, &point, 1);
    refused::<hypercurve::CurveLocationComponent2>(&curve, &point, 0);
    let locus = curve.parameters_of(&point).unwrap();
    let CurveParameterLocation::Components(parts) = &locus else {
        panic!("mixed inverse")
    };
    assert_eq!(
        parts
            .iter()
            .map(|part| part.span_index())
            .collect::<Vec<_>>(),
        [0, 1, 2]
    );
    for t in 2..=11 {
        assert_eq!(
            locus
                .contains(&Real::from(t).into(), curve.domain())
                .unwrap(),
            t <= 5 || t == 11
        );
    }
}

/// Pin the rational comparison work of the two projected inverse fixtures
/// before injecting any failures. Warming caches is outside the count.
#[cfg(feature = "dispatch-trace")]
fn check_dispatch(curve: &Curve3, point: &GeometricPoint3, expected: u64) {
    use hypercurve::{PredicatePolicy, evaluate_under};
    use hyperreal::dispatch_trace;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        evaluate_under(policy, || {
            curve.parameters_of(point).unwrap();
            dispatch_trace::reset();
            dispatch_trace::with_recording(|| curve.parameters_of(point)).unwrap();
            assert_eq!(
                dispatch_trace::take_trace().path_count(
                    "hyperlimit",
                    "compare_reals",
                    "exact-rational"
                ),
                expected
            );
        })
        .certified()
        .unwrap();
    }
}

/// The xz plane cuts the circle twice in space. In its closed chart the
/// first intersection occurs at both ends, even after a refused buffer.
#[test]
fn plane_visit_storage_retry() {
    use crate::{CurveSurfaceContactKind, CurveSurfaceIntersection, CurveSurfacePoint, Surface};
    let circle = Curve3::circle_arc(
        x(0),
        Vector3::x(),
        Vector3::y(),
        2.into(),
        Real::zero(),
        Real::tau(),
    )
    .unwrap();
    let plane = Surface::plane(x(0), Vector3::x(), Vector3::z()).unwrap();
    let run = || plane.intersect_curve(&circle);
    for result in [
        with_refused_reservation::<Real, _>(0, run),
        with_refused_reservation::<CurveSurfacePoint, _>(0, run),
    ] {
        assert!(matches!(
            result,
            Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        ));
    }
    let CurveSurfaceIntersection::Points(points) = run().unwrap() else {
        panic!("three isolated contacts")
    };
    assert_eq!(points.len(), 3);
    for (hit, (t, coord)) in
        points
            .iter()
            .zip([(Real::zero(), 2), (Real::pi(), -2), (Real::tau(), 2)])
    {
        assert_eq!(hit.parameter.compare(&t.into()).unwrap(), Ordering::Equal);
        assert!(hit.point.coincides_with(&x(coord).into()).unwrap());
        assert_eq!(hit.kind, CurveSurfaceContactKind::Simple);
    }
}
