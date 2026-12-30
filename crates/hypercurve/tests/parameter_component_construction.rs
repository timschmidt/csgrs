//! Construction, domain admission and source-chart identity of exact parameter components.

use hypercurve::{
    Curve2, CurveLocationComponent2, CurveParameter2, CurveParameterRange2, CurveParameterSet2,
    Point2, RationalBezier2,
};
use hyperreal::Real;
/// A selected root survives a descending chart and evaluation rejects an unrelated source chart.
#[test]
fn component_metadata_preserves_selected_charts_without_claiming_incidence() {
    let alpha: CurveParameter2 = hypercurve::BezierParameterPolynomial::try_new_power_basis(
        [-1, 1, 0, 0, 0, 1].map(Real::from).to_vec(),
    )
    .unwrap()
    .isolate_unit_interval_roots()
    .unwrap()[0]
        .clone()
        .into();
    assert!(alpha.scalar().is_none());
    let component = CurveLocationComponent2::from_span_parameters(
        0,
        3.into(),
        (-2).into(),
        CurveParameterSet2::Single(alpha.clone()),
        [true, true],
    )
    .unwrap();
    let global = alpha.affine_image(&(-5).into(), &3.into()).unwrap();
    assert!(component.contains_parameter(&global).unwrap());
    let unit = Curve2::try_from(
        RationalBezier2::try_new(vec![Point2::from_values(7, 9); 2], vec![Real::one(); 2]).unwrap(),
    )
    .unwrap();
    assert!(unit.point_at_component(&component, &global).is_err());
    let unit_component = CurveLocationComponent2::from_span_parameters(
        0,
        0.into(),
        1.into(),
        CurveParameterSet2::Single(alpha.clone()),
        [true, true],
    )
    .unwrap();
    assert!(
        unit.point_at_component(&unit_component, &alpha)
            .unwrap()
            .coincides_with(&Point2::from_values(7, 9).into())
            .unwrap()
    );
}
/// Reject degenerate charts, out-of-range selections and open singletons.
#[test]
fn invalid_or_empty_component_metadata_never_publishes() {
    let range = || CurveParameterSet2::Range(CurveParameterRange2::unit());
    assert!(
        CurveLocationComponent2::from_span_parameters(0, 1.into(), 1.into(), range(), [true, true])
            .is_err()
    );
    for value in [-1, 2] {
        assert!(
            CurveLocationComponent2::from_span_parameters(
                0,
                0.into(),
                1.into(),
                CurveParameterSet2::Single(Real::from(value).into()),
                [true, true]
            )
            .is_err()
        );
    }
    for inclusion in [[false, true], [true, false], [false, false]] {
        assert!(
            CurveLocationComponent2::from_span_parameters(
                0,
                0.into(),
                1.into(),
                CurveParameterSet2::Single(Real::zero().into()),
                inclusion
            )
            .is_err()
        );
    }
    let r = CurveParameterRange2::try_new(Real::from(-1).into(), Real::one().into()).unwrap();
    assert!(
        CurveLocationComponent2::from_span_parameters(
            0,
            0.into(),
            1.into(),
            CurveParameterSet2::Range(r),
            [true, true]
        )
        .is_err()
    );
}

/// Independent radical endpoints keep their exact authoring expressions in either orientation.
#[test]
fn unrelated_radicals_survive_chart_construction_and_endpoint_queries() {
    let a = Real::from(2).sqrt().unwrap();
    let b = Real::from(3).sqrt().unwrap();
    for (start, end) in [(&a, &b), (&b, &a)] {
        let component = CurveLocationComponent2::from_span_parameters(
            0,
            start.clone(),
            end.clone(),
            CurveParameterSet2::Range(CurveParameterRange2::unit()),
            [false, true],
        )
        .unwrap();
        assert_eq!(component.span_range().endpoints(), (start, end));
        let CurveParameterSet2::Range(global) = component.parameters().unwrap() else {
            panic!("range expected")
        };
        assert_eq!(global.end().scalar(), Some(end));
        assert!(component.contains_parameter(&end.clone().into()).unwrap());
        assert!(!component.contains_parameter(&start.clone().into()).unwrap());
        let domain =
            CurveParameterRange2::try_new(Real::from(-5).into(), Real::from(5).into()).unwrap();
        let mapped = component
            .affine_image_restricted(&(-1).into(), &Real::zero(), &domain)
            .unwrap()
            .unwrap();
        assert_eq!(mapped.span_range().endpoints(), (&-start, &-end));
        assert!(mapped.contains_parameter(&(-end).into()).unwrap());
        assert!(!mapped.contains_parameter(&(-start).into()).unwrap());

        let outside = if start == &a {
            Real::from(3)
        } else {
            Real::zero()
        };
        let touching = CurveParameterRange2::try_new(end.clone().into(), outside.into()).unwrap();
        let singleton = component
            .affine_image_restricted(&Real::one(), &Real::zero(), &touching)
            .unwrap()
            .unwrap();
        assert!(
            matches!(singleton.local_parameters(), CurveParameterSet2::Single(local) if local.scalar() == Some(&Real::one()))
        );
        assert!(
            matches!(singleton.parameters().unwrap(), CurveParameterSet2::Single(global) if global.scalar() == Some(end))
        );
    }
}

/// A spline's terminal point preimage must evaluate in its original radical knot chart.
#[test]
fn spline_endpoint_location_replays_the_authored_knot() {
    let start = Real::from(2).sqrt().unwrap();
    let end = Real::from(3).sqrt().unwrap();
    let target = Point2::from_values(1, 0);
    let curve = Curve2::try_from(
        hypercurve::NurbsCurve2::try_new(
            1,
            vec![Point2::from_values(0, 0), target.clone()],
            vec![Real::one(); 2],
            vec![start.clone(), start.clone(), end.clone(), end.clone()],
        )
        .unwrap(),
    )
    .unwrap();
    assert_eq!(
        curve
            .parameter_from_span(0, &Real::one().into())
            .unwrap()
            .scalar(),
        Some(&end)
    );
    let hypercurve::CurvePointLocations2::Locations(locations) =
        curve.point_locations(&target.clone().into()).unwrap()
    else {
        panic!("isolated endpoint expected")
    };
    assert_eq!(locations.len(), 1);
    assert_eq!(locations[0].span_range().endpoints(), (&start, &end));
    assert_eq!(locations[0].parameter().unwrap().scalar(), Some(&end));
    let component = CurveLocationComponent2::from_span_parameters(
        0,
        start,
        end.clone(),
        CurveParameterSet2::Single(Real::one().into()),
        [true, true],
    )
    .unwrap();
    assert!(
        curve
            .point_at_component(&component, &end.into())
            .unwrap()
            .coincides_with(&target.into())
            .unwrap()
    );
}
