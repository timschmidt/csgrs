//! Refuse the intermediate tables of a translated two-span section.

use super::*;
use crate::reservation::{with_refused_layout, with_refused_reservation};

/// Construct (x,y,h(y)+x) from two quadratic Bernstein nets meeting at
/// y=2. Ruling fractions x in the unit interval map to knots −2 through 7.
fn graph(heights: [i32; 5]) -> (Surface, Surface) {
    let points = heights
        .into_iter()
        .enumerate()
        .map(|(i, z)| {
            [0, 1]
                .map(|x| Point3::new(x.into(), Real::from(i as i32), Real::from(z + x)))
                .to_vec()
        })
        .collect();
    let patch = Surface::nurbs(
        1,
        2,
        points,
        vec![vec![Real::one(); 2]; 5],
        [-2, -2, 7, 7].map(Real::from).to_vec(),
        [2, 2, 2, 4, 4, 7, 7, 7].map(Real::from).to_vec(),
    )
    .unwrap();
    (
        Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap(),
        patch,
    )
}

/// A failed reservation must neither publish a prefix nor authorize a fallback.
fn assert_terminal_exhaustion(error: GeometryError) {
    assert_eq!(error, GeometryError::Numeric(hyperreal::Problem::Exhausted));
    assert!(error.is_resource_failure());
    assert!(!error.allows_alternative_proof());
}

/// Each local graph has x=2t(1−t). Exercise degree elevation, both
/// carrier tables and the joined spline before consuming the same source
/// at its ends, span midpoints and shared knot.
#[test]
fn translated_graph_storage() {
    let (plane, patch) = graph([0, -1, 0, -1, 0]);
    let SurfaceSurfaceIntersection::Curve(section) = plane.intersect_surface(&patch).unwrap()
    else {
        panic!("one complete graph");
    };
    let run = || section.second_pcurve().materialize();
    for skip in [0, 1] {
        assert_terminal_exhaustion(
            with_refused_layout::<CurvePoint2, _>(Some(4), skip, run).unwrap_err(),
        );
        assert_terminal_exhaustion(
            with_refused_layout::<MaterializedSurfacePcurve, _>(Some(2), skip, run).unwrap_err(),
        );
    }
    assert_terminal_exhaustion(with_refused_layout::<Curve2, _>(Some(2), 0, run).unwrap_err());
    let half = (Real::one() / Real::from(2)).unwrap();
    let mid = (Real::from(11) / Real::from(2)).unwrap();
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        hypercurve::evaluate_under(policy, || {
            let joined = run().unwrap();
            assert_eq!(joined.curve().family(), CurveFamily2::Nurbs);
            for (v, y, x) in [
                (2.into(), 0, 0.into()),
                (3.into(), 1, half.clone()),
                (4.into(), 2, 0.into()),
                (mid.clone(), 3, half.clone()),
                (7.into(), 4, 0.into()),
            ] {
                let parameter = v.clone().into();
                let spatial = joined.spatial_parameter_at(&parameter).unwrap();
                assert_eq!(spatial.try_real(), Some(&v));
                let uv = joined.curve().point_at(&parameter).unwrap();
                assert!(
                    uv.coincides_with(
                        &CurvePoint2::new(Real::from(9) * &x - Real::from(2), v).into()
                    )
                    .unwrap()
                );
                let expected = Point3::new(x, y.into(), 0.into()).into();
                assert!(
                    patch
                        .point_at(&uv)
                        .unwrap()
                        .coincides_with(&expected)
                        .unwrap()
                );
                assert!(
                    section
                        .curve()
                        .point_at(&spatial)
                        .unwrap()
                        .coincides_with(&expected)
                        .unwrap()
                );
            }
        })
        .certified()
        .unwrap();
    }
}

/// The ends are isolated and the two retained intervals meet at the
/// internal knot. Losing any output table would change the section.
#[test]
fn translated_clip_storage() {
    let (plane, patch) = graph([0, 1, -1, 1, 0]);
    let run = || plane.intersect_surface(&patch);
    assert_terminal_exhaustion(with_refused_layout::<Segment2, _>(Some(4), 0, run).unwrap_err());
    assert_terminal_exhaustion(with_refused_layout::<Contour2, _>(Some(1), 0, run).unwrap_err());
    assert_terminal_exhaustion(
        with_refused_layout::<(Real, Real), _>(Some(2), 0, run).unwrap_err(),
    );
    assert_terminal_exhaustion(
        with_refused_layout::<SurfaceIntersectionCurve, _>(Some(1), 0, run).unwrap_err(),
    );
    assert_terminal_exhaustion(with_refused_reservation::<GeometricPoint3, _>(0, run).unwrap_err());
    let SurfaceSurfaceIntersection::Components(parts) = run().unwrap() else {
        panic!("two points and a joined trace")
    };
    assert_eq!(parts.points().len(), 2);
    for y in [0, 4] {
        let expected = Point3::new(0.into(), y.into(), 0.into()).into();
        assert!(
            parts
                .points()
                .iter()
                .any(|p| p.coincides_with(&expected).unwrap())
        );
    }
    let [section] = parts.surface_curves() else {
        panic!("one joined graph")
    };
    assert_eq!(section.polynomial_contact_exponent(), Some(1));
    assert!(
        section
            .curve()
            .point_at(&Real::from(4).into())
            .unwrap()
            .coincides_with(&Point3::new(1.into(), 2.into(), 0.into()).into())
            .unwrap()
    );
}

/// Exercise the independent UV graph built by edge validation. The
/// constant coordinate 3 must survive both the joined chart and retry.
#[test]
fn translated_validation_storage() {
    let coefficients = [3, 3, 3, 3, 3].map(Real::from);
    let weights = [1, 2, 1, 2, 1].map(Real::from);
    let knots = [2, 2, 2, 4, 4, 7, 7, 7].map(Real::from);
    let run =
        || materialize_nurbs_parameter_graph(2, &coefficients, &weights, &knots, SurfaceIsoAxis::V);
    assert_terminal_exhaustion(with_refused_layout::<Point3, _>(Some(5), 0, run).unwrap_err());
    assert_terminal_exhaustion(with_refused_layout::<Curve2, _>(Some(2), 0, run).unwrap_err());
    let uv = run().unwrap();
    for v in [2, 3, 4, 5, 7] {
        assert!(
            uv.point_at(&Real::from(v).into())
                .unwrap()
                .coincides_with(&CurvePoint2::from_values(3, v).into())
                .unwrap()
        );
    }
}

/// A stop during the transverse clip cannot certify either emptiness
/// or an isolated tangent. Neither failure changes a later section.
#[test]
fn translated_clip_retry() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let (plane, patch) = graph([2, -1, 2, 1, 1]);
    let run = || plane.intersect_surface(&patch);
    let token = CancellationToken::new();
    let mut direct = None;
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        token.cancel();
        direct = run().err();
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert!(
        direct
            .as_ref()
            .is_some_and(GeometryError::is_resource_failure),
        "{direct:?}"
    );
    #[cfg(feature = "dispatch-trace")]
    let run = || {
        use hyperreal::dispatch_trace;
        dispatch_trace::reset();
        let result = dispatch_trace::with_recording(run);
        let trace = dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count("hypercurve", "algebraic-chord-pair", "general-rational"),
            2
        );
        assert_eq!(
            trace.path_count("hypercurve", "algebraic-chord-pair", "source-complete"),
            2
        );
        assert_eq!(trace.correlation_summary().approximation_events, 0);
        result
    };
    assert!(matches!(run().unwrap(), SurfaceSurfaceIntersection::None));
    let (plane, patch) = graph([1, -1, 1, 1, 1]);
    let tangent = || plane.intersect_surface(&patch);
    let denied =
        crate::OperationContext::strict(WorkBudget::ZERO).evaluate(|| direct = tangent().err());
    assert!(denied.result.is_err());
    assert!(
        direct
            .as_ref()
            .is_some_and(GeometryError::is_resource_failure),
        "{direct:?}"
    );
    let SurfaceSurfaceIntersection::Point(point) = tangent().unwrap() else {
        panic!("one lower-limit tangent")
    };
    assert!(
        point
            .coincides_with(&Point3::new(0.into(), 1.into(), 0.into()).into())
            .unwrap()
    );
}
