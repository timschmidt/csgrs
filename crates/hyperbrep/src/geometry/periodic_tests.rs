//! Exact plane contacts in authored circular and elliptic angular charts.
use super::*;

/// Check both traversals at the lower endpoint, on each side of it, and at the tangent upper endpoint.
#[test]
fn conic_plane_contact_keeps_exact_endpoint_lifts() {
    let q = |n, d| (Real::from(n) / Real::from(d)).unwrap();
    let a = q(3, 4).atan().unwrap();
    let tiny = q(1, 1_000_000) * q(1, 1_000_000);
    for elliptical in [false, true] {
        for shift in [Real::zero(), Real::from(100) * Real::tau()] {
            let start = &a + &shift;
            let end = Real::pi() * q(1, 2) + &shift;
            let center = Point3::new(10.into(), 0.into(), 0.into());
            let curve = if elliptical {
                Curve3::ellipse_arc(
                    center,
                    Vector3::x(),
                    Vector3::z(),
                    10.into(),
                    5.into(),
                    start,
                    end,
                )
            } else {
                Curve3::circle_arc(center, Vector3::x(), Vector3::z(), 5.into(), start, end)
            }
            .unwrap();
            for reversed in [false, true] {
                let curve = if reversed {
                    curve.reversed().unwrap()
                } else {
                    curve.clone()
                };
                for height in [
                    Real::from(3),
                    Real::from(3) - &tiny,
                    Real::from(3) + &tiny,
                    Real::from(5),
                ] {
                    let plane = Surface::plane(
                        Point3::new(0.into(), 0.into(), height.clone()),
                        Vector3::x(),
                        Vector3::y(),
                    )
                    .unwrap();
                    let relation = plane.intersect_curve(&curve).unwrap_or_else(|e| panic!("ellipse={elliptical} shift={shift:?} reversed={reversed} height={height:?}: {e:?}"));
                    if height == Real::from(3) - &tiny {
                        assert!(matches!(relation, CurveSurfaceIntersection::None));
                        continue;
                    }
                    let CurveSurfaceIntersection::Points(points) = relation else {
                        panic!("one contact")
                    };
                    assert_eq!(points.len(), 1);
                    assert_eq!(
                        compare_reals(
                            &points[0].point.try_coordinates().unwrap().z,
                            &height,
                            crate::STRICT_PREDICATES
                        )
                        .value(),
                        Some(Ordering::Equal)
                    );
                    if height == Real::from(3) {
                        let endpoint = if reversed {
                            curve.domain().represented_end().unwrap()
                        } else {
                            curve.domain().represented_start().unwrap()
                        };
                        assert_eq!(
                            compare_reals(
                                points[0].parameter.try_real().unwrap(),
                                endpoint,
                                crate::STRICT_PREDICATES
                            )
                            .value(),
                            Some(Ordering::Equal)
                        );
                        assert_eq!(
                            compare_reals(
                                &points[0].point.try_coordinates().unwrap().x,
                                &Real::from(if elliptical { 18 } else { 14 }),
                                crate::STRICT_PREDICATES
                            )
                            .value(),
                            Some(Ordering::Equal)
                        );
                        assert_eq!(points[0].kind, CurveSurfaceContactKind::Simple);
                    } else if height == Real::from(5) {
                        assert_eq!(points[0].kind, CurveSurfaceContactKind::Repeated);
                    } else {
                        assert_eq!(
                            compare_reals(
                                points[0].parameter.try_real().unwrap(),
                                curve.domain().represented_start().unwrap(),
                                crate::STRICT_PREDICATES
                            )
                            .value(),
                            Some(Ordering::Greater)
                        );
                        assert_eq!(
                            compare_reals(
                                points[0].parameter.try_real().unwrap(),
                                curve.domain().represented_end().unwrap(),
                                crate::STRICT_PREDICATES
                            )
                            .value(),
                            Some(Ordering::Less)
                        );
                    }
                }
            }
        }
    }
}

/// A chord through the seam gives two endpoint visits and one distinct interior visit.
#[test]
fn a_full_circle_contact_retains_both_seam_parameters() {
    let angle = (Real::from(3) / Real::from(4)).unwrap().atan().unwrap();
    let curve = Curve3::circle_arc(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        Real::from(5),
        angle.clone(),
        angle + Real::tau(),
    )
    .unwrap();
    let plane = Surface::plane(
        Point3::new(0.into(), 3.into(), 0.into()),
        Vector3::x(),
        Vector3::z(),
    )
    .unwrap();
    for curve in [curve.clone(), curve.reversed().unwrap()] {
        let CurveSurfaceIntersection::Points(points) = plane.intersect_curve(&curve).unwrap()
        else {
            panic!("circle contacts")
        };
        assert_eq!(points.len(), 3);
        assert_eq!(
            compare_reals(
                points[0].parameter.try_real().unwrap(),
                curve.domain().represented_start().unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            compare_reals(
                points[2].parameter.try_real().unwrap(),
                curve.domain().represented_end().unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        for (point, x) in points.iter().zip([4, -4, 4]) {
            assert_eq!(
                compare_reals(
                    &point.point.try_coordinates().unwrap().x,
                    &Real::from(x),
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
            assert_eq!(
                compare_reals(
                    &point.point.try_coordinates().unwrap().y,
                    &Real::from(3),
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
            assert_eq!(point.kind, CurveSurfaceContactKind::Simple);
        }
    }
}

/// An evaluated endpoint supplies the on-conic proof normally provided by
/// a pulled-back equation. Both chart limits must survive this shortcut.
#[test]
fn full_turn_on_conic_inverse_retains_both_limits() {
    let start = Real::from(2).sqrt().unwrap();
    let curve = Curve3::circle_arc(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        5.into(),
        start.clone(),
        start + Real::tau(),
    )
    .unwrap();
    let CurveGeometry3::CircleArc(arc) = &curve.data.geometry else {
        panic!("expected a native circle");
    };
    for point in [curve.start().unwrap(), curve.end().unwrap()] {
        let CurveParameterLocation::Parameters(visits) =
            location::locate_ellipse_arc_parameters_on_conic(&curve, arc, &point).unwrap()
        else {
            panic!("expected two seam visits");
        };
        assert_eq!(visits.len(), 2);
        assert_eq!(
            visits[0].compare(curve.domain().start()).unwrap(),
            Ordering::Equal
        );
        assert_eq!(
            visits[1].compare(curve.domain().end()).unwrap(),
            Ordering::Equal
        );
    }
}

/// At √2 each coordinate uses a signed quarter-turn proof. Adding 10⁻¹⁵⁰⁰
/// exceeds the optional coefficient limit, leaving the sweep as witness.
/// Both routes retain the comparison counts and the strict receipt.
#[cfg(feature = "dispatch-trace")]
#[test]
fn full_turn_inverse_certifies_both_visits_under_each_policy() {
    use hyperreal::dispatch_trace;

    let root = Real::from(2).sqrt().unwrap();
    let tiny: Real = "1e-1500".parse().unwrap();
    for (phase, rational, congruences) in [
        (Real::zero(), 7, 0),
        (root.clone(), 2, 2),
        (root + tiny, 2, 0),
    ] {
        for policy in [
            hypercurve::PredicatePolicy::STRICT,
            hypercurve::PredicatePolicy::APPROXIMATE_512,
        ] {
            let receipt = hypercurve::evaluate_under(policy, || {
                let curve = Curve3::circle_arc(
                    Point3::origin(),
                    Vector3::x(),
                    Vector3::y(),
                    5.into(),
                    phase.clone(),
                    &phase + Real::tau(),
                )
                .unwrap();
                let point = curve.start().unwrap();
                dispatch_trace::reset();
                let visits =
                    dispatch_trace::with_recording(|| curve.parameters_of(&point).unwrap());
                let trace = dispatch_trace::take_trace();
                assert!(matches!(visits, CurveParameterLocation::Parameters(p) if p.len() == 2));
                assert_eq!(trace.operation_count("hyperlimit", "compare_reals"), 13);
                assert_eq!(
                    trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                    rational
                );
                assert_eq!(
                    trace.path_count("computable", "normal_form", "trig-congruence-quotient"),
                    congruences
                );
            });
            assert_eq!(receipt.certainty(), hypercurve::CurveCertainty::Certified);
        }
    }
}
