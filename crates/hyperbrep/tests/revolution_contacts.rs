//! Curve contacts and axis-normal plane sections of full revolutions of
//! line, rational Bézier and NURBS profiles.
//!
//! Expectations come from the defining geometry stated beside each witness.

use hyperbrep::*;
use std::cmp::Ordering;

/// Build exact knot values and expected parameters from integer ratios.
fn q(n: i64, d: i64) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}

/// Package exact coordinates, including algebraic expectations on the sphere.
fn p(x: Real, y: Real, z: Real) -> Point3 {
    Point3::new(x, y, z)
}

/// Lift a lattice point into the exact spatial coordinate field.
fn pi(x: i64, y: i64, z: i64) -> Point3 {
    Point3::new(x.into(), y.into(), z.into())
}

/// Use a finite segment with the unit interval as its parameter chart.
fn line(start: Point3, end: Point3) -> Curve3 {
    Curve3::line(start, end).unwrap()
}

/// Sweep the complete profile about the z-axis through the origin.
fn revolve(profile: Curve3) -> Surface {
    Surface::revolution(profile, Point3::origin(), Vector3::z()).unwrap()
}

/// x = 1, 0 <= z <= 2 revolved about z: the unit cylinder wall of height 2.
fn wall() -> Surface {
    revolve(line(pi(1, 0, 0), pi(1, 0, 2)))
}

/// Rational quadratic arc of the radius-5 circle in the xz half-plane x >= 0
/// from angle 0 to θ with cos(θ/2) = 4/5: P1 = (5, 0, 15/4), w1 = 4/5 and
/// P2 = (5 cos θ, 0, 5 sin θ) = (7/5, 0, 24/5). Revolved about z it is the
/// sphere |p| = 5 restricted to 0 <= z <= 24/5.
fn zone() -> Surface {
    revolve(
        Curve3::rational_bezier(
            vec![
                pi(5, 0, 0),
                p(5.into(), 0.into(), q(15, 4)),
                p(q(7, 5), 0.into(), q(24, 5)),
            ],
            vec![Real::one(), q(4, 5), Real::one()],
        )
        .unwrap(),
    )
}

/// Require isolated contacts and verify incidence on the queried spatial curve.
fn contacts(surface: &Surface, curve: &Curve3) -> Vec<CurveSurfacePoint> {
    match surface.intersect_curve(curve).unwrap() {
        CurveSurfaceIntersection::Points(points) => {
            for point in &points {
                assert!(
                    point
                        .point
                        .coincides_with(&curve.point_at(&point.parameter).unwrap())
                        .unwrap()
                );
            }
            points
        }
        other => panic!("isolated contacts required, found {other:?}"),
    }
}

/// Compare the ordered answers against independent exact parameters and contact kinds.
fn assert_parameters(points: &[CurveSurfacePoint], expected: &[(Real, CurveSurfaceContactKind)]) {
    assert_eq!(points.len(), expected.len());
    for (point, (parameter, kind)) in points.iter().zip(expected) {
        assert_eq!(
            point
                .parameter
                .compare(&Parameter::from_real(parameter.clone()))
                .unwrap(),
            Ordering::Equal
        );
        assert_eq!(point.kind, *kind);
    }
}

/// Compare both ends of a coincident interval in the spatial curve chart.
fn assert_range(range: &ParameterRange, start: Real, end: Real) {
    assert_eq!(
        range.start().compare(&Parameter::from_real(start)).unwrap(),
        Ordering::Equal
    );
    assert_eq!(
        range.end().compare(&Parameter::from_real(end)).unwrap(),
        Ordering::Equal
    );
}

/// Decode and validate a fresh model in this process and check its native JSON round trip.
fn reload(model: &Model) -> Model {
    let json = model.to_json().unwrap();
    let cold = RawModel::from_json(&json, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(cold.to_json().unwrap(), json);
    cold
}

use CurveSurfaceContactKind::{Repeated, Simple};

/// x = -2 + 4t at height 1 meets the unit wall at x = ±1, t = 1/4 and 3/4.
#[test]
fn line_crosses_a_revolved_segment_wall_twice() {
    let curve = line(pi(-2, 0, 1), pi(2, 0, 1));
    let points = contacts(&wall(), &curve);
    assert_parameters(&points, &[(q(1, 4), Simple), (q(3, 4), Simple)]);
    assert!(
        points[0]
            .point
            .coincides_with(&pi(-1, 0, 1).into())
            .unwrap()
    );
    assert!(points[1].point.coincides_with(&pi(1, 0, 1).into()).unwrap());
    // Above the profile's height range the wall is absent.
    assert!(matches!(
        wall()
            .intersect_curve(&line(pi(-2, 0, 3), pi(2, 0, 3)))
            .unwrap(),
        CurveSurfaceIntersection::None
    ));
}

/// The vertical line x = 0, y = 1 lies on the wall for 0 <= z <= 2, which is
/// t in [1/4, 3/4] of z = -1 + 4t.
#[test]
fn axial_line_on_the_wall_is_one_coincident_range() {
    let CurveSurfaceIntersection::Overlap(range) = wall()
        .intersect_curve(&line(pi(0, 1, -1), pi(0, 1, 3)))
        .unwrap()
    else {
        panic!("one coincident range required");
    };
    assert_range(&range, q(1, 4), q(3, 4));
}

/// At height 3 the zone is the circle of radius 4, so x = -6 + 12t meets it
/// at x = ±4 (t = 1/6, 5/6); y = 4 is tangent at x = 0; y = 1 meets it at
/// x = ±sqrt(15).
#[test]
fn sphere_zone_contacts_are_complete_tangent_and_irrational() {
    let points = contacts(&zone(), &line(pi(-6, 0, 3), pi(6, 0, 3)));
    assert_parameters(&points, &[(q(1, 6), Simple), (q(5, 6), Simple)]);
    let points = contacts(&zone(), &line(pi(-6, 4, 3), pi(6, 4, 3)));
    assert_parameters(&points, &[(q(1, 2), Repeated)]);
    let points = contacts(&zone(), &line(pi(-6, 1, 3), pi(6, 1, 3)));
    let root = Real::from(15).sqrt().unwrap();
    assert_eq!(points.len(), 2);
    for (point, x) in points.iter().zip([-root.clone(), root]) {
        assert_eq!(point.kind, Simple);
        assert!(
            point
                .point
                .coincides_with(&p(x, Real::one(), Real::from(3)).into())
                .unwrap()
        );
    }
    // Above the zone's top latitude 24/5 there is no contact.
    assert!(matches!(
        zone()
            .intersect_curve(&line(pi(-6, 0, 5), pi(6, 0, 5)))
            .unwrap(),
        CurveSurfaceIntersection::None
    ));
}

/// A latitude circle and a rotated meridian both lie on the zone.
#[test]
fn latitude_and_meridian_arcs_are_contained() {
    // Radius-4 latitude at height 3, with cos(θ/2) = 3/5.
    let latitude = Curve3::rational_bezier(
        vec![
            pi(4, 0, 3),
            p(4.into(), q(16, 3), 3.into()),
            p(q(-28, 25), q(96, 25), 3.into()),
        ],
        vec![Real::one(), q(3, 5), Real::one()],
    )
    .unwrap();
    let meridian = Curve3::rational_bezier(
        vec![
            pi(0, 5, 0),
            p(0.into(), 5.into(), q(15, 4)),
            p(0.into(), q(7, 5), q(24, 5)),
        ],
        vec![Real::one(), q(4, 5), Real::one()],
    )
    .unwrap();
    for curve in [latitude, meridian] {
        assert!(matches!(
            zone().intersect_curve(&curve).unwrap(),
            CurveSurfaceIntersection::Contained
        ));
    }
}

/// Two-span NURBS curve and profile keep their authored knot parameters.
/// The profile x = 1, 0 <= z <= 4 is the cylinder wall of height 4; the curve
/// x = 2u - 6 at height 2 meets it at u = 5/2 and 7/2.
#[test]
fn nurbs_curve_and_profile_keep_authored_knot_parameters() {
    let profile = Curve3::nurbs(
        2,
        vec![pi(1, 0, 0), pi(1, 0, 1), pi(1, 0, 3), pi(1, 0, 4)],
        vec![Real::one(); 4],
        [0, 0, 0, 1, 2, 2, 2].map(Real::from).to_vec(),
    )
    .unwrap();
    let curve = Curve3::nurbs(
        2,
        vec![pi(-2, 0, 2), pi(-1, 0, 2), pi(1, 0, 2), pi(2, 0, 2)],
        vec![Real::one(); 4],
        [2, 2, 2, 3, 4, 4, 4].map(Real::from).to_vec(),
    )
    .unwrap();
    assert_parameters(
        &contacts(&revolve(profile), &curve),
        &[(q(5, 2), Simple), (q(7, 2), Simple)],
    );
}

/// Split at the positive root on the sphere zone, then recover both contact
/// parameters from the reloaded spatial curve.
#[test]
fn selected_contact_splits_an_edge_and_replays() {
    let curve = line(pi(-6, 1, 3), pi(6, 1, 3));
    let points = contacts(&zone(), &curve);
    let mut builder = ModelBuilder::new();
    let start = builder
        .vertex(curve.point_at(curve.domain().start()).unwrap())
        .unwrap();
    let end = builder
        .vertex(curve.point_at(curve.domain().end()).unwrap())
        .unwrap();
    let id = builder.curve(curve.clone()).unwrap();
    builder
        .edge(&start, &end, &id, curve.domain().clone())
        .unwrap();
    let model = builder.finish().unwrap();
    let split = model
        .edges()
        .next()
        .unwrap()
        .split(points[1].parameter.clone())
        .unwrap();
    assert!(
        split
            .details()
            .vertex()
            .point()
            .coincides_with(&points[1].point)
            .unwrap()
    );
    let cold = reload(split.model());
    assert_eq!(cold.edges().count(), 2);
    let again = contacts(&zone(), cold.curves().next().unwrap().geometry());
    assert_eq!(again.len(), 2);
    for (a, b) in points.iter().zip(&again) {
        assert_eq!(a.parameter.compare(&b.parameter).unwrap(), Ordering::Equal);
    }
}

/// Check typed refusal for a native angular arc and retry the same wall and
/// transverse segment after a zero-work query.
#[test]
fn unsupported_families_remain_typed_and_budgets_recover() {
    let circle = Curve3::circle_arc(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        Real::one(),
        Real::zero(),
        Real::one(),
    )
    .unwrap();
    let surface = wall();
    assert!(matches!(
        surface.intersect_curve(&circle),
        Err(GeometryError::UnsupportedIntersection)
    ));
    let curve = line(pi(-2, 0, 1), pi(2, 0, 1));
    let denied =
        OperationContext::strict(WorkBudget::ZERO).evaluate(|| surface.intersect_curve(&curve));
    assert_eq!(denied.result.unwrap_err().limit(), 0);
    assert_parameters(
        &contacts(&surface, &curve),
        &[(q(1, 4), Simple), (q(3, 4), Simple)],
    );
}

/// The same unit wall about the x-directed axis through (1, 2, 3): the profile
/// is y = 3, z = 3 for 1 <= x <= 3. The line x = 2, z = 3, y = 4t meets it at
/// y = 2 ± 1, t = 1/4 and 3/4; at x = 4 it is beyond the profile's axial range.
#[test]
fn off_origin_axis_uses_the_authored_frame() {
    let surface =
        Surface::revolution(line(pi(1, 3, 3), pi(3, 3, 3)), pi(1, 2, 3), Vector3::x()).unwrap();
    let points = contacts(&surface, &line(pi(2, 0, 3), pi(2, 4, 3)));
    assert_parameters(&points, &[(q(1, 4), Simple), (q(3, 4), Simple)]);
    assert!(points[0].point.coincides_with(&pi(2, 1, 3).into()).unwrap());
    assert!(matches!(
        surface
            .intersect_curve(&line(pi(4, 0, 3), pi(4, 4, 3)))
            .unwrap(),
        CurveSurfaceIntersection::None
    ));
}

/// A plane normal to the x-axis selects two positive radii and one
/// singular point. The two angular charts start on different radial rays.
/// End knots and the shared interior knot must stay in the authored domain.
#[test]
fn plane_retains_axis_point_with_latitudes() {
    let profile = Curve3::nurbs(
        1,
        vec![
            pi(3, 2, 3),
            pi(4, 3, 3),
            pi(3, 4, 3),
            pi(2, 4, 4),
            pi(3, 2, 6),
        ],
        vec![Real::one(); 5],
        [2, 2, 4, 7, 8, 11, 11].map(Real::from).to_vec(),
    )
    .unwrap();
    let plane = Surface::plane(pi(3, 2, 3), Vector3::y(), Vector3::z()).unwrap();
    for reverse in [false, true] {
        let axis = if reverse { -Vector3::x() } else { Vector3::x() };
        let sweep = Surface::revolution(profile.clone(), pi(1, 2, 3), axis).unwrap();
        for swapped in [false, true] {
            let (first, second) = if swapped {
                (&sweep, &plane)
            } else {
                (&plane, &sweep)
            };
            let SurfaceSurfaceIntersection::Components(parts) =
                first.intersect_surface(second).unwrap()
            else {
                panic!("one isolated axis point and two circles required")
            };
            assert!(parts.curves().is_empty());
            assert_eq!(parts.points().len(), 1);
            assert!(
                parts.points()[0]
                    .coincides_with(&pi(3, 2, 3).into())
                    .unwrap()
            );
            assert_eq!(parts.surface_curves().len(), 2);
            let quarter = (Real::pi() / Real::from(2)).unwrap();
            let sign = if reverse { -1 } else { 1 };
            for (section, (v, start, end)) in parts.surface_curves().iter().zip([
                (7, pi(3, 4, 3), pi(3, 2, 3 + sign * 2)),
                (11, pi(3, 2, 6), pi(3, 2 - sign * 3, 3)),
            ]) {
                assert_eq!(section.curve().kind(), Curve3Kind::CircleArc);
                assert_eq!(
                    section.curve().domain().end().try_real(),
                    Some(&Real::tau())
                );
                let arc = section.subcurve(&Real::zero(), &quarter).unwrap();
                assert_eq!(arc.curve().start().unwrap(), start);
                assert_eq!(arc.curve().end().unwrap(), end);
                let t = quarter.clone().into();
                let uv1 = arc.first_pcurve().point_at(&t).unwrap();
                let uv2 = arc.second_pcurve().point_at(&t).unwrap();
                let uv = if swapped { &uv1 } else { &uv2 };
                assert!(
                    uv.coincides_with(
                        &hypercurve::Point2::new(quarter.clone(), Real::from(v)).into()
                    )
                    .unwrap()
                );
                let expected = end.into();
                assert!(
                    first
                        .point_at(&uv1)
                        .unwrap()
                        .coincides_with(&expected)
                        .unwrap()
                );
                assert!(
                    second
                        .point_at(&uv2)
                        .unwrap()
                        .coincides_with(&expected)
                        .unwrap()
                );
                let mut builder = ModelBuilder::new();
                let a = builder.vertex(start.into()).unwrap();
                let b = builder.vertex(expected).unwrap();
                let curve = builder.curve(arc.curve().clone()).unwrap();
                let edge = builder
                    .edge(&a, &b, &curve, arc.curve().domain().clone())
                    .unwrap();
                for (surface, chart) in [(first, arc.first_pcurve()), (second, arc.second_pcurve())]
                {
                    let support = builder.surface(surface.clone()).unwrap();
                    let map = chart.materialize().unwrap();
                    let correspondence = match map.correspondence() {
                        SurfacePcurveCorrespondence::Affine { scale, offset } => {
                            assert_eq!(surface.kind(), SurfaceKind::Revolution);
                            ParameterCorrespondence::affine(scale.clone(), offset.clone()).unwrap()
                        }
                        SurfacePcurveCorrespondence::AngularSweep {
                            spatial_start,
                            spatial_end,
                        } => {
                            assert_eq!(surface.kind(), SurfaceKind::Plane);
                            assert_eq!(spatial_start, &Real::zero());
                            assert_eq!(spatial_end, &quarter);
                            ParameterCorrespondence::angular_sweep()
                        }
                    };
                    let chart = builder.pcurve(Pcurve::new(map.curve().clone())).unwrap();
                    builder
                        .validate_edge_image(
                            &edge,
                            Direction::Forward,
                            &chart,
                            correspondence,
                            &support,
                        )
                        .unwrap();
                }
                let cold = reload(&builder.finish().unwrap());
                let recut = plane
                    .intersect_curve(cold.curves().next().unwrap().geometry())
                    .unwrap();
                assert!(matches!(recut, CurveSurfaceIntersection::Contained));
            }
        }
    }
}

/// The profile visits the axis twice at height zero. One point is
/// sufficient even when a third visit sweeps a tiny positive circle.
#[test]
fn plane_coalesces_only_axis_visits() {
    let plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    for radius in [Real::zero(), q(1, 1_000_000_000_000)] {
        let profile = Curve3::nurbs(
            1,
            vec![
                pi(0, 0, 0),
                pi(1, 0, 1),
                p(radius.clone(), 0.into(), 0.into()),
                pi(1, 0, -1),
                pi(0, 0, 0),
            ],
            vec![Real::one(); 5],
            [0, 0, 1, 2, 3, 4, 4].map(Real::from).to_vec(),
        )
        .unwrap();
        let sweep = revolve(profile);
        for result in [
            plane.intersect_surface(&sweep),
            sweep.intersect_surface(&plane),
        ] {
            let point = match result.unwrap() {
                SurfaceSurfaceIntersection::Point(point) if radius == Real::zero() => *point,
                SurfaceSurfaceIntersection::Components(parts) if radius != Real::zero() => {
                    assert_eq!(parts.surface_curves().len(), 1);
                    assert!(parts.curves().is_empty());
                    assert_eq!(
                        parts.surface_curves()[0].curve().start().unwrap(),
                        p(radius.clone(), 0.into(), 0.into())
                    );
                    assert_eq!(parts.points().len(), 1);
                    parts.points()[0].clone()
                }
                _ => panic!("incorrect axis contact census"),
            };
            assert!(point.coincides_with(&Point3::origin().into()).unwrap());
        }
    }
}

/// The only zero of z = 2t³−1 is selected. At that parameter x=z
/// and y=0 prove axis incidence without a scalar parameter. A small
/// nonzero y instead requires a circle with a selected latitude. Check
/// recovery from work denial and preserve the root across native replay.
#[test]
fn plane_retains_selected_axis_contact() {
    let plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    for y in [Real::zero(), q(1, 1_000_000_000_000)] {
        let profile = Curve3::rational_bezier(
            [-1, -1, -1, 1]
                .map(|z| p(z.into(), y.clone(), z.into()))
                .to_vec(),
            vec![Real::one(); 4],
        )
        .unwrap();
        let sweep = revolve(profile.clone());
        let denied =
            OperationContext::strict(WorkBudget::ZERO).evaluate(|| plane.intersect_surface(&sweep));
        assert_eq!(denied.result.unwrap_err().limit(), 0);
        let points = contacts(&plane, &profile);
        assert_eq!(points.len(), 1);
        assert!(points[0].parameter.try_real().is_none());
        assert!(points[0].point.try_coordinates().is_none());
        for (first, second, policy) in [
            (&plane, &sweep, hypercurve::PredicatePolicy::STRICT),
            (&sweep, &plane, hypercurve::PredicatePolicy::APPROXIMATE_512),
            (&sweep, &plane, hypercurve::PredicatePolicy::STRICT),
        ] {
            let outcome = hypercurve::evaluate_under(policy, || first.intersect_surface(second));
            assert_eq!(outcome.certainty(), hypercurve::CurveCertainty::Certified);
            let result = outcome.into_unverified();
            if y != Real::zero() {
                assert_eq!(result.unwrap_err(), GeometryError::UnrepresentablePoint);
                continue;
            }
            let SurfaceSurfaceIntersection::Point(point) = result.unwrap() else {
                panic!("one selected axis point required")
            };
            assert!(point.try_coordinates().is_none());
            assert!(point.coincides_with(&Point3::origin().into()).unwrap());
            assert!(point.coincides_with(&points[0].point).unwrap());
            let mut builder = ModelBuilder::new();
            builder.vertex(*point).unwrap();
            let cold = reload(&builder.finish().unwrap());
            let point = cold.vertices().next().unwrap();
            assert!(point.point().try_coordinates().is_none());
            let (source, parameter) = point.point().curve_source().unwrap();
            assert_eq!(source.kind(), Curve3Kind::RationalBezier);
            assert_eq!(
                parameter.compare(&points[0].parameter).unwrap(),
                Ordering::Equal
            );
            assert!(
                point
                    .point()
                    .coincides_with(&Point3::origin().into())
                    .unwrap()
            );
        }
    }
}

/// A full radial sweep inside the plane is bounded containment. A
/// partially coplanar span and duplicate latitudes still require more
/// than one constant-profile map or a separate overlap description.
#[test]
fn plane_distinguishes_contained_and_partial_revolutions() {
    let plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let sweep = revolve(line(pi(2, 0, 0), pi(4, 0, 0)));
    assert!(matches!(
        plane.intersect_surface(&sweep).unwrap(),
        SurfaceSurfaceIntersection::ContainedSurface(SurfaceIntersectionOperand::Second)
    ));
    assert!(matches!(
        sweep.intersect_surface(&plane).unwrap(),
        SurfaceSurfaceIntersection::ContainedSurface(SurfaceIntersectionOperand::First)
    ));
    for controls in [
        vec![pi(2, 0, 0), pi(4, 0, 0), pi(4, 0, 1)],
        vec![pi(2, 0, 0), pi(4, 0, 1), pi(0, 2, 0)],
    ] {
        let sweep = revolve(
            Curve3::nurbs(
                1,
                controls,
                vec![Real::one(); 3],
                [2, 2, 5, 7, 7].map(Real::from).to_vec(),
            )
            .unwrap(),
        );
        assert_eq!(
            plane.intersect_surface(&sweep).unwrap_err(),
            GeometryError::UnsupportedIntersection
        );
        assert_eq!(
            sweep.intersect_surface(&plane).unwrap_err(),
            GeometryError::UnsupportedIntersection
        );
    }
}
