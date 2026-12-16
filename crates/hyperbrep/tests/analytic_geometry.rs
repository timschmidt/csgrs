//! Verify native analytic inspection against authored frames, parameter domains and images.

use hyperbrep::{Curve3, Point2, Point3, Real, Surface, SurfaceParameterDomain, Vector3};

/// Recover the same radius and angular map after restricting or reversing the source.
#[test]
fn borrowed_circle_maps_reversal_and_subdivision_without_a_new_carrier() {
    let source = Curve3::circle_arc(
        Point3::new(2.into(), 3.into(), 5.into()),
        Vector3::x(),
        Vector3::y(),
        3.into(),
        Real::pi(),
        Real::tau(),
    )
    .unwrap();
    let middle = (&Real::pi() * Real::from(3) / Real::from(2)).unwrap();
    for curve in [
        source.clone(),
        source.reversed().unwrap(),
        source.subcurve(&middle, &Real::tau()).unwrap(),
    ] {
        let view = curve.circular_geometry().unwrap();
        for t in [
            curve.domain().represented_start().unwrap().clone(),
            ((curve.domain().represented_start().unwrap()
                + curve.domain().represented_end().unwrap())
                / Real::from(2))
            .unwrap(),
            curve.domain().represented_end().unwrap().clone(),
        ] {
            let delta = &t - curve.domain().represented_start().unwrap();
            let angle = if view.increasing_angle {
                view.angle_at_start + delta
            } else {
                view.angle_at_start - delta
            };
            let expected = view.center.clone()
                + (view.x.clone() * angle.clone().cos() + view.y.clone() * angle.sin())
                    * view.radius;
            assert!(
                curve
                    .point_at(&t.into())
                    .unwrap()
                    .coincides_with(&expected.into())
                    .unwrap()
            );
        }
    }
    assert!(
        Curve3::line(Point3::origin(), Point3::new(1.into(), 0.into(), 0.into()))
            .unwrap()
            .circular_geometry()
            .is_none()
    );
    assert!(
        Curve3::ellipse_arc(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            3.into(),
            2.into(),
            Real::zero(),
            Real::pi()
        )
        .unwrap()
        .circular_geometry()
        .is_none()
    );
}

/// Check a cyclically permuted frame at two angles and an axial height beyond one turn.
#[test]
fn borrowed_cylinder_frame_exposes_the_exact_authored_chart() {
    let source = Surface::cylinder(
        Point3::new(2.into(), 3.into(), 5.into()),
        Vector3::y(),
        Vector3::z(),
        Vector3::x(),
        3.into(),
    )
    .unwrap();
    assert_full_turn(source.domain().u());
    assert!(matches!(
        source.domain().v(),
        SurfaceParameterDomain::Unbounded
    ));
    let view = source.cylindrical_geometry().unwrap();
    for uv in [
        Point2::origin(),
        Point2::new((Real::pi() / Real::from(2)).unwrap(), 7.into()),
    ] {
        let expected = view.origin.clone()
            + (view.x.clone() * uv.x.clone().cos() + view.y.clone() * uv.x.clone().sin())
                * view.radius
            + view.axis.clone() * &uv.y;
        let actual = source
            .point_at(&{
                let uv = &uv;
                hypercurve::Point2::new(uv.x.clone(), uv.y.clone()).into()
            })
            .map(|point| {
                point
                    .try_coordinates()
                    .expect("represented surface fixture")
                    .clone()
            })
            .unwrap();
        assert!(
            hyperbrep::GeometricPoint3::from(actual)
                .coincides_with(&expected.into())
                .unwrap()
        );
    }
    assert!(
        Surface::plane(Point3::origin(), Vector3::x(), Vector3::y())
            .unwrap()
            .cylindrical_geometry()
            .is_none()
    );
}

/// The analytic angular coordinate identifies shifts by one full turn about zero.
fn assert_full_turn(domain: &SurfaceParameterDomain) {
    let SurfaceParameterDomain::Periodic { start, period } = domain else {
        panic!("expected periodic angular coordinate")
    };
    assert_eq!(start, &Real::zero());
    assert_eq!(period, &Real::tau());
}

/// A cone has one periodic longitude and a half-infinite slant chart.
/// A ring torus has two periodic angles. Check the borrowed definitions and
/// non-origin world images against a translated, cyclically permuted frame.
#[test]
fn cone_and_torus_views_preserve_their_distinct_domains() {
    let origin = Point3::new(2.into(), 3.into(), 5.into());
    let angle = (Real::from(3) / Real::from(4)).unwrap().atan().unwrap();
    let cone = Surface::cone(
        origin.clone(),
        Vector3::y(),
        Vector3::z(),
        Vector3::x(),
        angle.clone(),
    )
    .unwrap();
    let view = cone.conical_geometry().unwrap();
    assert_eq!(view.apex, &origin);
    assert_eq!(
        (view.x, view.y, view.axis),
        (&Vector3::y(), &Vector3::z(), &Vector3::x())
    );
    assert_eq!(view.semi_angle, &angle);
    assert_full_turn(cone.domain().u());
    assert!(
        matches!(cone.domain().v(), SurfaceParameterDomain::LowerBounded { start } if start == &Real::zero())
    );
    assert!(cone.toroidal_geometry().is_none());
    let quarter = (Real::pi() / Real::from(2)).unwrap();
    let point = cone
        .point_at(&hypercurve::Point2::new(quarter.clone(), Real::from(5)).into())
        .unwrap();
    assert!(
        point
            .coincides_with(&Point3::new(6.into(), 3.into(), 8.into()).into())
            .unwrap()
    );

    let torus = Surface::torus(
        origin.clone(),
        Vector3::y(),
        Vector3::z(),
        Vector3::x(),
        7.into(),
        2.into(),
    )
    .unwrap();
    let view = torus.toroidal_geometry().unwrap();
    assert_eq!(view.center, &origin);
    assert_eq!(
        (view.x, view.y, view.axis),
        (&Vector3::y(), &Vector3::z(), &Vector3::x())
    );
    assert_eq!(
        (view.major_radius, view.minor_radius),
        (&Real::from(7), &Real::from(2))
    );
    assert_full_turn(torus.domain().u());
    assert_full_turn(torus.domain().v());
    assert!(torus.conical_geometry().is_none());
    let point = torus
        .point_at(&hypercurve::Point2::new(Real::pi(), -quarter).into())
        .unwrap();
    assert!(
        point
            .coincides_with(&Point3::new(0.into(), (-4).into(), 5.into()).into())
            .unwrap()
    );
}

/// The horizontal quarter circle has squared radii 25 and 17. At each
/// intermediate radius it sweeps a quarter turn about z. Integrating
/// r dr over this angle gives 2π, independent of the starting longitude.
#[test]
fn horizontal_circular_revolution_measures_radial_change() {
    use hyperbrep::{ArchiveLimits, Matrix4, RawModel, builder};
    let quarter = (Real::pi() / Real::from(2)).unwrap();
    let profile = Curve3::circle_arc(
        Point3::new(4.into(), 0.into(), 3.into()),
        Vector3::x(),
        Vector3::y(),
        1.into(),
        Real::zero(),
        quarter.clone(),
    )
    .unwrap();
    for arc in [profile.clone(), profile.reversed().unwrap()] {
        let sheet = builder::revolution_patch(
            arc,
            Point3::origin(),
            Vector3::z(),
            Real::zero(),
            quarter.clone(),
        )
        .unwrap();
        let map = Matrix4::affine_nonuniform_scale([(-2).into(), 2.into(), 2.into()]);
        let moved = sheet.model().transformed(&map).unwrap();
        for (model, factor) in [(sheet.model(), 2), (&moved, 8)] {
            let json = model.to_json().unwrap();
            let replay = RawModel::from_json(&json, &ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            assert_eq!(replay.to_json().unwrap(), json);
            for revision in [model, &replay] {
                let area = revision.faces().next().unwrap().area().unwrap();
                assert_eq!(
                    hyperlimit::compare_reals(
                        &area,
                        &(Real::from(factor) * Real::pi()),
                        hyperbrep::STRICT_PREDICATES
                    )
                    .value(),
                    Some(std::cmp::Ordering::Equal)
                );
            }
        }
    }
}

/// An offset vertical profile lies outside the meridian plane. A horizontal
/// arc turning through its maximum radius has overlapping radial bands.
/// Neither admits a single meridian or monotone radial area formula.
#[test]
fn circular_revolution_refuses_skew_and_folded_area_formulas() {
    use hyperbrep::{GeometryError, QueryError, builder};
    let quarter = (Real::pi() / Real::from(2)).unwrap();
    for (center, y, start) in [
        (
            Point3::new(4.into(), 3.into(), 0.into()),
            Vector3::z(),
            Real::zero(),
        ),
        (
            Point3::new(4.into(), 0.into(), 0.into()),
            Vector3::y(),
            -quarter.clone(),
        ),
    ] {
        let profile =
            Curve3::circle_arc(center, Vector3::x(), y, 1.into(), start, quarter.clone()).unwrap();
        let sheet = builder::revolution_patch(
            profile,
            Point3::origin(),
            Vector3::z(),
            Real::zero(),
            quarter.clone(),
        )
        .unwrap();
        assert!(matches!(
            sheet.model().faces().next().unwrap().area(),
            Err(QueryError::Geometry(GeometryError::UnsupportedMeasurement))
        ));
    }
}

/// A bounding ball that meets the axis cannot prove either clearance
/// or contact. Check the retained arc, including a tangent point that
/// is strictly between two off-axis endpoints.
#[test]
fn circular_revolution_distinguishes_clear_trims_from_axis_contact() {
    use hyperbrep::{ConstructionError, builder};
    let quarter = (Real::pi() / Real::from(2)).unwrap();
    let eighth = (&quarter / Real::from(2)).unwrap();
    let patch = |x: i32, start: Real, end: Real| {
        let arc = Curve3::circle_arc(
            Point3::new(x.into(), 0.into(), 0.into()),
            Vector3::x(),
            Vector3::z(),
            1.into(),
            start,
            end,
        )
        .unwrap();
        builder::revolution_patch(
            arc,
            Point3::origin(),
            Vector3::z(),
            Real::zero(),
            quarter.clone(),
        )
    };
    for (x, start, end) in [
        (0, Real::zero(), Real::pi()),
        (1, quarter.clone(), Real::pi() + &quarter),
    ] {
        assert!(matches!(
            patch(x, start, end),
            Err(ConstructionError::ProfileCrossesRevolutionAxis)
        ));
    }
    for (x, start, end, integral) in [
        (0, -eighth.clone(), eighth, Real::from(2).sqrt().unwrap()),
        (
            4,
            Real::zero(),
            quarter.clone(),
            Real::from(4) * &quarter + Real::one(),
        ),
    ] {
        let sheet = patch(x, start, end).unwrap();
        let area = sheet.model().faces().next().unwrap().area().unwrap();
        assert_eq!(
            hyperlimit::compare_reals(&area, &(&quarter * integral), hyperbrep::STRICT_PREDICATES)
                .value(),
            Some(std::cmp::Ordering::Equal)
        );
    }
}

/// Pin the rational comparisons of a certified circular meridian area
/// query separately from construction and archive admission.
#[cfg(feature = "dispatch-trace")]
#[test]
fn circular_revolution_meridian_area_dispatch() {
    use hyperreal::dispatch_trace;
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        dispatch_trace::reset();
        let receipt = hypercurve::evaluate_under(policy, || {
            let quarter = (Real::pi() / Real::from(2)).unwrap();
            let arc = Curve3::circle_arc(
                Point3::new(4.into(), 0.into(), 0.into()),
                Vector3::x(),
                Vector3::z(),
                1.into(),
                0.into(),
                quarter.clone(),
            )
            .unwrap();
            let sheet = hyperbrep::builder::revolution_patch(
                arc,
                Point3::origin(),
                Vector3::z(),
                0.into(),
                quarter.clone(),
            )
            .unwrap();
            let face = sheet.model().faces().next().unwrap();
            let area = dispatch_trace::with_recording(|| face.area().unwrap());
            let trace = dispatch_trace::take_trace();
            let expected = &quarter * (Real::from(4) * &quarter + Real::one());
            assert_eq!(
                hyperlimit::compare_reals(&area, &expected, hyperbrep::STRICT_PREDICATES).value(),
                Some(std::cmp::Ordering::Equal)
            );
            trace.path_count("hyperlimit", "compare_reals", "exact-rational")
        });
        assert_eq!(receipt.certainty(), hypercurve::CurveCertainty::Certified);
        assert_eq!(receipt.into_unverified(), 20);
    }
}
