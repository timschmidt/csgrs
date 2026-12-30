//! Independent adversarial controls for the complete image dispatch.
use super::*;

/// Stage a full circle with the supplied radial frame and a horizontal angular
/// pcurve. Independently check the endpoint disagrees with the analytic surface.
fn circle_image(
    surface: Surface,
    center: Point3,
    height: Real,
    radial: Vector3,
) -> Result<(), BuildError> {
    let mut builder = ArenaModelBuilder::new();
    let point = center.clone() + radial.clone();
    let vertex = builder.vertex(point.clone().into()).unwrap();
    let curve = builder
        .curve(
            Curve3::circle_arc(
                center,
                radial,
                Vector3::y(),
                Real::one(),
                Real::zero(),
                Real::tau(),
            )
            .unwrap(),
        )
        .unwrap();
    let edge = builder
        .edge(
            vertex,
            vertex,
            curve,
            ParameterDomain::new(Real::zero(), Real::tau())
                .unwrap()
                .into(),
        )
        .unwrap();
    let pcurve = builder
        .pcurve(Pcurve::new(
            Curve2::try_from(
                LineSeg2::try_new(
                    CurvePoint2::new(Real::zero(), height.clone()),
                    CurvePoint2::new(Real::tau(), height.clone()),
                )
                .unwrap(),
            )
            .unwrap(),
        ))
        .unwrap();
    let edge_use = builder
        .edge_use(
            edge,
            Direction::Forward,
            pcurve,
            ParameterCorrespondence::affine(Real::tau(), Real::zero()).unwrap(),
        )
        .unwrap();
    // The exact points differ even though the centers and the two tangents
    // at parameter zero coincide. No numerical oracle or tolerance is needed.
    let expected = surface
        .evaluate_real(&Point2::new(Real::zero(), height))
        .unwrap();
    assert!(!points_equal(&point, &expected).unwrap());
    builder.validate_edge_use_image(
        builder.curve_ref(curve).unwrap(),
        builder.edge_ref(edge).unwrap(),
        builder.edge_use_ref(edge_use).unwrap(),
        builder.pcurve_ref(pcurve).unwrap(),
        &surface,
    )
}

/// Require the cylinder image proof to reject an opposite radial direction and a tilted circle.
#[test]
fn cylinder_image_rejects_wrong_radial_phase_and_tilted_plane() {
    let surface = Surface::cylinder(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        Vector3::z(),
        Real::one(),
    )
    .unwrap();
    let results = [-Vector3::x(), Vector3::z()]
        .map(|radial| circle_image(surface.clone(), Point3::origin(), Real::zero(), radial));
    assert_eq!(
        results,
        [
            Err(BuildError::EdgeUseSupportMismatch),
            Err(BuildError::EdgeUseSupportMismatch)
        ]
    );
}

/// Require the sphere image proof to reject an opposite radial direction and a tilted circle.
#[test]
fn sphere_image_rejects_wrong_radial_phase_and_tilted_plane() {
    let surface = Surface::sphere(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        Vector3::z(),
        Real::one(),
    )
    .unwrap();
    let results = [-Vector3::x(), Vector3::z()]
        .map(|radial| circle_image(surface.clone(), Point3::origin(), Real::zero(), radial));
    assert_eq!(
        results,
        [
            Err(BuildError::EdgeUseSupportMismatch),
            Err(BuildError::EdgeUseSupportMismatch)
        ]
    );
}

/// Require the cone image proof to reject an opposite radial direction and a tilted circle.
#[test]
fn cone_image_rejects_wrong_radial_phase_and_tilted_plane() {
    let surface = Surface::cone(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        Vector3::z(),
        (Real::pi() / Real::from(4)).unwrap(),
    )
    .unwrap();
    let results = [-Vector3::x(), Vector3::z()].map(|radial| {
        circle_image(
            surface.clone(),
            Point3::new(Real::zero(), Real::zero(), Real::one()),
            Real::from(2).sqrt().unwrap(),
            radial,
        )
    });
    assert_eq!(
        results,
        [
            Err(BuildError::EdgeUseSupportMismatch),
            Err(BuildError::EdgeUseSupportMismatch)
        ]
    );
}

/// On a line-profile extrusion the UV line (t,2t) traces a spatial
/// segment. A curved profile with the same endpoints bends that image.
#[test]
fn diagonal_line_on_an_affine_extrusion_preserves_endpoint_agreement() {
    let a = Point3::origin();
    let b = Point3::new(1.into(), 0.into(), 0.into());
    let end = Point3::new(1.into(), 0.into(), 2.into());
    let mut builder = crate::ModelBuilder::new();
    let curve = Curve3::line(a.clone(), end.clone()).unwrap();
    let domain = curve.domain().clone();
    let va = builder.vertex(a.clone().into()).unwrap();
    let vb = builder.vertex(end.into()).unwrap();
    let c = builder.curve(curve).unwrap();
    let edge = builder.edge(&va, &vb, &c, domain).unwrap();
    let line = LineSeg2::try_new(
        CurvePoint2::from_values(0, 0),
        CurvePoint2::from_values(1, 2),
    )
    .unwrap();
    let uv = builder
        .pcurve(Pcurve::new(line.try_into().unwrap()))
        .unwrap();
    let straight = Curve3::line(a.clone(), b.clone()).unwrap();
    let bent = Curve3::rational_bezier(
        vec![a, Point3::new(0.into(), 1.into(), 0.into()), b],
        vec![Real::one(); 3],
    )
    .unwrap();
    for (profile, expected) in [
        (bent, Err(BuildError::EdgeUseSupportMismatch)),
        (straight, Ok(())),
    ] {
        let surface = builder
            .surface(Surface::extrusion(profile, Vector3::z()).unwrap())
            .unwrap();
        assert_eq!(
            builder.validate_edge_image(
                &edge,
                Direction::Forward,
                &uv,
                ParameterCorrespondence::identity(),
                &surface
            ),
            expected
        );
    }
}
