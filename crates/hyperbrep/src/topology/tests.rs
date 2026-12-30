//! Topology construction and certificate regressions.

use super::*;
use hypercurve::{CircularArc2, Curve2, LineSeg2, Point2 as CurvePoint2};
use hyperlattice::Vector3;

/// A local comparison helper must honor the requested scalar and
/// point policies, including strict rechecks after finite refinement.
#[test]
fn predicate_policy_is_explicit() {
    crate::check_test_predicate_policies(compare_reals, point3_equal);
}

/// Lift a signed fixture integer exactly into scalar arithmetic.
fn r(value: i32) -> Real {
    Real::from(value)
}

/// Place a fixture vertex or control point at integer model coordinates.
fn p(x: i32, y: i32, z: i32) -> Point3 {
    Point3::new(r(x), r(y), r(z))
}

/// Build exact planar chart coordinates for a boundary endpoint or center.
fn uv(x: i32, y: i32) -> CurvePoint2 {
    CurvePoint2::new(r(x), r(y))
}

/// Trace a zero divisor through construction and Boolean errors to the original typed
/// arithmetic cause.
#[test]
fn construction_error_chain_retains_numeric_failure() {
    use hyperreal::Problem;
    use std::error::Error;

    let build = divide_vector_by_real(Vector3::x(), &Real::zero()).unwrap_err();
    assert_eq!(
        build,
        BuildError::Geometry(GeometryError::Numeric(Problem::DivideByZero))
    );
    let construction = crate::construction::ConstructionError::from(build);
    let boolean = crate::boolean_kernel::BooleanError::from(construction);
    let mut cause: &(dyn Error + 'static) = &boolean;
    while let Some(source) = cause.source() {
        cause = source;
    }
    assert_eq!(
        cause.downcast_ref::<Problem>(),
        Some(&Problem::DivideByZero)
    );
}

/// Stage a forward right triangle in the xy plane with legs 2 and 3. Return the face
/// and its three directed edges for adjacency checks.
fn add_planar_triangle(builder: &mut ArenaModelBuilder) -> (FaceId, [EdgeId; 3]) {
    let vertices = [
        builder.vertex((p(0, 0, 0)).into()).unwrap(),
        builder.vertex((p(2, 0, 0)).into()).unwrap(),
        builder.vertex((p(0, 3, 0)).into()).unwrap(),
    ];
    let model_points = [p(0, 0, 0), p(2, 0, 0), p(0, 3, 0)];
    let parameter_points = [uv(0, 0), uv(2, 0), uv(0, 3)];
    let mut edges = Vec::new();
    let mut edge_uses = Vec::new();
    for index in 0..3 {
        let next = (index + 1) % 3;
        let curve = builder
            .curve(Curve3::line(model_points[index].clone(), model_points[next].clone()).unwrap())
            .unwrap();
        let edge = builder
            .edge(
                vertices[index],
                vertices[next],
                curve,
                (ParameterDomain::unit()).into(),
            )
            .unwrap();
        let pcurve = builder
            .pcurve(Pcurve::new(
                Curve2::try_from(
                    LineSeg2::try_new(
                        parameter_points[index].clone(),
                        parameter_points[next].clone(),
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
                ParameterCorrespondence::identity(),
            )
            .unwrap();
        edges.push(edge);
        edge_uses.push(edge_use);
    }
    let wire = builder.wire(edge_uses).unwrap();
    let surface = builder
        .surface(Surface::plane(p(0, 0, 0), Vector3::x(), Vector3::y()).unwrap())
        .unwrap();
    let face = builder
        .face(surface, Orientation::Forward, wire, Vec::new())
        .unwrap();
    (face, edges.try_into().unwrap())
}

/// Validate a radius-two planar disk as an open shell. Retain four quarter-circle
/// uses in angular order so the test can replay their sweep correspondences.
fn planar_circle_model() -> (ArenaModel, [EdgeUseId; 4]) {
    let mut builder = ArenaModelBuilder::new();
    let points = [p(2, 0, 0), p(0, 2, 0), p(-2, 0, 0), p(0, -2, 0)];
    let parameters = [uv(2, 0), uv(0, 2), uv(-2, 0), uv(0, -2)];
    let vertices = points
        .iter()
        .cloned()
        .map(|point| builder.vertex((point).into()).unwrap())
        .collect::<Vec<_>>();
    let half_pi = (Real::pi() / r(2)).unwrap();
    let mut uses = Vec::new();
    for index in 0..4 {
        let next = (index + 1) % 4;
        let start_angle = &half_pi * r(index as i32);
        let end_angle = &half_pi * r(index as i32 + 1);
        let curve = builder
            .curve(
                Curve3::circle_arc(
                    p(0, 0, 0),
                    Vector3::x(),
                    Vector3::y(),
                    r(2),
                    start_angle.clone(),
                    end_angle.clone(),
                )
                .unwrap(),
            )
            .unwrap();
        let edge = builder
            .edge(
                vertices[index],
                vertices[next],
                curve,
                (ParameterDomain::new(start_angle, end_angle).unwrap()).into(),
            )
            .unwrap();
        let pcurve = builder
            .pcurve(Pcurve::new(
                Curve2::try_from(
                    CircularArc2::try_from_center(
                        parameters[index].clone(),
                        parameters[next].clone(),
                        uv(0, 0),
                        false,
                    )
                    .unwrap(),
                )
                .unwrap(),
            ))
            .unwrap();
        uses.push(
            builder
                .edge_use(
                    edge,
                    Direction::Forward,
                    pcurve,
                    ParameterCorrespondence::angular_sweep(),
                )
                .unwrap(),
        );
    }
    let use_ids: [EdgeUseId; 4] = uses.clone().try_into().unwrap();
    let wire = builder.wire(uses).unwrap();
    let surface = builder
        .surface(Surface::plane(p(0, 0, 0), Vector3::x(), Vector3::y()).unwrap())
        .unwrap();
    let face = builder
        .face(surface, Orientation::Forward, wire, Vec::new())
        .unwrap();
    builder.shell(vec![face]).unwrap();
    (builder.finish().unwrap(), use_ids)
}

/// Check the first quarter arc at pcurve parameter 1/2 through both images and
/// recover the same edge parameter after native validation.
#[test]
fn angular_sweep_correspondence_certifies_a_complete_planar_circle() {
    let (model, uses) = planar_circle_model();
    let half = (Real::one() / r(2)).unwrap();
    let first_parameter = model
        .edge_parameter_at(uses[0], &crate::Parameter::from(half.clone()))
        .unwrap();
    let first_use = model.edge_use(uses[0]).unwrap();
    let edge = model.edge(first_use.edge()).unwrap();
    let spatial = model
        .curve(edge.curve())
        .unwrap()
        .evaluate_real(first_parameter.try_real().unwrap())
        .unwrap();
    let face = model.faces().next().unwrap().1;
    let surface_parameter = model
        .pcurve(first_use.pcurve())
        .unwrap()
        .point_at(&crate::Parameter::from(half.clone()))
        .unwrap();
    let from_face = model
        .surface(face.surface())
        .unwrap()
        .evaluate_real(&Point2::new(
            surface_parameter.coordinates().unwrap().x().clone(),
            surface_parameter.coordinates().unwrap().y().clone(),
        ))
        .unwrap();
    assert_eq!(
        point3_equal(&spatial, &from_face, crate::STRICT_PREDICATES).value(),
        Some(true)
    );
    assert!(matches!(
        model.edge_use(uses[0]).unwrap().parameter_correspondence(),
        ParameterCorrespondence::AngularSweep
    ));

    let json = model.to_json().unwrap();
    assert!(json.contains("\"AngularSweep\""));
    let decoded = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(
        decoded
            .edge_parameter_at(uses[0], &crate::Parameter::from(half))
            .unwrap()
            .compare(&first_parameter)
            .unwrap(),
        std::cmp::Ordering::Equal
    );
}

/// Validate a quarter-turn frustum patch with two meridians and two latitude arcs,
/// including reversed uses with negative affine scales.
#[test]
fn revolution_patch_certifies_complete_meridian_and_latitude_images() {
    let profile = Curve3::line(p(2, 0, 0), p(3, 0, 1)).unwrap();
    let surface = Surface::revolution(profile, Point3::origin(), Vector3::z()).unwrap();
    let quarter = (Real::pi() / Real::from(2)).unwrap();
    let parameters = [
        Point2::new(Real::zero(), Real::zero()),
        Point2::new(quarter.clone(), Real::zero()),
        Point2::new(quarter.clone(), Real::one()),
        Point2::new(Real::zero(), Real::one()),
    ];
    let points = parameters
        .iter()
        .map(|parameter| surface.evaluate_real(parameter).unwrap())
        .collect::<Vec<_>>();
    let mut builder = ArenaModelBuilder::new();
    let vertices = points
        .iter()
        .cloned()
        .map(|point| builder.vertex((point).into()).unwrap())
        .collect::<Vec<_>>();
    let curves = [
        Curve3::circle_arc(
            p(0, 0, 0),
            Vector3::x(),
            Vector3::y(),
            r(2),
            Real::zero(),
            quarter.clone(),
        )
        .unwrap(),
        Curve3::line(points[1].clone(), points[2].clone()).unwrap(),
        Curve3::circle_arc(
            p(0, 0, 1),
            Vector3::x(),
            Vector3::y(),
            r(3),
            Real::zero(),
            quarter.clone(),
        )
        .unwrap(),
        Curve3::line(points[0].clone(), points[3].clone()).unwrap(),
    ];
    let domains = [
        ParameterDomain::new(Real::zero(), quarter.clone()).unwrap(),
        ParameterDomain::unit(),
        ParameterDomain::new(Real::zero(), quarter.clone()).unwrap(),
        ParameterDomain::unit(),
    ];
    let endpoints = [(0, 1), (1, 2), (3, 2), (0, 3)];
    let edges = curves
        .into_iter()
        .zip(domains)
        .zip(endpoints)
        .map(|((curve, domain), (start, end))| {
            let curve = builder.curve(curve).unwrap();
            builder
                .edge(vertices[start], vertices[end], curve, (domain).into())
                .unwrap()
        })
        .collect::<Vec<_>>();
    let pcurve_points = [
        (
            CurvePoint2::new(Real::zero(), Real::zero()),
            CurvePoint2::new(quarter.clone(), Real::zero()),
        ),
        (
            CurvePoint2::new(quarter.clone(), Real::zero()),
            CurvePoint2::new(quarter.clone(), Real::one()),
        ),
        (
            CurvePoint2::new(quarter.clone(), Real::one()),
            CurvePoint2::new(Real::zero(), Real::one()),
        ),
        (
            CurvePoint2::new(Real::zero(), Real::one()),
            CurvePoint2::new(Real::zero(), Real::zero()),
        ),
    ];
    let directions = [
        Direction::Forward,
        Direction::Forward,
        Direction::Reversed,
        Direction::Reversed,
    ];
    let correspondences = [
        ParameterCorrespondence::affine(quarter.clone(), Real::zero()).unwrap(),
        ParameterCorrespondence::identity(),
        ParameterCorrespondence::affine(-quarter.clone(), quarter).unwrap(),
        ParameterCorrespondence::affine(-Real::one(), Real::one()).unwrap(),
    ];
    let uses = edges
        .into_iter()
        .zip(pcurve_points)
        .zip(directions)
        .zip(correspondences)
        .map(|(((edge, (start, end)), direction), correspondence)| {
            let pcurve = builder
                .pcurve(Pcurve::new(
                    Curve2::try_from(LineSeg2::try_new(start, end).unwrap()).unwrap(),
                ))
                .unwrap();
            builder
                .edge_use(edge, direction, pcurve, correspondence)
                .unwrap()
        })
        .collect();
    let wire = builder.wire(uses).unwrap();
    let surface = builder.surface(surface).unwrap();
    let face = builder
        .face(surface, Orientation::Forward, wire, Vec::new())
        .unwrap();
    builder.shell(vec![face]).unwrap();
    builder.finish().unwrap();
}

/// Shear the chart while preserving both diameter endpoints. Require rejection
/// because the semicircle interiors leave the spatial circle.
#[test]
fn analytic_image_certificate_rejects_a_sheared_arc_between_matching_endpoints() {
    let mut builder = ArenaModelBuilder::new();
    let vertices = [
        builder.vertex((p(1, 0, 0)).into()).unwrap(),
        builder.vertex((p(-1, 0, 0)).into()).unwrap(),
    ];
    let angle_domains = [(Real::zero(), Real::pi()), (Real::pi(), Real::tau())];
    let parameter_points = [(uv(1, 0), uv(-1, 0)), (uv(-1, 0), uv(1, 0))];
    let mut uses = Vec::new();
    for index in 0..2 {
        let (start_angle, end_angle) = &angle_domains[index];
        let curve = builder
            .curve(
                Curve3::circle_arc(
                    p(0, 0, 0),
                    Vector3::x(),
                    Vector3::y(),
                    Real::one(),
                    start_angle.clone(),
                    end_angle.clone(),
                )
                .unwrap(),
            )
            .unwrap();
        let edge = builder
            .edge(
                vertices[index],
                vertices[(index + 1) % 2],
                curve,
                (ParameterDomain::new(start_angle.clone(), end_angle.clone()).unwrap()).into(),
            )
            .unwrap();
        let pcurve = builder
            .pcurve(Pcurve::new(
                Curve2::try_from(
                    CircularArc2::try_from_center(
                        parameter_points[index].0.clone(),
                        parameter_points[index].1.clone(),
                        uv(0, 0),
                        false,
                    )
                    .unwrap(),
                )
                .unwrap(),
            ))
            .unwrap();
        uses.push(
            builder
                .edge_use(
                    edge,
                    Direction::Forward,
                    pcurve,
                    ParameterCorrespondence::angular_sweep(),
                )
                .unwrap(),
        );
    }
    let wire = builder.wire(uses).unwrap();
    let sheared_plane = builder
        .surface(
            Surface::plane(
                p(0, 0, 0),
                Vector3::x(),
                Vector3::from_xyz(Real::one(), Real::one(), Real::zero()),
            )
            .unwrap(),
        )
        .unwrap();
    assert_eq!(
        builder.face(sheared_plane, Orientation::Forward, wire, Vec::new()),
        Err(BuildError::EdgeUseSupportMismatch)
    );
}

/// Close the supplied integer polygon in the xy plane, linking the last vertex back
/// to the first. Pair each straight edge with a forward identity pcurve. The fixture
/// supplies valid geometry and controls winding.
fn add_planar_wire(builder: &mut ArenaModelBuilder, coordinates: &[(i32, i32)]) -> WireId {
    let vertices = coordinates
        .iter()
        .map(|(x, y)| builder.vertex((p(*x, *y, 0)).into()).unwrap())
        .collect::<Vec<_>>();
    let mut uses = Vec::with_capacity(coordinates.len());
    for index in 0..coordinates.len() {
        let next = (index + 1) % coordinates.len();
        let (x0, y0) = coordinates[index];
        let (x1, y1) = coordinates[next];
        let curve = builder
            .curve(Curve3::line(p(x0, y0, 0), p(x1, y1, 0)).unwrap())
            .unwrap();
        let edge = builder
            .edge(
                vertices[index],
                vertices[next],
                curve,
                (ParameterDomain::unit()).into(),
            )
            .unwrap();
        let pcurve = builder
            .pcurve(Pcurve::new(
                Curve2::try_from(LineSeg2::try_new(uv(x0, y0), uv(x1, y1)).unwrap()).unwrap(),
            ))
            .unwrap();
        uses.push(
            builder
                .edge_use(
                    edge,
                    Direction::Forward,
                    pcurve,
                    ParameterCorrespondence::identity(),
                )
                .unwrap(),
        );
    }
    builder.wire(uses).unwrap()
}

/// Check all entity counts and both edge and vertex adjacency for an open triangular
/// shell.
#[test]
fn builder_commits_private_typed_arenas_with_retained_adjacency() {
    let mut builder = ArenaModelBuilder::new();
    let (face, edges) = add_planar_triangle(&mut builder);
    let shell = builder.shell(vec![face]).unwrap();
    let model = builder.finish().unwrap();

    assert_eq!(
        model.counts(),
        ModelCounts {
            vertices: 3,
            curves: 3,
            pcurves: 3,
            surfaces: 1,
            edges: 3,
            edge_uses: 3,
            wires: 1,
            faces: 1,
            shells: 1,
            solids: 0,
        }
    );
    assert_eq!(model.shell(shell).unwrap().faces(), &[face]);
    assert_eq!(model.uses_of_edge(edges[0]).unwrap().len(), 1);
    assert_eq!(
        model
            .edges_at_vertex(model.edge(edges[0]).unwrap().start())
            .unwrap()
            .len(),
        2
    );
}

/// Require the first broken junction to be identified when two forward edges end at
/// the same vertex.
#[test]
fn builder_rejects_topologically_disconnected_wires() {
    let mut builder = ArenaModelBuilder::new();
    let vertices = [
        builder.vertex((p(0, 0, 0)).into()).unwrap(),
        builder.vertex((p(1, 0, 0)).into()).unwrap(),
        builder.vertex((p(2, 0, 0)).into()).unwrap(),
    ];
    let mut uses = Vec::new();
    for (start, end) in [(0, 1), (2, 1)] {
        let curve = builder
            .curve(Curve3::line(p(start, 0, 0), p(end, 0, 0)).unwrap())
            .unwrap();
        let edge = builder
            .edge(
                vertices[start as usize],
                vertices[end as usize],
                curve,
                (ParameterDomain::unit()).into(),
            )
            .unwrap();
        let pcurve = builder
            .pcurve(Pcurve::new(
                Curve2::try_from(LineSeg2::try_new(uv(start, 0), uv(end, 0)).unwrap()).unwrap(),
            ))
            .unwrap();
        uses.push(
            builder
                .edge_use(
                    edge,
                    Direction::Forward,
                    pcurve,
                    ParameterCorrespondence::identity(),
                )
                .unwrap(),
        );
    }
    assert_eq!(
        builder.wire(uses),
        Err(BuildError::DisconnectedWire { at: 0 })
    );
}

/// Require the unused edge use to appear by identity in the validation report when no
/// wire claims it.
#[test]
fn finish_reports_orphan_topology_instead_of_publishing_invalid_model() {
    let mut builder = ArenaModelBuilder::new();
    let start = builder.vertex((p(0, 0, 0)).into()).unwrap();
    let end = builder.vertex((p(1, 0, 0)).into()).unwrap();
    let curve = builder
        .curve(Curve3::line(p(0, 0, 0), p(1, 0, 0)).unwrap())
        .unwrap();
    let edge = builder
        .edge(start, end, curve, (ParameterDomain::unit()).into())
        .unwrap();
    let pcurve = builder
        .pcurve(Pcurve::new(
            Curve2::try_from(LineSeg2::try_new(uv(0, 0), uv(1, 0)).unwrap()).unwrap(),
        ))
        .unwrap();
    let edge_use = builder
        .edge_use(
            edge,
            Direction::Forward,
            pcurve,
            ParameterCorrespondence::identity(),
        )
        .unwrap();

    let report = builder.finish().unwrap_err();
    assert_eq!(report.errors(), &[BuildError::OrphanEdgeUse(edge_use)]);
}

/// Distinguish a monotone weighted quadratic from one whose collinear image doubles
/// back.
#[test]
fn rational_line_image_certificate_rejects_collinear_backtracking() {
    let monotone = Curve3::rational_bezier(
        vec![p(0, 0, 0), p(1, 0, 0), p(3, 0, 0)],
        vec![Real::one(), r(2), r(5)],
    )
    .unwrap();
    assert!(certified_monotone_line_curve_image(&monotone).unwrap());

    let backtracking = Curve3::rational_bezier(
        vec![p(0, 0, 0), p(3, 0, 0), p(2, 0, 0)],
        vec![Real::one(), r(2), r(5)],
    )
    .unwrap();
    assert!(!certified_monotone_line_curve_image(&backtracking).unwrap());
}

/// Check exact areas and reloads for straight and monotone planar extrusions and the
/// analytic area of a normal quarter-cylinder. Preserve unsupported measurement for
/// the curved, backtracking, oblique and elliptical counterexamples.
#[test]
fn extrusion_area_certifies_constant_and_line_image_laws_and_rejects_variable_speed_profiles() {
    let profiles = [
        Curve3::rational_bezier(
            vec![p(0, 0, 0), p(1, 0, 0), p(2, 0, 0)],
            vec![Real::one(), r(2), r(3)],
        )
        .unwrap(),
        Curve3::nurbs(
            2,
            vec![p(0, 0, 0), p(1, 0, 0), p(2, 0, 0)],
            vec![Real::one(), r(2), r(3)],
            vec![r(2), r(2), r(2), r(5), r(5), r(5)],
        )
        .unwrap(),
    ];
    for profile in profiles {
        let (model, face) =
            crate::construction::extrusion_patch(profile, Vector3::z(), Real::zero(), r(3))
                .unwrap();
        let area = model.face_area(face).unwrap();
        assert_eq!(
            compare_reals(&area, &r(6), crate::STRICT_PREDICATES).value(),
            Some(std::cmp::Ordering::Equal)
        );
        let replayed = crate::ImportedModel::from_json(
            &model.to_json().unwrap(),
            &crate::ArchiveLimits::default(),
        )
        .unwrap()
        .validate()
        .unwrap();
        assert_eq!(
            compare_reals(
                &replayed.face_area(face).unwrap(),
                &r(6),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(std::cmp::Ordering::Equal)
        );
    }

    let planar_profiles = [
        Curve3::rational_bezier(
            vec![p(0, 0, 0), p(2, 1, 0), p(0, 2, 0)],
            vec![Real::one(), r(2), r(3)],
        )
        .unwrap(),
        Curve3::nurbs(
            2,
            vec![p(0, 0, 0), p(2, 1, 0), p(0, 2, 0)],
            vec![Real::one(), r(2), r(3)],
            vec![r(2), r(2), r(2), r(5), r(5), r(5)],
        )
        .unwrap(),
    ];
    for profile in planar_profiles {
        assert!(certified_monotone_planar_extrusion_image(&profile, &Vector3::x()).unwrap());
        let (model, face) =
            crate::construction::extrusion_patch(profile, Vector3::x(), Real::zero(), r(3))
                .unwrap();
        assert_eq!(
            compare_reals(
                &model.face_area(face).unwrap(),
                &r(6),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(std::cmp::Ordering::Equal)
        );
        let replayed = crate::ImportedModel::from_json(
            &model.to_json().unwrap(),
            &crate::ArchiveLimits::default(),
        )
        .unwrap()
        .validate()
        .unwrap();
        assert_eq!(
            compare_reals(
                &replayed.face_area(face).unwrap(),
                &r(6),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(std::cmp::Ordering::Equal)
        );
    }

    let curved = Curve3::rational_bezier(
        vec![p(0, 0, 0), p(1, 1, 0), p(2, 0, 0)],
        vec![Real::one(), r(2), r(3)],
    )
    .unwrap();
    let (model, face) =
        crate::construction::extrusion_patch(curved, Vector3::z(), Real::zero(), r(3)).unwrap();
    assert_eq!(
        model.face_area(face),
        Err(QueryError::Geometry(GeometryError::UnsupportedMeasurement))
    );

    let backtracking = Curve3::rational_bezier(
        vec![p(0, 0, 0), p(2, 3, 0), p(0, 2, 0)],
        vec![Real::one(), r(2), r(3)],
    )
    .unwrap();
    assert!(!certified_monotone_planar_extrusion_image(&backtracking, &Vector3::x()).unwrap());
    let (backtracking_model, backtracking_face) =
        crate::construction::extrusion_patch(backtracking, Vector3::x(), Real::zero(), r(3))
            .unwrap();
    assert_eq!(
        backtracking_model.face_area(backtracking_face),
        Err(QueryError::Geometry(GeometryError::UnsupportedMeasurement))
    );

    let circle = Curve3::circle_arc(
        p(0, 0, 0),
        Vector3::x(),
        Vector3::y(),
        r(2),
        Real::zero(),
        (Real::pi() / r(2)).unwrap(),
    )
    .unwrap();
    let (normal_model, normal_face) =
        crate::construction::extrusion_patch(circle.clone(), Vector3::z(), Real::zero(), r(3))
            .unwrap();
    assert_eq!(
        compare_reals(
            &normal_model.face_area(normal_face).unwrap(),
            &(r(3) * Real::pi()),
            crate::STRICT_PREDICATES
        )
        .value(),
        Some(std::cmp::Ordering::Equal)
    );
    let (oblique_model, oblique_face) = crate::construction::extrusion_patch(
        circle,
        Vector3::from_xyz(Real::one(), Real::zero(), Real::one()),
        Real::zero(),
        r(3),
    )
    .unwrap();
    assert_eq!(
        oblique_model.face_area(oblique_face),
        Err(QueryError::Geometry(GeometryError::UnsupportedMeasurement))
    );

    let ellipse = Curve3::ellipse_arc(
        p(0, 0, 0),
        Vector3::x(),
        Vector3::y(),
        r(2),
        Real::one(),
        Real::zero(),
        (Real::pi() / r(2)).unwrap(),
    )
    .unwrap();
    let (ellipse_model, ellipse_face) =
        crate::construction::extrusion_patch(ellipse, Vector3::z(), Real::zero(), r(3)).unwrap();
    assert_eq!(
        ellipse_model.face_area(ellipse_face),
        Err(QueryError::Geometry(GeometryError::UnsupportedMeasurement))
    );
}

/// Require the canonical curve, pcurve, surface and model handles to support thread
/// transfer and shared access.
#[test]
fn canonical_model_and_geometry_are_send_and_sync() {
    /// Impose both thread-safety bounds at compile time without constructing a value.
    fn assert_send_sync<T: Send + Sync>() {}

    assert_send_sync::<Curve3>();
    assert_send_sync::<Pcurve>();
    assert_send_sync::<Surface>();
    assert_send_sync::<ArenaModel>();
}

/// Stage a 10 by 10 square in the xy plane with a centered 4 by 4 hole.
fn square_with_hole() -> (ArenaModelBuilder, FaceId) {
    let mut builder = ArenaModelBuilder::new();
    let outer = add_planar_wire(&mut builder, &[(0, 0), (10, 0), (10, 10), (0, 10)]);
    let inner = add_planar_wire(&mut builder, &[(3, 3), (3, 7), (7, 7), (7, 3)]);
    let surface = builder
        .surface(Surface::plane(p(0, 0, 0), Vector3::x(), Vector3::y()).unwrap())
        .unwrap();
    let face = builder
        .face(surface, Orientation::Forward, outer, vec![inner])
        .unwrap();
    (builder, face)
}

/// Subtract a 4-by-4 hole from a 10-by-10 face. Reject same-winding and exterior hole
/// loops with distinct diagnostics.
#[test]
fn planar_face_certifies_inner_wire_orientation_nesting_and_area() {
    let (mut builder, face) = square_with_hole();
    builder.shell(vec![face]).unwrap();
    let model = builder.finish().unwrap();
    assert_eq!(
        compare_reals(
            &model.face_area(face).unwrap(),
            &Real::from(84),
            crate::STRICT_PREDICATES
        )
        .value(),
        Some(std::cmp::Ordering::Equal)
    );

    let mut wrong_orientation = ArenaModelBuilder::new();
    let outer = add_planar_wire(
        &mut wrong_orientation,
        &[(0, 0), (10, 0), (10, 10), (0, 10)],
    );
    let inner = add_planar_wire(&mut wrong_orientation, &[(3, 3), (7, 3), (7, 7), (3, 7)]);
    let surface = wrong_orientation
        .surface(Surface::plane(p(0, 0, 0), Vector3::x(), Vector3::y()).unwrap())
        .unwrap();
    assert_eq!(
        wrong_orientation.face(surface, Orientation::Forward, outer, vec![inner]),
        Err(BuildError::InconsistentWireOrientation(inner))
    );

    let mut outside = ArenaModelBuilder::new();
    let outer = add_planar_wire(&mut outside, &[(0, 0), (10, 0), (10, 10), (0, 10)]);
    let inner = add_planar_wire(&mut outside, &[(12, 2), (12, 4), (14, 4), (14, 2)]);
    let surface = outside
        .surface(Surface::plane(p(0, 0, 0), Vector3::x(), Vector3::y()).unwrap())
        .unwrap();
    assert_eq!(
        outside.face(surface, Orientation::Forward, outer, vec![inner]),
        Err(BuildError::InnerWireOutside(inner))
    );
}

/// Admit common factors ±π despite leading zero weights. Reject a completely zero
/// control sequence on either side.
#[cfg(test)]
#[test]
fn homogeneous_pcurve_validation_requires_a_nonzero_projective_scale() {
    use hypercurve::HomogeneousControl2;
    let expected = [
        HomogeneousControl2::new(Real::one(), Real::zero(), Real::one()),
        HomogeneousControl2::new(Real::zero(), Real::one(), Real::zero()),
        HomogeneousControl2::new(-Real::one(), Real::zero(), Real::one()),
    ];
    for prefix in [
        Vec::new(),
        vec![HomogeneousControl2::new(
            Real::zero(),
            Real::zero(),
            Real::zero(),
        )],
        vec![HomogeneousControl2::new(
            Real::one(),
            Real::one(),
            Real::zero(),
        )],
    ] {
        let expected: Vec<_> = prefix.into_iter().chain(expected.iter().cloned()).collect();
        for scale in [Real::pi(), -Real::pi()] {
            let scaled: Vec<_> = expected
                .iter()
                .map(|control| {
                    HomogeneousControl2::new(
                        control.x() * &scale,
                        control.y() * &scale,
                        control.weight() * &scale,
                    )
                })
                .collect();
            validate_homogeneous_pcurve_controls(&scaled, &expected).unwrap();
        }
        let zero = vec![
            HomogeneousControl2::new(Real::zero(), Real::zero(), Real::zero());
            expected.len()
        ];
        assert!(validate_homogeneous_pcurve_controls(&zero, &expected).is_err());
        assert!(validate_homogeneous_pcurve_controls(&expected, &zero).is_err());
    }
}

mod planar;

/// A collapsed span at radius two meets the segment at one point.
/// Its free source parameter is a component, not an isolated visit.
/// Exercise the boundary predicate directly, before shell admission.
#[test]
fn revolution_boundary_point_image_contact() {
    let path =
        |curve| CertifiedRevolutionBoundary::Curved(CurvePath2::try_new(vec![curve]).unwrap());
    let constant = path(
        QuadraticBezier2::new(uv(2, 1), uv(2, 1), uv(2, 1))
            .try_into()
            .unwrap(),
    );
    let line = |height| {
        path(
            LineSeg2::try_new(uv(1, height), uv(3, height))
                .unwrap()
                .try_into()
                .unwrap(),
        )
    };
    let hit = line(1);
    let miss = line(2);
    for (a, b) in [(&hit, &constant), (&constant, &hit)] {
        let report = a
            .as_curve_path()
            .unwrap()
            .intersect_path(&b.as_curve_path().unwrap())
            .unwrap();
        assert!(
            report.is_complete() && report.contacts().is_empty() && report.overlaps().is_empty()
        );
        assert_eq!(report.parameter_components().len(), 1);
        assert_eq!(a.intersects(b), Ok(true));
    }
    assert_eq!(constant.intersects(&miss), Ok(false));
    assert_eq!(miss.intersects(&constant), Ok(false));
}

/// Deny each axis of a nonsquare lattice independently. Chart recovery,
/// cap recognition and area must report exhaustion, then recover on the
/// same data, including the shifted native domain of a clamped spline.
#[test]
fn tensor_lattice_storage_retry() {
    use crate::construction::{nurbs_patch, rational_bezier_patch};
    use crate::reservation::with_refused_layout;

    let controls = vec![
        vec![p(0, 0, 0), p(2, 0, 0), p(4, 0, 0)],
        vec![p(0, 6, 0), p(2, 6, 0), p(4, 6, 0)],
    ];
    let weights = vec![vec![r(1); 3]; 2];
    let bezier = rational_bezier_patch(controls.clone(), weights.clone()).unwrap();
    let spline = nurbs_patch(
        2,
        1,
        controls,
        weights,
        [2, 2, 2, 5, 5, 5].map(r).to_vec(),
        [-1, -1, 1, 1].map(r).to_vec(),
    )
    .unwrap();
    for ((model, face), start, end) in [(bezier, (0, 0), (1, 1)), (spline, (2, -1), (5, 1))] {
        let surface = model.surface(model.face(face).unwrap().surface()).unwrap();
        let mut builder = ArenaModelBuilder::new();
        let id = builder.surface(surface.clone()).unwrap();
        for count in [3, 2] {
            let exhausted = GeometryError::Numeric(hyperreal::Problem::Exhausted);
            assert_eq!(
                with_refused_layout::<Real, _>(Some(count), 0, || surface.affine_parameter_plane())
                    .unwrap_err(),
                exhausted
            );
            assert_eq!(
                with_refused_layout::<Real, _>(Some(count), 0, || builder
                    .canonical_prism_plane(id))
                .unwrap_err(),
                BuildError::Geometry(exhausted.clone())
            );
            assert_eq!(
                with_refused_layout::<Real, _>(Some(count), 0, || model.face_area(face))
                    .unwrap_err(),
                QueryError::Geometry(exhausted)
            );
        }
        #[cfg(feature = "dispatch-trace")]
        {
            use hypercurve::PredicatePolicy;
            use hyperreal::dispatch_trace;
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                hypercurve::evaluate_under(policy, || {
                    let bezier = surface.kind() == SurfaceKind::RationalBezier;
                    let check = |comparisons, zeros, run: &dyn Fn()| {
                        run();
                        dispatch_trace::reset();
                        dispatch_trace::with_recording(run);
                        let trace = dispatch_trace::take_trace();
                        assert_eq!(
                            trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                            comparisons
                        );
                        assert_eq!(trace.path_count("real", "constructor", "zero"), zeros);
                    };
                    check(25, 51, &|| {
                        assert!(surface.affine_parameter_plane().unwrap().is_some())
                    });
                    check(38, if bezier { 78 } else { 83 }, &|| {
                        assert!(builder.canonical_prism_plane(id).unwrap().is_some())
                    });
                    check(28, if bezier { 43 } else { 47 }, &|| {
                        model.face_area(face).unwrap();
                    });
                })
                .certified()
                .unwrap();
            }
        }
        let plane = surface.affine_parameter_plane().unwrap().unwrap();
        for ((u, v), expected) in [(start, p(0, 0, 0)), (end, p(4, 6, 0))] {
            let point = plane.evaluate_real(&Point2::new(r(u), r(v))).unwrap();
            assert!(points_equal(&point, &expected).unwrap());
        }
        assert!(builder.canonical_prism_plane(id).unwrap().is_some());
        assert!(real_values_equal(&model.face_area(face).unwrap(), &r(24)).unwrap());
    }
}

/// Half of a projective chart need not cover half of its parallelogram.
/// Only the constant-weight case can scale this trim by the full area.
#[test]
fn tensor_lattice_area_requires_chart_or_complete_coverage() {
    let controls = vec![vec![p(0, 0, 0), p(4, 0, 0)], vec![p(0, 6, 0), p(4, 6, 0)]];
    let frame_u = p(4, 0, 0) - p(0, 0, 0);
    let frame_v = p(0, 6, 0) - p(0, 0, 0);
    for (weights, affine, complete) in [
        ([[1, 1], [1, 1]], true, true),
        ([[1, 2], [3, 6]], false, true),
        ([[1, 2], [3, 5]], false, false),
    ] {
        let surface = Surface::rational_bezier(
            controls.clone(),
            weights.map(|row| row.map(r).to_vec()).to_vec(),
        )
        .unwrap();
        assert_eq!(surface.affine_parameter_plane().unwrap().is_some(), affine);
        assert_eq!(
            surface
                .bezier_chart_matches_frame(&p(0, 0, 0), &frame_u, &frame_v)
                .unwrap(),
            affine
        );
        assert!(
            !surface
                .bezier_chart_matches_frame(&p(0, 0, 0), &frame_v, &frame_u)
                .unwrap()
        );
        let image = || surface.affine_tensor_image().unwrap().unwrap();
        assert_eq!(image().trim_area(&r(1)).unwrap(), affine.then(|| r(12)));
        assert_eq!(image().trim_area(&r(2)).unwrap(), complete.then(|| r(24)));
    }
}

/// A long chain supplied backwards must retain its original scan order.
/// A failed visit table must leave all intervals available for retry.
#[test]
fn sweep_storage_interval_visits() {
    let intervals = (0..65).rev().map(|i| (r(i), r(i + 1))).collect::<Vec<_>>();
    let intervals = intervals.iter().map(|(a, b)| (a, b)).collect::<Vec<_>>();
    let run = || validation::chart::exact_intervals_tile(&intervals, &r(0), &r(65));
    assert_eq!(
        crate::reservation::with_refused_layout::<bool, _>(Some(65), 0, run),
        Err(BuildError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        )))
    );
    assert!(run().unwrap());
    assert!(!validation::chart::exact_intervals_tile(&intervals[1..], &r(0), &r(65)).unwrap());
    assert!(!validation::chart::exact_intervals_tile(&[], &r(0), &r(0)).unwrap());
}

/// The left edge is split, shuffled and reversed. An extra continuation,
/// a missing half, a diagonal or a displaced side must defeat coverage.
#[test]
fn sweep_storage_chart_sides() {
    let line = |x, y, u, v| LineSeg2::try_new(uv(x, y), uv(u, v)).unwrap();
    let mut lines = vec![
        line(0, 2, 0, 1),
        line(0, 0, 2, 0),
        line(2, 2, 0, 2),
        line(2, 0, 2, 2),
        line(0, 0, 0, 1),
    ];
    let tiles = |lines: &[LineSeg2]| {
        validation::chart::axis_aligned_lines_tile_rectangle(
            lines.iter().map(|line| Ok(Some(line))),
            &r(0),
            &r(2),
            &r(0),
            &r(2),
        )
    };
    assert!(tiles(&lines).unwrap());
    lines.push(line(0, 1, 0, 2));
    assert!(!tiles(&lines).unwrap());
    assert!(!tiles(&lines[..4]).unwrap());
    lines[4] = line(0, 0, 1, 1);
    assert!(!tiles(&lines[..5]).unwrap());
    lines[4] = line(1, 0, 1, 1);
    assert!(!tiles(&lines[..5]).unwrap());
}
