//! Planar certificate searches and material clipped to an oriented line.
use super::*;
use crate::reservation::with_refused_reservation;

/// A storage refusal is a numeric failure at the geometry boundary.
fn exhausted<T>(result: Result<T, BuildError>) {
    assert!(matches!(
        result,
        Err(BuildError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        )))
    ));
}

/// Both trim loops must survive a projection retry. A transverse cut
/// through the central hole yields two closed pieces and four hits.
#[test]
fn planar_line_hole_storage() {
    let (builder, face) = square_with_hole();
    let run = || builder.face_line_material(face, &p(0, 5, 0), &Vector3::x());
    #[cfg(feature = "dispatch-trace")]
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        use hyperreal::dispatch_trace;
        hypercurve::evaluate_under(policy, || {
            run().unwrap();
            dispatch_trace::reset();
            dispatch_trace::with_recording(run).unwrap();
            assert_eq!(
                dispatch_trace::take_trace().path_count(
                    "hyperlimit",
                    "compare_reals",
                    "exact-rational"
                ),
                32
            );
        })
        .certified()
        .unwrap();
    }
    for skip in 0..2 {
        exhausted(with_refused_reservation::<Segment2, _>(skip, run));
        exhausted(with_refused_reservation::<Contour2, _>(skip, run));
    }
    for skip in 0..4 {
        exhausted(with_refused_reservation::<Real, _>(skip, run));
    }
    exhausted(with_refused_reservation::<(Real, Real), _>(0, run));
    let material = run().unwrap();
    assert_eq!(material.contacts, [0, 3, 7, 10].map(r));
    assert_eq!(material.intervals, [(r(0), r(3)), (r(7), r(10))]);
    let tangent = builder
        .face_line_material(face, &p(0, 0, 0), &Vector3::from_xyz(r(1), r(-1), r(0)))
        .unwrap();
    assert_eq!(tangent.contacts, [r(0)]);
    assert!(tangent.intervals.is_empty());
    let along = builder
        .face_line_material(face, &p(0, 3, 0), &Vector3::x())
        .unwrap();
    assert_eq!(along.contacts, [0, 3, 7, 10].map(r));
    assert_eq!(along.intervals, [(r(0), r(3)), (r(3), r(7)), (r(7), r(10))]);
}

/// Inserting on either side of a full grid is atomic. Equal values
/// keep the original representative without consuming a reservation.
#[test]
fn planar_line_ordered_storage() {
    for x in [-1, 1] {
        let mut grid = vec![r(0)];
        let insert = |grid: &mut Vec<_>| insert_sorted_real(grid, &r(x));
        exhausted(with_refused_reservation::<Real, _>(0, || {
            insert_sorted_real(&mut grid, &r(0))?;
            insert(&mut grid)
        }));
        assert_eq!(grid, [r(0)]);
        insert(&mut grid).unwrap();
        assert_eq!(grid, [r(x.min(0)), r(x.max(0))]);
    }
}

/// A sphere is a valid whole face but cannot supply a polygonal region
/// or certify an empty section by the absence of projected vertices.
#[test]
fn planar_line_requires_outer_wire() {
    let mut builder = ArenaModelBuilder::new();
    let surface = builder
        .surface(
            Surface::sphere(p(0, 0, 0), Vector3::x(), Vector3::y(), Vector3::z(), r(2)).unwrap(),
        )
        .unwrap();
    let face = builder.whole_face(surface, Orientation::Forward).unwrap();
    let plane = Surface::plane(p(0, 0, 0), Vector3::x(), Vector3::y()).unwrap();
    assert!(matches!(
        builder.face_region_in_plane_frame(face, &plane),
        Err(BuildError::Geometry(GeometryError::UnsupportedIntersection))
    ));
    assert!(matches!(
        builder.face_line_material(face, &p(0, 0, 0), &Vector3::x()),
        Err(BuildError::Geometry(GeometryError::UnsupportedIntersection))
    ));
}

/// Isolate the plane-side test from edge admission. Replace two staged
/// positions only, retaining the xy chart. One height is undecided,
/// the other proves the shell cannot have this supporting plane.
#[test]
fn planar_shell_outside_witness() {
    let mut builder = ArenaModelBuilder::new();
    let (face, _) = add_planar_triangle(&mut builder);
    let shell = builder.shell(vec![face]).unwrap();
    builder.vertices[0].point = Point3::new(r(0), r(0), unresolved_positive_difference()).into();
    assert!(matches!(
        builder.certify_convex_planar_shell(shell),
        Err(BuildError::Geometry(
            GeometryError::PredicateUnresolved { .. }
        ))
    ));
    builder.vertices[1].point = p(2, 0, 1).into();
    for _ in 0..16 {
        assert!(!builder.certify_convex_planar_shell(shell).unwrap());
    }
}

/// Isolate incidence using an undecidable candidate and a proved
/// match. Unavailable evidence alone must remain an error.
#[test]
fn planar_face_shared_witness() {
    let mut builder = ArenaModelBuilder::new();
    let (face, _) = add_planar_triangle(&mut builder);
    builder.vertices[0].point = Point3::new(unresolved_positive_difference(), r(0), r(0)).into();
    let run = || builder.faces_share_vertex_at(face, face, &p(0, 0, 0));
    assert!(matches!(
        run(),
        Err(BuildError::Geometry(
            GeometryError::PredicateUnresolved { .. }
        ))
    ));
    builder.vertices[1].point = p(0, 0, 0).into();
    for _ in 0..16 {
        assert!(
            builder
                .faces_share_vertex_at(face, face, &p(0, 0, 0))
                .unwrap()
        );
    }
}

/// Exercise both witness orders directly without assuming a hash table
/// layout. Once a proof succeeds, the search must stop. Encountered
/// resource and reference failures cannot defer to another candidate.
#[test]
fn planar_face_witness_orders() {
    let mut builder = ArenaModelBuilder::new();
    let point = p(0, 0, 0);
    let close = builder
        .vertex(Point3::new(unresolved_positive_difference(), r(0), r(0)).into())
        .unwrap();
    let exact = builder.vertex(point.clone().into()).unwrap();
    let other = builder.vertex(p(1, 0, 0).into()).unwrap();
    let invalid = VertexId(u32::MAX);
    let matches = |vertex: &Vertex| points_equal(vertex.represented_point()?, &point);
    let unknown = builder.any_vertex_proves([close], matches).unwrap_err();
    assert!(matches!(
        unknown,
        BuildError::Geometry(GeometryError::PredicateUnresolved { .. })
    ));
    assert_eq!(
        builder.any_vertex_proves([close, other], matches),
        Err(unknown)
    );
    assert!(!builder.any_vertex_proves([other], matches).unwrap());
    for order in [[close, exact, invalid], [exact, close, invalid]] {
        assert!(builder.any_vertex_proves(order, matches).unwrap());
    }
    assert_eq!(
        builder
            .any_vertex_proves([close, invalid, exact], matches)
            .unwrap_err(),
        builder.vertex_ref(invalid).unwrap_err()
    );
    exhausted(builder.any_vertex_proves([close, other, exact], |vertex| {
        if std::ptr::eq(vertex, builder.vertex_ref(other)?) {
            return Err(GeometryError::Numeric(hyperreal::Problem::Exhausted).into());
        }
        matches(vertex)
    }));
}

/// Two walls of a box can meet on their common edge only when the
/// caller permits shared incidence. Retry a refused edge list and
/// a refused projection during the interior parity test.
#[test]
fn planar_shell_shared_edge_storage() {
    let (model, _) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
    let mut builder = ArenaModelBuilder::new();
    let solid = model.append_to_builder(&mut builder).unwrap()[0];
    let shell = builder.solids[solid.index()].outer();
    let mut walls = builder
        .shell_ref(shell)
        .unwrap()
        .faces
        .iter()
        .copied()
        .filter(|id| {
            builder
                .face_boundary_vertex_set(builder.face_ref(*id).unwrap())
                .unwrap()
                .into_iter()
                .filter(|vertex| {
                    let q = builder
                        .vertex_ref(*vertex)
                        .unwrap()
                        .represented_point()
                        .unwrap();
                    q.y == r(0) && q.z == r(0)
                })
                .count()
                == 2
        });
    let a = walls.next().unwrap();
    let b = walls.next().unwrap();
    assert!(walls.next().is_none());
    let conflict = |allow| {
        builder.transverse_planar_face_interiors_overlap(a, b, &p(0, 0, 0), &Vector3::x(), allow)
    };
    exhausted(with_refused_reservation::<EdgeId, _>(0, || conflict(true)));
    assert!(!conflict(true).unwrap());
    assert!(conflict(false).unwrap());
    let classify = || builder.classify_point_against_planar_shell(shell, &p(1, 1, 1));
    exhausted(with_refused_reservation::<Segment2, _>(0, classify));
    assert_eq!(classify().unwrap(), SolidPointLocation::Inside);
    assert_eq!(
        builder
            .classify_point_against_planar_shell(shell, &p(1, 0, 0))
            .unwrap(),
        SolidPointLocation::Boundary
    );
    assert_eq!(
        builder
            .classify_point_against_planar_shell(shell, &p(3, 1, 1))
            .unwrap(),
        SolidPointLocation::Outside
    );
}

/// Neither the builder nor the model can use a different chart to mask
/// refused segment storage. A failed hole leaves no cached outer prefix.
#[test]
fn planar_face_contour_storage_retry() {
    let (mut builder, face) = square_with_hole();
    let outer = builder.face_ref(face).unwrap().outer().unwrap();
    exhausted(with_refused_reservation::<Segment2, _>(0, || {
        builder.build_wire_contour(outer)
    }));
    assert_eq!(
        builder.build_wire_contour(outer).unwrap().segments().len(),
        4
    );
    builder.shell(vec![face]).unwrap();
    let model = builder.finish().unwrap();
    let run = || model.face_contours(face);
    let error = GeometryError::Numeric(hyperreal::Problem::Exhausted);
    assert_eq!(
        with_refused_reservation::<Contour2, _>(0, run).unwrap_err(),
        error
    );
    for skip in 0..2 {
        assert_eq!(
            with_refused_reservation::<Segment2, _>(skip, run).unwrap_err(),
            error
        );
        assert!(model.data.face_contours[face.index()].get().is_none());
    }
    let loops = run().unwrap();
    assert_eq!(loops.len(), 2);
    assert_eq!(loops[0].signed_area().unwrap(), Some(r(100)));
    assert_eq!(loops[1].signed_area().unwrap(), Some(r(-16)));
    assert!(std::ptr::eq(loops, run().unwrap()));
}

/// Exercise the outer and inner directed images independently. Only the
/// open hole is excluded, and a refused path list cannot publish a prefix.
#[test]
fn planar_face_query_storage_retry() {
    let (mut builder, face) = square_with_hole();
    builder.shell(vec![face]).unwrap();
    let model = builder.finish().unwrap();
    let classify = |x| model.classify_point_on_face(face, &p(x, 5, 0));
    #[cfg(feature = "dispatch-trace")]
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        use hyperreal::dispatch_trace;
        hypercurve::evaluate_under(policy, || {
            classify(5).unwrap();
            dispatch_trace::reset();
            dispatch_trace::with_recording(|| classify(5)).unwrap();
            assert_eq!(
                dispatch_trace::take_trace().path_count(
                    "hyperlimit",
                    "point_in_ordered_aabb2_coordinates",
                    "exact-rational"
                ),
                10
            );
        })
        .certified()
        .unwrap();
    }

    let error = GeometryError::Numeric(hyperreal::Problem::Exhausted);
    assert_eq!(
        with_refused_reservation::<CurvePath2, _>(0, || model.face_curve_paths(face)).unwrap_err(),
        error
    );
    assert_eq!(model.face_curve_paths(face).unwrap().len(), 2);
    for skip in 0..2 {
        assert_eq!(
            with_refused_reservation::<Curve2, _>(skip, || classify(5)).unwrap_err(),
            error
        );
    }
    use ContourPointLocation::{Boundary, Inside, Outside};
    for (x, expected) in [
        (-1, Outside),
        (0, Boundary),
        (1, Inside),
        (3, Boundary),
        (5, Outside),
        (7, Boundary),
        (9, Inside),
    ] {
        assert_eq!(classify(x).unwrap(), Classification::Decided(expected));
    }
}

/// An unavailable duplicate set must leave both loops available. Reject
/// the exterior reused as a hole and a repeated hole before admitting the
/// original ordered pair with its exact area.
#[test]
fn builder_hole_set_retry() {
    let (mut builder, id) = square_with_hole();
    let face = builder.faces.pop().unwrap();
    assert_eq!(builder.face_shell.pop(), Some(None));
    builder.wire_face.fill(None);
    let outer = face.outer().unwrap();
    let inner = face.inner()[0];
    let mut run = |holes| builder.face(face.surface(), face.orientation(), outer, holes);
    exhausted(with_refused_reservation::<WireId, _>(0, || {
        run(vec![inner])
    }));
    assert_eq!(run(vec![outer]), Err(BuildError::DuplicateWire(outer)));
    assert_eq!(
        run(vec![inner, inner]),
        Err(BuildError::DuplicateWire(inner))
    );
    assert_eq!(builder.wire_face, [None, None]);
    let retry = builder
        .face(face.surface(), face.orientation(), outer, vec![inner])
        .unwrap();
    assert_eq!(retry, id);
    assert_eq!(builder.wire_face, [Some(id), Some(id)]);
    builder.shell(vec![id]).unwrap();
    assert_eq!(builder.finish().unwrap().face_area(id).unwrap(), r(84));
}

/// If the orphan list cannot grow, report exhaustion alone. On replay
/// all nine unclaimed wires precede the face missing its shell.
#[test]
fn builder_orphan_report_retry() {
    let stage = || {
        let (mut builder, face) = square_with_hole();
        let mut expected = Vec::new();
        for i in 1..=9 {
            let wire = add_planar_wire(&mut builder, &[(0, 0), (i, 0), (0, i)]);
            expected.push(BuildError::OrphanWire(wire));
        }
        expected.push(BuildError::OrphanFace(face));
        (builder, expected)
    };
    for skip in 0..2 {
        let (builder, _) = stage();
        let report =
            with_refused_reservation::<BuildError, _>(skip, || builder.finish()).unwrap_err();
        assert_eq!(
            report.errors(),
            &[BuildError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            ))]
        );
    }
    let (builder, expected) = stage();
    assert_eq!(builder.finish().unwrap_err().into_errors(), expected);
}
