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
    exhausted(crate::reservation::with_refused_layout::<VertexId, _>(
        Some(8),
        0,
        run,
    ));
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
    let refusal = BuildError::Geometry(GeometryError::PredicateUnresolved {
        needed: hyperlimit::RefinementNeed::StorageUnavailable,
        stage: hyperlimit::Escalation::Filter,
    });
    let mut visited = 0;
    let result = builder.any_vertex_proves([other, exact], |vertex| {
        visited += 1;
        if std::ptr::eq(vertex, builder.vertex_ref(other)?) {
            return Err(refusal.clone());
        }
        matches(vertex)
    });
    assert_eq!(result, Err(refusal));
    assert_eq!(visited, 1);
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

/// Refuse each carrier and both vertex tables before issuing their first
/// IDs. The isolated records must still be addressable after publication.
#[test]
fn staging_geometry_retry() {
    let mut builder = ArenaModelBuilder::new();
    let mut vertex = || builder.vertex(p(0, 0, 0).into());
    exhausted(with_refused_reservation::<Vertex, _>(0, &mut vertex));
    exhausted(with_refused_reservation::<Vec<EdgeId>, _>(0, &mut vertex));
    let start = vertex().unwrap();
    assert_eq!(start.index(), 0);
    assert_eq!(builder.vertex_edges.len(), 1);

    let mut curve = || builder.curve(Curve3::line(p(0, 0, 0), p(2, 0, 0)).unwrap());
    exhausted(with_refused_reservation::<Curve3, _>(0, &mut curve));
    let line = curve().unwrap();
    let mut pcurve = || {
        builder.pcurve(Pcurve::new(
            Curve2::try_from(LineSeg2::try_new(uv(0, 0), uv(2, 0)).unwrap()).unwrap(),
        ))
    };
    exhausted(with_refused_reservation::<Pcurve, _>(0, &mut pcurve));
    let chart = pcurve().unwrap();
    let mut surface =
        || builder.surface(Surface::plane(p(0, 0, 0), Vector3::x(), Vector3::y()).unwrap());
    exhausted(with_refused_reservation::<Surface, _>(0, &mut surface));
    let plane = surface().unwrap();

    assert_eq!([line.index(), chart.index(), plane.index()], [0; 3]);
    let model = builder.finish().unwrap();
    assert!(model.edges_at_vertex(start).unwrap().is_empty());
    assert!(model.curve(line).is_some());
    assert!(model.pcurve(chart).is_some());
    assert!(model.surface(plane).is_some());
}

/// Refuse each growing table while restoring the third side of a triangle.
/// Preserve the first two sides, including the links at both endpoints.
#[test]
fn staging_incidence_retry() {
    let mut builder = ArenaModelBuilder::new();
    let (face, [first, second, third]) = add_planar_triangle(&mut builder);
    let usage = builder.edge_uses.pop().unwrap();
    let owner = builder.edge_use_wire.pop().unwrap().unwrap();
    let mut uses = builder.edge_uses_by_edge.pop().unwrap();
    let last = uses.pop().unwrap();
    let edge = builder.edges.pop().unwrap();
    for vertex in [edge.start, edge.end] {
        let edges = &mut builder.vertex_edges[vertex.index()];
        assert_eq!(edges.pop(), Some(third));
        edges.shrink_to_fit();
    }
    builder.edges.shrink_to_fit();
    builder.edge_uses_by_edge.shrink_to_fit();
    let mut restore = || builder.edge(edge.start, edge.end, edge.curve, edge.domain.clone());
    exhausted(with_refused_reservation::<Edge, _>(0, &mut restore));
    exhausted(with_refused_reservation::<Vec<EdgeUseId>, _>(
        0,
        &mut restore,
    ));
    exhausted(with_refused_reservation::<EdgeId, _>(0, &mut restore));
    exhausted(with_refused_reservation::<EdgeId, _>(1, &mut restore));
    assert_eq!(builder.edges.len(), 2);
    assert_eq!(builder.edge_uses_by_edge.len(), 2);
    assert_eq!(builder.vertex_edges[edge.start.index()], [second]);
    assert_eq!(builder.vertex_edges[edge.end.index()], [first]);
    assert_eq!(
        builder
            .edge(edge.start, edge.end, edge.curve, edge.domain)
            .unwrap(),
        third
    );

    builder.edge_uses.shrink_to_fit();
    builder.edge_use_wire.shrink_to_fit();
    let mut restore = || {
        builder.edge_use(
            third,
            usage.direction,
            usage.pcurve,
            usage.parameter_correspondence.clone(),
        )
    };
    exhausted(with_refused_reservation::<EdgeUse, _>(0, &mut restore));
    exhausted(with_refused_reservation::<Option<WireId>, _>(
        0,
        &mut restore,
    ));
    exhausted(with_refused_reservation::<EdgeUseId, _>(0, &mut restore));
    assert_eq!(restore().unwrap(), last);
    assert_eq!(builder.edge_use_wire.len(), 3);
    assert_eq!(builder.edge_use_wire[last.index()].replace(owner), None);
    builder.shell(vec![face]).unwrap();
    let model = builder.finish().unwrap();
    assert_eq!(model.edges_at_vertex(edge.start).unwrap(), [second, third]);
    assert_eq!(model.edges_at_vertex(edge.end).unwrap(), [first, third]);
    assert_eq!(model.uses_of_edge(third).unwrap(), [last]);
    assert_eq!(model.wire_of_edge_use(last), Some(owner));
    assert_eq!(model.face_area(face).unwrap(), r(3));
    assert_eq!(
        model.revalidated().unwrap().to_json().unwrap(),
        model.to_json().unwrap()
    );
}

/// Reject a half-period before requesting space. A complete circle
/// occupies exactly one incidence slot at its common endpoint.
#[test]
fn staging_periodic_retry() {
    let mut builder = ArenaModelBuilder::new();
    let seam = builder.vertex(p(2, 0, 0).into()).unwrap();
    let circle = builder
        .curve(
            Curve3::circle_arc(
                p(0, 0, 0),
                Vector3::x(),
                Vector3::y(),
                r(2),
                Real::zero(),
                Real::tau(),
            )
            .unwrap(),
        )
        .unwrap();
    let mut close = |end| {
        builder.edge(
            seam,
            seam,
            circle,
            ParameterDomain::new(Real::zero(), end).unwrap().into(),
        )
    };
    exhausted(with_refused_reservation::<EdgeId, _>(0, || {
        assert_eq!(close(Real::pi()), Err(BuildError::ClosedEdgePeriodMismatch));
        close(Real::tau())
    }));
    let edge = close(Real::tau()).unwrap();
    assert_eq!(edge.index(), 0);
    let model = builder.finish().unwrap();
    assert_eq!(model.edges_at_vertex(seam).unwrap(), [edge]);
    assert!(model.uses_of_edge(edge).unwrap().is_empty());
}

/// Release only the last unowned fixture wire so its original chart
/// uses can exercise the certified admission path on the same builder.
fn unstage_wire(builder: &mut ArenaModelBuilder, id: WireId) -> Vec<EdgeUseId> {
    let uses = builder.wires.pop().unwrap().edge_uses;
    assert_eq!(id.index(), builder.wires.len());
    assert_eq!(builder.wire_face.pop(), Some(None));
    for usage in &uses {
        assert_eq!(builder.edge_use_wire[usage.index()].take(), Some(id));
    }
    uses
}

/// Neither a mixed nor an all-line wire needs replacement curves.
/// Refuse the second duplicate check, retry without claiming any use
/// twice and leave a pending chart allocation failure for insertion.
#[test]
fn staging_mixed_wire_retry() {
    let mut builder = ArenaModelBuilder::new();
    let mixed = add_planar_wire(&mut builder, &[(0, 0), (2, 0), (0, 2)]);
    let straight = add_planar_wire(&mut builder, &[(4, 0), (6, 0), (4, 2)]);
    let lines = unstage_wire(&mut builder, straight);
    let uses = unstage_wire(&mut builder, mixed);

    // Elevate the last side without changing its image or linear parameter.
    let last = builder.edge_uses[uses[2].index()].pcurve;
    builder.pcurves[last.index()] =
        Pcurve::new(Curve2::try_from(QuadraticBezier2::new(uv(0, 2), uv(0, 1), uv(0, 0))).unwrap());
    exhausted(with_refused_reservation::<EdgeUseId, _>(1, || {
        assert_eq!(
            builder
                .wire_with_simplicity_certificate(uses.clone(), true)
                .unwrap(),
            mixed
        );
        builder.wire_with_simplicity_certificate(lines.clone(), true)
    }));
    assert!(
        lines
            .iter()
            .all(|id| builder.edge_use_wire[id.index()].is_none())
    );
    assert!(
        uses.iter()
            .all(|id| builder.edge_use_wire[id.index()] == Some(mixed))
    );
    assert_eq!(unstage_wire(&mut builder, mixed), uses);
    builder.pcurves.shrink_to_fit();
    exhausted(with_refused_reservation::<Pcurve, _>(0, || {
        assert_eq!(
            builder
                .wire_with_simplicity_certificate(uses, true)
                .unwrap(),
            mixed
        );
        assert_eq!(
            builder
                .wire_with_simplicity_certificate(lines, true)
                .unwrap(),
            straight
        );
        builder.pcurve(builder.pcurves[last.index()].clone())
    }));
    assert!(builder.pcurves[last.index()].line_segment().is_none());
}

/// Inject an inconsistent private certificate with a collapsed final
/// line. Even the first carrier must retain its original proof object.
#[test]
fn staging_wire_rewrite_retry() {
    let mut builder = ArenaModelBuilder::new();
    let id = add_planar_wire(&mut builder, &[(0, 0), (2, 0), (0, 2)]);
    let uses = unstage_wire(&mut builder, id);
    let last = builder.edge_uses[uses[2].index()].pcurve;
    let original = std::mem::replace(
        &mut builder.pcurves[last.index()],
        Pcurve::new(Curve2::try_from(LineSeg2::new_unchecked(uv(0, 2), uv(0, 2))).unwrap()),
    );
    let before = builder.pcurves.clone();
    assert_eq!(
        builder.wire_with_simplicity_certificate(uses.clone(), true),
        Err(BuildError::Geometry(
            GeometryError::PlanarCurveConstruction(hypercurve::CurveError::ZeroLengthLine)
        ))
    );
    assert!(builder.wires.is_empty() && builder.wire_face.is_empty());
    assert!(builder.edge_use_wire.iter().all(Option::is_none));
    for (old, current) in before.iter().zip(&builder.pcurves) {
        assert!(std::ptr::eq(
            old.line_segment().unwrap(),
            current.line_segment().unwrap()
        ));
    }
    builder.pcurves[last.index()] = original;
    assert_eq!(
        builder
            .wire_with_simplicity_certificate(uses, true)
            .unwrap(),
        id
    );
    let surface = builder
        .surface(Surface::plane(p(0, 0, 0), Vector3::x(), Vector3::y()).unwrap())
        .unwrap();
    let face = builder
        .face(surface, Orientation::Forward, id, Vec::new())
        .unwrap();
    builder.shell(vec![face]).unwrap();
    let model = builder.finish().unwrap();
    assert_eq!(model.face_area(face).unwrap(), r(2));
}

/// The first two sides are native restrictions of one longer line.
/// Keep each original carrier (including its support and parameter
/// lineage) through admission and in-memory replay. Check an independent
/// cut and its area again after raw geometry validation.
#[test]
fn staging_line_fragment_evidence() {
    let mut builder = ArenaModelBuilder::new();
    let original = add_planar_wire(&mut builder, &[(0, 0), (2, 0), (4, 0), (0, 3)]);
    let uses = unstage_wire(&mut builder, original);

    let source = Curve2::try_from(LineSeg2::try_new(uv(0, 0), uv(4, 0)).unwrap()).unwrap();
    let half = (Real::one() / r(2)).unwrap();
    let (first, second) = source.split_at(half.clone().into()).unwrap();
    let fragments = [first, second];
    let charts = [0, 1].map(|i| builder.edge_uses[uses[i].index()].pcurve);
    let edge = builder.edge_uses[uses[0].index()].edge;
    for (chart, curve) in charts.iter().zip(&fragments) {
        builder.pcurves[chart.index()] = Pcurve::new(curve.clone());
    }
    let wire = builder
        .wire_with_simplicity_certificate(uses, true)
        .unwrap();
    assert_eq!(wire, original);
    let surface = builder
        .surface(Surface::plane(p(0, 0, 0), Vector3::x(), Vector3::y()).unwrap())
        .unwrap();
    let face = builder
        .face(surface, Orientation::Forward, wire, Vec::new())
        .unwrap();
    builder.shell(vec![face]).unwrap();
    let model = builder.finish().unwrap();
    let replay = model.revalidated().unwrap();
    for revision in [&model, &replay] {
        assert_eq!(revision.face_area(face).unwrap(), r(6));
        for (i, chart) in charts.iter().enumerate() {
            let curve = revision.pcurve(*chart).unwrap().curve();
            let point = curve.point_at(&half.clone().into()).unwrap();
            assert_eq!(point.coordinates(), Some(&uv(1 + 2 * i as i32, 0)));
            assert!(std::ptr::eq(
                curve.geometry().unwrap(),
                fragments[i].geometry().unwrap()
            ));
        }
    }
    let (cut, _) = replay.split_edge(edge, half.into()).unwrap();
    let decoded = cut.to_raw().unwrap().validate().unwrap();
    assert_eq!(decoded.to_json().unwrap(), cut.to_json().unwrap());
    assert_eq!(decoded.counts().edges, 5);
    assert_eq!(decoded.face_area(face).unwrap(), r(6));
}

/// The next side's start cannot repair a collapsed interior chart.
/// Refuse an inconsistent private proof before any wire is claimed.
#[test]
fn staging_collapsed_interior_line() {
    let mut builder = ArenaModelBuilder::new();
    let wire = add_planar_wire(&mut builder, &[(0, 0), (2, 0), (0, 2)]);
    let uses = unstage_wire(&mut builder, wire);
    let chart = builder.edge_uses[uses[0].index()].pcurve;
    let original = std::mem::replace(
        &mut builder.pcurves[chart.index()],
        Pcurve::new(Curve2::try_from(LineSeg2::new_unchecked(uv(0, 0), uv(0, 0))).unwrap()),
    );
    assert_eq!(
        builder.wire_with_simplicity_certificate(uses.clone(), true),
        Err(BuildError::Geometry(
            GeometryError::PlanarCurveConstruction(hypercurve::CurveError::ZeroLengthLine)
        ))
    );
    assert!(builder.wires.is_empty() && builder.wire_face.is_empty());
    assert!(builder.edge_use_wire.iter().all(Option::is_none));
    let line = builder.pcurves[chart.index()].line_segment().unwrap();
    assert_eq!(line.start(), line.end());
    builder.pcurves[chart.index()] = original;
    assert_eq!(
        builder
            .wire_with_simplicity_certificate(uses, true)
            .unwrap(),
        wire
    );
}

/// Certifying a native triangle must retain its unit charts without
/// creating new scalar endpoint pairs under either enclosing policy.
#[cfg(feature = "dispatch-trace")]
#[test]
fn staging_original_chart_dispatch() {
    use hyperreal::dispatch_trace;
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        hypercurve::evaluate_under(policy, || {
            let mut builder = ArenaModelBuilder::new();
            let wire = add_planar_wire(&mut builder, &[(0, 0), (2, 0), (0, 2)]);
            let uses = unstage_wire(&mut builder, wire);
            dispatch_trace::reset();
            let restored = dispatch_trace::with_recording(|| {
                builder.wire_with_simplicity_certificate(uses, true)
            });
            let trace = dispatch_trace::take_trace();
            assert_eq!(restored.unwrap(), wire);
            // Each side must prove distinct rational endpoints even when
            // the caller supplies simplicity. No squared lengths are needed.
            assert_eq!(
                trace.path_count("hypercurve", "line-endpoint-admission", "distinct-rational"),
                3
            );
            assert_eq!(trace.path_count("real", "constructor", "rational"), 0);
            assert_eq!(trace.path_count("real", "constructor", "zero"), 0);
            assert_eq!(trace.path_count("real", "constructor", "one"), 0);
        })
        .certified()
        .unwrap();
    }
}

/// A triangular prism has two triangular caps and three rectangular wall
/// charts. Each wall must reuse its four mapped points around the whole
/// cycle, including the seam. Check volume independently of sharing.
#[test]
fn staging_wall_chart_corners() {
    let corners = [uv(0, 0), uv(4, 0), uv(0, 3)];
    let path = CurvePath2::try_new(
        (0..3)
            .map(|i| {
                Curve2::try_from(
                    LineSeg2::try_new(corners[i].clone(), corners[(i + 1) % 3].clone()).unwrap(),
                )
                .unwrap()
            })
            .collect(),
    )
    .unwrap();
    let (model, solid) = crate::construction::extrude_path(&path, r(-2), r(3)).unwrap();
    let replay = model.revalidated().unwrap();
    for revision in [&model, &replay] {
        assert_eq!(revision.solid_volume(solid).unwrap(), r(30));
        let line = |id: EdgeUseId| {
            revision
                .pcurve(revision.edge_use(id).unwrap().pcurve())
                .unwrap()
                .line_segment()
                .unwrap()
        };
        let mut walls = 0;
        for (_, wire) in revision.wires() {
            let uses = wire.edge_uses();
            if uses.len() == 3 {
                continue;
            }
            assert_eq!(uses.len(), 4);
            for i in 0..4 {
                let a = line(uses[i]).end();
                let b = line(uses[(i + 1) % 4]).start();
                assert_eq!(a, b);
                assert!(std::ptr::eq(a.x(), b.x()) && std::ptr::eq(a.y(), b.y()));
            }
            walls += 1;
        }
        assert_eq!(walls, 3);
    }
    assert_eq!(model.to_json().unwrap(), replay.to_json().unwrap());
}
