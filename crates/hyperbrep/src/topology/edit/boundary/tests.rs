//! Exercise retained traces on trimmed sheets. Check exact coverage,
//! spatial images, edit revisions, hole assignment and recovery after
//! refused storage. Replay selected partitions before further cuts.

use super::*;

/// Embed integer fixture coordinates in model space.
fn p(x: i32, y: i32, z: i32) -> Point3 {
    Point3::new(x.into(), y.into(), z.into())
}
/// Close a polygon in its supplied traversal order with exact line segments.
fn path(points: &[(i32, i32)]) -> CurvePath2 {
    CurvePath2::try_new(
        (0..points.len())
            .map(|i| {
                let a = points[i];
                let b = points[(i + 1) % points.len()];
                Curve2::try_from(
                    LineSeg2::try_new(
                        CurvePoint2::new(a.0.into(), a.1.into()),
                        CurvePoint2::new(b.0.into(), b.1.into()),
                    )
                    .unwrap(),
                )
                .unwrap()
            })
            .collect(),
    )
    .unwrap()
}
/// An eight-by-eight square sheet with a clockwise two-by-two square hole.
fn fixture() -> (ArenaModel, FaceId) {
    crate::construction::planar_face(
        &path(&[(0, 0), (8, 0), (8, 8), (0, 8)]),
        &[path(&[(2, 2), (2, 4), (4, 4), (4, 2)])],
        p(0, 0, 0),
        Vector3::x(),
        Vector3::y(),
    )
    .unwrap()
}
/// Lift a spatial line already in the face plane to both operand charts.
fn trace(model: &ArenaModel, face: FaceId, start: Point3, end: Point3) -> SurfaceIntersectionCurve {
    SurfaceIntersectionCurve::on_plane(
        Curve3::line(start, end).unwrap(),
        model.surface(model.face(face).unwrap().surface()).unwrap(),
    )
    .unwrap()
}

/// Join four quarter circles of the given integer radius around the origin.
fn circle_path(radius: i32, clockwise: bool) -> CurvePath2 {
    let mut points = [(radius, 0), (0, radius), (-radius, 0), (0, -radius)];
    if clockwise {
        points.reverse();
    }
    CurvePath2::try_new(
        (0..4)
            .map(|index| {
                let (x, y) = points[index];
                let (nx, ny) = points[(index + 1) % 4];
                Curve2::try_from(
                    CircularArc2::try_from_center(
                        CurvePoint2::new(x.into(), y.into()),
                        CurvePoint2::new(nx.into(), ny.into()),
                        CurvePoint2::new(0.into(), 0.into()),
                        clockwise,
                    )
                    .unwrap(),
                )
                .unwrap()
            })
            .collect(),
    )
    .unwrap()
}

#[test]
/// Require both partition APIs to reject a bridge crossing the hole, in both input orders.
fn bridge_partition_rejects_traces_crossing_a_hole() {
    let (model, face) = fixture();
    let original = model.to_json().unwrap();
    // Both traces attach to the outer wire and the hole. The upper trace
    // reaches the far side of the hole by passing through its interior.
    let curves = vec![
        Curve3::line(p(8, 3, 0), p(2, 3, 0)).unwrap(),
        Curve3::line(p(0, 2, 0), p(2, 2, 0)).unwrap(),
    ];
    for curves in [
        curves.clone(),
        curves.iter().rev().map(|c| c.reversed().unwrap()).collect(),
    ] {
        let result = model.split_face_by_curves(face, &curves);
        assert!(
            matches!(&result, Err(TopologyEditError::Validation(report))
            if report.errors().iter().any(|error| matches!(error, BuildError::SelfIntersectingWire(_)))),
            "crossing a source hole must fail with a topology diagnostic: {result:?}"
        );
        let retained = curves
            .iter()
            .map(|curve| {
                SurfaceIntersectionCurve::on_plane(
                    curve.clone(),
                    model.surface(model.face(face).unwrap().surface()).unwrap(),
                )
                .unwrap()
            })
            .collect::<Vec<_>>();
        let result =
            model.split_face_by_surface_curves(face, &retained, SurfaceIntersectionOperand::First);
        assert!(
            matches!(&result, Err(TopologyEditError::Validation(report))
            if report.errors().iter().any(|error| matches!(error, BuildError::SelfIntersectingWire(_)))),
            "retained trace entry point must enforce the same contract: {result:?}"
        );
    }
    assert_eq!(model.to_json().unwrap(), original);
}

#[test]
/// Split an annulus across two radial bridges and check both exact half areas and archive replay.
fn planar_line_partition_consumes_complete_annular_bridge_cycles() {
    let (model, face) = crate::construction::planar_face(
        &circle_path(5, false),
        &[circle_path(2, true)],
        p(0, 0, 0),
        Vector3::x(),
        Vector3::y(),
    )
    .unwrap();
    let original = model.to_json().unwrap();
    let curves = vec![
        Curve3::line(p(-5, 0, 0), p(-2, 0, 0)).unwrap(),
        Curve3::line(p(2, 0, 0), p(5, 0, 0)).unwrap(),
    ];
    for curves in [
        curves.clone(),
        curves.iter().rev().map(|c| c.reversed().unwrap()).collect(),
    ] {
        let (partitioned, partition) = model.split_face_by_curves(face, &curves).unwrap();
        assert_eq!(partition.faces.len(), 2);
        for &face in &partition.faces {
            assert_eq!(
                compare_reals(
                    &partitioned.face_area(face).unwrap(),
                    &((Real::from(21) * Real::pi()) / Real::from(2)).unwrap(),
                    crate::STRICT_PREDICATES,
                )
                .value(),
                Some(std::cmp::Ordering::Equal)
            );
        }
        assert_eq!(partition.traces.len(), 2);
        assert!(
            partition
                .traces
                .iter()
                .all(|trace| !trace.splits.is_empty())
        );
        let encoded = partitioned.to_json().unwrap();
        assert_eq!(
            crate::persistence::ImportedModel::from_json(
                &encoded,
                &crate::ArchiveLimits::default()
            )
            .unwrap()
            .validate()
            .unwrap()
            .to_json()
            .unwrap(),
            encoded
        );
    }
    assert_eq!(model.to_json().unwrap(), original);
}

#[test]
/// Replay both chart endpoints of each overlap on the subdivided rim and on the hole in both directions.
fn complete_circular_boundary_coverage_replays_native_charts_and_holes() {
    let (source, face) = crate::construction::planar_face(
        &circle_path(5, false),
        &[circle_path(2, true)],
        p(0, 0, 0),
        Vector3::x(),
        Vector3::y(),
    )
    .unwrap();
    let edge = source
        .edge_use(
            source
                .wire(source.face(face).unwrap().outer().unwrap())
                .unwrap()
                .edge_uses()[0],
        )
        .unwrap()
        .edge();
    let domain = source.edge(edge).unwrap().domain();
    let midpoint = ((domain.start().try_real().unwrap() + domain.end().try_real().unwrap())
        / Real::from(2))
    .unwrap();
    let (model, _) = source.split_edge(edge, midpoint.into()).unwrap();
    let original = model.to_json().unwrap();
    for radius in [5, 2] {
        let trace = SurfaceIntersectionCurve::on_plane(
            Curve3::circle_arc(
                p(0, 0, 0),
                Vector3::x(),
                Vector3::y(),
                radius.into(),
                Real::zero(),
                Real::tau(),
            )
            .unwrap(),
            model.surface(model.face(face).unwrap().surface()).unwrap(),
        )
        .unwrap();
        for trace in [trace.clone(), trace.reversed().unwrap()] {
            let (unchanged, partition) = model
                .split_face_by_surface_curves(
                    face,
                    std::slice::from_ref(&trace),
                    SurfaceIntersectionOperand::First,
                )
                .unwrap();
            assert_eq!(unchanged.to_json().unwrap(), original);
            assert_eq!(partition.faces, vec![face]);
            let proof = partition.traces[0].boundary.as_ref().unwrap();
            assert!(!proof.overlaps.is_empty());
            let materialized = trace.first_pcurve().materialize().unwrap();
            for overlap in &proof.overlaps {
                assert!(overlap.native_overlap.is_some());
                let boundary = model
                    .pcurve(model.edge_use(overlap.edge_use).unwrap().pcurve())
                    .unwrap();
                for (a, b) in [
                    (overlap.trace_range.start(), overlap.boundary_range.start()),
                    (overlap.trace_range.end(), overlap.boundary_range.end()),
                ] {
                    let actual = materialized.curve().point_at(&a.clone().into()).unwrap();
                    let expected = boundary.curve().point_at(&b.clone().into()).unwrap();
                    let actual = actual.coordinates().unwrap();
                    let expected = expected.coordinates().unwrap();
                    assert_eq!(
                        hyperlimit::point2_equal(
                            &Point2::new(actual.x().clone(), actual.y().clone()),
                            &Point2::new(expected.x().clone(), expected.y().clone()),
                            crate::STRICT_PREDICATES,
                        )
                        .value(),
                        Some(true)
                    );
                }
            }
        }
    }
}

#[test]
/// Distinguish complete circles from a smaller circle, a nearby radius and a semicircular rim.
fn partial_circles_and_near_circles_do_not_become_boundary_proofs() {
    let (model, face) = crate::construction::planar_face(
        &circle_path(5, false),
        &[],
        p(0, 0, 0),
        Vector3::x(),
        Vector3::y(),
    )
    .unwrap();
    let surface = model.surface(model.face(face).unwrap().surface()).unwrap();
    let tiny = (Real::one() / Real::from(1_000_000_000_000_i64)).unwrap();
    for radius in [Real::from(2), Real::from(5) + tiny] {
        let trace = SurfaceIntersectionCurve::on_plane(
            Curve3::circle_arc(
                p(0, 0, 0),
                Vector3::x(),
                Vector3::y(),
                radius,
                Real::zero(),
                Real::tau(),
            )
            .unwrap(),
            surface,
        )
        .unwrap();
        assert!(
            model
                .retained_surface_trace_on_boundary(face, &trace, SurfaceIntersectionOperand::First)
                .unwrap()
                .is_none()
        );
    }
    let semi = CurvePath2::try_new(vec![
        Curve2::try_from(
            CircularArc2::try_from_center(
                CurvePoint2::new(5.into(), 0.into()),
                CurvePoint2::new((-5).into(), 0.into()),
                CurvePoint2::new(0.into(), 0.into()),
                false,
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_from(
            LineSeg2::try_new(
                CurvePoint2::new((-5).into(), 0.into()),
                CurvePoint2::new(5.into(), 0.into()),
            )
            .unwrap(),
        )
        .unwrap(),
    ])
    .unwrap();
    let (model, face) =
        crate::construction::planar_face(&semi, &[], p(0, 0, 0), Vector3::x(), Vector3::y())
            .unwrap();
    let trace = SurfaceIntersectionCurve::on_plane(
        Curve3::circle_arc(
            p(0, 0, 0),
            Vector3::x(),
            Vector3::y(),
            5.into(),
            Real::zero(),
            Real::tau(),
        )
        .unwrap(),
        model.surface(model.face(face).unwrap().surface()).unwrap(),
    )
    .unwrap();
    assert!(
        model
            .retained_surface_trace_on_boundary(face, &trace, SurfaceIntersectionOperand::First)
            .unwrap()
            .is_none()
    );
}

#[test]
/// Check exact paired intervals across a subdivided side, a restricted trace and a hole edge.
fn complete_boundary_coverage_retains_subdivision_direction_and_holes() {
    let (source, face) = fixture();
    let edge = source
        .edge_use(
            source
                .wire(source.face(face).unwrap().outer().unwrap())
                .unwrap()
                .edge_uses()[0],
        )
        .unwrap()
        .edge();
    let (model, _) = source
        .split_edge(edge, ((Real::one() / Real::from(2)).unwrap()).into())
        .unwrap();
    let original = model.to_json().unwrap();
    for (start, end, count) in [
        (p(0, 0, 0), p(8, 0, 0), 2),
        (p(8, 0, 0), p(0, 0, 0), 2),
        (p(1, 0, 0), p(3, 0, 0), 1),
        (p(2, 2, 0), p(2, 4, 0), 1),
    ] {
        let trace = trace(&model, face, start, end);
        let (unchanged, partition) = model
            .split_face_by_surface_curves(
                face,
                std::slice::from_ref(&trace),
                SurfaceIntersectionOperand::First,
            )
            .unwrap();
        assert_eq!(partition.faces, vec![face]);
        assert_eq!(unchanged.to_json().unwrap(), original);
        let record = &partition.traces[0];
        assert!(record.splits.is_empty());
        assert_eq!(record.segments.len(), 1);
        let boundary = record.boundary.as_ref().unwrap();
        assert_eq!(boundary.source.to_json().unwrap(), original);
        assert_eq!(boundary.overlaps.len(), count);
        assert_eq!(
            boundary.overlaps.first().unwrap().trace_range.start(),
            &Real::zero()
        );
        assert_eq!(
            boundary.overlaps.last().unwrap().trace_range.end(),
            &Real::one()
        );
        for overlap in &boundary.overlaps {
            let use_ = boundary.source.edge_use(overlap.edge_use).unwrap();
            let edge_curve = boundary.source.pcurve(use_.pcurve()).unwrap();
            let materialized = boundary.intersection.first_pcurve().materialize().unwrap();
            for (a, b) in [
                (overlap.trace_range.start(), overlap.boundary_range.start()),
                (overlap.trace_range.end(), overlap.boundary_range.end()),
            ] {
                let actual = materialized.curve().point_at(&a.clone().into()).unwrap();
                let expected = edge_curve.curve().point_at(&b.clone().into()).unwrap();
                assert_eq!(actual, expected);
            }
        }
        // An existing boundary can join nonadjacent vertices. The
        // diagnostic must also cover traces with no vertex arguments.
        let error = model
            .split_face_by_surface_curve(face, &trace, SurfaceIntersectionOperand::First)
            .unwrap_err();
        assert_eq!(error, TopologyEditError::DegenerateFaceSplit);
        assert_eq!(
            error.to_string(),
            "inputs do not define the requested face split"
        );
    }
}

#[test]
/// Reject overhanging, interior and slightly displaced lines as complete boundary coverage.
fn partial_coverage_and_near_offsets_do_not_become_boundary_proofs() {
    let (model, face) = fixture();
    let tiny = (Real::one() / Real::from(1_000_000_000_000_i64)).unwrap();
    for (a, b) in [
        (p(-1, 0, 0), p(9, 0, 0)),
        (p(0, 2, 0), p(8, 2, 0)),
        (
            Point3::new(0.into(), tiny.clone(), 0.into()),
            Point3::new(8.into(), tiny, 0.into()),
        ),
    ] {
        let trace = trace(&model, face, a, b);
        assert!(
            model
                .retained_surface_trace_on_boundary(face, &trace, SurfaceIntersectionOperand::First)
                .unwrap()
                .is_none()
        );
    }
    assert_eq!(model.face_area(face).unwrap(), Real::from(60));
}

#[test]
/// Reject a spatial Bézier arch with a straight boundary pcurve, then admit the true boundary line.
fn boundary_endpoint_agreement_does_not_certify_a_forged_spatial_image() {
    let (model, face) = fixture();
    let original = model.to_json().unwrap();
    let pcurve = Curve2::try_from(
        LineSeg2::try_new(
            CurvePoint2::new(0.into(), 0.into()),
            CurvePoint2::new(8.into(), 0.into()),
        )
        .unwrap(),
    )
    .unwrap();
    let forged = SurfaceIntersectionCurve::from_exact_pcurves(
        Curve3::rational_bezier(
            vec![p(0, 0, 0), p(4, 0, 1), p(8, 0, 0)],
            vec![Real::one(); 3],
        )
        .unwrap(),
        pcurve.clone(),
        pcurve,
    )
    .unwrap();
    assert!(matches!(
        model.split_face_by_surface_curves(face, &[forged], SurfaceIntersectionOperand::First),
        Err(TopologyEditError::Build(
            BuildError::UnsupportedEdgeUseAgreement { .. }
        ))
    ));
    assert_eq!(model.to_json().unwrap(), original);
    let valid = trace(&model, face, p(0, 0, 0), p(8, 0, 0));
    assert!(
        model
            .split_face_by_surface_curves(face, &[valid], SurfaceIntersectionOperand::First)
            .is_ok()
    );
}

/// A horizontal cut through a square hole must fail through every ordinary
/// cut API, even when both endpoints already have boundary vertex IDs.
#[test]
fn straight_crosscut_cannot_pass_through_a_hole() {
    let outer = path(&[(0, 0), (8, 0), (8, 3), (8, 8), (0, 8), (0, 3)]);
    let hole = path(&[(2, 2), (2, 4), (4, 4), (4, 2)]);
    let (model, face) =
        crate::construction::planar_face(&outer, &[hole], p(0, 0, 0), Vector3::x(), Vector3::y())
            .unwrap();
    let before = model.to_json().unwrap();
    let vertex = |x| {
        model
            .vertices()
            .find(|(_, v)| v.point().try_coordinates() == Some(&p(x, 3, 0)))
            .unwrap()
            .0
    };
    let line = Curve3::line(p(0, 3, 0), p(8, 3, 0)).unwrap();
    let retained = trace(&model, face, p(0, 3, 0), p(8, 3, 0));
    let operand = SurfaceIntersectionOperand::First;
    let chain = [
        trace(&model, face, p(0, 3, 0), p(5, 3, 0)),
        trace(&model, face, p(5, 3, 0), p(8, 3, 0)),
    ];
    for result in [
        model.split_face(face, vertex(0), vertex(8)).map(|_| ()),
        model.split_face_by_curve(face, &line).map(|_| ()),
        model.split_face_by_curves(face, &[line]).map(|_| ()),
        model
            .split_face_by_surface_curve(face, &retained, operand)
            .map(|_| ()),
        model
            .split_face_by_surface_curves(face, &[retained], operand)
            .map(|_| ()),
        model
            .split_face_by_surface_curve_chain(face, &chain, operand)
            .map(|_| ()),
    ] {
        assert!(
            matches!(result, Err(TopologyEditError::Validation(ref report))
            if report.errors().iter().any(|error| matches!(error, BuildError::IntersectingFaceWires { .. }))),
            "{result:?}"
        );
    }
    assert_eq!(model.to_json().unwrap(), before);
    let valid = Curve3::line(p(0, 6, 0), p(8, 6, 0)).unwrap();
    let (cut, details) = model.split_face_by_curve(face, &valid).unwrap();
    let mut areas = [
        cut.face_area(details.face.first_face).unwrap(),
        cut.face_area(details.face.second_face).unwrap(),
    ];
    if areas[0] == Real::from(44) {
        areas.swap(0, 1);
    }
    assert_eq!(areas, [Real::from(16), Real::from(44)]);
    let archive = cut.to_json().unwrap();
    let replay = crate::ImportedModel::from_json(&archive, &crate::ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(replay.to_json().unwrap(), archive);
}

/// The outer endpoints of a chord can lie on opposite arms of a U. Its
/// interior crosses both sides of the gap and cannot bound a material face.
#[test]
fn straight_crosscut_cannot_cross_a_concave_outer_wire() {
    let outer = path(&[
        (0, 0),
        (6, 0),
        (6, 6),
        (4, 6),
        (4, 2),
        (2, 2),
        (2, 6),
        (0, 6),
    ]);
    let (model, face) =
        crate::construction::planar_face(&outer, &[], p(0, 0, 0), Vector3::x(), Vector3::y())
            .unwrap();
    for (a, b) in [(0, 6), (6, 0)] {
        let cut = Curve3::line(p(a, 4, 0), p(b, 4, 0)).unwrap();
        let result = model.split_face_by_curve(face, &cut).map(|_| ());
        assert!(
            matches!(result, Err(TopologyEditError::Validation(ref report))
            if report.errors().iter().any(|error| matches!(error, BuildError::SelfIntersectingWire(_)))),
            "{result:?}"
        );
    }
}

/// A loop may enclose the hole's representative vertex while crossing the
/// rest of its boundary. Both single-curve and piecewise loops must reject it.
#[test]
fn enclosed_face_cannot_inherit_a_hole_crossing_its_outer_wire() {
    let (model, face) = fixture();
    let operand = SurfaceIntersectionOperand::First;
    let surface = model.surface(model.face(face).unwrap().surface()).unwrap();
    let circle = SurfaceIntersectionCurve::on_plane(
        Curve3::circle_arc(
            p(2, 3, 0),
            -Vector3::x(),
            -Vector3::y(),
            (Real::from(3) / Real::from(2)).unwrap(),
            Real::zero(),
            Real::tau(),
        )
        .unwrap(),
        surface,
    )
    .unwrap();
    let corners = [(1, 1), (3, 1), (3, 5), (1, 5)];
    let pieces = (0..4)
        .map(|i| {
            let (x, y) = corners[i];
            let (u, v) = corners[(i + 1) % 4];
            trace(&model, face, p(x, y, 0), p(u, v, 0))
        })
        .collect::<Vec<_>>();
    for result in [
        model
            .split_face_by_surface_curve(face, &circle, operand)
            .map(|_| ()),
        model
            .split_face_by_surface_curve_loop(face, &pieces, operand)
            .map(|_| ()),
        model
            .split_face_by_surface_curves(face, &pieces, operand)
            .map(|_| ()),
    ] {
        assert!(
            matches!(result, Err(TopologyEditError::Validation(ref report))
            if report.errors().iter().any(|error| matches!(error, BuildError::IntersectingFaceWires { .. }))),
            "{result:?}"
        );
    }
}

/// Refuse both collecting and ordering the two overlaps of a backwards
/// trace, then storing the proof and the assembled partition. No refusal
/// may turn a boundary proof into an ordinary cut.
#[test]
fn boundary_reservation_retry() {
    let (source, face) = fixture();
    let wire = source.face(face).unwrap().outer().unwrap();
    let edge = source
        .edge_use(source.wire(wire).unwrap().edge_uses()[0])
        .unwrap()
        .edge();
    let half = (Real::one() / Real::from(2)).unwrap();
    let (model, _) = source.split_edge(edge, half.clone().into()).unwrap();
    let original = model.to_json().unwrap();
    let trace = trace(&model, face, p(8, 0, 0), p(0, 0, 0));
    let run = || {
        model.split_face_by_surface_curves(
            face,
            std::slice::from_ref(&trace),
            SurfaceIntersectionOperand::First,
        )
    };
    use crate::reservation::with_refused_reservation;
    // The isolated image validator stages its carrier before collecting
    // the proved trace. Preserve the error from that temporary builder.
    assert_eq!(
        with_refused_reservation::<Curve3, _>(0, run).unwrap_err(),
        TopologyEditError::Build(BuildError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        )))
    );
    assert_eq!(model.to_json().unwrap(), original);
    for result in [
        with_refused_reservation::<ArenaBoundaryTraceOverlap, _>(0, run),
        with_refused_reservation::<ArenaBoundaryTraceOverlap, _>(1, run),
        with_refused_reservation::<Curve3, _>(1, run),
        with_refused_reservation::<ArenaFaceTracePartition, _>(0, run),
        with_refused_reservation::<ArenaFaceTracePartition, _>(1, run),
    ] {
        assert!(matches!(
            result,
            Err(TopologyEditError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        ));
        assert_eq!(model.to_json().unwrap(), original);
        let (unchanged, partition) = run().unwrap();
        assert_eq!(unchanged.to_json().unwrap(), original);
        assert!(partition.traces[0].splits.is_empty());
        let proof = partition.traces[0].boundary.as_ref().unwrap();
        let [first, second] = proof.overlaps.as_slice() else {
            panic!("two halves")
        };
        assert_eq!(first.trace_range.end(), &half);
        assert_eq!(second.trace_range.start(), &half);
        for overlap in &proof.overlaps {
            assert_eq!(overlap.boundary_range.start(), &Real::one());
            assert_eq!(overlap.boundary_range.end(), &Real::zero());
        }
    }
}

/// A counterclockwise cut above the sheet's existing hole. Positive weights
/// confine the quintic to 5 <= y <= 6 and preserve increasing x, so the new
/// outer wire follows the input even when the area integral is unavailable.
fn upper_loop(model: &ArenaModel, face: FaceId, curved: bool) -> Vec<SurfaceIntersectionCurve> {
    let mut pieces = vec![
        trace(model, face, p(1, 6, 0), p(6, 6, 0)),
        trace(model, face, p(6, 6, 0), p(6, 7, 0)),
        trace(model, face, p(6, 7, 0), p(1, 7, 0)),
        trace(model, face, p(1, 7, 0), p(1, 6, 0)),
    ];
    if curved {
        let bow = Curve3::rational_bezier(
            vec![
                p(1, 6, 0),
                p(2, 5, 0),
                p(3, 5, 0),
                p(4, 5, 0),
                p(5, 5, 0),
                p(6, 6, 0),
            ],
            [1, 2, 3, 4, 5, 1].map(Real::from).to_vec(),
        )
        .unwrap();
        let surface = model.surface(model.face(face).unwrap().surface()).unwrap();
        pieces[0] = SurfaceIntersectionCurve::on_plane(bow, surface).unwrap();
    }
    pieces
}

/// Observe the inner result separately from the enclosing budget receipt.
/// Exhaust the scope before the selected proof and allow an unbounded retry.
fn denied_proof<T>(proof: impl FnOnce() -> T) -> T {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
    let mut result = None;
    let receipt = with_budget(WorkBudget::ZERO, || {
        consume(WorkKind::RootRefinement, 1).unwrap_err();
        result = Some(proof());
    });
    assert!(receipt.result.is_err());
    result.unwrap()
}

/// A stopped integral, simple-loop proof or grid classification must keep
/// its own diagnostic even when another witness could settle the orientation.
#[test]
fn surface_loop_proof_retry() {
    use super::super::surface_loop::{
        surface_loop_orientation, winding_on_grid, winding_orientation,
    };
    use hypercurve::{CurveOperation2, ExactCurveError, UncertaintyReason};
    use std::cmp::Ordering;
    let (model, face) = fixture();
    for curved in [false, true] {
        let pieces = upper_loop(&model, face, curved);
        let path = CurvePath2::try_new(
            pieces
                .iter()
                .map(|piece| {
                    piece
                        .pcurve(SurfaceIntersectionOperand::First)
                        .materialize()
                        .unwrap()
                        .curve()
                        .clone()
                })
                .collect(),
        )
        .unwrap();
        let contour = path.boundary_loop().unwrap();
        let area = contour.signed_area().unwrap();
        assert_eq!(area, (!curved).then(|| Real::from(5)));
        let failed = if curved {
            denied_proof(|| surface_loop_orientation(&path, Ok(None)))
        } else {
            surface_loop_orientation(&path, denied_proof(|| contour.signed_area()))
        };
        let (operation, family) = if curved {
            (
                CurveOperation2::Construction,
                Some(CurveFamily2::RationalBezier),
            )
        } else {
            (CurveOperation2::Evaluation, None)
        };
        assert!(
            matches!(&failed, Err(TopologyEditError::Geometry(GeometryError::PlanarCurve(
            ExactCurveError::Blocked(blocker)))) if blocker.operation() == operation &&
            blocker.family() == family && blocker.reason() == UncertaintyReason::BudgetExhausted),
            "{failed:?}"
        );
        assert_eq!(
            surface_loop_orientation(&path, Ok(area)),
            Ok(Ordering::Greater)
        );
        assert_eq!(winding_orientation(&path), Ok(Ordering::Greater));
        let grid = || winding_on_grid(&path, [1, if curved { 5 } else { 6 }, 6, 7].map(Real::from));
        let stopped = denied_proof(grid);
        assert!(
            matches!(&stopped, Err(TopologyEditError::Geometry(GeometryError::PlanarCurve(
            ExactCurveError::Blocked(blocker)))) if blocker.operation() == CurveOperation2::Classification &&
            blocker.family().is_none() && blocker.reason() == UncertaintyReason::BudgetExhausted),
            "{stopped:?}"
        );
        assert_eq!(grid(), Ok(Ordering::Greater));
    }
}

/// Reversing every piece switches which use of each edge bounds the enclosed
/// face. The original square hole remains outside both versions of the cut.
#[test]
fn surface_loop_reversal_keeps_hole_ownership() {
    let (model, face) = fixture();
    let hole = model.face(face).unwrap().inner()[0];
    let original = model.to_json().unwrap();
    for curved in [false, true] {
        let mut pieces = upper_loop(&model, face, curved);
        for direction in [Direction::Forward, Direction::Reversed] {
            if direction == Direction::Reversed {
                pieces.reverse();
                for piece in &mut pieces {
                    *piece = piece.reversed().unwrap();
                }
            }
            let (cut, split) = model
                .split_face_by_surface_curve_loop(face, &pieces, SurfaceIntersectionOperand::First)
                .unwrap();
            assert_eq!(split.first_face, face);
            assert_eq!(cut.face(face).unwrap().inner(), &[hole, split.first_wire]);
            let enclosed = cut.face(split.second_face).unwrap();
            assert_eq!(enclosed.outer(), Some(split.second_wire));
            assert!(enclosed.inner().is_empty());
            for wire in [split.first_wire, split.second_wire] {
                let uses = cut.wire(wire).unwrap().edge_uses();
                assert_eq!(uses.len(), 4);
                for id in uses {
                    let edge_use = cut.edge_use(*id).unwrap();
                    assert_eq!(edge_use.direction() == direction, wire == split.second_wire);
                    assert!(split.edges.contains(&edge_use.edge()));
                }
            }
            assert_eq!(model.to_json().unwrap(), original);
        }
    }
}

/// Denying temporary storage during chain orientation, UV preparation,
/// hole assignment or wire staging cannot change the original sheet.
/// A clean retry must still create both faces and all four shared edges.
#[test]
fn surface_loop_reservation_retry() {
    use crate::reservation::with_refused_reservation;
    let (model, face) = fixture();
    let pieces = upper_loop(&model, face, false);
    let original = model.to_json().unwrap();
    let split =
        || model.split_face_by_surface_curve_loop(face, &pieces, SurfaceIntersectionOperand::First);
    let check = |failure| {
        assert_eq!(
            failure,
            TopologyEditError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        );
        assert_eq!(model.to_json().unwrap(), original);
        let (cut, result) = split().unwrap();
        assert_eq!(result.edges.len(), 4);
        assert_eq!(cut.face(face).unwrap().inner().len(), 2);
        assert!(cut.face(result.second_face).unwrap().inner().is_empty());
    };
    check(with_refused_reservation::<SurfaceIntersectionCurve, _>(0, split).unwrap_err());
    check(with_refused_reservation::<(GeometricPoint3, GeometricPoint3), _>(0, split).unwrap_err());
    check(
        with_refused_reservation::<(Curve3, Pcurve, ParameterCorrespondence, bool), _>(0, split)
            .unwrap_err(),
    );
    check(with_refused_reservation::<Curve2, _>(0, split).unwrap_err());
    check(with_refused_reservation::<WireId, _>(0, split).unwrap_err());
    check(with_refused_reservation::<VertexId, _>(0, split).unwrap_err());
    check(with_refused_reservation::<EdgeId, _>(0, split).unwrap_err());
    for skip in 0..2 {
        check(with_refused_reservation::<EdgeUseId, _>(skip, split).unwrap_err());
    }
}

/// An open chain stages both outer-boundary attachments before copying
/// its interior junction. A refused copy must discard both attachments.
#[test]
fn surface_chain_junction_retry() {
    let (model, face) = fixture();
    let original = model.to_json().unwrap();
    let pieces = [
        trace(&model, face, p(0, 6, 0), p(4, 7, 0)),
        trace(&model, face, p(8, 6, 0), p(4, 7, 0)),
    ];
    let run = || {
        model.split_face_by_surface_curve_chain(face, &pieces, SurfaceIntersectionOperand::First)
    };
    let failed = crate::reservation::with_refused_reservation::<GeometricPoint3, _>(0, run);
    assert!(matches!(
        failed,
        Err(TopologyEditError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        )))
    ));
    assert_eq!(model.to_json().unwrap(), original);
    let (cut, split) = run().unwrap();
    assert_eq!(split.edges.len(), 2);
    assert_eq!(
        cut.edge(split.edges[0]).unwrap().end(),
        cut.edge(split.edges[1]).unwrap().start()
    );
    assert_eq!(model.to_json().unwrap(), original);
}

/// A miss on one end must not consume an allocation failure at the
/// other. Check both orders on the two half cuts, then the valid full
/// cut, through line, retained-segment and two-piece chain routing.
#[test]
fn partition_endpoint_refusal_retry() {
    use crate::reservation::with_refused_reservation;
    let (model, face) = fixture();
    let original = model.to_json().unwrap();
    let operand = SurfaceIntersectionOperand::First;
    for (x, y) in [(0, 4), (4, 8), (0, 8)] {
        let a = p(x, 6, 0);
        let b = p(y, 6, 0);
        let traces = [trace(&model, face, a.clone(), b.clone())];
        let pieces = [
            trace(&model, face, a.clone(), p(3, 7, 0)),
            trace(&model, face, p(3, 7, 0), b.clone()),
        ];
        let line = Curve3::line(a, b).unwrap();
        let planar = || model.split_face_by_curves(face, std::slice::from_ref(&line));
        let retained = || model.split_face_by_surface_curves(face, &traces, operand);
        let chain = || model.split_face_by_surface_curves(face, &pieces, operand);
        let cases: [&dyn Fn() -> Result<_, TopologyEditError>; 3] = [&planar, &retained, &chain];
        for (i, run) in cases.into_iter().enumerate() {
            for skip in 0..2 {
                let failure = with_refused_reservation::<VertexId, _>(skip, run).unwrap_err();
                assert_eq!(
                    failure,
                    TopologyEditError::Geometry(GeometryError::Numeric(
                        hyperreal::Problem::Exhausted
                    )),
                    "x={x} y={y} entry={i} skip={skip}"
                );
                assert_eq!(model.to_json().unwrap(), original);
                if x == 4 || y == 4 {
                    assert!(
                        matches!(run(), Err(TopologyEditError::FaceSplitTraceNotInSingleRegion{face:f,segment:0,..}) if f == face)
                    );
                    continue;
                }
                let (cut, partition) = run().unwrap();
                let [a, b] = partition.faces.as_slice() else {
                    panic!("two descendants")
                };
                let area = cut.face_area(*a).unwrap();
                let other = cut.face_area(*b).unwrap();
                let upper = Real::from(if i == 2 { 12 } else { 16 });
                assert!(area == upper || other == upper);
                assert_eq!(&area + &other, Real::from(60));
                assert_eq!(partition.traces.len(), if i == 2 { 2 } else { 1 });
            }
        }
    }
}

/// Locate a corner and a strict edge interior. Check refusal while listing
/// edges, collecting a matched vertex or parameter, and retaining the
/// descendant. The cut must still isolate the eight-unit triangle on retry.
#[test]
fn partition_candidate_storage_retry() {
    use crate::reservation::with_refused_reservation;
    let (model, face) = fixture();
    let original = model.to_json().unwrap();
    let line = Curve3::line(p(0, 8, 0), p(8, 6, 0)).unwrap();
    let run = || model.split_face_by_curves(face, std::slice::from_ref(&line));
    let check = |failure| {
        assert_eq!(
            failure,
            TopologyEditError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        );
        assert_eq!(model.to_json().unwrap(), original);
        let (cut, partition) = run().unwrap();
        let [a, b] = partition.faces.as_slice() else {
            panic!("two descendants")
        };
        let areas = [cut.face_area(*a).unwrap(), cut.face_area(*b).unwrap()];
        assert!(areas.contains(&Real::from(8)) && areas.contains(&Real::from(52)));
        assert_eq!(
            cut.face(*a).unwrap().inner().len() + cut.face(*b).unwrap().inner().len(),
            1
        );
    };
    check(with_refused_reservation::<EdgeId, _>(0, run).unwrap_err());
    check(with_refused_reservation::<VertexId, _>(1, run).unwrap_err());
    check(with_refused_reservation::<(EdgeId, Parameter), _>(0, run).unwrap_err());
    check(with_refused_reservation::<(usize, FaceId), _>(0, run).unwrap_err());
}

/// Thread two square holes at their midlines. The third hole is a
/// parabola and its chord, entirely above the three horizontal bridges.
fn bridge_sheet() -> (ArenaModel, FaceId, [SurfaceIntersectionCurve; 3]) {
    let a = CurvePoint2::from_values(1, 6);
    let b = CurvePoint2::from_values(3, 6);
    let cap = CurvePath2::try_new(vec![
        Curve2::try_from(hypercurve::QuadraticBezier2::new(
            a.clone(),
            CurvePoint2::from_values(2, 8),
            b.clone(),
        ))
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(b, a).unwrap()).unwrap(),
    ])
    .unwrap();
    let (model, face) = crate::construction::planar_face(
        &path(&[(0, 0), (8, 0), (8, 8), (0, 8)]),
        &[
            path(&[(1, 3), (1, 5), (3, 5), (3, 3)]),
            path(&[(5, 3), (5, 5), (7, 5), (7, 3)]),
            cap,
        ],
        p(0, 0, 0),
        Vector3::x(),
        Vector3::y(),
    )
    .unwrap();
    let pieces = [(0, 1), (3, 5), (7, 8)].map(|(a, b)| trace(&model, face, p(a, 4, 0), p(b, 4, 0)));
    (model, face, pieces)
}

/// Compaction retires the second crossed wire and shifts the untouched
/// curved wire down one slot. The cap has width two and height one, so
/// it removes 4/3 from the upper half only. Check its apex after replay.
#[test]
fn bridge_preserves_uncrossed_bezier_hole() {
    let (source, face, mut pieces) = bridge_sheet();
    let original = source.to_json().unwrap();
    let holes = source.face(face).unwrap().inner();
    for reverse in [false, true] {
        if reverse {
            pieces.reverse();
            for piece in &mut pieces {
                *piece = piece.reversed().unwrap();
            }
        }
        let lines = pieces.clone().map(|piece| piece.curve().clone());
        for result in [
            source.split_face_by_curves(face, &lines),
            source.split_face_by_surface_curves(face, &pieces, SurfaceIntersectionOperand::First),
        ] {
            let (cut, partition) = result.unwrap();
            assert_eq!(partition.faces.len(), 2);
            assert_eq!(partition.traces.len(), 3);
            let json = cut.to_json().unwrap();
            let replay = crate::persistence::ImportedModel::from_json(
                &json,
                &crate::ArchiveLimits::default(),
            )
            .unwrap()
            .validate()
            .unwrap();
            assert_eq!(replay.to_json().unwrap(), json);
            for model in [&cut, &replay] {
                let upper = model.face_of_wire(holes[1]).unwrap();
                assert_eq!(model.face(upper).unwrap().inner(), &[holes[1]]);
                let lower = *partition.faces.iter().find(|id| **id != upper).unwrap();
                assert!(model.face(lower).unwrap().inner().is_empty());
                assert_eq!(model.face_area(lower).unwrap(), Real::from(28));
                assert_eq!(
                    model.face_area(upper).unwrap(),
                    (Real::from(80) / Real::from(3)).unwrap()
                );
                assert_eq!(
                    model.classify_point_on_face(upper, &p(2, 7, 0)).unwrap(),
                    Classification::Decided(ContourPointLocation::Boundary)
                );
            }
            // Split the reloaded upper half vertically, clear of the cap.
            let upper = replay.face_of_wire(holes[1]).unwrap();
            let line = Curve3::line(p(4, 4, 0), p(4, 8, 0)).unwrap();
            let (next, split) = replay.split_face_by_curve(upper, &line).unwrap();
            let owner = next.face_of_wire(holes[1]).unwrap();
            assert!([split.face.first_face, split.face.second_face].contains(&owner));
            assert_eq!(
                next.face_area(owner).unwrap(),
                (Real::from(38) / Real::from(3)).unwrap()
            );
        }
    }
    assert_eq!(source.to_json().unwrap(), original);
}

/// A refused endpoint search must not let either API skip the bridge
/// route. The original revision remains reusable after both failures.
#[test]
fn bridge_endpoint_reservation_retry() {
    use crate::reservation::with_refused_reservation;
    let (model, face) = fixture();
    let pieces = [
        trace(&model, face, p(0, 3, 0), p(2, 3, 0)),
        trace(&model, face, p(4, 3, 0), p(8, 3, 0)),
    ];
    let lines = pieces.clone().map(|piece| piece.curve().clone());
    let original = model.to_json().unwrap();
    let planar = || model.split_face_by_curves(face, &lines);
    let retained =
        || model.split_face_by_surface_curves(face, &pieces, SurfaceIntersectionOperand::First);
    let cases: [&dyn Fn() -> Result<_, TopologyEditError>; 2] = [&planar, &retained];
    for run in cases {
        for failure in [
            with_refused_reservation::<(WireId, VertexId), _>(0, run),
            with_refused_reservation::<(WireId, EdgeId), _>(0, run),
            with_refused_reservation::<(WireId, FaceSplitEndpointLocation), _>(0, run),
        ] {
            assert_eq!(
                failure.unwrap_err(),
                TopologyEditError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted))
            );
            assert_eq!(model.to_json().unwrap(), original);
        }
        let (cut, result) = run().unwrap();
        assert_eq!(result.faces.len(), 2);
        for id in result.faces {
            assert!(cut.face(id).unwrap().inner().is_empty());
        }
    }
}

/// Refuse each matching allocation in intermediate validation before
/// reaching the partition buffer. Every replay must report the single
/// numeric failure and leave the source revision unchanged.
fn check_replay_refusals<T, R>(
    model: &ArenaModel,
    skips: std::ops::Range<usize>,
    run: impl Fn() -> Result<R, TopologyEditError>,
) {
    let before = model.to_json().unwrap();
    for skip in skips {
        let result = crate::reservation::with_refused_reservation::<T, _>(skip, &run);
        let Err(TopologyEditError::Validation(report)) = result else {
            panic!("expected a replay failure at reservation {skip}");
        };
        assert_eq!(
            report.errors(),
            &[BuildError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            ))]
        );
        assert_eq!(model.to_json().unwrap(), before);
    }
}

/// Discard the staged subdivision if either incidence map, either
/// directed path, compaction, the shared edit or the last trace fails. A retry must share a single complete split.
#[test]
fn bridge_record_reservation_retry() {
    use crate::reservation::with_refused_reservation;
    let (model, face, pieces) = bridge_sheet();
    let original = model.to_json().unwrap();
    let run =
        || model.split_face_by_surface_curves(face, &pieces, SurfaceIntersectionOperand::First);
    let check = |failure| {
        assert_eq!(
            failure,
            TopologyEditError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        );
        assert_eq!(model.to_json().unwrap(), original);
    };
    check(with_refused_reservation::<(WireId, WireId), _>(0, run).unwrap_err());
    check(with_refused_reservation::<ArenaBoundaryBridgeFaceSplit, _>(0, run).unwrap_err());
    check(with_refused_reservation::<(WireId, Vec<usize>), _>(0, run).unwrap_err());
    check(with_refused_reservation::<(WireId, Vec<(usize, VertexId)>), _>(0, run).unwrap_err());
    check(with_refused_reservation::<((WireId, usize), usize), _>(0, run).unwrap_err());
    for skip in 0..2 {
        check(
            crate::reservation::with_refused_layout::<Option<EdgeUseId>, _>(Some(3), skip, run)
                .unwrap_err(),
        );
    }
    check(with_refused_reservation::<WireId, _>(0, run).unwrap_err());
    // Each of six subdivisions reserves the complete owner table once.
    // The next reservation still belongs to wire compaction.
    check_replay_refusals::<Option<WireId>, _>(&model, 0..6, run);
    check(with_refused_reservation::<Option<WireId>, _>(6, run).unwrap_err());
    // Subdivisions replay wire storage before compaction.
    check_replay_refusals::<Wire, _>(&model, 0..6, run);
    check(with_refused_reservation::<Wire, _>(6, run).unwrap_err());
    check(with_refused_reservation::<[EdgeUseId; 2], _>(0, run).unwrap_err());
    check(with_refused_reservation::<ArenaFaceTracePartition, _>(0, run).unwrap_err());
    // The replayed carriers precede the three bridge trace arrays.
    check_replay_refusals::<Curve3, _>(&model, 0..22, run);
    for skip in 22..25 {
        check(with_refused_reservation::<Curve3, _>(skip, run).unwrap_err());
    }
    check(with_refused_reservation::<ArenaSurfaceCurveFaceSplit, _>(2, run).unwrap_err());
    check(with_refused_reservation::<(ArenaModel, ArenaModel), _>(2, run).unwrap_err());
    // Six subdivisions copy shell members and commit wire owners.
    // The two-face replay also reserves its duplicate set and frontier.
    check_replay_refusals::<FaceId, _>(&model, 0..16, run);
    check(with_refused_reservation::<FaceId, _>(16, run).unwrap_err());
    let (cut, result) = run().unwrap();
    let json = cut.to_json().unwrap();
    assert_eq!(result.traces.len(), 3);
    let mut shared = None;
    for (index, trace) in result.traces.iter().enumerate() {
        let [ArenaSurfaceCurveFaceSplit::Bridge(piece)] = trace.splits.as_slice() else {
            panic!("one bridge per material interval");
        };
        assert_eq!(piece.bridge_index, index);
        assert!(triomphe::Arc::ptr_eq(
            shared.get_or_insert(&piece.face),
            &piece.face
        ));
        assert_eq!(piece.face.edges.len(), 3);
        assert_eq!(
            piece.face.wire_remap[model.face(face).unwrap().inner()[1].index()],
            None
        );
        let [(before, after)] = trace.snapshots.as_slice() else {
            panic!("one revision pair per bridge");
        };
        assert_eq!(before.to_json().unwrap(), original);
        assert_eq!(after.to_json().unwrap(), json);
    }
}

/// The segment y = 8 - x cuts the cap between its apex and left end
/// and leaves through the chord at (2, 6). Classifying the left end
/// alone cannot establish that either descendant owns the whole hole.
#[test]
fn bridge_crossing_a_bezier_hole_fails_validation() {
    let (source, face, mut pieces) = bridge_sheet();
    let original = source.to_json().unwrap();
    pieces[0] = trace(&source, face, p(0, 8, 0), p(3, 5, 0));
    let lines = pieces.map(|piece| piece.curve().clone());
    let result = source.split_face_by_curves(face, &lines);
    assert!(
        matches!(&result, Err(TopologyEditError::Validation(report)) if report.errors().iter().any(|error|matches!(error,BuildError::IntersectingFaceWires{..}))),
        "{result:?}"
    );
    assert_eq!(source.to_json().unwrap(), original);
}

/// Four plane sections form either an inscribed diamond, four two-piece
/// cuts with the same image, or a smaller diamond wholly inside the sheet.
/// Only the last is a hole and an enclosed face.
#[test]
fn retained_diamond_respects_rim_junctions() {
    let (source, face) = crate::construction::planar_face(
        &path(&[(0, 0), (8, 0), (8, 8), (0, 8)]),
        &[],
        p(0, 0, 0),
        Vector3::x(),
        Vector3::y(),
    )
    .unwrap();
    let original = source.to_json().unwrap();
    let plane = source
        .surface(source.face(face).unwrap().surface())
        .unwrap();
    let rim = [(4, 0), (8, 4), (4, 8), (0, 4)];
    let chain = [
        (4, 0),
        (6, 2),
        (8, 4),
        (6, 6),
        (4, 8),
        (2, 6),
        (0, 4),
        (2, 2),
    ];
    let inner = [(4, 2), (6, 4), (4, 6), (2, 4)];
    for points in [&rim[..], &chain[..], &inner[..]] {
        let enclosed = points == inner;
        let mut pieces = points
            .iter()
            .zip(points.iter().cycle().skip(1))
            .map(|(&(x, y), &(u, v))| {
                let line = Curve3::line(p(x, y, 0), p(u, v, 0)).unwrap();
                let wall = Surface::extrusion(line, Vector3::z()).unwrap();
                let crate::SurfaceSurfaceIntersection::Curve(piece) =
                    plane.intersect_surface(&wall).unwrap()
                else {
                    panic!("one bounded section per vertical wall")
                };
                *piece
            })
            .collect::<Vec<_>>();
        let mut previous = None;
        for reversed in [false, true] {
            if reversed {
                pieces.reverse();
                for piece in &mut pieces {
                    *piece = piece.reversed().unwrap();
                }
            }
            let (cut, partition) = source
                .split_face_by_surface_curves(face, &pieces, SurfaceIntersectionOperand::First)
                .unwrap();
            assert_eq!(partition.faces.len(), if enclosed { 2 } else { 5 });
            assert_eq!(partition.traces.len(), points.len());
            for trace in partition.traces {
                let [split] = trace.splits.as_slice() else {
                    panic!("one edit for each trace")
                };
                if enclosed {
                    assert!(matches!(split, ArenaSurfaceCurveFaceSplit::LoopMember(_)));
                } else if points == chain {
                    assert!(matches!(split, ArenaSurfaceCurveFaceSplit::ChainMember(_)));
                } else {
                    assert!(matches!(split, ArenaSurfaceCurveFaceSplit::Open(_)));
                }
            }
            let json = cut.to_json().unwrap();
            assert_eq!(previous.get_or_insert_with(|| json.clone()), &json);
            let replay = crate::persistence::ImportedModel::from_json(
                &json,
                &crate::ArchiveLimits::default(),
            )
            .unwrap()
            .validate()
            .unwrap();
            assert_eq!(replay.to_json().unwrap(), json);
            let center = partition
                .faces
                .iter()
                .copied()
                .find(|id| {
                    replay.classify_point_on_face(*id, &p(4, 4, 0)).unwrap()
                        == Classification::Decided(ContourPointLocation::Inside)
                })
                .unwrap();
            for id in partition.faces {
                let area = if enclosed {
                    if id == center { 8 } else { 56 }
                } else if id == center {
                    32
                } else {
                    8
                };
                assert_eq!(replay.face_area(id).unwrap(), Real::from(area));
                assert_eq!(
                    replay.face(id).unwrap().inner().len(),
                    usize::from(enclosed && id != center)
                );
            }
        }
    }
    assert_eq!(source.to_json().unwrap(), original);
}

/// Lift the segment endpoints to exact lines for the square network tests.
fn check_cut_network(lines: &[[(i32, i32); 2]], regions: &[(i32, i32, i32)]) {
    let curves = lines
        .iter()
        .map(|&[(x, y), (u, v)]| Curve3::line(p(x, y, 0), p(u, v, 0)).unwrap());
    check_curve_network(curves, regions);
}

/// Partition an eight-unit square in both trace orders. Check the line
/// entry point on straight networks. Match every shared edge to the
/// requested endpoints and each independent interior witness to
/// a different face with the expected area, including after archive replay.
fn check_curve_network(curves: impl IntoIterator<Item = Curve3>, regions: &[(i32, i32, i32)]) {
    let (source, face) = crate::construction::planar_face(
        &path(&[(0, 0), (8, 0), (8, 8), (0, 8)]),
        &[],
        p(0, 0, 0),
        Vector3::x(),
        Vector3::y(),
    )
    .unwrap();
    let original = source.to_json().unwrap();
    let plane = source
        .surface(source.face(face).unwrap().surface())
        .unwrap();
    let mut pieces = curves
        .into_iter()
        .map(|curve| SurfaceIntersectionCurve::on_plane(curve, plane).unwrap())
        .collect::<Vec<_>>();
    let mut previous = None;
    for reverse in [false, true] {
        if reverse {
            pieces.reverse();
            for piece in &mut pieces {
                *piece = piece.reversed().unwrap();
            }
        }
        let (cut, part) = source
            .split_face_by_surface_curves(face, &pieces, SurfaceIntersectionOperand::First)
            .unwrap();
        assert_eq!(part.faces.len(), regions.len());
        assert_eq!(part.traces.len(), pieces.len());
        let mut edges = Vec::new();
        for piece in &part.traces {
            let id = match piece.splits.as_slice() {
                [ArenaSurfaceCurveFaceSplit::Open(split)] => split.face.edge,
                [ArenaSurfaceCurveFaceSplit::ChainMember(member)] => {
                    member.chain.edges[member.chain_index]
                }
                _ => panic!("expected one open cut per trace"),
            };
            assert!(!edges.contains(&id));
            edges.push(id);
            let [a, b] = cut.uses_of_edge(id).unwrap() else {
                panic!("shared edge")
            };
            assert_ne!(
                cut.edge_use(*a).unwrap().direction(),
                cut.edge_use(*b).unwrap().direction()
            );
            let edge = cut.edge(id).unwrap();
            let requested = pieces[piece.source_index].curve();
            let ends = [requested.start().unwrap(), requested.end().unwrap()];
            for vertex in [edge.start(), edge.end()] {
                assert!(ends.contains(cut.vertex(vertex).unwrap().represented_point().unwrap()));
            }
        }
        if pieces.iter().all(|t| t.curve().kind() == Curve3Kind::Line) {
            let lines = pieces.iter().map(|t| t.curve().clone()).collect::<Vec<_>>();
            let (from_lines, details) = source.split_face_by_curves(face, &lines).unwrap();
            assert_eq!(from_lines.to_json().unwrap(), cut.to_json().unwrap());
            assert_eq!(details.faces, part.faces);
            for (a, b) in details.traces.iter().zip(&part.traces) {
                assert_eq!(a.source_index, b.source_index);
                assert_eq!(a.splits.len(), b.splits.len());
            }
            assert_eq!(details.traces.len(), part.traces.len());
        }
        let json = cut.to_json().unwrap();
        assert_eq!(previous.get_or_insert_with(|| json.clone()), &json);
        let replay =
            crate::persistence::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
        assert_eq!(replay.to_json().unwrap(), json);
        for model in [&cut, &replay] {
            let mut seen = Vec::new();
            for &(x, y, area) in regions {
                let mut owners = part.faces.iter().copied().filter(|id| {
                    model.classify_point_on_face(*id, &p(x, y, 0)).unwrap()
                        == Classification::Decided(ContourPointLocation::Inside)
                });
                let owner = owners.next().unwrap();
                assert!(owners.next().is_none());
                assert!(!seen.contains(&owner));
                seen.push(owner);
                assert!(model.face(owner).unwrap().inner().is_empty());
                assert_eq!(model.face_area(owner).unwrap(), Real::from(area));
            }
        }
    }
    assert_eq!(source.to_json().unwrap(), original);
}

/// Three paths between the same boundary points enclose two triangles.
/// The two interior bends identify different sides of the straight cut.
#[test]
fn shared_anchors_use_the_interior_chain_junction() {
    check_cut_network(
        &[
            [(0, 4), (4, 2)],
            [(4, 2), (8, 4)],
            [(0, 4), (4, 6)],
            [(4, 6), (8, 4)],
            [(0, 4), (8, 4)],
        ],
        &[(4, 1, 24), (4, 3, 8), (4, 5, 8), (4, 7, 24)],
    );
}

/// With no straight cut between the anchors, the first chain exposes
/// both anchors to the second. Its bend lies inside only one descendant.
#[test]
fn two_bent_paths_share_their_anchors() {
    check_cut_network(
        &[
            [(0, 4), (4, 2)],
            [(4, 2), (8, 4)],
            [(0, 4), (4, 6)],
            [(4, 6), (8, 4)],
        ],
        &[(4, 1, 24), (4, 4, 16), (4, 7, 24)],
    );
}

/// The left arm follows y = 4 + 6t(1-t) at x = 4t. The integral of
/// its rise adds four units to the lower face. The point (2, 5) would
/// belong to the upper left face if the arm were replaced by its chord.
#[test]
fn curved_arm_keeps_its_image_at_a_three_way_junction() {
    check_curve_network(
        [
            Curve3::rational_bezier(
                vec![p(0, 4, 0), p(2, 7, 0), p(4, 4, 0)],
                vec![Real::one(); 3],
            )
            .unwrap(),
            Curve3::line(p(4, 4, 0), p(8, 4, 0)).unwrap(),
            Curve3::line(p(4, 4, 0), p(4, 8, 0)).unwrap(),
        ],
        &[(2, 5, 36), (2, 7, 12), (6, 6, 16)],
    );
}

/// Four rays arriving at an interior point create four squares sharing
/// one vertex even when no two rays arrive as a single spanning trace.
#[test]
fn four_rays_share_a_partition_vertex() {
    check_cut_network(
        &[
            [(0, 4), (4, 4)],
            [(4, 4), (4, 0)],
            [(4, 4), (8, 4)],
            [(4, 8), (4, 4)],
        ],
        &[(2, 2, 16), (2, 6, 16), (6, 2, 16), (6, 6, 16)],
    );
}

/// Two three-way junctions give two full-height side strips and a
/// divided center strip. The horizontal piece ends on both new cuts.
#[test]
fn adjacent_three_way_partition_junctions() {
    check_cut_network(
        &[
            [(2, 0), (2, 4)],
            [(2, 4), (2, 8)],
            [(6, 0), (6, 4)],
            [(6, 4), (6, 8)],
            [(2, 4), (6, 4)],
        ],
        &[(1, 4, 16), (4, 2, 16), (4, 6, 16), (7, 4, 16)],
    );
}

/// The inner square meets four spokes. Its sides separate the four
/// trapezoids from the center and cannot be consumed as a detached loop.
#[test]
fn spokes_connect_an_interior_cycle_to_the_boundary() {
    check_cut_network(
        &[
            [(2, 2), (6, 2)],
            [(6, 2), (6, 6)],
            [(6, 6), (2, 6)],
            [(2, 6), (2, 2)],
            [(0, 0), (2, 2)],
            [(8, 0), (6, 2)],
            [(8, 8), (6, 6)],
            [(0, 8), (2, 6)],
        ],
        &[(4, 4, 16), (4, 1, 12), (7, 4, 12), (4, 7, 12), (1, 4, 12)],
    );
}

/// A dangling arm cannot publish the first complete cut alone. Extend it
/// to the top rim, then deny graph planning and the final snapshot.
/// The full T must remain available on retry.
#[test]
fn branch_plan_retry() {
    use crate::reservation::with_refused_reservation;
    let (model, face) = fixture();
    let original = model.to_json().unwrap();
    let mut pieces = [
        trace(&model, face, p(0, 6, 0), p(4, 6, 0)),
        trace(&model, face, p(4, 6, 0), p(8, 6, 0)),
        trace(&model, face, p(4, 6, 0), p(4, 7, 0)),
    ];
    let operand = SurfaceIntersectionOperand::First;
    assert!(matches!(
        model.split_face_by_surface_curves(face, &pieces, operand),
        Err(TopologyEditError::FaceSplitTraceNotInSingleRegion { .. })
    ));
    pieces[2] = trace(&model, face, p(4, 6, 0), p(4, 8, 0));
    let run = || model.split_face_by_surface_curves(face, &pieces, operand);
    let check = |failure| {
        assert_eq!(
            failure,
            TopologyEditError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        );
        assert_eq!(model.to_json().unwrap(), original);
    };
    check(with_refused_reservation::<OrderedSurfaceCurveTrace, _>(0, run).unwrap_err());
    check(with_refused_reservation::<[bool; 2], _>(0, run).unwrap_err());
    check(with_refused_reservation::<Option<usize>, _>(0, run).unwrap_err());
    check(with_refused_reservation::<Vec<usize>, _>(0, run).unwrap_err());
    check(with_refused_reservation::<ArenaFaceTracePartition, _>(0, run).unwrap_err());
    check(with_refused_reservation::<(ArenaModel, ArenaModel), _>(2, run).unwrap_err());
    let (cut, partition) = run().unwrap();
    assert_eq!(partition.traces.len(), 3);
    assert_eq!(partition.faces.len(), 3);
    let mut areas = partition
        .faces
        .iter()
        .map(|id| cut.face_area(*id).unwrap())
        .collect::<Vec<_>>();
    let bottom = areas.iter().position(|a| *a == Real::from(44)).unwrap();
    assert_eq!(cut.face(partition.faces[bottom]).unwrap().inner().len(), 1);
    areas.remove(bottom);
    assert_eq!(areas, [Real::from(8), Real::from(8)]);
}

/// Two crossing segments require a third trim parameter on the later
/// trace. A refused insertion or face list growth cannot lose a quadrant.
#[test]
fn crossing_trace_storage_retry() {
    use crate::reservation::with_refused_reservation;
    let (model, face) = fixture();
    let original = model.to_json().unwrap();
    let pieces = [
        trace(&model, face, p(0, 6, 0), p(8, 6, 0)),
        trace(&model, face, p(6, 0, 0), p(6, 8, 0)),
    ];
    let run =
        || model.split_face_by_surface_curves(face, &pieces, SurfaceIntersectionOperand::First);
    // Two single-face replays precede the staged shell list. The
    // connected pair is then replayed before descendant list growth.
    check_replay_refusals::<FaceId, _>(&model, 1..5, run);
    check_replay_refusals::<FaceId, _>(&model, 6..10, run);
    for failure in [
        with_refused_reservation::<Parameter, _>(2, run),
        with_refused_reservation::<FaceId, _>(5, run),
        with_refused_reservation::<FaceId, _>(10, run),
        with_refused_reservation::<ArenaSurfaceCurveFaceSplit, _>(1, run),
    ] {
        assert_eq!(
            failure.unwrap_err(),
            TopologyEditError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        );
        assert_eq!(model.to_json().unwrap(), original);
    }
    let (cut, partition) = run().unwrap();
    assert_eq!(partition.faces.len(), 4);
    assert_eq!(
        partition
            .traces
            .iter()
            .map(|t| t.splits.len())
            .sum::<usize>(),
        3
    );
    let areas = partition
        .faces
        .iter()
        .map(|id| cut.face_area(*id).unwrap())
        .collect::<Vec<_>>();
    assert!(areas.contains(&Real::from(32)));
    assert!(areas.contains(&Real::from(4)));
    assert_eq!(areas.iter().filter(|a| **a == Real::from(12)).count(), 2);
}

/// Reordering the planar cuts for a bridge must not renumber the
/// bad pair or the unattachable arm in an error. The covered rim is
/// present in the input even when it needs no topology edit.
#[test]
fn planar_bridge_errors_name_the_callers_lines() {
    let (model, face) = fixture();
    let before = model.to_json().unwrap();
    let line = |a, b| Curve3::line(a, b).unwrap();
    let right = line(p(8, 3, 0), p(4, 3, 0));
    let left = line(p(2, 3, 0), p(0, 3, 0));
    let rim = line(p(0, 0, 0), p(8, 0, 0));
    let short = line(p(5, 3, 0), p(6, 3, 0));
    let dangling = line(p(5, 6, 0), p(8, 6, 0));
    for reverse in [false, true] {
        let order = |mut lines: [Curve3; 4]| {
            if reverse {
                lines.reverse();
                for c in &mut lines {
                    *c = c.reversed().unwrap();
                }
            }
            lines
        };
        let overlap = order([right.clone(), rim.clone(), short.clone(), left.clone()]);
        let result = model.split_face_by_curves(face, &overlap);
        let (first, second) = if reverse { (3, 1) } else { (0, 2) };
        assert_eq!(
            result.unwrap_err(),
            TopologyEditError::OverlappingFaceSplitTraces { first, second }
        );
        let arms = order([dangling.clone(), right.clone(), rim.clone(), left.clone()]);
        let result = model.split_face_by_curves(face, &arms);
        let err = result.unwrap_err();
        let TopologyEditError::FaceSplitTraceNotInSingleRegion { trace, .. } = err else {
            panic!("{err:?}")
        };
        // Without a complete bridge cycle the first left bridge has no
        // second outer-boundary attachment.
        assert_eq!(trace, if reverse { 0 } else { 3 });
        let valid = [right.clone(), rim.clone(), left.clone()];
        let run = || model.split_face_by_curves(face, &valid);
        for err in [
            crate::reservation::with_refused_reservation::<SurfaceIntersectionCurve, _>(0, run),
            crate::reservation::with_refused_reservation::<(usize, LineSeg2), _>(0, run),
        ] {
            assert_eq!(
                err.unwrap_err(),
                TopologyEditError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted))
            );
            assert_eq!(model.to_json().unwrap(), before);
        }
        let (cut, part) = run().unwrap();
        assert_eq!(part.faces.len(), 2);
        assert_eq!(part.traces.len(), 3);
        let mut seen = [false; 3];
        for t in &part.traces {
            assert!(!std::mem::replace(&mut seen[t.source_index], true));
            if t.source_index == 1 {
                let proof = t.boundary.as_ref().unwrap();
                assert!(proof.source.same_snapshot(&model));
                assert_eq!(proof.overlaps.len(), 1);
                assert!(t.splits.is_empty());
            } else {
                assert!(matches!(
                    t.splits.as_slice(),
                    [ArenaSurfaceCurveFaceSplit::Bridge(_)]
                ));
                assert!(t.boundary.is_none());
            }
        }
        let areas = part
            .faces
            .iter()
            .map(|id| cut.face_area(*id).unwrap())
            .collect::<Vec<_>>();
        assert_eq!(areas.len(), 2);
        assert!(areas.contains(&Real::from(22)));
        assert!(areas.contains(&Real::from(38)));
        assert_eq!(model.to_json().unwrap(), before);
    }
}

/// A crossing requires growing the descendants and retaining two splits
/// for the later trace. Deny the scratch and publication buffers in turn.
#[test]
fn planar_crossing_storage_retry() {
    use crate::reservation::with_refused_reservation;
    let (model, face) = fixture();
    let before = model.to_json().unwrap();
    let curves = [
        Curve3::line(p(6, 0, 0), p(6, 8, 0)).unwrap(),
        Curve3::line(p(8, 6, 0), p(0, 6, 0)).unwrap(),
    ];
    let run = || model.split_face_by_curves(face, &curves);
    let check = |error| {
        assert_eq!(
            error,
            TopologyEditError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        );
        assert_eq!(model.to_json().unwrap(), before);
    };
    check(with_refused_reservation::<OrderedFaceSplitTrace, _>(0, run).unwrap_err());
    check(with_refused_reservation::<FaceId, _>(0, run).unwrap_err());
    check_replay_refusals::<FaceId, _>(&model, 1..5, run);
    check(with_refused_reservation::<FaceId, _>(5, run).unwrap_err());
    check_replay_refusals::<FaceId, _>(&model, 6..10, run);
    check(with_refused_reservation::<FaceId, _>(10, run).unwrap_err());
    check(with_refused_reservation::<(usize, LineSeg2), _>(0, run).unwrap_err());
    check(with_refused_reservation::<ArenaFaceTracePartition, _>(0, run).unwrap_err());
    // Three subdivisions between the first and second segment lists.
    check(with_refused_reservation::<Curve3, _>(0, run).unwrap_err());
    check_replay_refusals::<Curve3, _>(&model, 1..5, run);
    check(with_refused_reservation::<Curve3, _>(5, run).unwrap_err());
    check_replay_refusals::<Curve3, _>(&model, 6..9, run);
    check(with_refused_reservation::<Curve3, _>(9, run).unwrap_err());
    check(with_refused_reservation::<Real, _>(0, run).unwrap_err());
    check(with_refused_reservation::<ArenaSurfaceCurveFaceSplit, _>(1, run).unwrap_err());
    check(with_refused_reservation::<(ArenaModel, ArenaModel), _>(1, run).unwrap_err());
    let (cut, part) = run().unwrap();
    let [first, second] = part.traces.as_slice() else {
        panic!("two cuts")
    };
    assert_eq!((first.source_index, second.source_index), (1, 0));
    assert_eq!((first.splits.len(), second.splits.len()), (1, 2));
    assert_eq!((first.snapshots.len(), second.snapshots.len()), (1, 2));
    assert_eq!(part.faces.len(), 4);
    assert_eq!(second.segments[0].end().unwrap(), p(6, 6, 0));
    assert_eq!(second.segments[1].start().unwrap(), p(6, 6, 0));
    assert!(first.snapshots[0].0.same_snapshot(&model));
    assert!(second.snapshots[1].1.same_snapshot(&cut));
    assert_eq!(model.to_json().unwrap(), before);
}

/// Plane projection must not manufacture a junction by flattening
/// a lifted vertex. Overlaps between two fully covered traces still
/// count against the planar line API's distinct-cut requirement.
#[test]
fn planar_network_rejects_lifted_and_overlapping_inputs() {
    let (model, face) = fixture();
    let original = model.to_json().unwrap();
    let lifted = [
        Curve3::line(p(4, 6, 1), p(8, 6, 0)).unwrap(),
        Curve3::line(p(0, 6, 0), p(4, 6, 1)).unwrap(),
    ];
    assert!(matches!(
        model.split_face_by_curves(face, &lifted),
        Err(TopologyEditError::FaceSplitTraceNotInSingleRegion { trace: 1, .. })
    ));
    let lines = [
        Curve3::line(p(4, 3, 0), p(8, 3, 0)).unwrap(),
        Curve3::line(p(0, 0, 0), p(8, 0, 0)).unwrap(),
        Curve3::line(p(0, 3, 0), p(2, 3, 0)).unwrap(),
        Curve3::line(p(2, 0, 0), p(5, 0, 0)).unwrap(),
    ];
    let result = model.split_face_by_curves(face, &lines);
    assert!(matches!(
        result,
        Err(TopologyEditError::OverlappingFaceSplitTraces {
            first: 1,
            second: 3
        })
    ));
    assert_eq!(model.to_json().unwrap(), original);
}

/// A square with opposite corners available for a chord. No boundary
/// subdivision should allocate records before the chord itself.
fn square_diagonal() -> (ArenaModel, FaceId, Curve3) {
    let (model, face) = crate::construction::planar_face(
        &path(&[(0, 0), (8, 0), (8, 8), (0, 8)]),
        &[],
        p(0, 0, 0),
        Vector3::x(),
        Vector3::y(),
    )
    .unwrap();
    (model, face, Curve3::line(p(0, 0, 0), p(8, 8, 0)).unwrap())
}

/// Only validation builds the new contour cache. A refused cache must
/// give one exhaustion finding and leave the original sheet unchanged.
#[test]
fn split_cache_growth_retry() {
    let (model, face, chord) = square_diagonal();
    let before = model.to_json().unwrap();
    let run = || model.split_face_by_curve(face, &chord);
    let failure =
        crate::reservation::with_refused_layout::<OnceLock<Vec<Contour2>>, _>(Some(2), 0, run);
    let TopologyEditError::Validation(report) = failure.unwrap_err() else {
        panic!("expected cache storage failure during replay")
    };
    assert_eq!(
        report.errors(),
        &[BuildError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        ))]
    );
    assert_eq!(model.to_json().unwrap(), before);
    let (cut, split) = run().unwrap();
    assert_eq!(cut.uses_of_edge(split.face.edge).unwrap().len(), 2);
    for id in [split.face.first_face, split.face.second_face] {
        assert_eq!(cut.face_area(id).unwrap(), Real::from(32));
    }
}

/// A single closed trace separates two existing holes. Stage the
/// first hole inside and the second outside the loop in both traversals.
/// The original exterior must be checked again with its new inner wire.
#[test]
fn closed_cut_separates_existing_holes() {
    let (model, face) = crate::construction::planar_face(
        &path(&[(-10, -10), (10, -10), (10, 10), (-10, 10)]),
        &[
            path(&[(-1, -1), (-1, 1), (1, 1), (1, -1)]),
            path(&[(7, 7), (7, 9), (9, 9), (9, 7)]),
        ],
        p(0, 0, 0),
        Vector3::x(),
        Vector3::y(),
    )
    .unwrap();
    let source = model.face(face).unwrap();
    let surface = model.surface(source.surface()).unwrap();
    let curve = Curve3::rational_bezier(
        vec![
            p(0, -4, 0),
            p(6, -4, 0),
            p(6, 4, 0),
            p(0, 4, 0),
            p(-6, 4, 0),
            p(-6, -4, 0),
            p(0, -4, 0),
        ],
        vec![Real::one(); 7],
    )
    .unwrap();
    let trace = SurfaceIntersectionCurve::on_plane(curve, surface).unwrap();
    let original = model.to_json().unwrap();
    for section in [&trace, &trace.reversed().unwrap()] {
        let run =
            || model.split_face_by_surface_curve(face, section, SurfaceIntersectionOperand::First);
        for skip in 0..2 {
            assert!(matches!(
                crate::reservation::with_refused_reservation::<WireId, _>(skip, run),
                Err(TopologyEditError::Geometry(GeometryError::Numeric(
                    hyperreal::Problem::Exhausted
                )))
            ));
            assert_eq!(model.to_json().unwrap(), original);
        }
        let (cut, split) = run().unwrap();
        let details = split.closed().unwrap();
        assert_eq!(
            cut.face(face).unwrap().inner(),
            &[source.inner()[1], details.first_wire]
        );
        assert_eq!(
            cut.face(details.second_face).unwrap().inner(),
            &[source.inner()[0]]
        );
        assert_eq!(
            cut.face(details.second_face).unwrap().outer(),
            Some(details.second_wire)
        );
        let text = cut.to_json().unwrap();
        let cold =
            crate::persistence::ImportedModel::from_json(&text, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
        assert_eq!(cold.to_json().unwrap(), text);
        assert!(
            real_values_equal(
                &(cold.face_area(face).unwrap() + cold.face_area(details.second_face).unwrap()),
                &Real::from(392)
            )
            .unwrap()
        );
    }
}

/// Refuse each new path and record table before replay. An unsuccessful
/// open cut must leave the same corners available for an exact retry.
#[test]
fn open_cut_storage_retry() {
    use crate::reservation::with_refused_layout;
    let (model, face, chord) = square_diagonal();
    let before = model.to_json().unwrap();
    let run = || model.split_face_by_curve(face, &chord);
    for failed in [
        with_refused_layout::<EdgeUseId, _>(Some(3), 0, run),
        with_refused_layout::<EdgeUseId, _>(Some(3), 1, run),
        with_refused_layout::<Vertex, _>(Some(4), 0, run),
        with_refused_layout::<Curve3, _>(Some(5), 0, run),
        with_refused_layout::<Pcurve, _>(Some(6), 0, run),
        with_refused_layout::<Edge, _>(Some(5), 0, run),
        with_refused_layout::<EdgeUse, _>(Some(6), 0, run),
        with_refused_layout::<EdgeId, _>(Some(1), 0, run),
        with_refused_layout::<Wire, _>(Some(2), 0, run),
        with_refused_layout::<Face, _>(Some(2), 0, run),
        with_refused_layout::<Shell, _>(Some(1), 0, run),
        with_refused_layout::<FaceId, _>(Some(2), 0, run),
    ] {
        assert_eq!(
            failed.unwrap_err(),
            TopologyEditError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        );
        assert_eq!(model.to_json().unwrap(), before);
    }
    let (cut, details) = run().unwrap();
    let first = cut.wire(details.face.first_wire).unwrap();
    let second = cut.wire(details.face.second_wire).unwrap();
    assert_eq!(first.edge_uses().last(), Some(&details.face.edge_uses[0]));
    assert_eq!(second.edge_uses().last(), Some(&details.face.edge_uses[1]));
    assert_eq!(
        cut.revalidated().unwrap().to_json().unwrap(),
        cut.to_json().unwrap()
    );
}
