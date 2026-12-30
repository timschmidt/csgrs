//! Public ownership regressions for staged keys, immutable revision references,
//! edits and the revisions retained by derived results.

// Rustdoc follows the fixture builder through nested geometry for auto traits.
#![cfg_attr(doc, recursion_limit = "256")]

use hyperbrep::*;
use hypercurve::{Curve2, CurvePath2, LineSeg2, Point2 as CurvePoint2};

/// Embed integer fixture coordinates exactly.
fn point(x: i32, y: i32, z: i32) -> Point3 {
    Point3::new(Real::from(x), Real::from(y), Real::from(z))
}

/// Two components prepared in one builder scope, a triangular sheet and a solid
/// unit sphere. Keys remain available to check resolution after publication.
struct Staged {
    /// Builder that issued every key in this fixture.
    builder: ModelBuilder,
    /// Three counterclockwise triangle corners at z=0.
    vertices: Vec<VertexKey>,
    /// Spatial segments in boundary order.
    curves: Vec<Curve3Key>,
    /// Matching directed planar chart segments.
    pcurves: Vec<PcurveKey>,
    /// Unit-domain edges joining successive triangle corners.
    edges: Vec<EdgeKey>,
    /// Forward traversals with identity parameter correspondences.
    uses: Vec<EdgeUseKey>,
    /// World xy support of the sheet.
    plane: SurfaceKey,
    /// Closed outer triangle wire.
    wire: WireKey,
    /// The trimmed triangular face.
    face: FaceKey,
    /// The sheet shell containing the triangle.
    shell: ShellKey,
    /// The sphere solid with its own closed shell.
    solid: SolidKey,
}

/// Stage a fresh copy of both components so that independently constructed
/// fixtures have equal geometry and distinct construction scopes.
fn staged() -> Staged {
    let mut builder = ModelBuilder::new();
    let points = [point(0, 0, 0), point(2, 0, 0), point(0, 2, 0)];
    let vertices = points
        .iter()
        .cloned()
        .map(|p| builder.vertex((p).into()).unwrap())
        .collect::<Vec<_>>();
    let mut curves = Vec::new();
    let mut pcurves = Vec::new();
    let mut edges = Vec::new();
    let mut uses = Vec::new();
    for i in 0..3 {
        let next = (i + 1) % 3;
        let curve = builder
            .curve(Curve3::line(points[i].clone(), points[next].clone()).unwrap())
            .unwrap();
        let edge = builder
            .edge(
                &vertices[i],
                &vertices[next],
                &curve,
                (ParameterDomain::unit()).into(),
            )
            .unwrap();
        let line = LineSeg2::try_new(
            CurvePoint2::new(points[i].x.clone(), points[i].y.clone()),
            CurvePoint2::new(points[next].x.clone(), points[next].y.clone()),
        )
        .unwrap();
        let pcurve = builder
            .pcurve(Pcurve::new(Curve2::try_from(line).unwrap()))
            .unwrap();
        let edge_use = builder
            .edge_use(
                &edge,
                Direction::Forward,
                &pcurve,
                ParameterCorrespondence::identity(),
            )
            .unwrap();
        curves.push(curve);
        pcurves.push(pcurve);
        edges.push(edge);
        uses.push(edge_use);
    }
    let wire = builder.wire(&uses).unwrap();
    let plane = builder
        .surface(Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap())
        .unwrap();
    let face = builder
        .face(&plane, Orientation::Forward, &wire, &[])
        .unwrap();
    let shell = builder.shell(std::slice::from_ref(&face)).unwrap();
    let sphere = builder
        .surface(
            Surface::sphere(
                point(0, 0, 5),
                Vector3::x(),
                Vector3::y(),
                Vector3::z(),
                Real::one(),
            )
            .unwrap(),
        )
        .unwrap();
    let sphere_face = builder.whole_face(&sphere, Orientation::Forward).unwrap();
    let sphere_shell = builder.shell(&[sphere_face]).unwrap();
    let solid = builder.solid(&sphere_shell, &[]).unwrap();
    Staged {
        builder,
        vertices,
        curves,
        pcurves,
        edges,
        uses,
        plane,
        wire,
        face,
        shell,
        solid,
    }
}

/// Require the builder to identify the offending key family.
fn foreign<T: std::fmt::Debug>(result: Result<T, BuildError>, kind: EntityKind) {
    assert_eq!(
        result.unwrap_err(),
        BuildError::Reference(GeometryReferenceError::ForeignBuilder { kind })
    );
}

#[test]
/// Mix keys from two builders, then publish the original entities and verify
/// their counts, adjacency and typed lookup.
fn all_builder_reference_inputs_reject_foreign_keys_before_mutation() {
    let mut own = staged();
    let other = staged();
    for (edge, pcurve, surface, kind) in [
        (
            &other.edges[0],
            &own.pcurves[0],
            &own.plane,
            EntityKind::Edge,
        ),
        (
            &own.edges[0],
            &other.pcurves[0],
            &own.plane,
            EntityKind::Pcurve,
        ),
        (
            &own.edges[0],
            &own.pcurves[0],
            &other.plane,
            EntityKind::Surface,
        ),
    ] {
        foreign(
            own.builder.validate_edge_image(
                edge,
                Direction::Forward,
                pcurve,
                ParameterCorrespondence::identity(),
                surface,
            ),
            kind,
        );
    }
    assert!(matches!(
        own.builder.validate_edge_image(
            &own.edges[0],
            Direction::Forward,
            &own.pcurves[1],
            ParameterCorrespondence::identity(),
            &own.plane,
        ),
        Err(BuildError::EdgeUseImageMismatch {
            endpoint: Endpoint::Start
        })
    ));
    for _ in 0..3 {
        own.builder
            .validate_edge_image(
                &own.edges[0],
                Direction::Forward,
                &own.pcurves[0],
                ParameterCorrespondence::identity(),
                &own.plane,
            )
            .unwrap();
    }
    foreign(
        own.builder.edge(
            &other.vertices[0],
            &own.vertices[1],
            &own.curves[0],
            (ParameterDomain::unit()).into(),
        ),
        EntityKind::Vertex,
    );
    foreign(
        own.builder.edge(
            &own.vertices[0],
            &other.vertices[1],
            &own.curves[0],
            (ParameterDomain::unit()).into(),
        ),
        EntityKind::Vertex,
    );
    foreign(
        own.builder.edge(
            &own.vertices[0],
            &own.vertices[1],
            &other.curves[0],
            (ParameterDomain::unit()).into(),
        ),
        EntityKind::Curve3,
    );
    foreign(
        own.builder.edge_use(
            &other.edges[0],
            Direction::Forward,
            &own.pcurves[0],
            ParameterCorrespondence::identity(),
        ),
        EntityKind::Edge,
    );
    foreign(
        own.builder.edge_use(
            &own.edges[0],
            Direction::Forward,
            &other.pcurves[0],
            ParameterCorrespondence::identity(),
        ),
        EntityKind::Pcurve,
    );
    foreign(own.builder.wire(&other.uses), EntityKind::EdgeUse);
    foreign(
        own.builder
            .face(&other.plane, Orientation::Forward, &own.wire, &[]),
        EntityKind::Surface,
    );
    foreign(
        own.builder
            .face(&own.plane, Orientation::Forward, &other.wire, &[]),
        EntityKind::Wire,
    );
    foreign(
        own.builder.face(
            &own.plane,
            Orientation::Forward,
            &own.wire,
            std::slice::from_ref(&other.wire),
        ),
        EntityKind::Wire,
    );
    foreign(
        own.builder.whole_face(&other.plane, Orientation::Forward),
        EntityKind::Surface,
    );
    foreign(
        own.builder.shell(std::slice::from_ref(&other.face)),
        EntityKind::Face,
    );
    foreign(own.builder.solid(&other.shell, &[]), EntityKind::Shell);
    foreign(
        own.builder
            .solid(&own.shell, std::slice::from_ref(&other.shell)),
        EntityKind::Shell,
    );
    let model = own.builder.finish().unwrap();
    assert_eq!(model.counts().vertices, 3);
    assert_eq!(model.counts().curves, 3);
    assert_eq!(model.counts().pcurves, 3);
    assert_eq!(model.counts().surfaces, 2);
    assert_eq!(model.counts().wires, 1);
    assert_eq!(model.counts().edges, 3);
    assert_eq!(model.counts().edge_uses, 3);
    assert_eq!(model.counts().faces, 2);
    assert_eq!(model.counts().shells, 2);
    assert_eq!(model.counts().solids, 1);
    // Every published key resolves to the expected entity; traversal retains owner.
    let surface = model.surface(&own.plane).unwrap();
    let wire = model.wire(&own.wire).unwrap();
    let face = model.face(&own.face).unwrap();
    let shell = model.shell(&own.shell).unwrap();
    let solid = model.solid(&own.solid).unwrap();
    for i in 0..3 {
        let vertex = model.vertex(&own.vertices[i]).unwrap();
        let edge = model.edge(&own.edges[i]).unwrap();
        let edge_use = model.edge_use(&own.uses[i]).unwrap();
        assert_eq!(edge.start(), vertex);
        assert_eq!(
            edge.end(),
            model.vertex(&own.vertices[(i + 1) % 3]).unwrap()
        );
        assert_eq!(edge.curve(), model.curve(&own.curves[i]).unwrap());
        assert_eq!(edge_use.edge(), edge);
        assert_eq!(edge_use.pcurve(), model.pcurve(&own.pcurves[i]).unwrap());
        assert_eq!(edge_use.wire(), wire);
        assert_eq!(vertex.edges().len(), 2);
        assert!(vertex.edges().all(|e| e.model().same_revision(&model)));
    }
    assert_eq!(face.surface(), surface);
    assert_eq!(wire.face(), face);
    assert_eq!(face.shell(), shell);
    assert_eq!(solid.outer().solid(), Some(solid));
    assert!(matches!(
        model.vertex(&other.vertices[0]),
        Err(GeometryReferenceError::ForeignModel {
            kind: EntityKind::Vertex
        })
    ));
}

#[test]
/// Compare equality, hashing and edit acceptance across a clone, an identity
/// transform, an archive replay and a committed revision.
fn cloned_models_share_identity_but_transformed_decoded_and_committed_models_do_not() {
    let staged = staged();
    let model = staged.builder.finish().unwrap();
    let vertex = model.vertex(&staged.vertices[0]).unwrap();
    let clone = model.clone();
    assert_eq!(clone.vertex(&staged.vertices[0]).unwrap(), vertex);
    let transformed = model.transformed(&Matrix4::identity()).unwrap();
    let decoded = RawModel::from_json(
        &model.to_json().unwrap(),
        &hyperbrep::ArchiveLimits::default(),
    )
    .unwrap()
    .validate()
    .unwrap();
    let committed = model.edit().commit().unwrap();
    for independent in [&transformed, &decoded, &committed] {
        assert!(!independent.same_revision(&model));
        assert_ne!(independent.vertices().next().unwrap(), vertex);
        assert!(matches!(
            independent.vertex(&staged.vertices[0]),
            Err(GeometryReferenceError::ForeignModel { .. })
        ));
        let mut edit = independent.edit();
        assert!(matches!(
            edit.replace_vertex(vertex, (point(7, 8, 9)).into()),
            Err(EditError::Reference(GeometryReferenceError::ForeignModel {
                kind: EntityKind::Vertex
            }))
        ));
        assert_eq!(
            edit.commit().unwrap().to_json().unwrap(),
            independent.to_json().unwrap()
        );
    }
    // Hashing follows the same revision identity as equality.
    #[allow(
        clippy::mutable_key_type,
        reason = "Entity hashes use only the immutable arena address and slot, never cached geometry"
    )]
    let mut identities = std::collections::HashSet::new();
    assert!(identities.insert(vertex));
    assert!(!identities.insert(clone.vertices().next().unwrap()));
    assert!(identities.insert(decoded.vertices().next().unwrap()));
    assert_eq!(identities.len(), 2);
}

#[test]
/// Substitute foreign entities into edit operations and compare the committed
/// archive with the original after valid identity edits.
fn every_transaction_relation_checks_ownership_before_staging() {
    let model = staged().builder.finish().unwrap();
    let other = staged().builder.finish().unwrap();
    let vertex = model.vertices().next().unwrap();
    let curve = model.curves().next().unwrap();
    let pcurve = model.pcurves().next().unwrap();
    let surface = model.surfaces().next().unwrap();
    let edge = model.edges().next().unwrap();
    let edge_use = model.edge_uses().next().unwrap();
    let wire = model.wires().next().unwrap();
    let face = model.faces().next().unwrap();
    let shell = model.shells().next().unwrap();
    let solid = model.solids().next().unwrap();
    let foreign_vertex = other.vertices().next().unwrap();
    let foreign_curve = other.curves().next().unwrap();
    let foreign_pcurve = other.pcurves().next().unwrap();
    let foreign_surface = other.surfaces().next().unwrap();
    let foreign_edge = other.edges().next().unwrap();
    let foreign_use = other.edge_uses().next().unwrap();
    let foreign_wire = other.wires().next().unwrap();
    let foreign_face = other.faces().next().unwrap();
    let foreign_shell = other.shells().next().unwrap();
    let foreign_solid = other.solids().next().unwrap();
    let before = model.to_json().unwrap();
    let mut edit = model.edit();
    /// Expect a foreign-model error for this staged edit.
    macro_rules! foreign {
        ($operation:expr) => {
            assert!(matches!(
                $operation,
                Err(EditError::Reference(
                    GeometryReferenceError::ForeignModel { .. }
                ))
            ));
        };
    }
    foreign!(edit.replace_vertex(foreign_vertex, vertex.point().clone()));
    foreign!(edit.replace_curve(foreign_curve, curve.geometry().clone()));
    foreign!(edit.replace_pcurve(foreign_pcurve, pcurve.geometry().clone()));
    foreign!(edit.replace_surface(foreign_surface, surface.geometry().clone()));
    foreign!(edit.replace_edge(
        foreign_edge,
        edge.start(),
        edge.end(),
        curve,
        edge.domain().clone()
    ));
    foreign!(edit.replace_edge(
        edge,
        foreign_vertex,
        edge.end(),
        curve,
        edge.domain().clone()
    ));
    foreign!(edit.replace_edge(
        edge,
        edge.start(),
        edge.end(),
        foreign_curve,
        edge.domain().clone()
    ));
    foreign!(edit.replace_edge_use(
        foreign_use,
        edge,
        Direction::Forward,
        pcurve,
        ParameterCorrespondence::identity()
    ));
    foreign!(edit.replace_edge_use(
        edge_use,
        foreign_edge,
        Direction::Forward,
        pcurve,
        ParameterCorrespondence::identity()
    ));
    foreign!(edit.replace_edge_use(
        edge_use,
        edge,
        Direction::Forward,
        foreign_pcurve,
        ParameterCorrespondence::identity()
    ));
    foreign!(edit.replace_wire(foreign_wire, &[edge_use]));
    foreign!(edit.replace_wire(wire, &[edge_use, foreign_use]));
    foreign!(edit.replace_face(foreign_face, surface, Orientation::Forward, wire, &[]));
    foreign!(edit.replace_face(face, foreign_surface, Orientation::Forward, wire, &[]));
    foreign!(edit.replace_face(face, surface, Orientation::Forward, foreign_wire, &[]));
    foreign!(edit.replace_face(face, surface, Orientation::Forward, wire, &[foreign_wire]));
    foreign!(edit.replace_whole_face(foreign_face, surface, Orientation::Forward));
    foreign!(edit.replace_whole_face(face, foreign_surface, Orientation::Forward));
    foreign!(edit.replace_shell(foreign_shell, &[face]));
    foreign!(edit.replace_shell(shell, &[face, foreign_face]));
    foreign!(edit.replace_solid(foreign_solid, solid.outer(), &[]));
    foreign!(edit.replace_solid(solid, foreign_shell, &[]));
    foreign!(edit.replace_solid(solid, solid.outer(), &[foreign_shell]));
    // A staged transform does not change which source references the edit accepts.
    edit.transform(&Matrix4::identity()).unwrap();
    edit.replace_vertex(vertex, vertex.point().clone()).unwrap();
    let committed = edit.commit().unwrap();
    assert_eq!(committed.to_json().unwrap(), before);
    assert_eq!(model.to_json().unwrap(), before);
}

#[cfg(feature = "tessellation")]
#[test]
/// Drop the creating body and resolve the original face through its chordal mesh.
fn a_derived_artifact_keeps_its_source_revision_alive() {
    let bodies = builder::cuboid(point(0, 0, 0), point(2, 2, 2)).unwrap();
    let face = bodies.model().faces().next().unwrap();
    let policy = tessellation::ChordalApproximationPolicy::uniform(
        std::num::NonZeroUsize::new(1).unwrap(),
        0,
    );
    let artifact = tessellation::approximate_face_chordally(face, policy).unwrap();
    assert_eq!(artifact.source_face(), face);
    drop(bodies);
    assert_eq!(artifact.source_face().area().unwrap(), Real::from(4));
    assert!(!artifact.triangles().is_empty());
}

#[test]
/// Reject vertices from an independently built cuboid. A valid midpoint split
/// preserves volume and publishes two edges meeting at the new vertex.
fn topology_edits_reject_foreign_related_entities_and_preserve_the_source() {
    let bodies = builder::cuboid(point(0, 0, 0), point(2, 2, 2)).unwrap();
    let foreign = builder::cuboid(point(0, 0, 0), point(2, 2, 2)).unwrap();
    let model = bodies.model();
    let before = model.to_json().unwrap();
    let face = model.faces().next().unwrap();
    let vertices = foreign.model().vertices().collect::<Vec<_>>();
    assert!(matches!(
        face.split(vertices[0], vertices[2]),
        Err(TopologyEditError::Reference(
            GeometryReferenceError::ForeignModel {
                kind: EntityKind::Vertex
            }
        ))
    ));
    let edge = model.edges().next().unwrap();
    let mut edit = model.edit();
    assert!(matches!(
        edit.replace_edge(
            edge,
            edge.start(),
            vertices[1],
            edge.curve(),
            edge.domain().clone()
        ),
        Err(EditError::Reference(GeometryReferenceError::ForeignModel {
            kind: EntityKind::Vertex
        }))
    ));
    assert_eq!(edit.commit().unwrap().to_json().unwrap(), before);
    let split = edge
        .split(((Real::one() / Real::from(2)).unwrap()).into())
        .unwrap();
    assert!(split.source_model().same_revision(model));
    assert!(!split.model().same_revision(model));
    assert_eq!(split.details().first().end(), split.details().vertex());
    assert_eq!(split.details().second().start(), split.details().vertex());
    assert_eq!(edge.uses().len(), 2);
    assert_eq!(split.details().edge_uses().len(), 2);
    for (original, continuation) in split.details().edge_uses() {
        let halves = match original.direction() {
            Direction::Forward => [split.details().first(), split.details().second()],
            Direction::Reversed => [split.details().second(), split.details().first()],
        };
        assert_eq!([original.edge(), continuation.edge()], halves);
        assert_eq!(original.direction(), continuation.direction());
        let uses = original.wire().edge_uses().collect::<Vec<_>>();
        let position = uses.iter().position(|u| *u == original).unwrap();
        assert_eq!(uses[position + 1], continuation);
    }
    assert_eq!(
        split.model().solids().next().unwrap().volume().unwrap(),
        Real::from(8)
    );
    assert_eq!(model.to_json().unwrap(), before);
}

#[test]
/// Check face provenance in the two-solid graph, independent ownership of the
/// intersection and the canonical empty result of self-difference.
fn boolean_outputs_keep_source_and_result_faces_in_their_correct_models() {
    let first = builder::cuboid(point(0, 0, 0), point(2, 2, 2)).unwrap();
    let second = builder::cuboid(point(1, 1, 1), point(3, 3, 3)).unwrap();
    let a = first.bodies().next().unwrap();
    let b = second.bodies().next().unwrap();
    let graph = boolean::intersection_graph(a, b).unwrap();
    // Each of the three upper faces of the first box cuts the two transverse
    // lower faces of the second box along a unit segment.
    assert_eq!(graph.intersections().len(), 6);
    assert_eq!(graph.trimmed_curve_fragments(), 6);
    assert_eq!(graph.unsupported_pairs(), 0);
    assert_eq!(graph.unresolved_trim_pairs(), 0);
    for pair in graph.intersections() {
        assert!(pair.first_face().model().same_revision(first.model()));
        assert!(pair.second_face().model().same_revision(second.model()));
    }
    let intersection = boolean::intersection(&first, &second).unwrap();
    assert_eq!(intersection.len(), 1);
    assert_eq!(
        intersection.bodies().next().unwrap().volume().unwrap(),
        Real::one()
    );
    assert!(!intersection.model().same_revision(first.model()));
    assert!(!intersection.model().same_revision(second.model()));
    let empty = boolean::difference(&first, &first).unwrap();
    assert!(empty.is_empty());
    assert_eq!(empty.model().counts().solids, 0);
}

/// A retained alias of a published triangle resolves its builder keys. A split
/// descendant rejects the same keys even when it reuses the source face slot.
#[test]
fn partition_snapshots_keep_keys_only_for_the_published_revision() {
    let staged = staged();
    let model = staged.builder.finish().unwrap();
    let source = model.face(&staged.face).unwrap();
    let unchanged = source.split_by_curves(&[]).unwrap();
    assert!(unchanged.model().same_revision(&model));
    assert_eq!(unchanged.model().face(&staged.face).unwrap(), source);

    let line = Curve3::line(point(1, 0, 0), point(0, 1, 0)).unwrap();
    let partition = source.split_by_curves(&[line]).unwrap();
    let trace = partition.details().traces().next().unwrap();
    let step = trace.splits().next().unwrap();
    assert_eq!(step.source_model().face(&staged.face).unwrap(), source);
    assert_eq!(
        step.source_model().vertex(&staged.vertices[0]).unwrap(),
        model.vertex(&staged.vertices[0]).unwrap()
    );
    assert!(!step.model().same_revision(&model));
    assert!(matches!(
        step.model().face(&staged.face),
        Err(GeometryReferenceError::ForeignModel {
            kind: EntityKind::Face
        })
    ));
}

/// Close four coplanar corners in the supplied order. Clockwise
/// traversal describes a hole in the planar partition fixtures.
fn quadrilateral(points: [(i32, i32); 4]) -> CurvePath2 {
    CurvePath2::try_new(
        (0..4)
            .map(|i| {
                let (x, y) = points[i];
                let (u, v) = points[(i + 1) % 4];
                Curve2::try_from(
                    LineSeg2::try_new(
                        CurvePoint2::new(Real::from(x), Real::from(y)),
                        CurvePoint2::new(Real::from(u), Real::from(v)),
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
/// Partition a square by two parallel lines and check that each intermediate
/// face is queried in the revision that created it.
fn multi_trace_details_borrow_each_split_revision_instead_of_the_final_arena() {
    let points = [(0, 0), (4, 0), (4, 4), (0, 4)];
    let path = quadrilateral(points);
    let sheets =
        builder::planar_face(&path, &[], Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let source = sheets.faces().next().unwrap();
    let traces = [
        Curve3::line(point(1, 0, 0), point(1, 4, 0)).unwrap(),
        Curve3::line(point(3, 0, 0), point(3, 4, 0)).unwrap(),
    ];
    let partition = source.split_by_curves(&traces).unwrap();
    let steps = partition
        .details()
        .traces()
        .flat_map(|trace| trace.splits())
        .collect::<Vec<_>>();
    assert_eq!(steps.len(), 2);
    assert_eq!(steps[0].model().counts().faces, 2);
    assert_eq!(steps[1].model().counts().faces, 3);
    assert!(steps[0].source_model().same_revision(source.model()));
    assert!(steps[1].source_model().same_revision(steps[0].model()));
    assert!(steps[1].model().same_revision(partition.model()));
    assert!(!steps[0].model().same_revision(partition.model()));
    let first_area = steps[0].first_face().area().unwrap() + steps[0].second_face().area().unwrap();
    assert_eq!(first_area, Real::from(16));
    let total_area = partition
        .details()
        .faces()
        .map(|face| face.area().unwrap())
        .fold(Real::zero(), |a, b| a + b);
    assert_eq!(total_area, Real::from(16));
}

#[cfg(feature = "tessellation")]
#[test]
/// A sphere grid can have representable sample counts and an impossible point array.
fn sphere_mesh_rejects_unaddressable_storage() {
    let sphere = builder::sphere(Real::one()).unwrap();
    let face = sphere.model().faces().next().unwrap();
    let segments = 1usize << (usize::BITS / 2 - 3);
    let policy = tessellation::ChordalApproximationPolicy::uniform(segments.try_into().unwrap(), 0);
    assert!(matches!(
        tessellation::approximate_face_chordally(face, policy),
        Err(tessellation::TessellationError::RefinementOverflow)
    ));

    let retry = tessellation::ChordalApproximationPolicy::uniform(std::num::NonZeroUsize::MIN, 0);
    let mesh = tessellation::approximate_face_chordally(face, retry).unwrap();
    assert_eq!(mesh.source_face(), face);
    assert_eq!(mesh.points().len(), 6);
    assert_eq!(mesh.triangles().len(), 8);
}

#[cfg(feature = "tessellation")]
#[test]
/// Reject impossible boundary and triangle arrays on a trimmed face, then mesh
/// the same source and check the exact subdivisions of its four boundary uses.
fn trimmed_face_mesh_rejects_unaddressable_storage() {
    use std::num::NonZeroUsize;
    use tessellation::{ChordalApproximationPolicy, TessellationError, approximate_face_chordally};
    let cuboid = builder::cuboid(point(0, 0, 0), point(2, 2, 2)).unwrap();
    let face = cuboid.model().faces().next().unwrap();
    for policy in [
        ChordalApproximationPolicy::uniform(NonZeroUsize::MAX, 0),
        ChordalApproximationPolicy::uniform(NonZeroUsize::new(usize::MAX / 4).unwrap(), 0),
        ChordalApproximationPolicy::uniform(NonZeroUsize::MIN, u8::MAX),
        ChordalApproximationPolicy::uniform(NonZeroUsize::MIN, (usize::BITS / 2 - 2) as u8),
    ] {
        assert!(matches!(
            approximate_face_chordally(face, policy),
            Err(TessellationError::RefinementOverflow)
        ));
    }

    // A square with n intervals per side has 2n² triangles and (n+1)² vertices.
    // Check every level where the indices fit but the spatial coordinates cannot.
    for level in 1..usize::BITS / 2 {
        let n = 1usize << level;
        if std::alloc::Layout::array::<[usize; 3]>(2 * n * n).is_ok()
            && std::alloc::Layout::array::<Point3>((n + 1) * (n + 1)).is_err()
        {
            let policy = ChordalApproximationPolicy::uniform(NonZeroUsize::MIN, level as u8);
            assert!(matches!(
                approximate_face_chordally(face, policy),
                Err(TessellationError::RefinementOverflow)
            ));
        }
    }

    let policy = ChordalApproximationPolicy::uniform(NonZeroUsize::new(2).unwrap(), 0);
    let mesh = approximate_face_chordally(face, policy).unwrap();
    assert_eq!(mesh.source_face(), face);
    assert_eq!(mesh.parameters().len(), 8);
    assert_eq!(mesh.triangles().len(), 6);
    assert!((0..8).all(|vertex| {
        mesh.triangles()
            .iter()
            .flatten()
            .any(|&index| index == vertex)
    }));
}

#[cfg(all(
    feature = "tessellation",
    target_os = "linux",
    target_pointer_width = "64"
))]
#[path = "support/child_receipt.rs"]
mod child_receipt;

/// Under a 256 MiB Linux address-space limit, a valid output layout can still
/// be refused by the allocator. Run in a child so a regression that aborts on
/// allocation failure cannot terminate the rest of the test suite.
#[cfg(all(
    feature = "tessellation",
    target_os = "linux",
    target_pointer_width = "64"
))]
#[test]
fn chordal_allocation_refusal_is_typed_and_retryable() {
    use std::num::NonZeroUsize;
    use tessellation::{ChordalApproximationPolicy, TessellationError, approximate_face_chordally};

    /// Select the worker invocation after the parent has set the address-space limit.
    const CHILD: &str = "HYPERBREP_TEST_LIMITED_CHORDAL_ALLOCATION";
    if std::env::var_os(CHILD).is_none() {
        let output = std::process::Command::new("bash")
            .args([
                "-c",
                "ulimit -c 0 && ulimit -v 262144 && exec \"$@\"",
                "bash",
            ])
            .arg(std::env::current_exe().unwrap())
            .args([
                "--exact",
                "chordal_allocation_refusal_is_typed_and_retryable",
                "--nocapture",
            ])
            .env(CHILD, "1")
            .output()
            .unwrap();
        child_receipt::require(output, CHILD);
        return;
    }

    // Establish containment even if the child marker was supplied externally.
    let limits = std::fs::read_to_string("/proc/self/limits").unwrap();
    let limit = limits
        .lines()
        .find_map(|line| line.strip_prefix("Max address space"))
        .unwrap();
    assert!(
        limit
            .split_whitespace()
            .next()
            .unwrap()
            .parse::<usize>()
            .unwrap()
            <= 256 << 20
    );
    let sphere = builder::sphere(Real::one()).unwrap();
    let face = sphere.model().faces().next().unwrap();
    let policy = ChordalApproximationPolicy::uniform(NonZeroUsize::new(1024).unwrap(), 0);
    assert!(matches!(
        approximate_face_chordally(face, policy),
        Err(TessellationError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        )))
    ));
    let retry = approximate_face_chordally(
        face,
        ChordalApproximationPolicy::uniform(NonZeroUsize::MIN, 0),
    )
    .unwrap();
    assert_eq!(retry.source_face(), face);
    assert_eq!(retry.triangles().len(), 8);
    child_receipt::confirm(CHILD);
}

/// Pin strict comparisons for a line, crossing, bridge and four rays
/// with and without four earlier cuts. Warm each edit before recording
/// partitioning. Check areas, revision ownership, caller indices and
/// serialization separately under both ambient policies.
#[cfg(feature = "dispatch-trace")]
#[test]
fn planar_partition_dispatch_and_ownership() {
    use hypercurve::PredicatePolicy;
    use hyperreal::dispatch_trace;
    let outer = quadrilateral([(0, 0), (8, 0), (8, 8), (0, 8)]);
    let hole = quadrilateral([(2, 2), (2, 4), (4, 4), (4, 2)]);
    let sheet = |holes: &[CurvePath2]| {
        builder::planar_face(&outer, holes, Point3::origin(), Vector3::x(), Vector3::y()).unwrap()
    };
    let plain = sheet(&[]);
    let holed = sheet(&[hole]);
    let line = |x, y, u, v| Curve3::line(point(x, y, 0), point(u, v, 0)).unwrap();
    for (source, mut lines, expected_areas, counts) in [
        (&holed, vec![line(0, 6, 8, 6)], &[44, 16][..], [474, 474]),
        (
            &holed,
            vec![line(0, 6, 8, 6), line(6, 0, 6, 8)],
            &[32, 12, 12, 4],
            [1534, 1534],
        ),
        (
            &holed,
            vec![line(0, 3, 2, 3), line(4, 3, 8, 3)],
            &[22, 38],
            [1150, 1150],
        ),
        (
            &plain,
            vec![
                line(0, 4, 4, 4),
                line(4, 4, 8, 4),
                line(4, 0, 4, 4),
                line(4, 4, 4, 8),
            ],
            &[16; 4],
            [1232, 1228],
        ),
        // Four full cuts precede the first unattached segment. The
        // network retry must publish the four strips only once.
        (
            &plain,
            vec![
                line(0, 1, 8, 1),
                line(0, 2, 8, 2),
                line(0, 3, 8, 3),
                line(0, 4, 8, 4),
                line(0, 6, 4, 6),
                line(4, 6, 8, 6),
                line(4, 4, 4, 6),
                line(4, 6, 4, 8),
            ],
            &[8; 8],
            [5738, 5758],
        ),
    ] {
        let face = source.faces().next().unwrap();
        let mut expected = None;
        for comparisons in counts {
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                let receipt = hypercurve::evaluate_under(policy, || {
                    let warm = face.split_by_curves(&lines).unwrap();
                    dispatch_trace::reset();
                    let result =
                        dispatch_trace::with_recording(|| face.split_by_curves(&lines).unwrap());
                    let trace = dispatch_trace::take_trace();
                    assert_eq!(
                        trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                        comparisons
                    );
                    let details = result.details();
                    assert_eq!(details.source_face(), face);
                    let mut areas = details
                        .faces()
                        .map(|f| f.area().unwrap())
                        .collect::<Vec<_>>();
                    assert_eq!(areas.len(), expected_areas.len());
                    for &area in expected_areas {
                        let i = areas.iter().position(|a| *a == Real::from(area)).unwrap();
                        areas.swap_remove(i);
                    }
                    let mut seen = vec![false; lines.len()];
                    assert_eq!(details.traces().len(), lines.len());
                    for record in details.traces() {
                        assert!(!std::mem::replace(&mut seen[record.source_index()], true));
                        assert!(record.source_model().same_revision(source.model()));
                        assert!(record.model().same_revision(result.model()));
                        assert!(record.boundary().is_none());
                        assert_eq!(record.splits().len(), record.segments().len());
                    }
                    let json = result.model().to_json().unwrap();
                    assert_eq!(warm.model().to_json().unwrap(), json);
                    json
                });
                let json = receipt.certified().unwrap();
                assert_eq!(expected.get_or_insert_with(|| json.clone()), &json);
            }
            lines.reverse();
            for piece in &mut lines {
                *piece = piece.reversed().unwrap();
            }
        }
    }
}

/// Record only the repeated operation, excluding construction of
/// its inputs and subsequent checks on the published result.
#[cfg(feature = "dispatch-trace")]
fn measured_graph_call<T>(expected: u64, run: impl Fn() -> T) -> T {
    use hyperreal::dispatch_trace;
    let _warm = run();
    dispatch_trace::reset();
    let result = dispatch_trace::with_recording(run);
    assert_eq!(
        dispatch_trace::take_trace().path_count("hyperlimit", "compare_reals", "exact-rational"),
        expected
    );
    result
}

/// Check strict rational comparisons after warming each public graph
/// operation. Three faces of each cube have two local cuts apiece.
/// Their indices restart on each face despite six retained pairs.
#[cfg(feature = "dispatch-trace")]
#[test]
fn graph_dispatch_and_local_indices() {
    use hypercurve::PredicatePolicy;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        hypercurve::evaluate_under(policy, || {
            let first = builder::cuboid(point(0, 0, 0), point(2, 2, 2)).unwrap();
            let second = builder::cuboid(point(1, 1, 1), point(3, 3, 3)).unwrap();
            let a = first.bodies().next().unwrap();
            let b = second.bodies().next().unwrap();
            let graph = measured_graph_call(469, || boolean::intersection_graph(a, b).unwrap());
            assert_eq!(graph.intersections().len(), 6);
            let left = measured_graph_call(5754, || graph.partition_first_planar_faces().unwrap());
            let right = measured_graph_call(5806, || graph.partition_second_faces().unwrap());
            for (parts, source) in [(&left, first.model()), (&right, second.model())] {
                assert_eq!(parts.partitions().len(), 3);
                let mut previous = None;
                for row in parts.partitions() {
                    assert!(row.source_face().model().same_revision(source));
                    let face = row.source_face().index();
                    assert!(previous.is_none_or(|i| i < face));
                    previous = Some(face);
                    let mut indices = row
                        .traces()
                        .map(|trace| trace.source_index())
                        .collect::<Vec<_>>();
                    indices.sort_unstable();
                    assert_eq!(indices, [0, 1]);
                    assert_eq!(row.faces().len(), 4);
                    for piece in row.faces() {
                        assert!(piece.model().same_revision(parts.model()));
                        assert_eq!(piece.area().unwrap(), Real::one());
                    }
                }
            }
            let op = BooleanOperation::Intersection;
            let selection = measured_graph_call(5784, || graph.select_first_faces(op).unwrap());
            assert_eq!(
                selection
                    .faces()
                    .filter(|f| f.action() == FaceSelectionAction::Keep)
                    .count(),
                3
            );
            let body = measured_graph_call(13467, || graph.stitch_selected_faces(op).unwrap());
            assert_eq!(body.len(), 1);
            assert_eq!(body.bodies().next().unwrap().volume().unwrap(), Real::one());

            let sphere = builder::sphere(Real::from(2)).unwrap();
            let other = sphere
                .transformed(&Matrix4::affine_translation([0.into(), 0.into(), 2.into()]))
                .unwrap();
            let graph = boolean::intersection_graph(
                sphere.bodies().next().unwrap(),
                other.bodies().next().unwrap(),
            )
            .unwrap();
            let caps = measured_graph_call(49, || graph.partition_second_faces().unwrap());
            assert_eq!(caps.model().counts().faces, 2);
            assert_eq!(caps.partitions().len(), 1);
            assert_eq!(caps.partitions().next().unwrap().traces().len(), 1);
        })
        .certified()
        .unwrap();
    }
}

/// Four conical sectors cut a single latitude. Check the warmed
/// comparison count in either order and retain one split on the
/// original sphere with its full volume.
#[cfg(feature = "dispatch-trace")]
#[test]
fn joined_latitude_dispatch() {
    use hypercurve::PredicatePolicy;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        hypercurve::evaluate_under(policy, || {
            let frustum = builder::cone_frustum(4.into(), 2.into(), 2.into()).unwrap();
            let sphere = builder::sphere(3.into())
                .unwrap()
                .transformed(&Matrix4::affine_translation([0.into(), 0.into(), 4.into()]))
                .unwrap();
            let a = sphere.bodies().next().unwrap();
            let b = frustum.bodies().next().unwrap();
            for (first, second, sphere_first) in [(a, b, true), (b, a, false)] {
                let graph = boolean::intersection_graph(first, second).unwrap();
                let caps = measured_graph_call(127, || {
                    if sphere_first {
                        graph.partition_first_faces()
                    } else {
                        graph.partition_second_faces()
                    }
                    .unwrap()
                });
                assert!(caps.source_model().same_revision(sphere.model()));
                assert_eq!(caps.partitions().len(), 1);
                assert_eq!(caps.partitions().next().unwrap().traces().len(), 1);
                assert_eq!(caps.model().counts().faces, 2);
                assert_eq!(
                    caps.model().solids().next().unwrap().volume().unwrap(),
                    Real::from(36) * Real::pi()
                );
            }
        })
        .certified()
        .unwrap();
    }
}

/// Exercise both operand slots on identical planar and cylindrical
/// solids and nested whole spheres. A coincident intersection belongs
/// to the first operand. A strict containment keeps the inner sphere.
#[cfg(feature = "dispatch-trace")]
#[test]
fn witness_selection_dispatch() {
    use boolean::FaceSelectionAction::{Discard, Keep};
    use hypercurve::PredicatePolicy;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        hypercurve::evaluate_under(policy, || {
            let cube = || builder::cuboid(point(0, 0, 0), point(2, 2, 2)).unwrap();
            let cylinder = || builder::cylinder(2.into(), 4.into()).unwrap();
            let sphere = |r: i32| builder::sphere(r.into()).unwrap();
            for (a, b, count, faces, nested) in [
                (cube(), cube(), 444, 6, false),
                (cylinder(), cylinder(), 2532, 6, false),
                (sphere(2), sphere(1), 1, 1, true),
            ] {
                let graph = boolean::intersection_graph(
                    a.bodies().next().unwrap(),
                    b.bodies().next().unwrap(),
                )
                .unwrap();
                for first in [true, false] {
                    let selected = measured_graph_call(count, || {
                        let op = BooleanOperation::Intersection;
                        if first {
                            graph.select_first_faces(op).unwrap()
                        } else {
                            graph.select_second_faces(op).unwrap()
                        }
                    });
                    let source = if first { a.model() } else { b.model() };
                    assert!(selected.partitioned().source_model().same_revision(source));
                    assert_eq!(selected.faces().len(), faces);
                    let (location, action) = match (nested, first) {
                        (false, true) => (SolidPointLocation::Boundary, Keep),
                        (false, false) => (SolidPointLocation::Boundary, Discard),
                        (true, true) => (SolidPointLocation::Outside, Discard),
                        (true, false) => (SolidPointLocation::Inside, Keep),
                    };
                    for face in selected.faces() {
                        assert_eq!(face.location(), location);
                        assert_eq!(face.action(), action);
                    }
                }
            }
        })
        .certified()
        .unwrap();
    }
}

/// The plane x=1 adds two meridians and splits both caps. Preserve
/// the whole cylinder and the exact rational comparison count when
/// changing which operand supplies the periodic chart.
#[cfg(feature = "dispatch-trace")]
#[test]
fn periodic_meridian_dispatch() {
    use hypercurve::PredicatePolicy;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        hypercurve::evaluate_under(policy, || {
            let cylinder = builder::cylinder(2.into(), 4.into()).unwrap();
            let cutter = builder::cuboid(point(1, -3, -1), point(3, 3, 5)).unwrap();
            let a = cylinder.bodies().next().unwrap();
            let b = cutter.bodies().next().unwrap();
            for (first, second, cylinder_first) in [(a, b, true), (b, a, false)] {
                let graph = boolean::intersection_graph(first, second).unwrap();
                let parts = measured_graph_call(1848, || {
                    if cylinder_first {
                        graph.partition_first_faces()
                    } else {
                        graph.partition_second_faces()
                    }
                    .unwrap()
                });
                assert!(parts.source_model().same_revision(cylinder.model()));
                assert_eq!(parts.partitions().len(), 4);
                assert_eq!(parts.model().counts().faces, 10);
                assert_eq!(
                    parts.model().solids().next().unwrap().volume().unwrap(),
                    Real::from(16) * Real::pi()
                );
            }
        })
        .certified()
        .unwrap();
    }
}

/// Check graph clipping on non-axial conics, periodic charts and
/// generator rays in both operand orders. Swapping operands changes
/// which surface owns each chart but preserves the fragment count.
#[cfg(feature = "dispatch-trace")]
#[test]
fn graph_clipping_dispatch() {
    use hypercurve::PredicatePolicy;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        hypercurve::evaluate_under(policy, || {
            let sphere = builder::sphere(2.into()).unwrap();
            let block = builder::cuboid(point(1, 1, -3), point(3, 3, 3)).unwrap();
            let cylinder = builder::cylinder(2.into(), 4.into()).unwrap();
            let slab = builder::cuboid(point(-3, -3, 1), point(3, 3, 3)).unwrap();
            let frustum = builder::cone_frustum(4.into(), 1.into(), 3.into()).unwrap();
            let cutter = builder::cuboid(point(0, -5, -1), point(5, 5, 4)).unwrap();
            for (first, second, fragments, [forward, reverse]) in [
                (&sphere, &block, 2, [220, 222]),
                (&cylinder, &slab, 8, [967, 967]),
                (&frustum, &cutter, 6, [1686, 1707]),
            ] {
                for (a, b, expected) in [(first, second, forward), (second, first, reverse)] {
                    let left = a.bodies().next().unwrap();
                    let right = b.bodies().next().unwrap();
                    let graph = measured_graph_call(expected, || {
                        boolean::intersection_graph(left, right).unwrap()
                    });
                    assert_eq!(graph.trimmed_curve_fragments(), fragments);
                    assert_eq!(graph.unresolved_trim_pairs(), 0);
                    for pair in graph.intersections() {
                        assert!(pair.first_face().model().same_revision(a.model()));
                        assert!(pair.second_face().model().same_revision(b.model()));
                    }
                }
            }
        })
        .certified()
        .unwrap();
    }
}
