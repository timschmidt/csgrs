//! Manifold admission and classification on two opposing triangular indentations.

use super::*;

/// Indent both ends of a triangular prism, optionally joining the two
/// tips at one vertex. Orient all twelve triangles for the chosen role.
fn indented_prism(
    pinched: bool,
    direction: ShellDirection,
) -> (ArenaModelBuilder, crate::ShellId, VertexId) {
    let mut builder = ArenaModelBuilder::new();
    let mut points = vec![
        p(-1, -1, -2),
        p(1, -1, -2),
        p(0, 1, -2),
        p(-1, -1, 2),
        p(1, -1, 2),
        p(0, 1, 2),
    ];
    let (bottom, top) = if pinched {
        points.push(Point3::origin());
        (6, 6)
    } else {
        points.extend([p(0, 0, -1), p(0, 0, 1)]);
        (6, 7)
    };
    let vertices = points
        .iter()
        .map(|point| builder.vertex(point.clone().into()).unwrap())
        .collect::<Vec<_>>();
    let mut edges = HashMap::new();
    let mut faces = Vec::new();
    let uv = [
        CurvePoint2::new(r(0), r(0)),
        CurvePoint2::new(r(1), r(0)),
        CurvePoint2::new(r(0), r(1)),
    ];
    for i in 0..3 {
        let j = (i + 1) % 3;
        for [a, b, c] in [
            [i, j, j + 3],
            [i, j + 3, i + 3],
            [j, i, bottom],
            [i + 3, j + 3, top],
        ] {
            let (b, c) = match direction {
                ShellDirection::Outward => (b, c),
                ShellDirection::Inward => (c, b),
            };
            faces.push(
                add_planar_face(
                    &mut builder,
                    &points,
                    &vertices,
                    &mut edges,
                    &[a, b, c],
                    &uv,
                    points[a].clone(),
                    &points[b] - &points[a],
                    &points[c] - &points[a],
                    Orientation::Forward,
                )
                .unwrap(),
            );
        }
    }
    let shell = builder.shell(faces).unwrap();
    (builder, shell, vertices[bottom])
}

/// A shared tip leaves every edge paired and the shell edge-connected.
/// Each fan closes separately, so no volume body may own this shell.
#[test]
fn planar_solid_requires_one_vertex_link_even_when_every_edge_is_paired() {
    let (mut builder, shell, tip) = indented_prism(true, ShellDirection::Outward);
    assert_eq!(
        builder.solid(shell, Vec::new()),
        Err(BuildError::NonManifoldSolidVertex(tip))
    );
    assert_eq!(builder.finish().unwrap().counts().solids, 0);
}

/// The same pinched shell oriented inward must fail before cavity ownership.
/// After rejection the outer shell can still be used by a valid solid.
#[test]
fn pinched_void_preserves_the_outer_shell_for_retry() {
    let (mut builder, void, tip) = indented_prism(true, ShellDirection::Inward);
    let outer = add_normalized_extrusion_shell(
        &mut builder,
        &[vec![p2(-3, -3), p2(3, -3), p2(3, 3), p2(-3, 3)]],
        r(-3),
        r(3),
        ShellDirection::Outward,
    )
    .unwrap();
    assert_eq!(
        builder.solid(outer, vec![void]),
        Err(BuildError::NonManifoldSolidVertex(tip))
    );
    let solid = builder.solid(outer, Vec::new()).unwrap();
    let model = builder.finish().unwrap();
    assert_eq!(model.counts().solids, 1);
    assert_eq!(model.solid_volume(solid).unwrap(), r(216));
}

/// A sheet archive cannot acquire volume semantics by adding a solid record.
#[test]
fn replay_rejects_pinched_shell_as_solid() {
    let (builder, shell, tip) = indented_prism(true, ShellDirection::Outward);
    let sheet = builder.finish().unwrap();
    let mut archive: serde_json::Value = serde_json::from_str(&sheet.to_json().unwrap()).unwrap();
    archive["solids"] = serde_json::json!([{"outer":shell.index(),"voids":[]}]);
    let input =
        crate::ImportedModel::from_json(&archive.to_string(), &crate::ArchiveLimits::default())
            .unwrap();
    assert!(
        matches!(input.validate(), Err(crate::PersistenceError::Build(BuildError::NonManifoldSolidVertex(id))) if id == tip)
    );
}

/// All four initial rays hit seams or vertices, but the tips are strictly apart.
#[test]
fn indented_prism_classifies_center_after_degenerate_rays() {
    let (mut builder, shell, _) = indented_prism(false, ShellDirection::Outward);
    let solid = builder.solid(shell, Vec::new()).unwrap();
    assert_eq!(
        builder
            .classify_point_against_planar_shell(shell, &Point3::origin())
            .unwrap(),
        SolidPointLocation::Inside
    );
    let model = builder.finish().unwrap();
    let json = model.to_json().unwrap();
    let replay = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    for model in [model, replay] {
        // Base area 2, height 4, less two pyramids of height 1.
        assert_eq!(model.solid_volume(solid).unwrap(), (r(20) / r(3)).unwrap());
        assert_eq!(
            model.classify_point(solid, &Point3::origin()).unwrap(),
            SolidPointLocation::Inside
        );
        assert_eq!(
            model.classify_point(solid, &p(0, 0, 1)).unwrap(),
            SolidPointLocation::Boundary
        );
        assert_eq!(
            model.classify_point(solid, &p(0, 0, 2)).unwrap(),
            SolidPointLocation::Outside
        );
        assert_eq!(model.to_json().unwrap(), json);
    }
}

/// Compare strict rational ray decisions in the two ambient policy contexts.
#[cfg(feature = "dispatch-trace")]
#[test]
fn indented_prism_ray_dispatch() {
    use hyperreal::dispatch_trace;
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        dispatch_trace::reset();
        let receipt = hypercurve::evaluate_under(policy, || {
            let (mut builder, shell, _) = indented_prism(false, ShellDirection::Outward);
            let solid = builder.solid(shell, Vec::new()).unwrap();
            let model = builder.finish().unwrap();
            let location = dispatch_trace::with_recording(|| {
                model.classify_point(solid, &Point3::origin()).unwrap()
            });
            assert_eq!(location, SolidPointLocation::Inside);
            let trace = dispatch_trace::take_trace();
            assert_eq!(
                trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                68
            );
        });
        assert_eq!(receipt.certainty(), hypercurve::CurveCertainty::Certified);
    }
}
