//! Metaball sampling/report fixtures and typed scalar/grid boundary checks.
//! Indexed closure and lossy volume signs do not certify continuous-field fidelity.

#[path = "support/sampled_metaball.rs"]
mod sampled_metaball;

use csgrs::solid::{self, MetaBall};
use hyperlattice::{Point3, Real};
use hyperlimit::PredicatePolicy;
use std::collections::HashMap;

/// Promote the exact binary value of a finite test literal.
fn r(value: f64) -> Real {
    Real::try_from(value).expect("test values must be finite")
}

/// Build a native point from finite binary64 fixture coordinates.
fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(r(x), r(y), r(z))
}

/// Count indexed edges with valence other than two, then paired edges traversed
/// in the same direction. Used only to explain an edge-closure assertion failure.
fn edge_defects(mesh: &hypermesh::TriangleMesh) -> (usize, usize) {
    let mut edges = HashMap::<(usize, usize), (usize, isize)>::new();
    for triangle in mesh.triangles.iter() {
        for [a, b] in [
            [triangle.v0, triangle.v1],
            [triangle.v1, triangle.v2],
            [triangle.v2, triangle.v0],
        ] {
            let key = if a < b { (a, b) } else { (b, a) };
            let entry = edges.entry(key).or_default();
            entry.0 += 1;
            entry.1 += if a < b { 1 } else { -1 };
        }
    }
    (
        edges.values().filter(|(count, _)| *count != 2).count(),
        edges
            .values()
            .filter(|(count, direction)| *count == 2 && *direction != 0)
            .count(),
    )
}

/// Sum lossy signed tetrahedral contributions divided by six, skipping terms
/// without a finite projection. This is a diagnostic sign estimate, not exact volume.
fn signed_volume(mesh: &hypermesh::TriangleMesh) -> f64 {
    mesh.triangles
        .iter()
        .filter_map(|triangle| {
            let a = mesh.positions[triangle.v0].to_vector();
            let b = mesh.positions[triangle.v1].to_vector();
            let c = mesh.positions[triangle.v2].to_vector();
            a.dot(&b.cross(&c)).to_f64_lossy()
        })
        .sum::<f64>()
        / 6.0
}

/// The retained two-source fixture produces active cells, indexed edge closure,
/// positive diagnostic volume and a vertex count matching its report.
#[test]
fn metaballs_generate_mesh_from_hyperreal_centers() {
    let balls = [
        MetaBall::new(p3(-0.35, 0.0, 0.0), r(0.6)),
        MetaBall::new(p3(0.35, 0.0, 0.0), r(0.6)),
    ];
    let solid::SampledMesh {
        mesh,
        diagnostics: Some(diagnostics),
    } = solid::metaballs_with_context(
        &balls,
        (6, 6, 6),
        r(0.35),
        r(0.2),
        csgrs::GeometryContext::STRICT,
        csgrs::solid::SampleOptions::with_diagnostics(),
    )
    .map(|outcome| outcome.value)
    .expect("valid metaball fixture")
    else {
        panic!("requested diagnostics must be returned");
    };

    assert!(diagnostics.crossing_cell_count > 0);
    assert!(diagnostics.surface_nets_vertex_count > 0);
    assert!(
        mesh.has_paired_indexed_edges().unwrap(),
        "edge defects: {:?}; diagnostics: {diagnostics:?}",
        edge_defects(&mesh),
    );
    assert!(signed_volume(&mesh) > 0.0);
    assert_eq!(mesh.positions.len(), diagnostics.surface_nets_vertex_count);
}

/// Unit influence retains its center pole and the independently expected value
/// 1/4 at distance two, using strict scalar comparison.
#[test]
fn metaball_influence_preserves_its_pole_and_positive_finite_values() {
    let ball = MetaBall::new(p3(0.0, 0.0, 0.0), r(1.0));
    assert!(matches!(
        ball.influence(&p3(0.0, 0.0, 0.0)),
        Err(hypersdf::SdfEvaluationError::Scalar {
            source: hyperreal::Problem::DivideByZero,
            ..
        })
    ));
    let influence = ball.influence(&p3(2.0, 0.0, 0.0)).expect("nonzero distance");
    assert_eq!(
        hyperlimit::compare_reals(&influence, &r(0.25), PredicatePolicy::STRICT).value(),
        Some(std::cmp::Ordering::Equal)
    );
}

/// An unrepresentable requested axis yields typed capacity overflow.
#[test]
fn metaballs_reject_unrepresentable_grid_dimensions() {
    let ball = MetaBall::new(p3(0.0, 0.0, 0.0), r(1.0));
    assert!(matches!(
        solid::metaballs_with_context(
            &[ball],
            (usize::MAX, 2, 2),
            r(1.0),
            r(0.0),
            csgrs::GeometryContext::STRICT,
            csgrs::solid::SampleOptions::with_diagnostics()
        ),
        Err(csgrs::errors::ValidationError::CapacityOverflow)
    ));
}

/// Both policies honor diagnostic presence and match mesh rows/local receipts
/// with diagnostics toggled for this fixture; the strict convenience path agrees.
#[test]
fn metaball_diagnostics_are_returned_exactly_when_requested_and_change_nothing_else() {
    use csgrs::solid::SampleOptions;
    let balls = [
        MetaBall::new(p3(-0.35, 0.0, 0.0), r(0.6)),
        MetaBall::new(p3(0.35, 0.0, 0.0), r(0.6)),
    ];
    for context in [
        csgrs::GeometryContext::STRICT,
        csgrs::GeometryContext::APPROXIMATE_512,
    ] {
        let sample = |options| {
            solid::metaballs_with_context(&balls, (6, 6, 6), r(0.35), r(0.2), context, options)
                .expect("valid metaball fixture")
        };
        let plain = sample(SampleOptions::default());
        let requested = sample(SampleOptions::with_diagnostics());
        assert!(plain.value.diagnostics.is_none());
        let diagnostics = requested.value.diagnostics.expect("requested diagnostics");
        assert_eq!(
            plain.value.mesh.positions.len(),
            diagnostics.surface_nets_vertex_count
        );
        assert_eq!(plain.value.mesh, requested.value.mesh);
        assert_eq!(plain.certainty, requested.certainty);
        let strict = solid::metaballs(&balls, (6, 6, 6), r(0.35), r(0.2)).unwrap();
        assert_eq!(strict, plain.value.mesh);
    }
}

/// Exercise the same complete single-ball boundary as the byte-driven harness
/// on every test run, including exact positions after a translation.
#[test]
fn bordered_single_ball_has_eight_exact_means_and_outward_faces() {
    let center = Point3::new(1.into(), 2.into(), (-3).into());
    let ball = solid::MetaBall::new(center.clone(), 1.into());
    let result = solid::metaballs_with_context(
        &[ball],
        (3, 3, 3),
        1.into(),
        0.into(),
        csgrs::GeometryContext::STRICT,
        solid::SampleOptions::with_diagnostics(),
    )
    .unwrap();
    assert_eq!(result.certainty, csgrs::GeometryCertainty::Certified);
    let sampled = result.value;
    sampled_metaball::assert_unit_ball(
        &center,
        &sampled.mesh,
        sampled.diagnostics.as_ref().unwrap(),
    );
}
