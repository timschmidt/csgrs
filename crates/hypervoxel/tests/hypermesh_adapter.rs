//! Carry source face identity, validation certainty and construction history into voxel consumers.
#![cfg(feature = "hypermesh-adapter")]

use hyperlimit::PredicatePolicy;
use hypermesh::{MeshCertainty, MeshContext, Point3, Real, Triangle, TriangleMesh};
use hypervoxel::{
    ExactTriangleSolid, GridFrame, MaterialRegionId, VoxelizationPolicy,
    adapt_hypermesh_exact_solid, voxelize_exact_triangle_solid,
};

/// Four outward triangles sharing the four integer-coordinate tetrahedron vertices.
fn tetrahedron_i64() -> TriangleMesh {
    TriangleMesh::new(
        vec![
            point(0, 0, 0),
            point(2, 0, 0),
            point(0, 2, 0),
            point(0, 0, 2),
        ],
        vec![
            Triangle::new(0, 2, 1),
            Triangle::new(0, 1, 3),
            Triangle::new(1, 2, 3),
            Triangle::new(2, 0, 3),
        ],
    )
}

/// Embed integer fixture coordinates in the exact Hypermesh scalar domain.
fn point(x: i64, y: i64, z: i64) -> Point3 {
    Point3::new(Real::from(x), Real::from(y), Real::from(z))
}

/// Fill a small frame and check that the certified schedule uses bounding-box rejection.
#[test]
fn hypermesh_exact_solid_adapts_to_scheduled_triangle_voxelization() {
    let mesh = tetrahedron_i64();
    let outcome =
        adapt_hypermesh_exact_solid(&MeshContext::new(PredicatePolicy::STRICT), &mesh).unwrap();
    assert_eq!(outcome.certainty, MeshCertainty::Certified);
    let solid = outcome.into_value();
    assert!(solid.report().exact_solid_source_ready);
    let solid = ExactTriangleSolid::new(solid).unwrap();
    assert_eq!(solid.triangle_count(), 4);
    assert_eq!(
        solid.mesh().clone().into_surface().into_triangles(),
        solid.mesh().surface().triangles()
    );

    let frame = GridFrame::unit(2).unwrap();
    let (_, report, schedule) = voxelize_exact_triangle_solid(
        frame,
        &solid,
        MaterialRegionId(9),
        VoxelizationPolicy::conservative_cover(),
    )
    .unwrap();
    assert!(report.predicate_certificates.is_fully_certified());
    assert!(schedule.boundary_aabb_rejections > 0);
}

/// One open triangle cannot establish solid closure.
#[test]
fn hypermesh_adapter_rejects_open_solid_evidence() {
    let open = TriangleMesh::new(
        vec![point(0, 0, 0), point(1, 0, 0), point(0, 1, 0)],
        vec![Triangle::new(0, 1, 2)],
    );
    assert!(
        adapt_hypermesh_exact_solid(&MeshContext::new(PredicatePolicy::STRICT), &open).is_err()
    );
}

/// An unresolved zero in the shared position arena forces the validation's
/// extrema comparison to use the requested predicate policy.
#[test]
fn terminal_validation_cannot_authorize_exact_voxel_filling() {
    let mesh = tetrahedron_i64();
    let mut positions = mesh.positions.to_vec();
    let zero = (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin();
    positions.push(Point3::new(zero, Real::one(), Real::one()));
    let mesh = TriangleMesh::new(positions, mesh.triangles.to_vec());
    let strict = MeshContext::new(PredicatePolicy::STRICT);
    let approximate = MeshContext::new(PredicatePolicy::APPROXIMATE_512);
    assert!(matches!(
        adapt_hypermesh_exact_solid(&strict, &mesh),
        Err(hypervoxel::HypervoxelError::Hypermesh(
            hypermesh::HypermeshError::PredicateUndecided { .. }
        ))
    ));
    let result = adapt_hypermesh_exact_solid(&approximate, &mesh).unwrap();
    assert_eq!(result.certainty, MeshCertainty::Approximate512Consumed);
    assert!(!result.value.report().exact_solid_source_ready);
    let frame = GridFrame::unit(0).unwrap();
    let material = MaterialRegionId(2);
    let policy = VoxelizationPolicy::conservative_cover();
    assert!(
        result
            .value
            .surface()
            .hypermesh_construction()
            .unwrap()
            .approximate_512_consumed()
    );
    assert!(
        hypervoxel::classify_cell_against_triangle_solid_mesh(
            hypervoxel::VoxelAddress::root(),
            &frame,
            &result.value
        )
        .is_err()
    );
    assert!(
        hypervoxel::voxelize_exact_triangle_solid_mesh(
            frame.clone(),
            &result.value,
            material,
            policy.clone()
        )
        .is_err()
    );
    let (_, surface_report) = hypervoxel::voxelize_exact_triangle_surface_mesh(
        frame,
        result.value.surface(),
        material,
        policy,
    )
    .unwrap();
    assert!(
        surface_report
            .hypermesh_construction
            .unwrap()
            .approximate_512_consumed()
    );
    assert!(ExactTriangleSolid::new(result.into_value()).is_err());
}

/// Consumers can distinguish an open shell from a bad index without parsing diagnostics.
#[test]
fn invalid_index_survives_as_a_typed_mesh_cause() {
    use std::error::Error;
    let mesh = TriangleMesh::new(vec![point(0, 0, 0)], vec![Triangle::new(0, 7, 0)]);
    let error =
        adapt_hypermesh_exact_solid(&MeshContext::new(PredicatePolicy::STRICT), &mesh).unwrap_err();
    assert_eq!(
        error
            .source()
            .and_then(|source| source.downcast_ref::<hypermesh::HypermeshError>()),
        Some(&hypermesh::HypermeshError::VertexIndexOutOfBounds {
            index: 7,
            vertex_count: 1
        })
    );
}

/// Revalidating projected, sampled coordinates may certify their local geometry.
/// All solid filling paths must still carry the original construction qualifications.
#[test]
fn locally_certified_voxelization_keeps_inherited_mesh_qualifications() {
    let tetra = tetrahedron_i64();
    let evidence = hypermesh::ConstructionEvidence::DECLARED_COORDINATES
        .with_sampling()
        .with_coordinate_projection()
        .with_predicate_certainty(MeshCertainty::Approximate512Consumed);
    let mesh = TriangleMesh::from_construction(
        tetra.positions.to_vec(),
        tetra.triangles.to_vec(),
        evidence,
    );
    let material = MaterialRegionId(3);
    let frame = GridFrame::unit(0).unwrap();
    let policy = VoxelizationPolicy::conservative_cover();
    for predicate_policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let result =
            adapt_hypermesh_exact_solid(&MeshContext::new(predicate_policy), &mesh).unwrap();
        assert_eq!(result.certainty, MeshCertainty::Certified);
        for (i, (source, copied)) in mesh
            .triangles
            .iter()
            .zip(result.value.surface().triangles())
            .enumerate()
        {
            assert_eq!(copied.source_face, Some(i as u64));
            let expected = source.indices().map(|j| {
                let p = &mesh.positions[j];
                [p.x.clone(), p.y.clone(), p.z.clone()]
            });
            assert_eq!(copied.vertices, expected);
        }
        let solid = ExactTriangleSolid::new(result.into_value()).unwrap();
        for report in [
            hypervoxel::voxelize_exact_triangle_solid_mesh(
                frame.clone(),
                solid.mesh(),
                material,
                policy.clone(),
            )
            .unwrap()
            .1,
            voxelize_exact_triangle_solid(frame.clone(), &solid, material, policy.clone())
                .unwrap()
                .1,
            hypervoxel::voxelize_exact_triangle_solid_by_component_consensus(
                frame.clone(),
                &solid,
                material,
                policy.clone(),
            )
            .unwrap()
            .1,
        ] {
            assert_eq!(report.hypermesh_construction, Some(evidence));
            assert!(report.exact_topology_ready());
        }
    }
}
