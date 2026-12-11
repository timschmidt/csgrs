//! Exact `hypermesh` input adapter.

use crate::{
    ExactTriangle3, ExactTriangleSolidMesh, ExactTriangleSurfaceMesh, HypervoxelError,
    HypervoxelResult,
};

/// Validate with Hypermesh's polygon-soup rules and copy each indexed triangle
/// with its zero-based source face ID. The outer certainty describes this validation.
/// The retained surface also carries the input's construction qualifications.
/// Only certified validation supplies the exact-closure flag for voxel filling.
/// Hypervoxel classifies the resulting triangle set using its own fill rules.
pub fn adapt_hypermesh_exact_solid(
    context: &hypermesh::MeshContext,
    mesh: &hypermesh::TriangleMesh,
) -> HypervoxelResult<hypermesh::MeshOutcome<ExactTriangleSolidMesh>> {
    let certainty = hypermesh::polygon_soup(context, &[mesh.as_ref()])
        .map_err(HypervoxelError::Hypermesh)?
        .certainty;
    let mut triangles = Vec::with_capacity(mesh.triangles.len());
    for (face, &triangle) in mesh.triangles.iter().enumerate() {
        let points = mesh
            .triangle_points(triangle)
            .map_err(HypervoxelError::Hypermesh)?;
        triangles.push(ExactTriangle3::new(
            points.map(|p| [p.x.clone(), p.y.clone(), p.z.clone()]),
            Some(face as u64),
        ));
    }
    let mut surface = ExactTriangleSurfaceMesh::new(triangles);
    surface.hypermesh_construction = Some(
        mesh.construction_evidence()
            .with_predicate_certainty(certainty),
    );
    Ok(hypermesh::MeshOutcome {
        value: ExactTriangleSolidMesh::new(
            surface,
            certainty == hypermesh::MeshCertainty::Certified,
        ),
        certainty,
    })
}
