//! Exact surfaces from Hyper-owned SVO-DAG storage.

use crate::{
    ExactVoxelFace, ExactVoxelSurfaceTriangleMesh, HypervoxelResult, SvoVoxelGrid,
    exact_voxel_surface_triangle_mesh_from_faces, extract_exposed_faces,
};

/// Expand retained leaves into finest-level sparse entries before extracting faces.
/// Work and storage can grow with the full occupied volume of a compressed leaf.
pub fn extract_svo_exposed_faces(grid: &SvoVoxelGrid) -> HypervoxelResult<Vec<ExactVoxelFace>> {
    extract_exposed_faces(&grid.to_sparse_grid()?)
}

/// Validate the expanded surface and split each accepted quad into two indexed
/// triangles. An empty tree yields an empty face list and a mesh construction error.
pub fn svo_exact_surface_triangle_mesh(
    grid: &SvoVoxelGrid,
) -> HypervoxelResult<ExactVoxelSurfaceTriangleMesh> {
    let faces = extract_svo_exposed_faces(grid)?;
    exact_voxel_surface_triangle_mesh_from_faces(&faces)
}
