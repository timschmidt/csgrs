//! Sparse-grid exact surface triangle mesh construction.

use crate::{
    ExactVoxelSurfaceTriangleMesh, HypervoxelResult, SparseVoxelGrid,
    exact_voxel_surface_triangle_mesh_from_faces, extract_exposed_faces,
};

/// Extract same-level exposed faces from retained cells, then require a nonempty,
/// consistently oriented closed lattice surface. Propagate extraction and topology errors.
pub fn sparse_exact_surface_triangle_mesh(
    grid: &SparseVoxelGrid,
) -> HypervoxelResult<ExactVoxelSurfaceTriangleMesh> {
    let faces = extract_exposed_faces(grid)?;
    exact_voxel_surface_triangle_mesh_from_faces(&faces)
}
