//! Page-backed exact voxel-surface triangle mesh construction.

use crate::{
    ChunkPagedSparseGrid, ExactVoxelSurfaceTriangleMesh, HypervoxelResult,
    exact_voxel_surface_triangle_mesh_from_faces, extract_chunk_paged_exposed_faces,
};

/// Extract faces in page traversal order, then validate their joint lattice topology.
/// Each emitted triangle retains the source address and side across page boundaries.
pub fn chunk_paged_exact_surface_triangle_mesh(
    grid: &ChunkPagedSparseGrid,
) -> HypervoxelResult<ExactVoxelSurfaceTriangleMesh> {
    let faces = extract_chunk_paged_exposed_faces(grid)?;
    exact_voxel_surface_triangle_mesh_from_faces(&faces)
}
