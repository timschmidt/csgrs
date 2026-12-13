//! Operations used by trees, buffered edits and world-space chunk containers.

use glam::{IVec2, IVec3, UVec3, Vec2, Vec3};

use crate::{
    Batch, Lod, MaxDepth, VoxInterner, VoxelTrait, utils::mesh::MeshData, world::VoxChunk,
};

/// Read material from a finest-level voxel using the node store that owns its root.
pub trait VoxOpsRead<T: VoxelTrait> {
    /// Return the material, or `None` for an empty cell. Trees and chunks panic outside
    /// the local half-open cube of side `2^depth`. Chunk placement does not offset this address.
    fn get(&self, interner: &VoxInterner<T>, position: IVec3) -> Option<T>;
}

/// Apply or buffer a material edit at a finest-level local address.
pub trait VoxOpsWrite<T: VoxelTrait> {
    /// Set one cell, clearing occupancy for the default value. A tree or chunk returns
    /// whether its root changed. A batch returns true whenever it records the edit, even
    /// when an identical edit was already pending. Out-of-bounds local addresses panic.
    fn set(&mut self, interner: &mut VoxInterner<T>, position: IVec3, voxel: T) -> bool;
}

/// Replace the material throughout a tree or the pending edits in a batch.
pub trait VoxOpsBulkWrite<T: VoxelTrait> {
    /// Set a uniform root in a tree or chunk. In a batch, discard earlier edits and
    /// select the uniform base to apply before subsequent individual writes.
    fn fill(&mut self, interner: &mut VoxInterner<T>, value: T);

    /// Empty a tree or chunk. On a batch, discard pending edits and the uniform base.
    /// Applying that reset batch leaves the target tree as it was.
    fn clear(&mut self, interner: &mut VoxInterner<T>);
}

/// Create and apply edits in the local coordinate frame of a tree or chunk.
pub trait VoxOpsBatch<T: VoxelTrait> {
    /// Create an empty batch at the same finest resolution as the target.
    fn create_batch(&self) -> Batch<T>;

    /// Apply the uniform fill, then the last edit at each addressed voxel.
    /// A tree reports whether its root changed and requires a matching batch depth.
    fn apply_batch(&mut self, interner: &mut VoxInterner<T>, batch: &Batch<T>) -> bool;
}

/// Append binary32 display geometry derived from occupied cells at the requested LOD.
pub trait VoxOpsMesh<T: VoxelTrait> {
    /// Append exposed cell quads at the supplied world offset. A positioned chunk
    /// treats its neighbors as empty and materializes a dense grid for a branch root.
    fn generate_naive_mesh_arrays(
        &self,
        interner: &VoxInterner<T>,
        mesh_data: &mut MeshData,
        offset: Vec3,
        lod: Lod,
    );

    /// Append material-grouped exposed quads at the supplied world offset. The chunk
    /// implementation uses packed occupancy and treats its neighbors as empty.
    fn generate_greedy_mesh_arrays(
        &self,
        interner: &VoxInterner<T>,
        mesh_data: &mut MeshData,
        offset: Vec3,
        lod: Lod,
    );
}

/// Resolution of the sampled grid after coarsening a tree, chunk, batch or model.
pub trait VoxOpsConfig {
    /// Subtract the LOD offset from the finest depth, saturating at the root.
    fn max_depth(&self, lod: Lod) -> MaxDepth;

    /// Return two raised to the reduced depth, including one cell at depth zero.
    fn voxels_per_axis(&self, lod: Lod) -> u32;
}

/// Inspect the root representation without visiting descendant nodes.
pub trait VoxOpsState {
    /// Test whether the root is the empty sentinel.
    fn is_empty(&self) -> bool;

    /// Test whether the root represents one occupied material throughout the cube.
    fn is_leaf(&self) -> bool;
}

/// Track whether derived data for the current root needs rebuilding.
pub trait VoxOpsDirty {
    /// Read the pending-update flag without clearing it.
    fn is_dirty(&self) -> bool;

    /// Request regeneration without editing voxel contents.
    fn mark_dirty(&mut self);

    /// Acknowledge the update without rebuilding any data.
    fn clear_dirty(&mut self);
}

/// Bundle local reads, single-cell writes, resolution, root occupancy and dirty tracking.
pub trait VoxOps<T: VoxelTrait>:
    VoxOpsRead<T> + VoxOpsWrite<T> + VoxOpsConfig + VoxOpsState + VoxOpsDirty
{
}

/// Planar placement in integer grid coordinates and binary32 world units.
pub trait VoxOpsSpatial2D {
    /// Return the signed grid address, measured in units of the implementing object.
    fn position_2d(&self) -> IVec2;

    /// Return the origin in the two world axes.
    fn world_position_2d(&self) -> Vec2;

    /// Return the centre in the same world frame as the origin.
    fn world_center_position_2d(&self) -> Vec2;

    /// Return the span along each world axis.
    fn world_size_2d(&self) -> Vec2;
}

/// Spatial placement of a chunk or other grid object in a binary32 world frame.
pub trait VoxOpsSpatial3D {
    /// Return the signed grid address. A chunk uses one integer step per chunk edge.
    fn position_3d(&self) -> IVec3;

    /// Return the origin on all three world axes. A chunk scales its signed address
    /// by its edge length after conversion to binary32.
    fn world_position_3d(&self) -> Vec3;

    /// Return the centre in world units, half a chunk edge from its origin on each axis.
    fn world_center_position_3d(&self) -> Vec3;

    /// Return the world extents along x, y and z.
    fn world_size_3d(&self) -> Vec3;
}

/// Require both planar and three-dimensional placement interfaces.
pub trait VoxOpsSpatial: VoxOpsSpatial2D + VoxOpsSpatial3D {}

/// Map unsigned local grid addresses to and from signed world grid addresses.
pub trait VoxOpsConvertPositions {
    /// Map a local grid address into the implementer’s signed placement frame.
    fn local_to_world(&self, position: UVec3) -> IVec3;

    /// Map an address in the implementer’s placement domain back to its unsigned grid.
    fn world_to_local(&self, position: IVec3) -> UVec3;
}

/// Describe the local chunk frame and its binary32 display scale.
pub trait VoxOpsChunkConfig {
    /// Return local axis lengths in chunks. A sparse model can have absent sites
    /// inside these bounds and signed sites outside them.
    fn chunk_dimensions(&self) -> UVec3;

    /// Return the stored world-space length of one chunk edge.
    fn chunk_size(&self) -> f32;

    /// Divide the chunk edge length by the number of cells per axis at this LOD.
    fn voxel_size(&self, lod: Lod) -> f32;
}

/// Look up stored chunks by unsigned local grid address. An empty stored chunk
/// still exists.
pub trait VoxOpsChunkLocalContainer<T: VoxelTrait> {
    /// Test storage membership at this local address, independently of the voxel root.
    fn has_local_chunk(&self, position: UVec3) -> bool;

    /// Borrow the stored chunk, or return `None` for an absent address.
    fn local_chunk(&self, position: UVec3) -> Option<&VoxChunk<T>>;

    /// Borrow an existing chunk for editing without inserting a missing one.
    fn local_chunk_mut(&mut self, position: UVec3) -> Option<&mut VoxChunk<T>>;
}

/// Look up stored chunks by signed world grid address.
pub trait VoxOpsChunkWorldContainer<T: VoxelTrait> {
    /// Test membership of the signed address in the chunk store.
    fn has_world_chunk(&self, position: IVec3) -> bool;

    /// Borrow the chunk at that signed address, or return `None` if absent.
    fn world_chunk(&self, position: IVec3) -> Option<&VoxChunk<T>>;

    /// Borrow an existing signed site for editing without creating a chunk.
    fn world_chunk_mut(&mut self, position: IVec3) -> Option<&mut VoxChunk<T>>;
}
