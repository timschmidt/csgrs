//! Fixed-depth voxel storage and operations on positioned chunks. A tree keeps a root
//! in its owning interner. Chunk access traits distinguish integer grid addresses
//! from binary32 world positions used in display meshing.

mod aabb2d;
mod voxops;
mod voxtree;

/// Test closed binary32 bounds in the plane, treating an inverted interval as empty.
pub use aabb2d::Aabb2d;
/// Require local reads, edits, resolution, occupancy queries and dirty tracking together.
pub use voxops::VoxOps;
/// Create and apply buffered edits at the target’s local resolution.
pub use voxops::VoxOpsBatch;
/// Fill or clear a volume, or reset the pending state of a batch.
pub use voxops::VoxOpsBulkWrite;
/// Query chunk counts, edge length and the display scale of cells at a chosen detail level.
pub use voxops::VoxOpsChunkConfig;
/// Look up stored chunks by unsigned local address without inserting missing chunks.
pub use voxops::VoxOpsChunkLocalContainer;
/// Borrow stored chunks by signed address in the world grid.
pub use voxops::VoxOpsChunkWorldContainer;
/// Resolve a detail offset to a grid depth and cell count per axis.
pub use voxops::VoxOpsConfig;
/// Translate between unsigned local indices and signed world grid positions.
pub use voxops::VoxOpsConvertPositions;
/// Mark or acknowledge pending updates to data derived from a root.
pub use voxops::VoxOpsDirty;
/// Append exposed quads to display buffers using naive or greedy meshing.
pub use voxops::VoxOpsMesh;
/// Read a finest-level cell in the half-open local cube of the owning tree.
pub use voxops::VoxOpsRead;
/// Require both planar and three-dimensional placement queries.
pub use voxops::VoxOpsSpatial;
/// Describe a signed planar grid address and its binary32 position and extent.
pub use voxops::VoxOpsSpatial2D;
/// Query a spatial grid address, world origin, center and size.
pub use voxops::VoxOpsSpatial3D;
/// Distinguish an empty root from a uniform occupied leaf or a branch.
pub use voxops::VoxOpsState;
/// Set or clear a local cell immediately or record the change in a batch.
pub use voxops::VoxOpsWrite;
/// Hold a fixed-depth root and copy edited paths in the owning interner.
pub use voxtree::VoxTree;
