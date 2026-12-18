//! Shared voxel values, packed node handles, depth selectors and buffered edits.

mod batch;
mod block_id;
mod lod;
mod max_depth;
mod traversal_depth;
mod voxel;

/// Buffer a uniform base and local overrides until a matching tree applies them.
pub use batch::Batch;
/// Pack node kind, child masks, generation and slot into one store-local handle.
pub use block_id::BlockId;
/// Request a coarser grid by the number of finest levels to omit.
pub use lod::Lod;
/// Validate the depth that fixes the finest grid side length at two to that power.
pub use max_depth::MaxDepth;
/// Pack a traversal level with its maximum and reject an initial level beyond it.
pub use traversal_depth::TraversalDepth;
/// Read and write one fixed-width material value in either byte order.
pub use voxel::ByteConversion;
/// Represent a cell material with a default for empty space and a rule for merging children.
pub use voxel::VoxelTrait;
