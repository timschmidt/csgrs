//! Fixed-depth voxel storage and operations on positioned chunks. A tree keeps a root
//! in its owning interner. Chunk access traits distinguish integer grid addresses
//! from binary32 world positions used in display meshing.

mod aabb2d;
mod voxops;
mod voxtree;

pub use aabb2d::Aabb2d;
pub use voxops::{
    VoxOps, VoxOpsBatch, VoxOpsBulkWrite, VoxOpsChunkConfig, VoxOpsChunkLocalContainer,
    VoxOpsChunkWorldContainer, VoxOpsConfig, VoxOpsConvertPositions, VoxOpsDirty, VoxOpsMesh,
    VoxOpsRead, VoxOpsSpatial, VoxOpsSpatial2D, VoxOpsSpatial3D, VoxOpsState, VoxOpsWrite,
};
pub use voxtree::VoxTree;
