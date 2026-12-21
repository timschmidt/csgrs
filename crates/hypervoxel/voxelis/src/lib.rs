//! Sparse voxel octree/DAG storage, editing, and meshing.
//!
//! Start with [`spatial::VoxTree`] for one fixed-depth volume or
//! [`world::VoxChunk`] for a positioned chunk. The `vtm` feature also
//! supplies `world::VoxModel` for chunked model interchange. Shared nodes are owned by
//! [`VoxInterner`], and operations are exposed through the traits in
//! [`spatial`].

#![warn(clippy::cargo)]
#![allow(clippy::needless_range_loop)]
#![allow(clippy::if_not_else)]

pub mod core;
pub mod interner;
pub mod io;
pub mod spatial;
pub mod utils;
pub mod world;

/// Group edits at one tree depth and apply the last write at each local address.
pub use core::Batch;
/// Refer to a node in the interner that issued its slot and generation.
pub use core::BlockId;
/// Select full resolution with zero or skip fine levels with a positive offset.
pub use core::Lod;
/// Set the finest tree level, from zero through six.
pub use core::MaxDepth;
/// Track the current descent level and its inclusive limit together.
pub use core::TraversalDepth;
/// Define a material’s empty value, byte encoding and reduction to coarser cells.
pub use core::VoxelTrait;
/// Own the shared node pool and its references for trees of one material type.
pub use interner::VoxInterner;

// The package example uses u8, which needs the built-in material implementations.
#[cfg(all(doctest, feature = "numeric_voxel_impls"))]
#[doc = include_str!("../README.md")]
mod readme_examples {}
