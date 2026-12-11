//! Caller-placed voxel chunks with externally owned node storage.

use glam::IVec3;

use super::{VoxChunk, bounds_volume};
use crate::{VoxInterner, VoxelTrait, spatial::VoxOpsBulkWrite};

/// Vector of chunks with room reserved for a dense grid. The caller assigns
/// positions and owns the interner for each chunk. Release populated chunks
/// before removing them or dropping the world while their store is still in use.
/// The default starts with zero dimensions.
pub struct VoxWorld<T: VoxelTrait> {
    /// Grid dimensions used at the last construction or resize.
    pub chunks_size: IVec3,
    /// Product of the grid dimensions, independent of the number of stored chunks.
    pub chunks_len: usize,
    /// Chunks inserted by the caller in their chosen order.
    pub chunks: Vec<VoxChunk<T>>,
}

impl<T: VoxelTrait> Default for VoxWorld<T> {
    /// Start with a zero-dimensional frame and an empty vector with no allocation.
    fn default() -> Self {
        Self {
            chunks_size: IVec3::ZERO,
            chunks_len: 0,
            chunks: Vec::new(),
        }
    }
}

impl<T: VoxelTrait> VoxWorld<T> {
    /// Reserve space for a 32 by 32 by 32 grid with no chunks inserted yet.
    pub fn new() -> Self {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxWorld::new");

        Self::with_size(IVec3::splat(32))
    }

    /// Reserve space for the given nonnegative dimensions. A zero axis gives
    /// zero capacity. Negative dimensions or an unrepresentable capacity panic.
    pub fn with_size(size: IVec3) -> Self {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxWorld::with_size");

        let chunks_len = bounds_volume(size);
        Self {
            chunks_size: size,
            chunks_len,
            chunks: Vec::with_capacity(chunks_len),
        }
    }

    /// Release every chunk root in its owning interner and clear the vector,
    /// preserving dimensions and capacity. All populated chunks must use this store.
    pub fn release_chunks(&mut self, store: &mut VoxInterner<T>) {
        for chunk in &mut self.chunks {
            chunk.clear(store);
        }
        self.chunks.clear();
    }

    /// Discard empty chunks, preserving dimensions and capacity. Panics before
    /// removing any entry if a populated chunk still owns a root in an external store.
    pub fn clear(&mut self) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxWorld::clear");

        assert!(
            self.chunks
                .iter()
                .all(|chunk| chunk.get_root_id().is_empty()),
            "release populated voxel chunks with their owning interner before clearing"
        );
        self.chunks.clear();
    }

    /// Replace the vector with an empty allocation for the new dimensions.
    /// Invalid dimensions, unrepresentable capacity or an outstanding root
    /// cause a panic before any existing entry is removed.
    pub fn resize(&mut self, size: IVec3) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxWorld::resize");

        let replacement = Self::with_size(size);
        self.clear();
        *self = replacement;
    }
}
