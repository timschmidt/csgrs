//! Fixed-capacity pool allocators used by the Voxelis node interner.
//!
//! [`PoolAllocator`] manages its own free list. [`PoolAllocatorLite`] leaves
//! the reuse order to its caller. Both track which issued slots are vacant.

#[cfg(feature = "memory_stats")]
mod allocator_stats;

mod pool_allocator;
mod pool_allocator_lite;

#[cfg(feature = "memory_stats")]
/// Current occupancy and reserved payload layout.
pub use allocator_stats::AllocatorStats;

/// Pool that selects the next recycled slot from its internal free list.
pub use pool_allocator::PoolAllocator;
/// Pool that reuses an explicitly supplied vacant index.
pub use pool_allocator_lite::PoolAllocatorLite;
