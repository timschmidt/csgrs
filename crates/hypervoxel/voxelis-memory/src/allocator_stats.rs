//! Optional counters for occupied and retired pool slots.

/// Payload layout and occupancy counters. A default record has all fields zero.
#[derive(Debug, Default)]
pub struct AllocatorStats {
    /// Number of slots currently counted as allocated.
    pub allocated_blocks: usize,
    /// Number of recycled slots available for reuse.
    pub free_blocks: usize,
    /// Stride in bytes, including link padding for a managed pool.
    pub block_size: usize,
    /// Alignment of each slot.
    pub block_align: usize,
    /// Payload capacity times stride in bytes. The vacancy bitmap and allocator overhead are additional.
    pub memory_budget: usize,
}
