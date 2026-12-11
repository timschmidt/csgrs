//! Pool occupancy, interning activity and lifetime high-water marks.

/// Copy of the counters in a memory-instrumented store. The default value has
/// zero in every field. A snapshot from a constructed store includes its sentinel.
/// Raw indexed imports affect occupancy and pattern counts without contributing
/// to canonical cache hits or misses.
#[derive(Debug, Default, Copy, Clone)]
pub struct InternerStats {
    /// Bytes requested for the five fixed node pools.
    pub requested_budget: usize,
    /// Requested bytes rounded down to a whole number of slots. Auxiliary tables and queues use additional memory.
    pub actual_budget: usize,
    /// Sum of the five per-slot element sizes in bytes.
    pub node_size: usize,
    /// Maximum occupied slots including the permanent empty branch.
    pub nodes_capacity: usize,
    /// Slot acquisitions since construction, counting the sentinel and each reuse.
    pub total_allocations: usize,
    /// Slot retirements since construction.
    pub total_deallocations: usize,
    /// Distinct slots issued at least once, including currently recycled slots.
    pub allocated_nodes: usize,
    /// Retired slots currently available on the free list.
    pub recycled_nodes: usize,
    /// Occupied slots including the sentinel, raw reservations and construction branches.
    pub alive_nodes: usize,
    /// Current leaf and branch table entries, including the empty branch.
    pub patterns: usize,
    /// Successful canonical acquisitions that reused an existing entry.
    pub total_cache_hits: usize,
    /// Successful canonical acquisitions that installed a new entry.
    pub total_cache_misses: usize,
    /// Canonical branch acquisitions served from the table.
    pub branch_cache_hits: usize,
    /// Canonical branch acquisitions that added a new pattern.
    pub branch_cache_misses: usize,
    /// Canonical leaf acquisitions served from the table.
    pub leaf_cache_hits: usize,
    /// Canonical leaf acquisitions that added a new pattern.
    pub leaf_cache_misses: usize,
    /// Branch collapse events explicitly reported by tree edits.
    pub collapsed_branches: usize,
    /// Occupied leaf slots, including indexed imports.
    pub leaf_nodes: usize,
    /// Occupied branch slots including the sentinel and unregistered branches.
    pub branch_nodes: usize,
    /// Largest simultaneous occupied-slot count, starting at one for the sentinel.
    pub max_alive_nodes: usize,
    /// Largest numeric slot index issued so far.
    pub max_node_id: usize,
    /// Largest count reached when retaining a branch, including temporary references.
    pub max_branch_ref_count: usize,
    /// Largest count reached when retaining a leaf, including temporary references.
    pub max_leaf_ref_count: usize,
    /// Largest generation recorded after recycling and wrap handling.
    pub max_generation: usize,
    /// Times a retiring slot reached the generation threshold and restarted at zero.
    pub generations_overflows: usize,
}
