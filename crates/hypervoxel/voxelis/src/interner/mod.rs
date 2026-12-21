//! Hash-consed storage shared by Voxelis trees and chunks.
//!
//! [`VoxInterner`] assigns generation-tagged [`BlockId`] values, deduplicates
//! equal leaves and branches, and recycles slots when reference counts reach
//! zero. IDs are meaningful only with the interner that issued them.

use std::collections::{HashMap, VecDeque, hash_map::Entry};

use voxelis_memory::PoolAllocatorLite;

use crate::{BlockId, VoxelTrait};

mod consts;
mod hash;
mod macros;
#[cfg(feature = "memory_stats")]
mod stats;

/// Tree, octant and table constants shared by interner consumers.
pub use consts::*;
/// Fingerprint table exposed for inspecting registered patterns.
pub use hash::PatternsHashmap;
#[cfg(feature = "memory_stats")]
/// Snapshot of the instrumented store’s pool and pattern counters.
pub use stats::InternerStats;

use hash::{
    IdentityHasherBuilder, compute_branch_hash_for_children, compute_empty_branch_hash,
    compute_leaf_hash_for_value,
};

/// Allocate a node index and initialize its metadata on first issue. A recycled
/// node retains its generation and cleared columns. Keeping the column borrows
/// separate allows a pattern-table entry to remain borrowed during allocation.
macro_rules! allocate_node_slot {
    ($store:ident, $exhausted:expr) => {{
        let fresh = $store.next_index;
        let index = crate::get_next_index_macro!($store, $exhausted);
        if index == fresh {
            $store.ref_counts.allocate(0, None);
            $store.generations.allocate(0, None);
            $store.children.allocate(EMPTY_CHILD, None);
            $store.hashes.allocate(0, None);
        }
        index
    }};
}

/// Eight child handles in octant order. Missing octants carry the empty sentinel.
pub type Children = [BlockId; MAX_CHILDREN];

/// Advances through a full-period probe sequence when two distinct node keys
/// have the same 64-bit fingerprint. The odd increment visits every `u64`
/// value before repeating while dispersing probes for the identity hasher.
#[inline(always)]
const fn next_pattern_key(key: u64) -> u64 {
    key.wrapping_add(0x9E37_79B9_7F4A_7C15)
}

/// A failed acquisition leaves the caller's existing references in place.
#[derive(Debug, PartialEq, Eq)]
pub(crate) enum InternError {
    /// The node is absent and the fixed slot pool cannot accommodate it.
    PoolFull,
    /// The live node already owns the maximum representable reference count.
    ReferenceOverflow,
}

impl std::fmt::Display for InternError {
    /// Distinguish the fixed node budget from saturation of an individual count.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::PoolFull => "Out of memory",
            Self::ReferenceOverflow => "voxel node reference count exceeds u32",
        })
    }
}

impl std::error::Error for InternError {}

/// Memory-budgeted owner of deduplicated voxel DAG nodes.
pub struct VoxInterner<T> {
    /// Branch and leaf maps keyed by collision-resolved fingerprints.
    patterns: [PatternsHashmap; 2],
    /// Recycled slots in last-in, first-out allocation order.
    free_indices: Vec<u32>,
    /// First never-issued slot. Capacity marks the end of the pool.
    next_index: u32,
    /// Incoming references from owners and occupied parent edges, indexed by slot.
    ref_counts: PoolAllocatorLite<u32>,
    /// Slot reuse counters carried in issued handles.
    generations: PoolAllocatorLite<u16>,
    /// Eight ordered child handles per branch. An absent edge uses the empty sentinel.
    children: PoolAllocatorLite<Children>,
    /// Initialized material for each issued slot, with room reserved up to capacity.
    values: Vec<T>,
    /// Table key assigned to each registered slot, including collision displacement.
    hashes: PoolAllocatorLite<u64>,
    /// Whether either table has ever required displacement, tracked separately per table.
    has_pattern_collisions: [bool; 2],
    /// Number of slots in each fixed pool, including slot zero.
    capacity: usize,
    /// Permanent empty handle stored at slot zero.
    empty_branch_id: BlockId,
    /// Fingerprint assigned to the sentinel at construction.
    empty_branch_hash: u64,
    /// Pending final-reference decrements in child insertion order.
    release_queue: VecDeque<BlockId>,
    #[cfg(feature = "memory_stats")]
    /// Activity counters present with memory instrumentation.
    stats: InternerStats,
}

impl<T: VoxelTrait> VoxInterner<T> {
    /// Initial entry reservation for each pattern table, independent of the node budget.
    const INITIAL_CAPACITY: usize = 16384;

    /// Round down to complete node slots, including the empty sentinel.
    /// The widest column must fit the host's vector layout independently
    /// of the u32 index limit. This check does not allocate the columns.
    pub(crate) fn node_capacity(budget: usize) -> Result<usize, &'static str> {
        let slots = budget / Self::node_size();
        if slots == 0 {
            return Err("Requested budget is too small");
        }
        if slots >= u32::MAX as usize
            || std::alloc::Layout::array::<Children>(slots).is_err()
            || std::alloc::Layout::array::<T>(slots).is_err()
        {
            return Err("Requested budget is too large");
        }
        Ok(slots)
    }

    /// Creates an interner whose node pools fit within `requested_budget`.
    ///
    /// The usable budget is rounded down to a whole number of node slots.
    ///
    /// # Panics
    ///
    /// Panics when the budget cannot hold one node or would require `u32::MAX`
    /// or more slots, or a pool column exceeds the host vector size limit.
    /// Map storage and release scratch are outside the pool budget.
    pub fn with_memory_budget(requested_budget: usize) -> Self {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxInterner::with_memory_budget");

        let nodes_capacity =
            Self::node_capacity(requested_budget).unwrap_or_else(|reason| panic!("{reason}"));

        let free_indices = Vec::with_capacity(nodes_capacity);

        let mut ref_counts = PoolAllocatorLite::new(nodes_capacity);
        let mut generations = PoolAllocatorLite::new(nodes_capacity);
        let mut children = PoolAllocatorLite::new(nodes_capacity);
        let mut values = Vec::with_capacity(nodes_capacity);
        let mut hashes = PoolAllocatorLite::new(nodes_capacity);

        let mut branch_patterns =
            HashMap::with_capacity_and_hasher(Self::INITIAL_CAPACITY, IdentityHasherBuilder);
        let leafs_patterns =
            HashMap::with_capacity_and_hasher(Self::INITIAL_CAPACITY, IdentityHasherBuilder);

        let empty_branch_hash = compute_empty_branch_hash();

        let empty_branch_index = 0;
        let empty_branch_generation = 0;
        let empty_branch_id =
            BlockId::new_branch(empty_branch_index, empty_branch_generation, 0, 0);
        assert_eq!(empty_branch_id, BlockId::EMPTY, "Empty branch id mismatch");

        ref_counts.allocate(0, None);
        generations.allocate(empty_branch_generation, None);
        children.allocate(EMPTY_CHILD, None);
        values.push(T::default());
        hashes.allocate(empty_branch_hash, None);
        branch_patterns.insert(empty_branch_hash, empty_branch_id);

        let release_queue = VecDeque::with_capacity(PREALLOCATED_STACK_SIZE.min(nodes_capacity));

        let next_index = empty_branch_index + 1;

        #[cfg(feature = "debug_trace_ref_counts")]
        {
            println!("empty_branch_hash: {empty_branch_hash:X}");
            println!("empty_branch_id: {empty_branch_id:?}");
            println!("next_index: {next_index}");
        }

        #[cfg(feature = "memory_stats")]
        let stats = InternerStats {
            requested_budget,
            actual_budget: nodes_capacity * Self::node_size(),
            node_size: Self::node_size(),
            nodes_capacity,
            total_allocations: 1,
            total_deallocations: 0,
            allocated_nodes: 1,
            recycled_nodes: 0,
            alive_nodes: 1,
            patterns: 1,
            total_cache_hits: 0,
            total_cache_misses: 0,
            branch_cache_hits: 0,
            branch_cache_misses: 0,
            leaf_cache_hits: 0,
            leaf_cache_misses: 0,
            collapsed_branches: 0,
            leaf_nodes: 0,
            branch_nodes: 1,
            max_alive_nodes: 1,
            max_node_id: 0,
            max_branch_ref_count: 0,
            max_leaf_ref_count: 0,
            max_generation: 0,
            generations_overflows: 0,
        };

        Self {
            free_indices,
            next_index,
            ref_counts,
            generations,
            children,
            values,
            hashes,
            patterns: [branch_patterns, leafs_patterns],
            has_pattern_collisions: [false; 2],
            capacity: nodes_capacity,
            empty_branch_id,
            empty_branch_hash,
            release_queue,
            #[cfg(feature = "memory_stats")]
            stats,
        }
    }

    #[inline(always)]
    /// Sum of the per-slot sizes for counts, generations, children, values and keys.
    pub const fn node_size() -> usize {
        PoolAllocatorLite::<u32>::block_size() + // ref_count
        PoolAllocatorLite::<u16>::block_size() + // generation
        PoolAllocatorLite::<Children>::block_size() + // children
        std::mem::size_of::<T>() + // value
        PoolAllocatorLite::<u64>::block_size() // hash
    }

    #[inline(always)]
    /// Borrow a live leaf material or branch aggregate from its issuing interner.
    pub fn get_value(&self, block_id: &BlockId) -> &T {
        debug_assert!(
            self.is_valid_block_id(block_id),
            "Invalid block id: {block_id:?}"
        );

        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxInterner::get_value");

        &self.values[block_id.index() as usize]
    }

    #[inline(always)]
    /// Copy the eight child handles of a live branch without retaining them.
    pub fn get_children(&self, block_id: &BlockId) -> Children {
        debug_assert!(block_id.is_branch(), "Cannot get children for value node",);
        debug_assert!(
            self.is_valid_block_id(block_id),
            "Invalid block id: {block_id:?}"
        );

        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxInterner::get_children");

        *self.children.get(block_id.index())
    }

    #[inline(always)]
    /// Borrow the octant array of a live branch until the next mutable store access.
    pub fn get_children_ref(&self, block_id: &BlockId) -> &Children {
        debug_assert!(block_id.is_branch(), "Cannot get children for value node",);
        debug_assert!(
            self.is_valid_block_id(block_id),
            "Invalid block id: {block_id:?}"
        );

        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxInterner::get_children_ref");

        self.children.get(block_id.index())
    }

    #[inline(always)]
    /// Borrow a child handle by value from a live branch. An octant outside 0..8 panics.
    pub fn get_child_id(&self, block_id: &BlockId, index: usize) -> BlockId {
        debug_assert!(block_id.is_branch(), "Cannot get children for value node",);
        debug_assert!(
            self.is_valid_block_id(block_id),
            "Invalid block id: {block_id:?}"
        );

        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxInterner::get_child_id");

        self.children.get(block_id.index())[index]
    }

    #[inline(always)]
    /// Read the live reference count for a handle from this store.
    pub fn get_ref(&self, block_id: &BlockId) -> u32 {
        debug_assert!(
            self.is_valid_block_id(block_id),
            "Invalid block id: {block_id:?}"
        );

        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxInterner::get_ref");

        *self.ref_counts.get(block_id.index())
    }

    /// Acquire one reference to a live node. Saturation panics before mutation.
    #[inline(always)]
    pub fn inc_ref(&mut self, block_id: &BlockId) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxInterner::inc_ref");
        self.retain(block_id, 1)
            .expect("voxel node reference count exceeds u32");
    }

    /// Release one owned reference. A final release recycles an ordinary slot and returns true.
    /// The sentinel remains registered. An unowned release panics before decrementing.
    /// This shallow operation requires the caller to account separately for a retired branch’s edges.
    pub fn dec_ref(&mut self, block_id: &BlockId) -> bool {
        debug_assert!(
            self.is_valid_block_id(block_id),
            "Invalid block id: {block_id:?}"
        );

        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxInterner::dec_ref");

        let block_index = block_id.index();

        let ref_count = self.ref_counts.get_mut(block_index);
        *ref_count = ref_count
            .checked_sub(1)
            .expect("insufficient voxel node references");

        if *ref_count == 0 && !block_id.is_empty() {
            self.remove_pattern(*block_id);

            self.recycle(block_id);

            true
        } else {
            false
        }
    }

    /// Retain one reference per occupied octant except `index`. An index
    /// outside the array skips none. Saturation rolls back the entire group.
    pub fn inc_child_refs(&mut self, children: &Children, index: usize) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxInterner::inc_child_refs");
        self.retain_child_refs(children, index)
            .expect("voxel node reference count exceeds u32");
    }

    /// Retain each occupied edge, counting repeated child handles separately.
    /// A saturated count causes a panic with all original counts preserved.
    pub fn inc_all_child_refs(&mut self, children: &Children) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxInterner::inc_all_child_refs");
        self.retain_child_refs(children, MAX_CHILDREN)
            .expect("voxel node reference count exceeds u32");
    }

    /// Retain all occupied edges except the skipped octant. Undo just the
    /// increments on overflow. A raw imported child can legitimately return
    /// to zero references while awaiting its first root or parent.
    pub(crate) fn retain_child_refs(
        &mut self,
        children: &Children,
        skip: usize,
    ) -> Result<(), InternError> {
        for (i, child) in children.iter().enumerate() {
            if i == skip || child.is_empty() {
                continue;
            }
            if let Err(error) = self.retain(child, 1) {
                for (j, prior) in children[..i].iter().enumerate() {
                    if j != skip && !prior.is_empty() {
                        *self.ref_counts.get_mut(prior.index()) -= 1;
                    }
                }
                return Err(error);
            }
            #[cfg(feature = "debug_trace_ref_counts")]
            println!(
                "Retained octant {i}: {child:?}, ref_count: {}",
                self.get_ref(child)
            );
        }
        Ok(())
    }

    /// Acquire several references at once. Overflow panics before mutation.
    pub fn inc_ref_by(&mut self, block_id: &BlockId, count: u32) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxInterner::inc_ref_by");

        #[cfg(feature = "debug_trace_ref_counts")]
        println!("Incrementing ref count for block: {block_id:?} by {count}");

        self.retain(block_id, count)
            .expect("voxel node reference count exceeds u32");
    }

    /// Acquire the requested references only if their addition fits this node.
    pub(crate) fn retain(&mut self, block_id: &BlockId, count: u32) -> Result<(), InternError> {
        debug_assert!(
            self.is_valid_block_id(block_id),
            "Invalid block id: {block_id:?}"
        );

        let refs = self.ref_counts.get_mut(block_id.index());
        *refs = refs
            .checked_add(count)
            .ok_or(InternError::ReferenceOverflow)?;

        #[cfg(feature = "memory_stats")]
        {
            if block_id.is_branch() {
                self.stats.max_branch_ref_count = self
                    .stats
                    .max_branch_ref_count
                    .max(*self.ref_counts.get(block_id.index()) as usize);
            } else {
                self.stats.max_leaf_ref_count = self
                    .stats
                    .max_leaf_ref_count
                    .max(*self.ref_counts.get(block_id.index()) as usize);
            }
        }
        Ok(())
    }

    /// Release a batch of owned references, recycling the slot on its last
    /// reference. The caller accounts for outgoing edges separately when
    /// releasing a branch this way. The sentinel stays registered. A decrement above the live count panics.
    pub fn dec_ref_by(&mut self, block_id: &BlockId, count: u32) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxInterner::dec_ref_by");

        #[cfg(feature = "debug_trace_ref_counts")]
        println!("Decrementing ref count for block: {block_id:?} by {count}");

        let block_index = block_id.index();

        let ref_count = self.ref_counts.get_mut(block_index);

        if count == 0 {
            return;
        }
        *ref_count = ref_count
            .checked_sub(count)
            .expect("insufficient voxel node references");

        if *ref_count == 0 && !block_id.is_empty() {
            self.remove_pattern(*block_id);

            self.recycle(block_id);
        }
    }

    /// Release one owned root reference. The sentinel survives its last reference.
    /// A release without a reference panics. When an ordinary node loses its last
    /// reference, retire its outgoing edges and recycle its slot. The FIFO
    /// work queue reuses processed entries and can grow with the pending frontier.
    pub fn dec_ref_recursive(&mut self, block_id: &BlockId) {
        debug_assert!(
            self.is_valid_block_id(block_id),
            "Invalid block id: {block_id:?}"
        );

        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxInterner::dec_ref_recursive");

        self.release_queue.push_back(*block_id);

        #[cfg(feature = "debug_trace_ref_counts")]
        {
            println!("dec_ref_recursive block_id: {block_id:?}");
            self.trace_node(*block_id);
        }

        while let Some(current_id) = self.release_queue.pop_front() {
            #[cfg(debug_assertions)]
            assert!(self.is_valid_block_id(&current_id));

            #[cfg(feature = "debug_trace_ref_counts")]
            {
                println!("Processing: {current_id:?}");
                self.trace_node(current_id);
            }

            let current_index = current_id.index();
            let ref_count = self.ref_counts.get_mut(current_index);

            #[cfg(feature = "debug_trace_ref_counts")]
            let current_ref_count = *ref_count;
            *ref_count = ref_count
                .checked_sub(1)
                .expect("insufficient voxel node references");

            #[cfg(feature = "debug_trace_ref_counts")]
            println!("    ref_count = {current_ref_count} -> {ref_count}");

            if *ref_count == 0 && !current_id.is_empty() {
                for child in self.children.get(current_index) {
                    if !child.is_empty() {
                        #[cfg(debug_assertions)]
                        assert!(self.is_valid_block_id(child));

                        let child_ref_count = self.ref_counts.get_mut(child.index());
                        if *child_ref_count > 1 {
                            #[cfg(feature = "debug_trace_ref_counts")]
                            println!(
                                "      handling child: {child:?} ref_count: {} -> {} in place",
                                *child_ref_count,
                                *child_ref_count - 1,
                            );
                            *child_ref_count -= 1;
                        } else {
                            #[cfg(feature = "debug_trace_ref_counts")]
                            println!(
                                "      adding child:   {child:?} ref_count: {child_ref_count}",
                            );
                            self.release_queue.push_back(*child);
                        }
                    }
                }

                self.remove_pattern(current_id);

                self.recycle(&current_id);
            }
        }

        #[cfg(feature = "debug_trace_ref_counts")]
        println!(
            " ...done release queue capacity: {}",
            self.release_queue.capacity()
        );
    }

    /// Release one shallow reference per occupied edge, including repeated handles.
    /// Use this when another owner retains the referenced subtrees or accounts for their edges.
    pub fn dec_child_refs(&mut self, children: &Children) {
        #[cfg(feature = "debug_trace_ref_counts")]
        {
            println!("Decrementing ref count for children: {children:?}");

            for (i, child_id) in children.iter().enumerate() {
                if !child_id.is_empty() {
                    let current_ref_count = self.get_ref(child_id);

                    let _recycled = self.dec_ref(child_id);

                    println!(
                        "  [{i}] Decrementing ref count for child_id: {child_id:?} ref_count: {current_ref_count} -> {}",
                        if _recycled { 0 } else { self.get_ref(child_id) },
                    );
                }
            }
        }

        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxInterner::dec_child_refs");

        #[cfg(not(feature = "debug_trace_ref_counts"))]
        for child_id in children.iter() {
            if !child_id.is_empty() {
                self.dec_ref(child_id);
            }
        }
    }

    /// Recycle a private, unregistered nonempty slot after accounting for all owners and edges.
    /// Advances its finite generation. Registered nodes are retired by the release methods.
    pub fn recycle(&mut self, block_id: &BlockId) {
        #[cfg(feature = "debug_trace_ref_counts")]
        println!("recycle block_id: {block_id:?}");

        assert!(
            block_id != &self.empty_branch_id,
            "Cannot recycle empty branch",
        );

        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxInterner::recycle");

        let block_index = block_id.index();

        // Reset every payload before making the slot available for reuse.
        self.values[block_index as usize] = T::default();
        *self.children.get_mut(block_index) = EMPTY_CHILD;
        *self.hashes.get_mut(block_index) = 0;
        *self.ref_counts.get_mut(block_index) = 0;
        let generation = self.generations.get_mut(block_index);
        *generation += 1;

        if *generation >= BlockId::MAX_GENERATION {
            *generation = 0;

            #[cfg(feature = "memory_stats")]
            {
                self.stats.generations_overflows += 1;
            }
        }

        #[cfg(feature = "memory_stats")]
        {
            self.stats.max_generation = self.stats.max_generation.max(*generation as usize);
        }

        debug_assert!(
            !self.free_indices.contains(&block_index),
            "Double free detected!"
        );

        self.free_indices.push(block_index);

        #[cfg(feature = "memory_stats")]
        {
            self.stats.alive_nodes -= 1;
            self.stats.total_deallocations += 1;
            self.stats.recycled_nodes += 1;
            let is_leaf = block_id.is_leaf();
            self.stats.leaf_nodes -= is_leaf as usize;
            self.stats.branch_nodes -= (!is_leaf) as usize;
            debug_assert_eq!(
                self.stats.alive_nodes,
                self.stats.branch_nodes + self.stats.leaf_nodes
            );
        }

        #[cfg(feature = "debug_trace_ref_counts")]
        println!("  Node recycled");
    }

    /// Acquire one owned reference to a nondefault leaf. A full pool can still
    /// satisfy a cache hit. The empty material, a saturated count or a miss in a full pool panics.
    #[inline(always)]
    pub fn get_or_create_leaf(&mut self, value: T) -> BlockId {
        self.intern_leaf(value)
            .unwrap_or_else(|error| panic!("{error}"))
    }

    /// Acquire a leaf or report a full pool or saturated live reference count.
    pub(crate) fn intern_leaf(&mut self, value: T) -> Result<BlockId, InternError> {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxInterner::get_or_create_leaf");

        let fingerprint = compute_leaf_hash_for_value(&value);
        self.get_or_create_leaf_with_fingerprint(value, fingerprint)
    }

    /// Compare candidate leaf values within a fingerprint probe sequence.
    #[inline(always)]
    fn get_or_create_leaf_with_fingerprint(
        &mut self,
        value: T,
        fingerprint: u64,
    ) -> Result<BlockId, InternError> {
        let mut pattern_key = fingerprint;
        loop {
            match self.patterns[PATTERNS_TYPE_LEAF].entry(pattern_key) {
                Entry::Occupied(entry) => {
                    let existing_id = *entry.get();
                    if !self.is_valid_block_id(&existing_id) {
                        #[cfg(feature = "debug_trace_ref_counts")]
                        self.dump_patterns();

                        panic!(
                            "Expired node in patterns: {existing_id:?} pattern key = {pattern_key:X}"
                        );
                    }
                    if self.values[existing_id.index() as usize] == value {
                        self.retain(&existing_id, 1)?;

                        #[cfg(feature = "debug_trace_ref_counts")]
                        println!(
                            "get_or_create_leaf: value: {value} fingerprint = {fingerprint:X} pattern_key = {pattern_key:X} existing_id = {existing_id:?} ref_count: {}",
                            self.get_ref(&existing_id)
                        );

                        #[cfg(feature = "memory_stats")]
                        {
                            self.stats.total_cache_hits += 1;
                            self.stats.leaf_cache_hits += 1;
                        }

                        return Ok(existing_id);
                    }

                    pattern_key = next_pattern_key(pattern_key);
                }
                Entry::Vacant(entry) => {
                    if pattern_key != fingerprint {
                        self.has_pattern_collisions[PATTERNS_TYPE_LEAF] = true;
                    }
                    let index = allocate_node_slot!(self, return Err(InternError::PoolFull));

                    let generation = *self.generations.get(index);

                    let block_id = BlockId::new_leaf(index, generation);

                    entry.insert(block_id);

                    self.set_slot_value(index, value);
                    *self.hashes.get_mut(index) = pattern_key;

                    debug_assert_eq!(
                        self.get_ref(&block_id),
                        0,
                        "New node should have zero ref count"
                    );

                    self.inc_ref(&block_id);

                    #[cfg(feature = "debug_trace_ref_counts")]
                    println!(
                        "get_or_create_leaf: value: {value} fingerprint = {fingerprint:X} pattern_key = {pattern_key:X} new_id = {block_id:?} ref_count: {}",
                        self.get_ref(&block_id)
                    );

                    #[cfg(feature = "memory_stats")]
                    {
                        self.stats.leaf_nodes += 1;
                        self.stats.patterns += 1;
                        self.stats.total_cache_misses += 1;
                        self.stats.leaf_cache_misses += 1;
                    }

                    return Ok(block_id);
                }
            }
        }
    }

    /// Interns a branch and transfers ownership of the supplied child references.
    ///
    /// Every non-empty child must already have one reference held for this
    /// call. A cache hit consumes those references and returns a reference to
    /// the existing branch; a miss retains them in the newly created branch.
    #[inline(always)]
    pub fn get_or_create_branch(&mut self, children: Children, types: u8, mask: u8) -> BlockId {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxInterner::get_or_create_branch");

        self.intern_branch(children, types, mask)
            .unwrap_or_else(|error| panic!("{error}"))
    }

    /// Transfer the supplied nonempty child references on success. The caller
    /// retains all of them on pool exhaustion or reference count saturation.
    pub(crate) fn intern_branch(
        &mut self,
        children: Children,
        types: u8,
        mask: u8,
    ) -> Result<BlockId, InternError> {
        let fingerprint = compute_branch_hash_for_children(&children, types, mask);
        self.get_or_create_branch_with_fingerprint(children, types, mask, fingerprint)
    }

    /// Compare oriented octant slots and masks within a fingerprint probe sequence.
    #[inline(always)]
    fn get_or_create_branch_with_fingerprint(
        &mut self,
        children: Children,
        types: u8,
        mask: u8,
        fingerprint: u64,
    ) -> Result<BlockId, InternError> {
        let mut pattern_key = fingerprint;
        loop {
            match self.patterns[PATTERNS_TYPE_BRANCH].entry(pattern_key) {
                Entry::Occupied(entry) => {
                    let existing_id = *entry.get();
                    assert!(
                        self.is_valid_block_id(&existing_id),
                        "Expired node in patterns: {existing_id:?} pattern key = {pattern_key:X}"
                    );
                    if existing_id.types() == types
                        && existing_id.mask() == mask
                        && self.children.get(existing_id.index()) == &children
                    {
                        #[cfg(feature = "debug_trace_ref_counts")]
                        println!(
                            "get_or_create_branch: children: {children:?} fingerprint = {fingerprint:X} pattern_key = {pattern_key:X} existing_id = {existing_id:?}"
                        );

                        self.retain(&existing_id, 1)?;
                        self.dec_child_refs(&children);

                        #[cfg(debug_assertions)]
                        self.ensure_valid_children(&children);

                        #[cfg(feature = "memory_stats")]
                        {
                            self.stats.total_cache_hits += 1;
                            self.stats.branch_cache_hits += 1;
                        }

                        return Ok(existing_id);
                    }

                    pattern_key = next_pattern_key(pattern_key);
                }
                Entry::Vacant(entry) => {
                    if pattern_key != fingerprint {
                        self.has_pattern_collisions[PATTERNS_TYPE_BRANCH] = true;
                    }
                    let index = allocate_node_slot!(self, return Err(InternError::PoolFull));

                    let generation = *self.generations.get(index);

                    let block_id = BlockId::new_branch(index, generation, types, mask);

                    debug_assert_ne!(block_id, BlockId::INVALID, "Invalid block id");

                    entry.insert(block_id);

                    // Cache the aggregate value used by coarser-LOD reads.
                    let values: [T; 8] =
                        std::array::from_fn(|i| self.values[children[i].index() as usize]);
                    let average = T::average(&values);

                    *self.children.get_mut(index) = children;
                    self.set_slot_value(index, average);
                    *self.hashes.get_mut(index) = pattern_key;

                    #[cfg(feature = "debug_trace_ref_counts")]
                    println!(
                        "get_or_create_branch: children: {children:?} fingerprint = {fingerprint:X} pattern_key = {pattern_key:X} new_id: {block_id:?} types: {types:2X} mask: {mask:2X}"
                    );

                    debug_assert_eq!(
                        self.get_ref(&block_id),
                        0,
                        "New node should have zero ref count"
                    );

                    self.inc_ref(&block_id);

                    #[cfg(feature = "memory_stats")]
                    {
                        self.stats.branch_nodes += 1;
                        self.stats.patterns += 1;
                        self.stats.total_cache_misses += 1;
                        self.stats.branch_cache_misses += 1;
                    }

                    return Ok(block_id);
                }
            }
        }
    }

    #[cfg(feature = "memory_stats")]
    /// Record one branch collapse in the instrumentation counters.
    pub fn bump_collapsed_branches(&mut self) {
        self.stats.collapsed_branches += 1;
    }

    /// Allocate an unregistered, empty construction branch with one owned reference.
    /// Panics when the pool has no available slot.
    pub fn create_empty_branch(&mut self) -> BlockId {
        let index = allocate_node_slot!(self, panic!("Out of memory"));

        let generation = *self.generations.get(index);

        self.set_slot_value(index, T::default());
        let block_id = BlockId::new_branch(index, generation, 0, 0);

        debug_assert_ne!(block_id, BlockId::INVALID, "Invalid block id");

        *self.children.get_mut(index) = EMPTY_CHILD;

        #[cfg(feature = "debug_trace_ref_counts")]
        println!("create_empty_branch: new_id: {block_id:?}");

        #[cfg(feature = "memory_stats")]
        {
            self.stats.branch_nodes += 1;
        }

        debug_assert_eq!(
            self.get_ref(&block_id),
            0,
            "New node should have zero ref count"
        );

        self.inc_ref(&block_id);

        block_id
    }

    /// Allocate an unregistered construction branch with one reference and the supplied
    /// octants. Supply consistent masks and transfer one reference for each occupied edge.
    /// This constructor does not compute the aggregate material. A full pool panics.
    pub fn create_branch(&mut self, children: Children, types: u8, mask: u8) -> BlockId {
        let index = allocate_node_slot!(self, panic!("Out of memory"));

        let generation = *self.generations.get(index);

        self.set_slot_value(index, T::default());
        let block_id = BlockId::new_branch(index, generation, types, mask);

        debug_assert_ne!(block_id, BlockId::INVALID, "Invalid block id");

        *self.children.get_mut(index) = children;

        #[cfg(feature = "debug_trace_ref_counts")]
        println!(
            "create_branch: children: {children:?} new_id: {block_id:?} types: {types:2X} mask: {mask:2X}"
        );

        #[cfg(feature = "memory_stats")]
        {
            self.stats.branch_nodes += 1;
        }

        debug_assert_eq!(
            self.get_ref(&block_id),
            0,
            "New node should have zero ref count"
        );

        self.inc_ref(&block_id);

        block_id
    }

    /// Replace one octant of a privately owned unregistered branch and return its updated
    /// packed handle. Supply the resulting masks and manage both edge counts. The stored
    /// aggregate is unchanged. An index outside 0..8 panics.
    pub fn update_branch(
        &mut self,
        block_id: &BlockId,
        child_id: &BlockId,
        child_index: usize,
        types: u8,
        mask: u8,
    ) -> BlockId {
        let block_index = block_id.index();

        let new_block_id = BlockId::new_branch(block_index, block_id.generation(), types, mask);

        debug_assert_ne!(new_block_id, BlockId::INVALID, "Invalid block id");

        self.children.get_mut(block_index)[child_index] = *child_id;

        #[cfg(feature = "debug_trace_ref_counts")]
        println!(
            "update_branch: block_id: {block_id:?} child_id: {child_id:?} child_index: {child_index} new_id: {new_block_id:?} types: {types:2X} mask: {mask:2X}"
        );

        new_block_id
    }

    /// Reserve the next generation-zero slot at the requested index for a trusted indexed
    /// import. It starts with zero references. Complete it once with `deserialize_branch`.
    /// A full pool, index mismatch or nonzero generation panics before reservation.
    pub fn preallocate_branch_id(&mut self, index: u32, types: u8, mask: u8) -> BlockId {
        self.reserve_import_slot(index);
        self.set_slot_value(index, T::default());

        #[cfg(feature = "memory_stats")]
        {
            self.stats.branch_nodes += 1;
        }
        BlockId::new_branch(index, 0, types, mask)
    }

    /// Install one nondefault material in the next generation-zero slot for a trusted
    /// indexed import. This registers its own pattern with zero initial references.
    /// An empty material, unexpected slot or generation, or full pool panics before reservation.
    pub fn deserialize_leaf(&mut self, index: u32, value: T) -> BlockId {
        let fingerprint = compute_leaf_hash_for_value(&value);
        let pattern_key = self.vacant_pattern_key(PATTERNS_TYPE_LEAF, fingerprint);

        self.reserve_import_slot(index);

        let block_id = BlockId::new_leaf(index, 0);

        self.set_slot_value(index, value);
        *self.hashes.get_mut(index) = pattern_key;

        self.patterns[PATTERNS_TYPE_LEAF].insert(pattern_key, block_id);
        if pattern_key != fingerprint {
            self.has_pattern_collisions[PATTERNS_TYPE_LEAF] = true;
        }

        #[cfg(feature = "memory_stats")]
        {
            self.stats.leaf_nodes += 1;
            self.stats.patterns += 1;
        }
        block_id
    }

    /// Complete a previously reserved branch exactly once, registering its pattern and
    /// retaining one reference per occupied octant. All child slots must already exist,
    /// including reservations for forward references. Supply an acyclic graph and its
    /// correct aggregate. Invalid masks, repeated completion and edge saturation panic.
    /// Use the VTM model reader for validation of the complete serialized graph.
    pub fn deserialize_branch(
        &mut self,
        block_id: BlockId,
        children: Children,
        types: u8,
        mask: u8,
        average: T,
    ) {
        assert!(
            block_id.is_branch() && !block_id.is_empty() && self.is_valid_block_id(&block_id),
            "invalid raw branch reservation"
        );
        let index = block_id.index();
        assert!(
            self.patterns[PATTERNS_TYPE_BRANCH]
                .get(self.hashes.get(index))
                .is_none_or(|registered| registered.index() != index),
            "branch already registered"
        );
        self.ensure_valid_children(&children);
        assert!(
            mask != 0 && (types, mask) == (block_id.types(), block_id.mask()),
            "inconsistent reserved branch masks"
        );
        for (octant, child) in children.iter().enumerate() {
            assert_eq!(
                !child.is_empty(),
                mask & (1 << octant) != 0,
                "inconsistent occupied octant"
            );
            assert_eq!(
                child.is_leaf(),
                types & (1 << octant) != 0,
                "inconsistent octant type"
            );
        }
        let fingerprint = compute_branch_hash_for_children(&children, types, mask);
        let pattern_key = self.vacant_pattern_key(PATTERNS_TYPE_BRANCH, fingerprint);

        self.inc_all_child_refs(&children);

        *self.children.get_mut(index) = children;
        self.set_slot_value(index, average);
        *self.hashes.get_mut(index) = pattern_key;

        self.patterns[PATTERNS_TYPE_BRANCH].insert(pattern_key, block_id);
        if pattern_key != fingerprint {
            self.has_pattern_collisions[PATTERNS_TYPE_BRANCH] = true;
        }

        #[cfg(feature = "memory_stats")]
        {
            self.stats.patterns += 1;
        }
    }

    /// Initialize a newly issued slot or replace the material of an existing slot.
    /// Fresh indices are issued consecutively and the vector reserves the full
    /// pool capacity at construction.
    fn set_slot_value(&mut self, index: u32, value: T) {
        let index = index as usize;
        if index == self.values.len() {
            self.values.push(value);
        } else {
            self.values[index] = value;
        }
    }

    /// Claim the next allocator slot for the legacy indexed importer. Check
    /// both the expected index and generation before consuming any capacity.
    fn reserve_import_slot(&mut self, expected: u32) {
        let next = self.free_indices.last().copied().unwrap_or(self.next_index);
        assert!((next as usize) < self.capacity, "Out of memory");
        assert_eq!(next, expected, "Invalid block id");
        if next != self.next_index {
            assert_eq!(*self.generations.get(next), 0, "Invalid generation");
        }
        allocate_node_slot!(self, panic!("Out of memory"));
    }

    #[inline]
    /// Find a free key along the full-period displacement sequence for this table.
    fn vacant_pattern_key(&self, pattern_type: usize, fingerprint: u64) -> u64 {
        let mut pattern_key = fingerprint;
        while self.patterns[pattern_type].contains_key(&pattern_key) {
            pattern_key = next_pattern_key(pattern_key);
        }
        pattern_key
    }

    /// Removes one logical open-addressed entry and closes the following probe
    /// cluster. Closing the cluster is necessary because later colliding keys
    /// must remain discoverable from their original fingerprints.
    #[inline]
    fn remove_pattern(&mut self, block_id: BlockId) {
        let pattern_type = block_id.is_leaf() as usize;
        let removed_key = *self.hashes.get(block_id.index());
        match self.patterns[pattern_type].entry(removed_key) {
            Entry::Occupied(entry) if *entry.get() == block_id => {
                entry.remove();
            }
            _ => return, // A private construction branch has no pattern entry.
        }
        #[cfg(feature = "memory_stats")]
        {
            self.stats.patterns -= 1;
        }

        if !self.has_pattern_collisions[pattern_type] {
            return;
        }

        let mut displaced = Vec::new();
        let mut pattern_key = next_pattern_key(removed_key);
        while let Some(displaced_id) = self.patterns[pattern_type].remove(&pattern_key) {
            displaced.push(displaced_id);
            pattern_key = next_pattern_key(pattern_key);
        }

        for displaced_id in displaced {
            let fingerprint = if displaced_id.is_empty() {
                self.empty_branch_hash
            } else if displaced_id.is_leaf() {
                compute_leaf_hash_for_value(&self.values[displaced_id.index() as usize])
            } else {
                compute_branch_hash_for_children(
                    self.children.get(displaced_id.index()),
                    displaced_id.types(),
                    displaced_id.mask(),
                )
            };
            let pattern_key = self.vacant_pattern_key(pattern_type, fingerprint);
            self.patterns[pattern_type].insert(pattern_key, displaced_id);
            *self.hashes.get_mut(displaced_id.index()) = pattern_key;
        }
    }

    /// Test slot lifetime in this store. Slot zero admits only the empty handle.
    /// An issued slot with zero references can be a pending raw import or a
    /// recycled slot. Only this case requires a free-list lookup. The check
    /// does not authenticate store provenance, node kind or packed child masks.
    /// A generation can recur after sufficiently many recycling operations.
    #[inline(always)]
    pub fn is_valid_block_id(&self, block_id: &BlockId) -> bool {
        let index = block_id.index();
        if index == 0 {
            return *block_id == BlockId::EMPTY;
        }
        index < self.next_index
            && *self.generations.get(index) == block_id.generation()
            && (*self.ref_counts.get(index) != 0 || !self.free_indices.contains(&index))
    }

    /// Panic if an occupied octant fails the store’s slot-lifetime check.
    pub fn ensure_valid_children(&self, children: &Children) {
        for child_id in children.iter() {
            if !child_id.is_empty() {
                assert!(
                    self.is_valid_block_id(child_id),
                    "Invalid child id: {child_id:?}"
                );
            }
        }
    }

    #[inline]
    /// Return the number of slots including the permanent empty branch.
    pub const fn capacity(&self) -> usize {
        self.capacity
    }

    /// Whether only the sentinel is registered. Unregistered construction slots may be live.
    pub fn patterns_empty(&self) -> bool {
        self.patterns[PATTERNS_TYPE_BRANCH].len() == 1
            && self.patterns[PATTERNS_TYPE_LEAF].is_empty()
    }

    /// Borrow the table of leaf pattern keys and handles. Iteration does not acquire owners.
    pub fn leaf_patterns(&self) -> &PatternsHashmap {
        &self.patterns[PATTERNS_TYPE_LEAF]
    }

    /// Borrow the branch table, including its permanent empty entry.
    pub fn branch_patterns(&self) -> &PatternsHashmap {
        &self.patterns[PATTERNS_TYPE_BRANCH]
    }

    #[cfg(feature = "memory_stats")]
    /// Copy the current counters, including temporary acquisitions and retired slots.
    pub fn stats(&self) -> InternerStats {
        self.stats
    }

    /// Print both tables and their referenced subtrees to stdout in hash-map iteration order.
    pub fn dump_patterns(&self) {
        println!("=== Leaf Patterns ===");
        for (hash, id) in self.patterns[PATTERNS_TYPE_LEAF].iter() {
            println!("{hash:X} -> {id:?}");
            self.dump_node(*id, 0, "  ");
        }
        println!("=== End of Patterns ===\n");

        println!("=== Branch Patterns ===");
        for (hash, id) in self.patterns[PATTERNS_TYPE_BRANCH].iter() {
            if *hash == self.empty_branch_hash {
                println!("{hash:X} -> EMPTY");
                continue;
            } else {
                println!("{hash:X} -> {id:?}");
                self.dump_node(*id, 0, "  ");
            }
        }
        println!("=== End of Patterns ===\n");
    }

    /// Report one node during an edit or release. Expanding shared paths
    /// on every update can dwarf the work and storage of the edit itself.
    /// Set `VOXELIS_TRACE_SUBTREES=1` before the first trace in this process
    /// for the complete recursive dump. Explicit [`Self::dump_node`] calls
    /// always expand their subtree.
    #[cfg(feature = "debug_trace_ref_counts")]
    pub(crate) fn trace_node(&self, id: BlockId) {
        /// One process-wide choice keeps concurrent traces in the same mode.
        static EXPAND: std::sync::LazyLock<bool> = std::sync::LazyLock::new(|| {
            std::env::var("VOXELIS_TRACE_SUBTREES").as_deref() == Ok("1")
        });
        if *EXPAND {
            self.dump_node(id, 0, "  ");
        } else if self.is_valid_block_id(&id) {
            println!("  Node: {id:?}, ref_count: {}", self.get_ref(&id));
        } else {
            println!("  Invalid block id: {id:?}");
        }
    }

    /// Print the reachable octants and a traversal count using the supplied indentation and depth.
    pub fn dump_node(&self, node_id: BlockId, depth: u8, prefix: &str) {
        let discovered_nodes = self.dump_node_internal(node_id, depth, prefix);
        println!("{prefix}Discovered nodes: {discovered_nodes}");
    }

    /// Count the root and each reachable occupied edge occurrence in an admitted acyclic tree.
    /// Shared subtrees count once per path. An expired root contributes zero and the sentinel one.
    pub fn count_nodes(&self, node_id: BlockId) -> u32 {
        self.count_nodes_internal(node_id)
    }

    /// Expand occupied octants recursively, testing slot lifetime on each visit.
    fn count_nodes_internal(&self, node_id: BlockId) -> u32 {
        if !self.is_valid_block_id(&node_id) {
            return 0;
        }

        let mut discovered_nodes = 1;

        if !node_id.is_leaf() {
            for child_id in self.get_children_ref(&node_id).iter() {
                if !child_id.is_empty() {
                    discovered_nodes += self.count_nodes_internal(*child_id);
                }
            }
        }

        discovered_nodes
    }

    /// Print one subtree with depth-scaled indentation and return the number of visits.
    /// Rejects a live traversal past the diagnostic depth limit.
    pub fn dump_node_internal(&self, node_id: BlockId, depth: u8, prefix: &str) -> u32 {
        let current_prefix = prefix.repeat((depth + 1) as usize).to_string();

        if !self.is_valid_block_id(&node_id) {
            println!("{current_prefix}Invalid block id: {node_id:?}");
            return 0;
        }

        if depth > MAX_ALLOWED_DEPTH as u8 {
            panic!("{current_prefix}Max depth reached");
        }

        let mut discovered_nodes = 1;

        let is_leaf = node_id.is_leaf();
        let node_hash = self.hashes.get(node_id.index());
        let node_ref_count = self.get_ref(&node_id);

        if depth == 0 {
            if !is_leaf {
                println!(
                    "{current_prefix}Branch[{}, {}] hash: {node_hash:X}, ref_count: {node_ref_count}",
                    node_id.index(),
                    node_id.generation(),
                );
            } else {
                let value = self.get_value(&node_id);
                println!(
                    "{current_prefix}Leaf[{}, {}] value: {value}, hash: {node_hash:X}, ref_count: {node_ref_count}",
                    node_id.index(),
                    node_id.generation(),
                );
                return discovered_nodes;
            }
        }

        let children = self.get_children(&node_id);

        let new_prefix = format!("{current_prefix}{prefix}");

        for (idx, child_id) in children.iter().enumerate() {
            match child_id {
                &BlockId::EMPTY => {
                    println!("{new_prefix}[{idx}]: -");
                }
                _ => {
                    if !self.is_valid_block_id(child_id) {
                        println!("{new_prefix}[{idx}]: Invalid id: {child_id:?}");
                    } else if child_id.is_leaf() {
                        let value = self.get_value(child_id);
                        let node_hash = self.hashes.get(child_id.index());
                        let node_ref_count = self.get_ref(child_id);
                        println!(
                            "{new_prefix}[{idx}]: Leaf[{}, {}] value: {value}, hash: {node_hash:X}, ref_count: {node_ref_count}",
                            child_id.index(),
                            child_id.generation(),
                        );
                        discovered_nodes += 1;
                    } else {
                        let node_hash = self.hashes.get(child_id.index());
                        let node_ref_count = self.get_ref(child_id);
                        println!(
                            "{new_prefix}[{idx}]: Branch[{}, {}] hash: {node_hash:X}, ref_count: {node_ref_count}",
                            child_id.index(),
                            child_id.generation(),
                        );
                        discovered_nodes += self.dump_node_internal(*child_id, depth + 1, prefix);
                    }
                }
            }
        }

        discovered_nodes
    }
}

#[cfg(all(test, feature = "numeric_voxel_impls"))]
mod tests {
    //! Collision resolution and reference retirement fixtures.
    use super::*;

    /// A small initial release buffer must recycle all owned children and permit reuse.
    #[test]
    fn recursive_release_can_outgrow_initial_scratch() {
        let mut interner = VoxInterner::<u8>::with_memory_budget(4096);
        interner.release_queue = VecDeque::with_capacity(2);
        for _ in 0..2 {
            let children = std::array::from_fn(|i| interner.get_or_create_leaf(i as u8 + 1));
            let root = interner.get_or_create_branch(children, 0xff, 0xff);
            interner.dec_ref_recursive(&root);
            assert!(interner.patterns_empty());
            assert_eq!(interner.free_indices.len(), 9);
        }
    }

    #[test]
    /// Deleting an earlier colliding value must leave the later material reachable by its own key.
    fn colliding_leaf_fingerprints_preserve_identity_across_removal() {
        let mut interner = VoxInterner::<i32>::with_memory_budget(4096);
        let fingerprint = 0x1234_5678_9ABC_DEF0;

        let first = interner
            .get_or_create_leaf_with_fingerprint(11, fingerprint)
            .unwrap();
        let second = interner
            .get_or_create_leaf_with_fingerprint(22, fingerprint)
            .unwrap();
        assert_ne!(first, second);
        assert_eq!(*interner.get_value(&first), 11);
        assert_eq!(*interner.get_value(&second), 22);
        assert_eq!(
            interner
                .get_or_create_leaf_with_fingerprint(11, fingerprint)
                .unwrap(),
            first
        );

        assert!(!interner.dec_ref(&first));
        assert!(interner.dec_ref(&first));
        assert_eq!(interner.get_or_create_leaf(22), second);
        assert_eq!(interner.leaf_patterns().len(), 1);
    }

    #[test]
    /// Equal probe starts for the sentinel and distinct branches must preserve every occupied octant.
    fn branch_fingerprint_collision_with_empty_and_peer_remains_exact() {
        let mut interner = VoxInterner::<i32>::with_memory_budget(4096);
        let first_leaf = interner.get_or_create_leaf(1);
        let second_leaf = interner.get_or_create_leaf(2);
        let mut first_children = EMPTY_CHILD;
        first_children[0] = first_leaf;
        let mut second_children = EMPTY_CHILD;
        second_children[0] = second_leaf;
        let fingerprint = interner.empty_branch_hash;

        let first = interner
            .get_or_create_branch_with_fingerprint(
                first_children,
                0b0000_0001,
                0b0000_0001,
                fingerprint,
            )
            .unwrap();
        let second = interner
            .get_or_create_branch_with_fingerprint(
                second_children,
                0b0000_0001,
                0b0000_0001,
                fingerprint,
            )
            .unwrap();
        assert_ne!(first, BlockId::EMPTY);
        assert_ne!(second, BlockId::EMPTY);
        assert_ne!(first, second);

        interner.inc_ref(&first_leaf);
        assert_eq!(
            interner
                .get_or_create_branch_with_fingerprint(
                    first_children,
                    0b0000_0001,
                    0b0000_0001,
                    fingerprint,
                )
                .unwrap(),
            first
        );
        assert!(!interner.dec_ref(&first));
        assert!(interner.dec_ref(&first));

        interner.inc_ref(&second_leaf);
        assert_eq!(
            interner.get_or_create_branch(second_children, 0b0000_0001, 0b0000_0001),
            second
        );
        assert_eq!(interner.branch_patterns().len(), 2);
    }

    /// A displaced cluster can straddle the permanent sentinel's home key.
    /// Reinsert the sentinel with the fingerprint for an empty branch.
    #[test]
    fn deleting_a_probe_cluster_before_the_empty_key_preserves_the_sentinel() {
        let mut store = VoxInterner::<u8>::with_memory_budget(4096);
        let preceding = store.empty_branch_hash.wrapping_sub(next_pattern_key(0));
        let mut roots = Vec::new();
        for material in [3, 4] {
            let mut children = EMPTY_CHILD;
            children[0] = store.get_or_create_leaf(material);
            roots.push(
                store
                    .get_or_create_branch_with_fingerprint(children, 1, 1, preceding)
                    .unwrap(),
            );
        }
        store.dec_ref_recursive(&roots[0]);
        assert_eq!(
            store.branch_patterns().get(&store.empty_branch_hash),
            Some(&BlockId::EMPTY)
        );
        let mut surviving = EMPTY_CHILD;
        surviving[0] = store.get_or_create_leaf(4);
        assert_eq!(store.get_or_create_branch(surviving, 1, 1), roots[1]);
        store.dec_ref_recursive(&roots[1]);
        store.dec_ref_recursive(&roots[1]);
        assert!(store.patterns_empty());
    }
}
