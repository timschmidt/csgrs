//! Fixed-depth material queries and copy-on-write edits of shared octree nodes.

use std::marker::PhantomData;

use glam::IVec3;

use crate::{
    Batch, BlockId, Lod, MaxDepth, TraversalDepth, VoxInterner, VoxelTrait, child_index_macro,
    child_index_macro_2,
    interner::{EMPTY_CHILD, MAX_ALLOWED_DEPTH, MAX_CHILDREN},
    utils::common::get_at_depth,
};

use super::{
    VoxOpsBatch, VoxOpsBulkWrite, VoxOpsConfig, VoxOpsDirty, VoxOpsRead, VoxOpsState, VoxOpsWrite,
};

/// Root handle for one fixed-depth sparse voxel DAG.
///
/// Nodes and values live in a [`VoxInterner`]; a tree must always be operated
/// on with the interner that owns its [`BlockId`]. Edits path-copy shared nodes,
/// allowing multiple trees to deduplicate identical subtrees.
///
/// The handle does not borrow the store. Call [`VoxOpsBulkWrite::clear`]
/// before dropping a populated tree if the store will remain in use. A
/// write can panic if the store cannot allocate a required node.
/// To expand a live root, pass [`Self::get_root_id`] and the effective
/// [`VoxOpsConfig::max_depth`] to [`crate::utils::common::to_vec`].
pub struct VoxTree<T: VoxelTrait> {
    /// Finest level accepted by coordinate and batch operations.
    max_depth: MaxDepth,
    /// One owned reference to a nonempty node, or the empty sentinel.
    root_id: BlockId,
    /// Set by geometry edits for consumers that rebuild derived data.
    dirty: bool,
    /// Bind this handle to its interner’s voxel type.
    _marker: PhantomData<T>,
}

impl<T: VoxelTrait> VoxTree<T> {
    /// Create an empty, clean tree with a local cube of side `2^max_depth`.
    pub fn new(max_depth: MaxDepth) -> Self {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxTree::new");

        Self {
            max_depth,
            root_id: BlockId::EMPTY,
            dirty: false,
            _marker: PhantomData,
        }
    }

    /// Copy the handle without acquiring another interner reference.
    pub fn get_root_id(&self) -> BlockId {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxTree::get_root_id");

        self.root_id
    }

    /// Install a borrowed live root from this interner, retaining it before
    /// releasing the old root. The caller supplies a subtree compatible with
    /// this depth. Used during deserialization, this preserves the dirty flag.
    pub fn set_root_id(&mut self, interner: &mut VoxInterner<T>, root_id: BlockId) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxTree::set_root_id");

        if self.root_id != root_id {
            if !root_id.is_empty() {
                interner.inc_ref(&root_id);
            }
            if !self.root_id.is_empty() {
                interner.dec_ref_recursive(&self.root_id);
            }
            self.root_id = root_id;
        }
    }
}

impl<T: VoxelTrait> VoxOpsRead<T> for VoxTree<T> {
    /// Read a local voxel. Each coordinate must be in the half-open cube of side 2^depth.
    fn get(&self, interner: &VoxInterner<T>, position: IVec3) -> Option<T> {
        assert!(position.x >= 0 && position.x < (1 << self.max_depth.max()));
        assert!(position.y >= 0 && position.y < (1 << self.max_depth.max()));
        assert!(position.z >= 0 && position.z < (1 << self.max_depth.max()));

        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxTree::get");

        get_at_depth(
            interner,
            self.root_id,
            &position,
            &TraversalDepth::new(0, self.max_depth.max()),
        )
    }
}

impl<T: VoxelTrait> VoxOpsWrite<T> for VoxTree<T> {
    /// Set or clear one in-bounds voxel and report whether the root changed.
    fn set(&mut self, interner: &mut VoxInterner<T>, position: IVec3, voxel: T) -> bool {
        assert!(position.x >= 0 && position.x < (1 << self.max_depth.max()));
        assert!(position.y >= 0 && position.y < (1 << self.max_depth.max()));
        assert!(position.z >= 0 && position.z < (1 << self.max_depth.max()));

        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxTree::set");

        #[cfg(feature = "debug_trace_ref_counts")]
        {
            println!("\n");
            println!("set position: {position:?} voxel: {voxel}");
        }

        let new_root_id = if !self.root_id.is_empty() {
            #[cfg(feature = "debug_trace_ref_counts")]
            {
                println!("Some(root) set position: {position:?} voxel: {voxel}");
                interner.trace_node(self.root_id);
            }

            set_at_root(
                interner,
                &self.root_id,
                &position,
                self.max_depth.max(),
                voxel,
            )
        } else if voxel != T::default() {
            #[cfg(feature = "debug_trace_ref_counts")]
            {
                println!("None set position: {position:?} voxel: {voxel}");
                interner.trace_node(self.root_id);
            }

            set_at_root(
                interner,
                &self.root_id,
                &position,
                self.max_depth.max(),
                voxel,
            )
        } else {
            return false;
        };

        #[cfg(feature = "debug_trace_ref_counts")]
        println!("\n setting new_root");

        if new_root_id != BlockId::INVALID {
            if !self.root_id.is_empty() {
                assert_ne!(new_root_id, self.root_id);

                #[cfg(feature = "debug_trace_ref_counts")]
                {
                    println!("existing_root_id:");
                    interner.trace_node(self.root_id);
                    println!("new_root_id:");
                    interner.trace_node(new_root_id);
                    println!(
                        "  existing_root_id: {:?} new_root: {new_root_id:?}",
                        self.root_id,
                    );
                }

                interner.dec_ref_recursive(&self.root_id);

                #[cfg(feature = "debug_trace_ref_counts")]
                {
                    println!("new_root after recycling existing_root position: {position:?}");
                    interner.trace_node(new_root_id);
                }
            } else {
                #[cfg(feature = "debug_trace_ref_counts")]
                {
                    println!("new_root_id:");
                    interner.trace_node(new_root_id);
                    println!("  new_root: {new_root_id:?}");
                }
            }

            assert!(
                interner.is_valid_block_id(&new_root_id),
                "Invalid new root id: {new_root_id:?}"
            );

            self.root_id = new_root_id;
            self.dirty = true;

            true
        } else {
            #[cfg(feature = "debug_trace_ref_counts")]
            println!("new_root is None");

            false
        }
    }
}

impl<T: VoxelTrait> VoxOpsBulkWrite<T> for VoxTree<T> {
    /// Replace the root with a uniform material, clearing it when given the default.
    fn fill(&mut self, interner: &mut VoxInterner<T>, value: T) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxTree::fill");

        if value != T::default() {
            if !self.root_id.is_empty() {
                interner.dec_ref_recursive(&self.root_id);
            }
            self.root_id = interner.get_or_create_leaf(value);
            self.dirty = true;
        } else {
            self.clear(interner);
        }
    }

    /// Release the root and mark a previously nonempty tree dirty.
    fn clear(&mut self, interner: &mut VoxInterner<T>) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxTree::clear");

        if !self.root_id.is_empty() {
            #[cfg(feature = "debug_trace_ref_counts")]
            println!("clear root_id: {:?}", self.root_id);

            interner.dec_ref_recursive(&self.root_id);

            self.root_id = BlockId::EMPTY;
            self.dirty = true;
        }
    }
}

impl<T: VoxelTrait> VoxOpsBatch<T> for VoxTree<T> {
    /// Allocate empty edit masks for this tree’s local coordinate cube.
    fn create_batch(&self) -> Batch<T> {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxTree::create_batch");

        Batch::new(self.max_depth)
    }

    /// Apply fill and last-write-wins patches at matching depth. Return whether the root changed. A depth mismatch panics before editing.
    fn apply_batch(&mut self, interner: &mut VoxInterner<T>, batch: &Batch<T>) -> bool {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxTree::apply_batch");

        assert_eq!(
            self.max_depth.max(),
            batch.max_depth(Lod::new(0)).max(),
            "batch depth must match tree depth"
        );
        if !batch.has_patches() && batch.to_fill().is_none() {
            return false;
        }

        let base = batch
            .to_fill()
            .map_or(BatchBase::Stored(self.root_id), BatchBase::Fill);
        let depth = self.max_depth.max();
        let new_root = if !batch.has_patches() {
            base.retain(interner)
        } else if depth == 0 {
            batch_leaf(interner, batch.values()[0][0])
        } else {
            let groups: Vec<_> = batch
                .masks()
                .iter()
                .enumerate()
                .filter_map(|(group, &masks)| (masks != (0, 0)).then_some(group))
                .collect();
            apply_batch_groups(interner, base, batch, depth, &groups)
        };

        let changed = new_root != self.root_id;
        if !self.root_id.is_empty() {
            interner.dec_ref_recursive(&self.root_id);
        }
        self.root_id = new_root;
        self.dirty |= changed;
        changed
    }
}

impl<T: VoxelTrait> VoxOpsConfig for VoxTree<T> {
    #[inline(always)]
    /// Reduce the finest level by the requested LOD, saturating at the root.
    fn max_depth(&self, lod: Lod) -> MaxDepth {
        self.max_depth.for_lod(lod)
    }

    #[inline(always)]
    /// Return the side length of the reduced grid in cells.
    fn voxels_per_axis(&self, lod: Lod) -> u32 {
        1 << self.max_depth.for_lod(lod).max()
    }
}

impl<T: VoxelTrait> VoxOpsState for VoxTree<T> {
    #[inline(always)]
    /// Check for the canonical empty root.
    fn is_empty(&self) -> bool {
        self.root_id.is_empty()
    }

    #[inline(always)]
    /// Check whether one material covers the whole tree.
    fn is_leaf(&self) -> bool {
        self.root_id.is_leaf()
    }
}

impl<T: VoxelTrait> VoxOpsDirty for VoxTree<T> {
    #[inline(always)]
    /// Read the pending derived-data update flag.
    fn is_dirty(&self) -> bool {
        self.dirty
    }

    #[inline(always)]
    /// Request regeneration of derived data.
    fn mark_dirty(&mut self) {
        self.dirty = true;
    }

    #[inline(always)]
    /// Acknowledge the pending update.
    fn clear_dirty(&mut self) {
        self.dirty = false;
    }
}

#[inline(always)]
/// Route the default material to removal and all other writes to path copying.
fn set_at_root<T: VoxelTrait>(
    interner: &mut VoxInterner<T>,
    node_id: &BlockId,
    position: &IVec3,
    max_depth: u8,
    voxel: T,
) -> BlockId {
    assert!(*node_id != BlockId::INVALID);

    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("set_at_root");

    let depth = TraversalDepth::new(0, max_depth);
    if voxel != T::default() {
        set_at_depth_iterative(interner, node_id, position, &depth, voxel)
    } else {
        remove_at_depth(interner, node_id, position, &depth)
    }
}

/// Descend with a fixed ancestor stack and rebuild toward the root. Return the invalid sentinel for a redundant write.
fn set_at_depth_iterative<T: VoxelTrait>(
    interner: &mut VoxInterner<T>,
    initial_node_id: &BlockId,
    position: &IVec3,
    initial_depth: &TraversalDepth,
    voxel: T,
) -> BlockId {
    #[cfg(feature = "debug_trace_ref_counts")]
    println!(
        "set_at_depth_iterative initial_node: {initial_node_id:?} position: {position:?} voxel: {voxel}"
    );

    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("set_at_depth_iterative");

    let mut stack = [const { (BlockId::INVALID, BlockId::INVALID, u8::MAX) }; MAX_ALLOWED_DEPTH];
    let mut current_node_id = *initial_node_id;

    let max_depth = initial_depth.max() as usize;
    let initial_depth = initial_depth.current() as usize;
    let mut current_depth = initial_depth;

    // Phase 1: descend down the tree and build the chain
    #[cfg(feature = "debug_trace_ref_counts")]
    {
        println!(" Phase 1 - Find the spot");
        interner.trace_node(current_node_id);
    }

    let mut leaf_node_id = BlockId::EMPTY;
    while current_depth < max_depth {
        #[cfg(feature = "debug_trace_ref_counts")]
        let current_node_ref_count = interner.get_ref(&current_node_id);

        let index = child_index_macro_2!(position, current_depth, max_depth);

        if current_node_id.is_branch() {
            #[cfg(feature = "debug_trace_ref_counts")]
            println!(
                "  depth: {current_depth}/{max_depth} i: {index:2x} current: {current_node_id:?} leaf: {leaf_node_id:?} ref_count: {current_node_ref_count} [1]"
            );

            stack[current_depth] = (current_node_id, leaf_node_id, index as u8);

            current_node_id = interner.get_child_id(&current_node_id, index);
        } else {
            if interner.get_value(&current_node_id) == &voxel {
                return BlockId::INVALID;
            }

            // Split leaf node
            leaf_node_id = current_node_id;
            current_node_id = BlockId::EMPTY;

            #[cfg(feature = "debug_trace_ref_counts")]
            println!(
                "  depth: {current_depth}/{max_depth} i: {index:2x} current: {current_node_id:?} leaf: {leaf_node_id:?} ref_count: {current_node_ref_count} [2]"
            );

            stack[current_depth] = (current_node_id, leaf_node_id, index as u8);
        }

        current_depth += 1;
    }

    // Phase 2: create a leaf at the correct depth
    #[cfg(feature = "debug_trace_ref_counts")]
    {
        println!(" Phase 2 - Create leaf");
        println!(
            "  depth: {current_depth}/{max_depth} current: {current_node_id:?} ref_count: {} is_valid: {}",
            interner.get_ref(&current_node_id),
            interner.is_valid_block_id(&current_node_id)
        );
    }

    if current_node_id.is_leaf() && interner.get_value(&current_node_id) == &voxel {
        #[cfg(feature = "debug_trace_ref_counts")]
        println!("  voxel already exists, no change required");
        return BlockId::INVALID;
    }

    current_node_id = interner.get_or_create_leaf(voxel);

    #[cfg(feature = "debug_trace_ref_counts")]
    println!(
        "   current: {current_node_id:?} ref_count: {}",
        interner.get_ref(&current_node_id)
    );

    // Phase 3: propagate upwards and create new branch nodes
    #[cfg(feature = "debug_trace_ref_counts")]
    println!(" Phase 3 - Propagate upwards");
    while current_depth > initial_depth {
        current_depth -= 1;

        let (parent_node_id, leaf_node_id, parent_node_index) = stack[current_depth];

        if !parent_node_id.is_empty() {
            #[cfg(feature = "debug_trace_ref_counts")]
            println!(
                "  depth: {current_depth}/{max_depth} i: {parent_node_index:2x} parent: {parent_node_id:?} current: {current_node_id:?} leaf: {leaf_node_id:?} [B]"
            );

            #[cfg(feature = "debug_trace_ref_counts")]
            for (child_idx, child) in interner.get_children(&parent_node_id).iter().enumerate() {
                if child_idx == parent_node_index as usize {
                    println!(
                        "   child[{child_idx}]: {child:?} [{}] => {current_node_id:?} [{}]",
                        interner.get_ref(child),
                        interner.get_ref(&current_node_id),
                    );
                } else {
                    println!(
                        "   child[{child_idx}]: {child:?} [{}]",
                        interner.get_ref(child)
                    );
                }
            }

            let types = (parent_node_id.types() & !(1 << parent_node_index))
                | ((current_node_id.is_leaf() as u8) << parent_node_index);

            let mut branch = interner.get_children(&parent_node_id);
            branch[parent_node_index as usize] = current_node_id;

            if !(types == 0xFF && branch.iter().all(|item| item == &current_node_id)) {
                let mask = parent_node_id.mask() | (1 << parent_node_index);

                interner.inc_child_refs(&branch, parent_node_index as usize);

                current_node_id = interner.get_or_create_branch(branch, types, mask);
            }
        } else if leaf_node_id.is_empty() {
            #[cfg(feature = "debug_trace_ref_counts")]
            println!(
                "  depth: {current_depth}/{max_depth} i: {parent_node_index:2x} parent: {parent_node_id:?} current: {current_node_id:?} leaf: {leaf_node_id:?} [E]"
            );

            let mut children = EMPTY_CHILD;
            children[parent_node_index as usize] = current_node_id;
            let types = (current_node_id.is_leaf() as u8) << parent_node_index;
            let mask = 1 << parent_node_index;
            current_node_id = interner.get_or_create_branch(children, types, mask);
        } else {
            #[cfg(feature = "debug_trace_ref_counts")]
            println!(
                "  depth: {current_depth}/{max_depth} i: {parent_node_index:2x} parent: {parent_node_id:?} current: {current_node_id:?} leaf: {leaf_node_id:?} [ESL]"
            );

            let mut children = [leaf_node_id; MAX_CHILDREN];
            interner.inc_ref_by(&leaf_node_id, 7);
            children[parent_node_index as usize] = current_node_id;
            let types = !(1 << parent_node_index)
                | ((current_node_id.is_leaf() as u8) << parent_node_index);
            let mask = 0xFF;
            current_node_id = interner.get_or_create_branch(children, types, mask);
        }
    }

    #[cfg(feature = "debug_trace_ref_counts")]
    {
        println!(" Phase 4 - Finalize");
        println!("  new_root: {current_node_id:?}");
        interner.trace_node(current_node_id);
    }

    current_node_id
}

/// Remove one voxel from a borrowed subtree. The empty sentinel represents a successful removal of the last material.
fn remove_at_depth<T: VoxelTrait>(
    interner: &mut VoxInterner<T>,
    node_id: &BlockId,
    position: &IVec3,
    depth: &TraversalDepth,
) -> BlockId {
    assert!(*node_id != BlockId::INVALID);

    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("remove_at_depth");

    if node_id.is_branch() {
        remove_at_depth_branch(interner, node_id, position, depth)
    } else {
        remove_at_depth_leaf(interner, node_id, position, depth)
    }
}

/// Follow a present octant and rebuild the branch with the remaining children. An absent octant leaves the root unchanged.
fn remove_at_depth_branch<T: VoxelTrait>(
    interner: &mut VoxInterner<T>,
    node_id: &BlockId,
    position: &IVec3,
    depth: &TraversalDepth,
) -> BlockId {
    #[cfg(feature = "debug_trace_ref_counts")]
    println!("remove_at_depth_branch node_id: {node_id:?} position: {position:?} depth: {depth:?}");

    assert!(interner.is_valid_block_id(node_id));
    assert!(depth.current() < depth.max(), "Branch node at max depth");

    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("remove_at_depth_branch");

    let index = child_index_macro!(position, depth);

    if node_id.has_child(index as u8) {
        let mut branch = interner.get_children(node_id);
        let child_id = branch[index];

        let new_child_id = remove_at_depth(interner, &child_id, position, &depth.increment());

        if new_child_id != BlockId::INVALID {
            assert!(interner.is_valid_block_id(&new_child_id));

            let is_empty = new_child_id.is_empty();

            let mask = if is_empty {
                node_id.mask() & !(1 << index)
            } else {
                node_id.mask()
            };

            if mask == 0 {
                BlockId::EMPTY
            } else {
                let is_branch = new_child_id.is_branch();
                assert!(is_branch, "Removing voxel should never produce a leaf node");

                let types = node_id.types() & !(1 << index);

                branch[index] = new_child_id;

                #[cfg(feature = "debug_trace_ref_counts")]
                println!(
                    ".. [new branch] remove_at_depth_branch node_id: {node_id:?} position: {position:?} depth: {depth:?}"
                );

                interner.inc_child_refs(&branch, index);

                interner.get_or_create_branch(branch, types, mask)
            }
        } else {
            #[cfg(feature = "debug_trace_ref_counts")]
            println!(
                ".. [invalid new_child_id] remove_at_depth_branch node_id: {node_id:?} position: {position:?} depth: {depth:?}"
            );
            BlockId::INVALID
        }
    } else {
        #[cfg(feature = "debug_trace_ref_counts")]
        println!(
            ".. [no child] remove_at_depth_branch node_id: {node_id:?} position: {position:?} depth: {depth:?}"
        );

        BlockId::INVALID
    }
}

/// Split a uniform leaf along the target path, preserving seven siblings at each finer level.
fn remove_at_depth_leaf<T: VoxelTrait>(
    interner: &mut VoxInterner<T>,
    node_id: &BlockId,
    position: &IVec3,
    depth: &TraversalDepth,
) -> BlockId {
    #[cfg(feature = "debug_trace_ref_counts")]
    println!("remove_at_depth_leaf node_id: {node_id:?} position: {position:?} depth: {depth:?}");

    assert!(interner.is_valid_block_id(node_id));

    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("remove_at_depth_leaf");

    if depth.current() == depth.max() {
        BlockId::EMPTY
    } else {
        // Removing below a uniform leaf expands it into a branch whose other
        // seven children retain the original leaf value.
        let new_node_id = remove_at_depth_leaf(interner, node_id, position, &depth.increment());

        assert!(interner.is_valid_block_id(&new_node_id));

        let index = child_index_macro!(position, depth);
        let mut children = [*node_id; MAX_CHILDREN];
        children[index] = new_node_id;

        let is_leaf = new_node_id.is_leaf();
        let is_empty = new_node_id.is_empty();
        let types = !(1 << index) | ((is_leaf as u8) << index);
        let mask = !(1 << index) | ((!is_empty as u8) << index);

        #[cfg(feature = "debug_trace_ref_counts")]
        println!("incrementing refs for node_id: {node_id:?}");

        interner.inc_ref_by(node_id, 7);

        interner.get_or_create_branch(children, types, mask)
    }
}

/// Subtree inherited by unedited octants. Materialize a uniform fill only where it survives.
#[derive(Clone, Copy)]
enum BatchBase<T> {
    /// Borrow an existing subtree from the destination tree.
    Stored(
        /// Live handle held by the original tree, or the empty sentinel.
        BlockId,
    ),
    /// Use this value throughout the subtree unless a patch overrides it.
    Fill(
        /// Uniform material to use where edits leave a cell unspecified.
        T,
    ),
}

impl<T: VoxelTrait> BatchBase<T> {
    /// Acquire the one reference needed by the resulting root or parent edge.
    fn retain(self, interner: &mut VoxInterner<T>) -> BlockId {
        match self {
            Self::Fill(value) => batch_leaf(interner, value),
            Self::Stored(id) => {
                if !id.is_empty() {
                    interner.inc_ref(&id);
                }
                id
            }
        }
    }
}

/// Return an owned leaf for a material, or the empty sentinel for a clear.
fn batch_leaf<T: VoxelTrait>(interner: &mut VoxInterner<T>, value: T) -> BlockId {
    if value == T::default() {
        BlockId::EMPTY
    } else {
        interner.get_or_create_leaf(value)
    }
}

/// Rebuild one edited subtree from its sorted, nonempty list of Morton leaf-parent
/// indices. The base is borrowed. Each nonempty result owns one reference.
/// Recursion visits only edited paths and is bounded by the tree's configured depth.
fn apply_batch_groups<T: VoxelTrait>(
    interner: &mut VoxInterner<T>,
    base: BatchBase<T>,
    batch: &Batch<T>,
    levels: u8,
    mut groups: &[usize],
) -> BlockId {
    let group = groups[0];
    let (set, clear) = batch.masks()[group];
    if levels == 1 {
        if clear == u8::MAX {
            return BlockId::EMPTY;
        }
        let values = &batch.values()[group];
        if set == u8::MAX && values.iter().all(|value| *value == values[0]) {
            #[cfg(feature = "memory_stats")]
            interner.bump_collapsed_branches();
            return batch_leaf(interner, values[0]);
        }
    }
    let inherited = match base {
        BatchBase::Stored(id) if id.is_branch() => {
            interner.get_children(&id).map(BatchBase::Stored)
        }
        uniform => [uniform; MAX_CHILDREN],
    };
    let mut children = EMPTY_CHILD;
    let mut mask = 0;
    let mut types = 0;
    for (i, child) in children.iter_mut().enumerate() {
        let bit = 1 << i;
        *child = if levels == 1 && (set | clear) & bit != 0 {
            batch_leaf(interner, batch.values()[group][i])
        } else if levels > 1 {
            // Each octant is a contiguous run within this prefix.
            let shift = 3 * (levels - 2);
            let count = groups.partition_point(|index| ((index >> shift) & 7) <= i);
            let (edits, rest) = groups.split_at(count);
            groups = rest;
            if edits.is_empty() {
                inherited[i].retain(interner)
            } else {
                apply_batch_groups(interner, inherited[i], batch, levels - 1, edits)
            }
        } else {
            inherited[i].retain(interner)
        };
        if !child.is_empty() {
            mask |= bit;
        }
        if child.is_leaf() {
            types |= bit;
        }
    }
    if mask == 0 {
        return BlockId::EMPTY;
    }
    if types == u8::MAX && children.iter().all(|id| *id == children[0]) {
        #[cfg(feature = "memory_stats")]
        interner.bump_collapsed_branches();
        interner.dec_ref_by(&children[0], 7);
        return children[0];
    }
    interner.get_or_create_branch(children, types, mask)
}

/// Local reads, root ownership and direct and batched edits on numeric voxel trees.
#[cfg(all(test, feature = "numeric_voxel_impls"))]
mod tests {
    use rand::Rng;

    use crate::utils::common::child_index;

    use super::*;

    /// Depth of the 32³ pattern fixtures, including both random workloads.
    const PATTERN_DEPTH: MaxDepth = MaxDepth::new(5);
    /// Bytes available to the node pool for each pattern or single-cell fixture.
    const MEMORY_BUDGET: usize = 1024 * 1024;
    /// Nonempty material shared by the solid, sparse, shell and diagonal fixtures.
    const TEST_VALUE: u8 = 3;
    /// First nonempty material in the repeated fill sequences.
    const START_VALUE: u8 = 1;
    /// Exclusive limit on the five successive fill materials.
    const END_VALUE: u8 = 6;

    /// Splitting two sibling leaves must clear both leaf bits and match the canonical batch root.
    #[test]
    fn direct_leaf_splits_preserve_child_types() {
        let mut interner = VoxInterner::<u8>::with_memory_budget(16 * 1024);
        let mut tree = VoxTree::new(MaxDepth::new(2));
        let mut batched = VoxTree::new(MaxDepth::new(2));
        tree.fill(&mut interner, 9);
        let mut batch = batched.create_batch();
        batch.just_fill(9);
        for pos in [IVec3::ZERO, IVec3::new(2, 0, 0)] {
            tree.set(&mut interner, pos, 3);
            batch.just_set(pos, 3);
        }
        let root = tree.get_root_id();
        assert_eq!(root.mask(), 0xff);
        assert_eq!(root.types(), 0xfc);
        assert!(batched.apply_batch(&mut interner, &batch));
        assert_eq!(batched.get_root_id(), root);
        tree.clear(&mut interner);
        batched.clear(&mut interner);
        assert!(interner.patterns_empty());
    }

    /// Installing borrowed roots retains exactly one tree reference, including on replay.
    #[test]
    fn replacing_borrowed_root_releases_previous_ownership() {
        let mut interner = VoxInterner::<u8>::with_memory_budget(1024);
        let mut tree = VoxTree::new(MaxDepth::new(1));
        let first = interner.get_or_create_leaf(1);
        let second = interner.get_or_create_leaf(2);
        tree.set_root_id(&mut interner, first);
        tree.set_root_id(&mut interner, first);
        assert_eq!(interner.get_ref(&first), 2);
        tree.set_root_id(&mut interner, second);
        assert_eq!(interner.get_ref(&first), 1);
        assert_eq!(interner.get_ref(&second), 2);
        tree.set_root_id(&mut interner, BlockId::EMPTY);
        assert_eq!(interner.get_ref(&second), 1);
        assert_eq!(interner.get_ref(&BlockId::EMPTY), 0);
        interner.dec_ref_recursive(&first);
        interner.dec_ref_recursive(&second);
        assert!(interner.patterns_empty());
    }

    /// An empty depth-three tree spans eight sites per axis at full resolution.
    #[test]
    fn test_create() {
        let tree = VoxTree::<u8>::new(MaxDepth::new(3));
        assert!(tree.is_empty());
        assert_eq!(tree.max_depth(Lod::new(0)).max(), 3);
        assert_eq!(tree.voxels_per_axis(Lod::new(0)), 8);
    }

    /// Check that every in-bounds site selects one of eight slots at each internal level.
    #[test]
    fn test_child_index() {
        for max_depth in 0..(MAX_ALLOWED_DEPTH as u8) {
            let voxels_per_axis = 1 << max_depth;
            for depth in 0..max_depth {
                for y in 0..voxels_per_axis {
                    for z in 0..voxels_per_axis {
                        for x in 0..voxels_per_axis {
                            let position = IVec3::new(x, y, z);
                            let result =
                                child_index(&position, &TraversalDepth::new(depth, max_depth));
                            assert!(result < 8);
                        }
                    }
                }
            }
        }
    }

    /// Overwrite the origin, reach the far corner and distinguish all eight sibling values.
    #[test]
    fn test_set_and_get() {
        let mut interner = VoxInterner::with_memory_budget(1024 * 2);

        let mut tree = VoxTree::new(MaxDepth::new(3));
        let position = IVec3::new(0, 0, 0);

        assert!(tree.set(&mut interner, position, 42));
        assert_eq!(tree.get(&interner, position), Some(42));

        assert!(tree.set(&mut interner, position, 24));
        assert_eq!(tree.get(&interner, position), Some(24));

        assert_eq!(tree.get(&interner, IVec3::new(1, 1, 1)), None);

        let max_pos = IVec3::new(7, 7, 7); // 2^3 - 1
        assert!(tree.set(&mut interner, max_pos, 99));
        assert_eq!(tree.get(&interner, max_pos), Some(99));

        tree.clear(&mut interner);

        let positions = [
            IVec3::new(0, 0, 0),
            IVec3::new(0, 0, 1),
            IVec3::new(0, 1, 0),
            IVec3::new(0, 1, 1),
            IVec3::new(1, 0, 0),
            IVec3::new(1, 0, 1),
            IVec3::new(1, 1, 0),
            IVec3::new(1, 1, 1),
        ];

        for (i, &pos) in positions.iter().enumerate() {
            tree.set(&mut interner, pos, (i + 1) as u8);
        }

        for (i, &pos) in positions.iter().enumerate() {
            assert_eq!(tree.get(&interner, pos).unwrap(), (i + 1) as u8);
        }
    }

    /// A single write populates the root and clearing it restores emptiness.
    #[test]
    fn test_is_empty() {
        let mut interner = VoxInterner::with_memory_budget(1024);

        let mut tree = VoxTree::new(MaxDepth::new(3));
        assert!(tree.is_empty());

        assert!(tree.set(&mut interner, IVec3::new(0, 0, 0), 1));
        assert!(!tree.is_empty());

        tree.clear(&mut interner);
        assert!(tree.is_empty());
    }

    /// Clearing eight distinct sibling values removes every local read result.
    #[test]
    fn test_clear() {
        let mut interner = VoxInterner::with_memory_budget(1024 * 2);

        let mut tree = VoxTree::new(MaxDepth::new(3));

        let positions = [
            IVec3::new(0, 0, 0),
            IVec3::new(0, 0, 1),
            IVec3::new(0, 1, 0),
            IVec3::new(0, 1, 1),
            IVec3::new(1, 0, 0),
            IVec3::new(1, 0, 1),
            IVec3::new(1, 1, 0),
            IVec3::new(1, 1, 1),
        ];

        for (i, &pos) in positions.iter().enumerate() {
            tree.set(&mut interner, pos, (i + 1) as u8);
        }

        tree.clear(&mut interner);
        assert!(tree.is_empty());

        for &pos in positions.iter() {
            assert!(tree.get(&interner, pos).is_none());
        }
    }

    /// Writing the empty material to the last occupied site removes the root.
    #[test]
    fn test_no_default_leaf_nodes() {
        let mut interner = VoxInterner::with_memory_budget(1024);

        let mut tree = VoxTree::new(MaxDepth::new(3));

        let position = IVec3::new(0, 0, 0);
        assert!(tree.set(&mut interner, position, 42));
        assert_eq!(tree.get(&interner, position), Some(42));
        assert!(!tree.is_empty());

        assert!(tree.set(&mut interner, position, 0));
        assert_eq!(tree.get(&interner, position), None);
        assert!(tree.is_empty());
    }

    /// After acknowledging a write, clearing the populated tree marks it dirty again.
    #[test]
    fn test_dirty_flag() {
        let mut interner = VoxInterner::with_memory_budget(1024);

        let mut tree = VoxTree::new(MaxDepth::new(3));
        assert!(!tree.is_dirty());

        assert!(tree.set(&mut interner, IVec3::new(0, 0, 0), 1));
        assert!(tree.is_dirty());

        tree.clear_dirty();
        assert!(!tree.is_dirty());

        tree.clear(&mut interner);
        assert!(tree.is_dirty());
    }

    /// Different values at one site keep two roots distinct within the same pool.
    #[test]
    fn test_shared_interner_uniqueness() {
        let mut interner = VoxInterner::with_memory_budget(1024);

        let mut tree1 = VoxTree::new(MaxDepth::new(3));
        let mut tree2 = VoxTree::new(MaxDepth::new(3));

        assert!(tree1.is_empty());
        assert!(tree2.is_empty());

        assert!(tree1.set(&mut interner, IVec3::new(0, 0, 0), 42));
        assert_eq!(tree1.get(&interner, IVec3::new(0, 0, 0)), Some(42));
        assert_eq!(tree2.get(&interner, IVec3::new(0, 0, 0)), None);

        assert!(tree2.set(&mut interner, IVec3::new(0, 0, 0), 24));
        assert_eq!(tree2.get(&interner, IVec3::new(0, 0, 0)), Some(24));
        assert_ne!(tree1.get_root_id(), tree2.get_root_id());
    }

    /// Identical single-site edits in two empty trees share the same live root.
    #[test]
    fn test_shared_interner_deduplication() {
        let mut interner = VoxInterner::with_memory_budget(1024);

        let mut tree1 = VoxTree::new(MaxDepth::new(3));
        let mut tree2 = VoxTree::new(MaxDepth::new(3));

        assert!(tree1.is_empty());
        assert!(tree2.is_empty());

        assert!(tree1.set(&mut interner, IVec3::new(0, 0, 0), 42));
        assert!(tree2.set(&mut interner, IVec3::new(0, 0, 0), 42));
        assert_eq!(tree1.get_root_id(), tree2.get_root_id());
    }

    /// A replacement changes the root once and repeating its value reports no change.
    #[test]
    fn test_set_behaviour() {
        let mut interner = VoxInterner::with_memory_budget(MEMORY_BUDGET);
        let mut tree = VoxTree::new(PATTERN_DEPTH);

        let position = IVec3::new(0, 0, 0);
        assert!(tree.set(&mut interner, position, TEST_VALUE));
        assert_eq!(tree.get(&interner, position), Some(TEST_VALUE));

        assert!(tree.set(&mut interner, position, TEST_VALUE + 1));
        assert_eq!(tree.get(&interner, position), Some(TEST_VALUE + 1));

        assert!(!tree.set(&mut interner, position, TEST_VALUE + 1));
        assert_eq!(tree.get(&interner, position), Some(TEST_VALUE + 1));
    }

    /// The first application of a one-site patch changes the root and replay leaves it unchanged.
    #[test]
    fn test_batch_double_apply() {
        let mut interner = VoxInterner::with_memory_budget(MEMORY_BUDGET);
        let mut tree = VoxTree::new(PATTERN_DEPTH);

        let position = IVec3::new(0, 0, 0);

        let mut batch = tree.create_batch();

        batch.set(&mut interner, position, TEST_VALUE);

        assert!(tree.apply_batch(&mut interner, &batch));
        assert!(!tree.apply_batch(&mut interner, &batch));
    }

    /// Split a uniform leaf at the origin for five fills and check every untouched site.
    #[test]
    fn test_patterns_set_expand_shared_leaf() {
        let mut interner = VoxInterner::with_memory_budget(MEMORY_BUDGET);
        let mut tree = VoxTree::new(PATTERN_DEPTH);
        let voxels_per_axis = tree.voxels_per_axis(Lod::new(0)) as i32;

        for value in START_VALUE..END_VALUE {
            tree.fill(&mut interner, value * 10);
            tree.set(&mut interner, IVec3::new(0, 0, 0), value);

            for y in 0..voxels_per_axis {
                for z in 0..voxels_per_axis {
                    for x in 0..voxels_per_axis {
                        let position = IVec3::new(x, y, z);
                        let value = if x == 0 && y == 0 && z == 0 {
                            value
                        } else {
                            value * 10
                        };
                        assert_eq!(tree.get(&interner, position), Some(value));
                    }
                }
            }
        }

        assert!(!tree.is_empty());
        assert!(!tree.is_leaf());
        assert_eq!(interner.get_ref(&tree.get_root_id()), 1);
    }

    /// One queued exception to a fill must produce a singly owned branch with one changed site.
    #[test]
    fn test_patterns_batch_expand_shared_leaf() {
        let background = 1_u8;
        let exception = 2_u8;

        let mut interner = VoxInterner::with_memory_budget(MEMORY_BUDGET);
        let mut tree = VoxTree::new(PATTERN_DEPTH);
        let voxels_per_axis = tree.voxels_per_axis(Lod::new(0)) as i32;

        let mut branch = tree.create_batch();

        branch.fill(&mut interner, background);
        branch.set(&mut interner, IVec3::new(0, 0, 0), exception);

        assert!(tree.apply_batch(&mut interner, &branch));

        for y in 0..voxels_per_axis {
            for z in 0..voxels_per_axis {
                for x in 0..voxels_per_axis {
                    let position = IVec3::new(x, y, z);
                    let value = if x == 0 && y == 0 && z == 0 {
                        exception
                    } else {
                        background
                    };
                    assert_eq!(tree.get(&interner, position), Some(value));
                }
            }
        }

        assert!(!tree.is_empty());
        assert!(!tree.is_leaf());
        assert_eq!(interner.get_ref(&tree.get_root_id()), 1);
    }

    /// Directly occupy even-parity sites and verify that all odd-parity sites stay empty.
    #[test]
    fn test_patterns_set_checkerboard() {
        let mut interner = VoxInterner::with_memory_budget(MEMORY_BUDGET);
        let mut tree = VoxTree::new(PATTERN_DEPTH);
        let voxels_per_axis = tree.voxels_per_axis(Lod::new(0)) as i32;

        for y in 0..voxels_per_axis {
            for z in 0..voxels_per_axis {
                for x in 0..voxels_per_axis {
                    if (x + y + z) % 2 == 0 {
                        let position = IVec3::new(x, y, z);
                        let value = 2;
                        assert!(tree.set(&mut interner, position, value));
                        assert_eq!(tree.get(&interner, position), Some(value));
                    }
                }
            }
        }

        for y in 0..voxels_per_axis {
            for z in 0..voxels_per_axis {
                for x in 0..voxels_per_axis {
                    let position = IVec3::new(x, y, z);
                    let value = if (x + y + z) % 2 == 0 { Some(2) } else { None };
                    assert_eq!(tree.get(&interner, position), value);
                }
            }
        }

        assert!(!tree.is_empty());
        assert!(!tree.is_leaf());
        assert_eq!(interner.get_ref(&tree.get_root_id()), 1);
    }

    /// Apply both checkerboard materials together and verify every site by coordinate parity.
    #[test]
    fn test_patterns_batch_checkerboard() {
        let mut interner = VoxInterner::with_memory_budget(MEMORY_BUDGET);
        let mut tree = VoxTree::new(PATTERN_DEPTH);
        let voxels_per_axis = tree.voxels_per_axis(Lod::new(0)) as i32;

        let mut batch = tree.create_batch();

        for y in 0..voxels_per_axis {
            for z in 0..voxels_per_axis {
                for x in 0..voxels_per_axis {
                    let position = IVec3::new(x, y, z);
                    let value = if (x + y + z) % 2 == 0 { 2 } else { 1 };
                    assert!(batch.set(&mut interner, position, value));
                }
            }
        }

        assert!(tree.apply_batch(&mut interner, &batch));

        for y in 0..voxels_per_axis {
            for z in 0..voxels_per_axis {
                for x in 0..voxels_per_axis {
                    let position = IVec3::new(x, y, z);
                    let value = if (x + y + z) % 2 == 0 { 2 } else { 1 };
                    assert_eq!(tree.get(&interner, position), Some(value));
                }
            }
        }

        assert!(!tree.is_empty());
        assert!(!tree.is_leaf());
        assert_eq!(interner.get_ref(&tree.get_root_id()), 1);
    }

    /// Point writes must eventually collapse the whole filled cube to one owned leaf.
    #[test]
    fn test_patterns_set_solid_fill_one_by_one() {
        let mut interner = VoxInterner::with_memory_budget(MEMORY_BUDGET);
        let mut tree = VoxTree::new(PATTERN_DEPTH);
        let voxels_per_axis = tree.voxels_per_axis(Lod::new(0)) as i32;

        for y in 0..voxels_per_axis {
            for z in 0..voxels_per_axis {
                for x in 0..voxels_per_axis {
                    let position = IVec3::new(x, y, z);
                    assert!(tree.set(&mut interner, position, TEST_VALUE));
                    assert_eq!(tree.get(&interner, position), Some(TEST_VALUE));
                }
            }
        }

        for y in 0..voxels_per_axis {
            for z in 0..voxels_per_axis {
                for x in 0..voxels_per_axis {
                    let position = IVec3::new(x, y, z);
                    assert_eq!(tree.get(&interner, position), Some(TEST_VALUE));
                }
            }
        }
        assert!(!tree.is_empty());
        assert!(tree.is_leaf());
        assert_eq!(interner.get_ref(&tree.get_root_id()), 1);
    }

    /// A batch with one identical edit per site must collapse to a single owned leaf.
    #[test]
    fn test_patterns_batch_solid_fill_one_by_one() {
        let mut interner = VoxInterner::with_memory_budget(MEMORY_BUDGET);
        let mut tree = VoxTree::new(PATTERN_DEPTH);
        let voxels_per_axis = tree.voxels_per_axis(Lod::new(0)) as i32;

        let mut batch = tree.create_batch();

        for y in 0..voxels_per_axis {
            for z in 0..voxels_per_axis {
                for x in 0..voxels_per_axis {
                    let position = IVec3::new(x, y, z);
                    assert!(batch.set(&mut interner, position, TEST_VALUE));
                }
            }
        }

        assert!(tree.apply_batch(&mut interner, &batch));

        for y in 0..voxels_per_axis {
            for z in 0..voxels_per_axis {
                for x in 0..voxels_per_axis {
                    let position = IVec3::new(x, y, z);
                    assert_eq!(tree.get(&interner, position), Some(TEST_VALUE));
                }
            }
        }
        assert!(!tree.is_empty());
        assert!(tree.is_leaf());
        assert_eq!(interner.get_ref(&tree.get_root_id()), 1);
    }

    /// Repaint the lower half along y five times and check the empty upper half after each pass.
    #[test]
    fn test_patterns_set_solid_fill_half_one_by_one() {
        let mut interner = VoxInterner::with_memory_budget(MEMORY_BUDGET);
        let mut tree = VoxTree::new(PATTERN_DEPTH);
        let voxels_per_axis = tree.voxels_per_axis(Lod::new(0)) as i32;
        let half_voxels_per_axis = voxels_per_axis / 2;

        for value in START_VALUE..END_VALUE {
            for y in 0..half_voxels_per_axis {
                for z in 0..voxels_per_axis {
                    for x in 0..voxels_per_axis {
                        let position = IVec3::new(x, y, z);
                        assert!(tree.set(&mut interner, position, value));
                        assert_eq!(tree.get(&interner, position), Some(value));
                    }
                }
            }

            for y in 0..voxels_per_axis {
                for z in 0..voxels_per_axis {
                    for x in 0..voxels_per_axis {
                        let position = IVec3::new(x, y, z);
                        assert_eq!(
                            tree.get(&interner, position),
                            if y < half_voxels_per_axis {
                                Some(value)
                            } else {
                                None
                            }
                        );
                    }
                }
            }
        }

        assert!(!tree.is_empty());
        assert!(!tree.is_leaf());
        assert_eq!(interner.get_ref(&tree.get_root_id()), 1);
    }

    /// Apply a fresh lower-half patch per material and preserve empty sites above the midpoint.
    #[test]
    fn test_patterns_batch_solid_fill_half_one_by_one() {
        let mut interner = VoxInterner::with_memory_budget(MEMORY_BUDGET);
        let mut tree = VoxTree::new(PATTERN_DEPTH);
        let voxels_per_axis = tree.voxels_per_axis(Lod::new(0)) as i32;
        let half_voxels_per_axis = voxels_per_axis / 2;

        for value in START_VALUE..END_VALUE {
            let mut batch = tree.create_batch();

            for y in 0..half_voxels_per_axis {
                for z in 0..voxels_per_axis {
                    for x in 0..voxels_per_axis {
                        let position = IVec3::new(x, y, z);
                        assert!(batch.set(&mut interner, position, value));
                    }
                }
            }

            assert!(tree.apply_batch(&mut interner, &batch));

            for y in 0..voxels_per_axis {
                for z in 0..voxels_per_axis {
                    for x in 0..voxels_per_axis {
                        let position = IVec3::new(x, y, z);
                        assert_eq!(
                            tree.get(&interner, position),
                            if y < half_voxels_per_axis {
                                Some(value)
                            } else {
                                None
                            }
                        );
                    }
                }
            }
        }

        assert!(!tree.is_empty());
        assert!(!tree.is_leaf());
        assert_eq!(interner.get_ref(&tree.get_root_id()), 1);
    }

    /// A direct fill represents every local read with a single reference to one leaf.
    #[test]
    fn test_patterns_set_solid_fill_fill_op() {
        let mut interner = VoxInterner::with_memory_budget(MEMORY_BUDGET);
        let mut tree = VoxTree::new(PATTERN_DEPTH);
        let voxels_per_axis = tree.voxels_per_axis(Lod::new(0)) as i32;

        tree.fill(&mut interner, TEST_VALUE);

        for y in 0..voxels_per_axis {
            for z in 0..voxels_per_axis {
                for x in 0..voxels_per_axis {
                    let position = IVec3::new(x, y, z);
                    assert_eq!(tree.get(&interner, position), Some(TEST_VALUE));
                }
            }
        }

        assert!(!tree.is_empty());
        assert!(tree.is_leaf());
        assert_eq!(interner.get_ref(&tree.get_root_id()), 1);
    }

    /// Applying a fill without point patches must install a uniform leaf with one owner.
    #[test]
    fn test_patterns_batch_solid_fill_fill_op() {
        let mut interner = VoxInterner::with_memory_budget(MEMORY_BUDGET);
        let mut tree = VoxTree::new(PATTERN_DEPTH);
        let voxels_per_axis = tree.voxels_per_axis(Lod::new(0)) as i32;

        let mut batch = tree.create_batch();

        batch.fill(&mut interner, TEST_VALUE);

        assert!(tree.apply_batch(&mut interner, &batch));

        for y in 0..voxels_per_axis {
            for z in 0..voxels_per_axis {
                for x in 0..voxels_per_axis {
                    let position = IVec3::new(x, y, z);
                    assert_eq!(tree.get(&interner, position), Some(TEST_VALUE));
                }
            }
        }

        assert!(!tree.is_empty());
        assert!(tree.is_leaf());
        assert_eq!(interner.get_ref(&tree.get_root_id()), 1);
    }

    /// Direct writes at multiples of four on all axes must leave the intervening sites empty.
    #[test]
    fn test_patterns_set_sparse_fill() {
        let mut interner = VoxInterner::with_memory_budget(MEMORY_BUDGET);
        let mut tree = VoxTree::new(PATTERN_DEPTH);
        let voxels_per_axis = tree.voxels_per_axis(Lod::new(0)) as i32;

        for y in (0..voxels_per_axis).step_by(4) {
            for z in (0..voxels_per_axis).step_by(4) {
                for x in (0..voxels_per_axis).step_by(4) {
                    let position = IVec3::new(x, y, z);
                    assert!(tree.set(&mut interner, position, TEST_VALUE));
                    assert_eq!(tree.get(&interner, position), Some(TEST_VALUE));
                }
            }
        }

        for y in 0..voxels_per_axis {
            for z in 0..voxels_per_axis {
                for x in 0..voxels_per_axis {
                    let position = IVec3::new(x, y, z);

                    if x % 4 == 0 && y % 4 == 0 && z % 4 == 0 {
                        assert_eq!(tree.get(&interner, position), Some(TEST_VALUE));
                    } else {
                        assert_eq!(tree.get(&interner, position), None);
                    }
                }
            }
        }

        assert!(!tree.is_empty());
        assert!(!tree.is_leaf());
        assert_eq!(interner.get_ref(&tree.get_root_id()), 1);
    }

    /// Check the entire cube after applying one patch on a grid with four-site spacing.
    #[test]
    fn test_patterns_batch_sparse_fill() {
        let mut interner = VoxInterner::with_memory_budget(MEMORY_BUDGET);
        let mut tree = VoxTree::new(PATTERN_DEPTH);
        let voxels_per_axis = tree.voxels_per_axis(Lod::new(0)) as i32;

        let mut batch = tree.create_batch();

        for y in (0..voxels_per_axis).step_by(4) {
            for z in (0..voxels_per_axis).step_by(4) {
                for x in (0..voxels_per_axis).step_by(4) {
                    let position = IVec3::new(x, y, z);
                    assert!(batch.set(&mut interner, position, TEST_VALUE));
                }
            }
        }

        assert!(tree.apply_batch(&mut interner, &batch));

        for y in 0..voxels_per_axis {
            for z in 0..voxels_per_axis {
                for x in 0..voxels_per_axis {
                    let position = IVec3::new(x, y, z);

                    if x % 4 == 0 && y % 4 == 0 && z % 4 == 0 {
                        assert_eq!(tree.get(&interner, position), Some(TEST_VALUE));
                    } else {
                        assert_eq!(tree.get(&interner, position), None);
                    }
                }
            }
        }

        assert!(!tree.is_empty());
        assert!(!tree.is_leaf());
        assert_eq!(interner.get_ref(&tree.get_root_id()), 1);
    }

    /// Assign x as material and verify that only the initially empty zero plane reports no change.
    #[test]
    fn test_patterns_set_gradient_fill() {
        let mut interner = VoxInterner::with_memory_budget(MEMORY_BUDGET);
        let mut tree = VoxTree::new(PATTERN_DEPTH);
        let voxels_per_axis = tree.voxels_per_axis(Lod::new(0)) as i32;

        for x in 0..voxels_per_axis {
            let value = (x % 256) as u8;
            for y in 0..voxels_per_axis {
                for z in 0..voxels_per_axis {
                    let position = IVec3::new(x, y, z);
                    assert_eq!(tree.set(&mut interner, position, value), value > 0);
                    assert_eq!(
                        tree.get(&interner, position),
                        if value > 0 { Some(value) } else { None }
                    );
                }
            }
        }

        for x in 0..voxels_per_axis {
            let value = (x % 256) as u8;
            for y in 0..voxels_per_axis {
                for z in 0..voxels_per_axis {
                    let position = IVec3::new(x, y, z);
                    assert_eq!(
                        tree.get(&interner, position),
                        if value > 0 { Some(value) } else { None }
                    );
                }
            }
        }

        assert!(!tree.is_empty());
        assert!(!tree.is_leaf());
        assert_eq!(interner.get_ref(&tree.get_root_id()), 1);
    }

    /// The batch accepts clears on the zero plane and fills each other plane with its x value.
    #[test]
    fn test_patterns_batch_gradient_fill() {
        let mut interner = VoxInterner::with_memory_budget(MEMORY_BUDGET);
        let mut tree = VoxTree::new(PATTERN_DEPTH);
        let voxels_per_axis = tree.voxels_per_axis(Lod::new(0)) as i32;

        let mut batch = tree.create_batch();

        for x in 0..voxels_per_axis {
            let value = (x % 256) as u8;
            for y in 0..voxels_per_axis {
                for z in 0..voxels_per_axis {
                    let position = IVec3::new(x, y, z);
                    assert!(batch.set(&mut interner, position, value));
                }
            }
        }

        assert!(tree.apply_batch(&mut interner, &batch));

        for x in 0..voxels_per_axis {
            let value = (x % 256) as u8;
            for y in 0..voxels_per_axis {
                for z in 0..voxels_per_axis {
                    let position = IVec3::new(x, y, z);
                    assert_eq!(
                        tree.get(&interner, position),
                        if value > 0 { Some(value) } else { None }
                    );
                }
            }
        }

        assert!(!tree.is_empty());
        assert!(!tree.is_leaf());
        assert_eq!(interner.get_ref(&tree.get_root_id()), 1);
    }

    /// Write all six outer faces directly and check that the interior stays empty.
    #[test]
    fn test_patterns_set_hollow_cube() {
        let mut interner = VoxInterner::with_memory_budget(MEMORY_BUDGET);
        let mut tree = VoxTree::new(PATTERN_DEPTH);
        let voxels_per_axis = tree.voxels_per_axis(Lod::new(0)) as i32;

        for y in 0..voxels_per_axis {
            for z in 0..voxels_per_axis {
                for x in 0..voxels_per_axis {
                    let is_edge = x == 0
                        || x == voxels_per_axis - 1
                        || y == 0
                        || y == voxels_per_axis - 1
                        || z == 0
                        || z == voxels_per_axis - 1;

                    let position = IVec3::new(x, y, z);
                    if is_edge {
                        assert!(tree.set(&mut interner, position, TEST_VALUE));
                        assert_eq!(tree.get(&interner, position), Some(TEST_VALUE));
                    } else {
                        assert_eq!(tree.get(&interner, position), None);
                    }
                }
            }
        }

        for y in 0..voxels_per_axis {
            for z in 0..voxels_per_axis {
                for x in 0..voxels_per_axis {
                    let is_edge = x == 0
                        || x == voxels_per_axis - 1
                        || y == 0
                        || y == voxels_per_axis - 1
                        || z == 0
                        || z == voxels_per_axis - 1;

                    let position = IVec3::new(x, y, z);
                    if is_edge {
                        assert_eq!(tree.get(&interner, position), Some(TEST_VALUE));
                    } else {
                        assert_eq!(tree.get(&interner, position), None);
                    }
                }
            }
        }

        assert!(!tree.is_empty());
        assert!(!tree.is_leaf());
        assert_eq!(interner.get_ref(&tree.get_root_id()), 1);
    }

    /// A single shell patch must occupy exactly the sites on at least one outer face.
    #[test]
    fn test_patterns_batch_hollow_cube() {
        let mut interner = VoxInterner::with_memory_budget(MEMORY_BUDGET);
        let mut tree = VoxTree::new(PATTERN_DEPTH);
        let voxels_per_axis = tree.voxels_per_axis(Lod::new(0)) as i32;

        let mut batch = tree.create_batch();

        for y in 0..voxels_per_axis {
            for z in 0..voxels_per_axis {
                for x in 0..voxels_per_axis {
                    let is_edge = x == 0
                        || x == voxels_per_axis - 1
                        || y == 0
                        || y == voxels_per_axis - 1
                        || z == 0
                        || z == voxels_per_axis - 1;

                    let position = IVec3::new(x, y, z);
                    if is_edge {
                        assert!(batch.set(&mut interner, position, TEST_VALUE));
                    }
                }
            }
        }

        assert!(tree.apply_batch(&mut interner, &batch));

        for y in 0..voxels_per_axis {
            for z in 0..voxels_per_axis {
                for x in 0..voxels_per_axis {
                    let is_edge = x == 0
                        || x == voxels_per_axis - 1
                        || y == 0
                        || y == voxels_per_axis - 1
                        || z == 0
                        || z == voxels_per_axis - 1;

                    let position = IVec3::new(x, y, z);
                    if is_edge {
                        assert_eq!(tree.get(&interner, position), Some(TEST_VALUE));
                    } else {
                        assert_eq!(tree.get(&interner, position), None);
                    }
                }
            }
        }

        assert!(!tree.is_empty());
        assert!(!tree.is_leaf());
        assert_eq!(interner.get_ref(&tree.get_root_id()), 1);
    }

    /// Check each direct diagonal edit and exclude every site whose coordinates differ.
    #[test]
    fn test_patterns_set_diagonal() {
        let mut interner = VoxInterner::with_memory_budget(MEMORY_BUDGET);
        let mut tree = VoxTree::new(PATTERN_DEPTH);
        let voxels_per_axis = tree.voxels_per_axis(Lod::new(0)) as i32;

        for i in 0..voxels_per_axis {
            let position = IVec3::new(i, i, i);
            assert!(tree.set(&mut interner, position, TEST_VALUE));
            assert_eq!(tree.get(&interner, position), Some(TEST_VALUE));
        }

        for y in 0..voxels_per_axis {
            for z in 0..voxels_per_axis {
                for x in 0..voxels_per_axis {
                    let position = IVec3::new(x, y, z);
                    assert_eq!(
                        tree.get(&interner, position),
                        if x == y && x == z {
                            Some(TEST_VALUE)
                        } else {
                            None
                        }
                    );
                }
            }
        }

        assert!(!tree.is_empty());
        assert!(!tree.is_leaf());
        assert_eq!(interner.get_ref(&tree.get_root_id()), 1);
    }

    /// After one batch, only sites with three identical coordinates may be occupied.
    #[test]
    fn test_patterns_batch_diagonal() {
        let mut interner = VoxInterner::with_memory_budget(MEMORY_BUDGET);
        let mut tree = VoxTree::new(PATTERN_DEPTH);
        let voxels_per_axis = tree.voxels_per_axis(Lod::new(0)) as i32;

        let mut batch = tree.create_batch();

        for i in 0..voxels_per_axis {
            let position = IVec3::new(i, i, i);
            assert!(batch.set(&mut interner, position, TEST_VALUE));
        }

        assert!(tree.apply_batch(&mut interner, &batch));

        for y in 0..voxels_per_axis {
            for z in 0..voxels_per_axis {
                for x in 0..voxels_per_axis {
                    let position = IVec3::new(x, y, z);
                    assert_eq!(
                        tree.get(&interner, position),
                        if x == y && x == z {
                            Some(TEST_VALUE)
                        } else {
                            None
                        }
                    );
                }
            }
        }

        assert!(!tree.is_empty());
        assert!(!tree.is_leaf());
        assert_eq!(interner.get_ref(&tree.get_root_id()), 1);
    }

    /// Replay the original 64-bit sequence on every host, then run an independent random trial.
    #[test]
    fn test_patterns_set_random_noise() {
        use rand::SeedableRng;
        use rand_xoshiro::Xoshiro256PlusPlus;

        // SmallRng selects a different generator on 32-bit targets.
        // Write 384 repeats the material installed by write 13.
        assert_eq!(
            check_random_writes(Xoshiro256PlusPlus::seed_from_u64(17)),
            [(384, IVec3::new(14, 14, 27), 188)]
        );
        check_random_writes(rand::rng());
    }

    /// Compare 1,000 direct edits with a dense table, including change and dirty
    /// flags. Return each unchanged write's one-based ordinal, site and material
    /// after checking that it retained the same singly owned root.
    fn check_random_writes(mut rng: impl Rng) -> Vec<(usize, IVec3, u8)> {
        let mut interner = VoxInterner::with_memory_budget(MEMORY_BUDGET);
        let mut tree = VoxTree::new(PATTERN_DEPTH);

        let voxels_per_axis = tree.voxels_per_axis(Lod::new(0)) as i32;
        let size = 1 << (3 * PATTERN_DEPTH.max());
        let mut data = vec![0; size as usize];

        let mut unchanged_writes = Vec::new();

        for ordinal in 1..=1000 {
            let x = rng.random_range(0..voxels_per_axis);
            let y = rng.random_range(0..voxels_per_axis);
            let z = rng.random_range(0..voxels_per_axis);
            let index = z * voxels_per_axis * voxels_per_axis + y * voxels_per_axis + x;
            let value = rng.random_range(1..=255) as u8;
            let expected_change = data[index as usize] != value;
            data[index as usize] = value;
            let position = IVec3::new(x, y, z);

            tree.clear_dirty();
            let previous_root = tree.get_root_id();
            assert_eq!(tree.set(&mut interner, position, value), expected_change);
            assert_eq!(tree.is_dirty(), expected_change);
            if !expected_change {
                unchanged_writes.push((ordinal, position, value));
                assert_eq!(tree.get_root_id(), previous_root);
                assert_eq!(interner.get_ref(&previous_root), 1);
            }
            assert_eq!(tree.get(&interner, position), Some(value));
        }

        for y in 0..voxels_per_axis {
            for z in 0..voxels_per_axis {
                for x in 0..voxels_per_axis {
                    let index = z * voxels_per_axis * voxels_per_axis + y * voxels_per_axis + x;
                    let expected_value = data[index as usize];
                    let position = IVec3::new(x, y, z);
                    assert_eq!(
                        tree.get(&interner, position),
                        if expected_value != 0 {
                            Some(expected_value)
                        } else {
                            None
                        }
                    );
                }
            }
        }

        assert!(!tree.is_empty());
        assert!(!tree.is_leaf());
        assert_eq!(interner.get_ref(&tree.get_root_id()), 1);
        unchanged_writes
    }

    /// Compare 1,000 queued edits with a dense last-write-wins table over the entire cube.
    #[test]
    fn test_patterns_batch_random_noise() {
        let mut interner = VoxInterner::with_memory_budget(MEMORY_BUDGET);
        let mut tree = VoxTree::new(PATTERN_DEPTH);

        let voxels_per_axis = tree.voxels_per_axis(Lod::new(0)) as i32;
        let size = 1 << (3 * PATTERN_DEPTH.max());
        let mut data = vec![0; size as usize];

        let mut batch = tree.create_batch();

        let mut rng = rand::rng();

        for _ in 0..1000 {
            let x = rng.random_range(0..voxels_per_axis);
            let y = rng.random_range(0..voxels_per_axis);
            let z = rng.random_range(0..voxels_per_axis);
            let index = z * voxels_per_axis * voxels_per_axis + y * voxels_per_axis + x;
            let value = rng.random_range(1..=255) as u8;
            data[index as usize] = value;
            let position = IVec3::new(x, y, z);

            assert!(batch.set(&mut interner, position, value));
        }

        assert!(tree.apply_batch(&mut interner, &batch));

        for y in 0..voxels_per_axis {
            for z in 0..voxels_per_axis {
                for x in 0..voxels_per_axis {
                    let index = z * voxels_per_axis * voxels_per_axis + y * voxels_per_axis + x;
                    let expected_value = data[index as usize];
                    let position = IVec3::new(x, y, z);
                    assert_eq!(
                        tree.get(&interner, position),
                        if expected_value != 0 {
                            Some(expected_value)
                        } else {
                            None
                        }
                    );
                }
            }
        }

        assert!(!tree.is_empty());
        assert!(!tree.is_leaf());
        assert_eq!(interner.get_ref(&tree.get_root_id()), 1);
    }

    /// At depth zero one origin write produces a singly owned root leaf.
    #[test]
    fn test_max_depth_zero() {
        let mut interner = VoxInterner::with_memory_budget(MEMORY_BUDGET);
        let mut tree = VoxTree::new(MaxDepth::new(0));

        let position = IVec3::new(0, 0, 0);
        assert!(tree.set(&mut interner, position, 1));
        assert_eq!(tree.get(&interner, position), Some(1));

        assert!(!tree.is_empty());
        assert!(tree.is_leaf());
        assert_eq!(interner.get_ref(&tree.get_root_id()), 1);
    }
}
