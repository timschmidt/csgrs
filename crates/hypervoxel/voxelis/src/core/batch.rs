//! Buffered voxel edits for one fixed-depth tree.
//!
//! A [`Batch`] stores the last set or clear operation for each addressed voxel.
//! Applying the batch lets a tree path-copy related edits together.
//!
//! ```
//! # #[cfg(feature = "numeric_voxel_impls")]
//! # {
//! use voxelis::{Batch, MaxDepth, VoxInterner, spatial::{VoxOpsBulkWrite, VoxOpsWrite}};
//! use glam::IVec3;
//!
//! let mut interner = VoxInterner::<u8>::with_memory_budget(1024);
//! let mut batch = Batch::<u8>::new(MaxDepth::new(4));
//! batch.fill(&mut interner, 2);
//! batch.set(&mut interner, IVec3::new(1, 2, 3), 1);
//! batch.set(&mut interner, IVec3::new(4, 5, 6), 0);
//! # }
//! ```

use glam::IVec3;

use crate::{
    Lod, MaxDepth, VoxInterner, VoxelTrait,
    interner::MAX_CHILDREN,
    spatial::{VoxOpsBulkWrite, VoxOpsConfig, VoxOpsWrite},
    utils::common::encode_child_index_path,
};

/// Accumulates voxel modifications for a tree with one configured depth.
#[derive(Debug)]
pub struct Batch<T: VoxelTrait> {
    /// Per leaf parent in Morton order, disjoint masks for material writes and clears.
    masks: Vec<(u8, u8)>,
    /// Last value written to each octant. Only masked entries describe edits.
    values: Vec<[T; MAX_CHILDREN]>,
    /// Optional uniform base applied before individual patches.
    to_fill: Option<T>,
    /// Depth of both the local coordinate cube and the destination tree.
    max_depth: MaxDepth,
    /// Set by an individual write and reset by clearing or replacing the batch.
    has_patches: bool,
}

impl<T: VoxelTrait> Batch<T> {
    /// Allocate one mask pair and eight values per leaf parent, including one
    /// group for the single voxel at depth zero.
    ///
    /// # Example
    ///
    /// ```rust
    /// use voxelis::{Batch, MaxDepth, VoxelTrait};
    ///
    /// fn empty_edits<T: VoxelTrait>() -> Batch<T> {
    ///     Batch::new(MaxDepth::new(4))
    /// }
    /// ```
    #[must_use]
    pub fn new(max_depth: MaxDepth) -> Self {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("Batch::new");

        let lower_depth = if max_depth.max() > 0 {
            max_depth.max() - 1
        } else {
            0
        };
        let size = 1 << (3 * lower_depth);

        Self {
            masks: vec![const { (0, 0) }; size],
            values: vec![[T::default(); MAX_CHILDREN]; size],
            to_fill: None,
            max_depth,
            has_patches: false,
        }
    }

    #[must_use]
    #[inline(always)]
    /// Returns the internal vector of (`set_mask`, `clear_mask`) pairs per node.
    pub fn masks(&self) -> &Vec<(u8, u8)> {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("Batch::masks");

        &self.masks
    }

    #[must_use]
    #[inline(always)]
    /// Returns the buffered voxel values array for each child of every node.
    pub fn values(&self) -> &Vec<[T; MAX_CHILDREN]> {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("Batch::values");

        &self.values
    }

    #[must_use]
    #[inline(always)]
    /// Returns the uniform fill value if `fill` was invoked; otherwise `None`.
    pub fn to_fill(&self) -> Option<T> {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("Batch::to_fill");

        self.to_fill
    }

    /// Returns the number of leaf-parent entries containing one or more edits.
    ///
    /// This is not necessarily the number of edited voxels because each mask
    /// entry represents up to eight sibling voxels.
    #[must_use]
    pub fn size(&self) -> usize {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("Batch::size");

        self.masks
            .iter()
            .filter(|(set_mask, clear_mask)| *set_mask != 0 || *clear_mask != 0)
            .count()
    }

    /// Returns whether the batch contains any per-voxel patches.
    ///
    /// A uniform fill alone does not count as a patch; inspect [`Self::to_fill`]
    /// when both forms of pending work matter.
    #[must_use]
    pub fn has_patches(&self) -> bool {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("Batch::has_patches");

        self.has_patches
    }

    /// Records a set or clear at `position` and returns `true`.
    ///
    /// # Arguments
    ///
    /// * `position` - 3D coordinates of the voxel to modify.
    /// * `voxel` - Value to set; `T::default()` records a clear.
    ///
    /// # Panics
    ///
    /// Panics if `position` is out of bounds for the configured `max_depth`.
    pub fn just_set(&mut self, position: IVec3, voxel: T) -> bool {
        assert!(position.x >= 0 && position.x < (1 << self.max_depth.max()));
        assert!(position.y >= 0 && position.y < (1 << self.max_depth.max()));
        assert!(position.z >= 0 && position.z < (1 << self.max_depth.max()));

        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("Batch::just_set");

        let full_path = encode_child_index_path(&position);

        let path = full_path & !0b111;
        let path_index = (path >> 3) as usize;
        let index = (full_path & 0b111) as usize;
        let bit = 1 << index;

        let (set_mask, clear_mask) = &mut self.masks[path_index];

        if voxel != T::default() {
            *set_mask |= bit;
            *clear_mask &= !bit;
        } else {
            *set_mask &= !bit;
            *clear_mask |= bit;
        }

        self.values[path_index][index] = voxel;

        self.has_patches = true;

        true
    }

    /// Clears existing operations and sets a uniform fill value for the batch.
    pub fn just_fill(&mut self, value: T) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("Batch::just_fill");

        self.just_clear();
        self.to_fill = Some(value);
    }

    /// Resets all recorded operations, clearing masks, values, and fill state.
    pub fn just_clear(&mut self) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("Batch::just_clear");

        self.masks.fill((0, 0));
        self.values.fill([T::default(); MAX_CHILDREN]);
        self.to_fill = None;
        self.has_patches = false;
    }
}

impl<T: VoxelTrait> VoxOpsWrite<T> for Batch<T> {
    /// Buffer a local edit without accessing the interner.
    fn set(&mut self, _interner: &mut VoxInterner<T>, position: IVec3, voxel: T) -> bool {
        self.just_set(position, voxel)
    }
}

impl<T: VoxelTrait> VoxOpsBulkWrite<T> for Batch<T> {
    /// Replace pending edits with a uniform base value.
    fn fill(&mut self, _interner: &mut VoxInterner<T>, value: T) {
        self.just_fill(value);
    }

    /// Discard pending work and return to an unfilled batch.
    fn clear(&mut self, _interner: &mut VoxInterner<T>) {
        self.just_clear();
    }
}

impl<T: VoxelTrait> VoxOpsConfig for Batch<T> {
    #[inline(always)]
    /// Return the configured depth reduced by the requested LOD.
    fn max_depth(&self, lod: Lod) -> MaxDepth {
        self.max_depth.for_lod(lod)
    }

    #[inline(always)]
    /// Count cells per axis at the reduced depth.
    fn voxels_per_axis(&self, lod: Lod) -> u32 {
        1 << self.max_depth.for_lod(lod).max()
    }
}

/// Exercise recorded edits through the fixed-depth tree and its owning interner.
#[cfg(all(test, feature = "numeric_voxel_impls"))]
mod tests {
    use super::*;
    use crate::spatial::{VoxOpsBatch, VoxOpsRead, VoxOpsState, VoxTree};

    /// A default-valued patch clears exactly its cell, including in a uniform root.
    #[test]
    fn batch_clear_preserves_siblings_and_replays_without_changes() {
        for depth in 0..=3 {
            let mut interner = VoxInterner::with_memory_budget(64 * 1024);
            let mut tree = VoxTree::<u8>::new(MaxDepth::new(depth));
            tree.fill(&mut interner, 9);
            let mut batch = tree.create_batch();
            batch.just_set(IVec3::ZERO, 0);
            assert!(tree.apply_batch(&mut interner, &batch));
            let side = 1 << depth;
            for x in 0..side {
                for y in 0..side {
                    for z in 0..side {
                        let pos = IVec3::new(x, y, z);
                        assert_eq!(tree.get(&interner, pos), (pos != IVec3::ZERO).then_some(9));
                    }
                }
            }
            assert!(!tree.apply_batch(&mut interner, &batch));
            tree.clear(&mut interner);
            assert!(interner.patterns_empty());
        }
    }

    /// A fill establishes the base for later overrides. Applying it twice retains one root reference.
    #[test]
    fn batch_fill_composes_with_sets_and_clears() {
        for depth in 0..=3 {
            let mut interner = VoxInterner::with_memory_budget(64 * 1024);
            let mut tree = VoxTree::<u8>::new(MaxDepth::new(depth));
            let mut batch = tree.create_batch();
            let last = IVec3::splat((1 << depth) - 1);
            batch.just_fill(9);
            batch.just_set(IVec3::ZERO, 0);
            batch.just_set(last, 3);
            assert!(tree.apply_batch(&mut interner, &batch));
            assert_eq!(tree.get(&interner, last), Some(3));
            if depth > 0 {
                assert_eq!(tree.get(&interner, IVec3::ZERO), None);
                assert_eq!(tree.get(&interner, IVec3::X), Some(9));
            }
            assert!(!tree.apply_batch(&mut interner, &batch));
            assert_eq!(interner.get_ref(&tree.get_root_id()), 1);
            batch.just_clear();
            assert!(!tree.apply_batch(&mut interner, &batch));
            batch.just_fill(0);
            assert!(tree.apply_batch(&mut interner, &batch));
            assert!(tree.is_empty());
            assert!(interner.patterns_empty());
        }
    }

    /// Patching every voxel supersedes the fill, including when the store holds only its sentinel.
    #[test]
    fn fully_overwritten_fill_requires_no_material_slot() {
        for depth in 0..=2 {
            let mut interner =
                VoxInterner::<u8>::with_memory_budget(VoxInterner::<u8>::node_size());
            let mut tree = VoxTree::new(MaxDepth::new(depth));
            let mut batch = tree.create_batch();
            batch.just_fill(7);
            for x in 0..1 << depth {
                for y in 0..1 << depth {
                    for z in 0..1 << depth {
                        batch.just_set(IVec3::new(x, y, z), 0);
                    }
                }
            }
            assert!(!tree.apply_batch(&mut interner, &batch));
            assert!(interner.patterns_empty());
        }
    }

    /// Mixed patch groups preserve a second tree sharing the old root.
    #[test]
    fn mixed_batches_match_a_dense_oracle_on_shared_subtrees() {
        let mut interner = VoxInterner::<u8>::with_memory_budget(128 * 1024);
        let mut tree = VoxTree::new(MaxDepth::new(3));
        let mut snapshot = VoxTree::new(MaxDepth::new(3));
        let mut expected = [0_u8; 512];
        let position = |i: usize| IVec3::new((i % 8) as i32, (i / 8 % 8) as i32, (i / 64) as i32);
        for round in 0..4 {
            let before = expected;
            snapshot.set_root_id(&mut interner, tree.get_root_id());
            let mut batch = tree.create_batch();
            if round == 2 {
                batch.just_fill(2);
                expected.fill(2);
            }
            for (i, value) in expected.iter_mut().enumerate() {
                if (i + round) % 3 == 0 {
                    batch.just_set(position(i), 7);
                    *value = ((i + round) % 5) as u8;
                    batch.just_set(position(i), *value);
                }
            }
            assert!(tree.apply_batch(&mut interner, &batch));
            assert!(!tree.apply_batch(&mut interner, &batch));
            for i in 0..512 {
                assert_eq!(
                    tree.get(&interner, position(i)),
                    (expected[i] != 0).then_some(expected[i])
                );
                assert_eq!(
                    snapshot.get(&interner, position(i)),
                    (before[i] != 0).then_some(before[i])
                );
            }
        }
        snapshot.clear(&mut interner);
        tree.clear(&mut interner);
        assert!(interner.patterns_empty());
    }

    /// Truncating a coordinate to its low Morton bits would overwrite the origin.
    #[test]
    fn batch_refuses_out_of_frame_coordinates_before_recording() {
        for coordinate in [-1024, 1024] {
            let mut batch = Batch::<u8>::new(MaxDepth::new(1));
            assert!(
                std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    batch.just_set(IVec3::splat(coordinate), 3);
                }))
                .is_err()
            );
            assert!(!batch.has_patches());
        }
    }

    /// A batch from another depth has different spatial meaning even when its masks fit.
    #[test]
    fn batch_refuses_mismatched_depth_before_changing_root() {
        let mut interner = VoxInterner::with_memory_budget(64 * 1024);
        let mut tree = VoxTree::<u8>::new(MaxDepth::new(2));
        let mut batch = Batch::new(MaxDepth::new(3));
        batch.just_fill(4);
        assert!(
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                tree.apply_batch(&mut interner, &batch);
            }))
            .is_err()
        );
        assert!(tree.is_empty());
        assert!(interner.patterns_empty());
    }
}
