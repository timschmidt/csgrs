//! Inputs and edit semantics shared by Criterion rows and their regression tests.

use std::hint::black_box;

use glam::IVec3;
use voxelis::{
    MaxDepth, VoxInterner,
    spatial::{VoxOpsBatch, VoxOpsWrite, VoxTree},
};

/// How a timed edit reaches the tree.
#[derive(Copy, Clone, Debug)]
pub(super) enum BenchType {
    /// Write each selected voxel directly.
    Single,
    /// Apply a patch through the tree's batch interface.
    Batch,
}

impl BenchType {
    /// Stable row label used in Criterion reports and command-line filters.
    pub(super) fn label(self) -> &'static str {
        match self {
            Self::Single => "single",
            Self::Batch => "batch",
        }
    }

    /// Apply one in-bounds edit and return whether the root changed. The batch
    /// row includes creating and dropping the patch for this position.
    pub(super) fn set_one(
        self,
        tree: &mut VoxTree<i32>,
        interner: &mut VoxInterner<i32>,
        position: IVec3,
        value: i32,
    ) -> bool {
        match self {
            Self::Single => tree.set(interner, position, value),
            Self::Batch => {
                let mut batch = tree.create_batch();
                batch.just_set(position, value);
                tree.apply_batch(interner, black_box(&batch))
            }
        }
    }
}

/// Nonempty materials for alternating constant and gradient writes.
pub(super) const MATERIALS: [i32; 2] = [1, 2];

/// Disjoint material offsets for the two coordinate-sum volumes of side at most 64.
pub(super) const SUM_OFFSETS: [i32; 2] = [1, 1000];

/// Return successive entries of a two-phase fixture, restarting after the second.
/// The timed direct writes and prebuilt batch selections use the same phase order.
pub(super) fn alternating<T: Copy>(values: [T; 2]) -> impl FnMut() -> T {
    let mut index = 0;
    move || {
        let value = values[index];
        index = 1 - index;
        value
    }
}

/// LOD 0 is always measured. Positive depths retain the historical exclusive
/// bound, so depth three with a request of six measures levels 0, 1 and 2.
pub(super) fn lods(requested_count: u8, depth: MaxDepth) -> std::ops::Range<u8> {
    0..requested_count.clamp(1, depth.max().max(1))
}
