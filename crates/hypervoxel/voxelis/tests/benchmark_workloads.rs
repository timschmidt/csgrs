//! Regression fixtures for the state transitions and LOD rows measured by Criterion.
#![cfg(feature = "numeric_voxel_impls")]

#[path = "../benches/support/workload.rs"]
mod workload;

use glam::IVec3;
use voxelis::{
    MaxDepth, VoxInterner,
    spatial::{VoxOpsRead, VoxTree},
};
use workload::{BenchType, MATERIALS, SUM_OFFSETS, alternating, lods};

/// Check every cell after each edit, including untouched neighbors, repeated
/// materials and revisits. A stale clear in a reused patch loses the first write.
#[test]
fn one_edit_preserves_other_positions() {
    for path in [BenchType::Single, BenchType::Batch] {
        let mut tree = VoxTree::new(MaxDepth::new(1));
        let mut interner = VoxInterner::with_memory_budget(1024 * 1024);
        let mut expected = [None; 8];
        for (index, material) in [(0, 11), (1, 23), (0, 17), (1, 23), (7, 17)] {
            let position =
                |i: usize| IVec3::new((i & 1) as i32, ((i >> 1) & 1) as i32, (i >> 2) as i32);
            let changed = expected[index] != Some(material);
            assert_eq!(
                path.set_one(&mut tree, &mut interner, position(index), material),
                changed,
                "{}",
                path.label()
            );
            expected[index] = Some(material);
            for (i, &value) in expected.iter().enumerate() {
                assert_eq!(
                    tree.get(&interner, position(i)),
                    value,
                    "{} at {i}",
                    path.label()
                );
            }
        }
    }
}

/// Repeated timed writes cycle back to the first material, including the
/// nonconsecutive offsets used by the coordinate-sum fixture.
#[test]
fn patterned_materials_repeat_in_batch_order() {
    for (phases, second) in [(MATERIALS, 2), (SUM_OFFSETS, 1000)] {
        let mut next = alternating(phases);
        let observed: [i32; 6] = std::array::from_fn(|_| next());
        assert_eq!(observed, [1, second, 1, second, 1, second]);
    }
}

/// Root-only trees still expose their finest level. Larger requests are
/// bounded separately for each tree in a mixed-depth invocation.
#[test]
fn lod_rows_follow_each_tree_depth() {
    for (requested, depth, expected) in [
        (6, 0, 1),
        (0, 0, 1),
        (0, 3, 1),
        (2, 3, 2),
        (6, 3, 3),
        (6, 6, 6),
    ] {
        assert_eq!(lods(requested, MaxDepth::new(depth)), 0..expected);
    }
}
