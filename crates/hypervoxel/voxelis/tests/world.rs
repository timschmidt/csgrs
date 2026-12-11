//! External-store ownership in the vector-backed world container.
#![cfg(feature = "numeric_voxel_impls")]

use glam::IVec3;
use std::panic::{AssertUnwindSafe, catch_unwind};
use voxelis::{
    MaxDepth, VoxInterner,
    spatial::VoxOpsBulkWrite,
    world::{VoxChunk, VoxWorld},
};

/// Discarding populated entries without their store cannot retire the roots.
#[test]
fn world_rejects_root_loss_on_clear_or_resize() {
    for resize in [false, true] {
        let mut world = VoxWorld::<u8>::with_size(IVec3::ONE);
        let mut store = VoxInterner::with_memory_budget(4096);
        let mut chunk = VoxChunk::with_position(1.0, MaxDepth::new(0), 0, 0, 0);
        chunk.fill(&mut store, 5);
        world.chunks.push(chunk);
        let result = catch_unwind(AssertUnwindSafe(|| {
            if resize {
                world.resize(IVec3::ZERO)
            } else {
                world.clear()
            }
        }));
        assert!(result.is_err());
        assert_eq!(world.chunks_size, IVec3::ONE);
        assert_eq!(world.chunks.len(), 1);
        assert_eq!(store.get_ref(&world.chunks[0].get_root_id()), 1);
        world.chunks[0].clear(&mut store);
        world.clear();
        assert!(world.chunks.is_empty());
        assert!(store.patterns_empty());
    }
}

/// Negative and oversized dimensions fail before replacing the current frame.
#[test]
fn dense_world_preserves_frame_on_invalid_size() {
    let mut world = VoxWorld::<u8>::default();
    assert_eq!(world.chunks_size, IVec3::ZERO);
    assert_eq!(world.chunks_len, 0);
    assert_eq!(world.chunks.capacity(), 0);
    world.resize(IVec3::new(1, 2, 3));
    for size in [IVec3::new(-1, 0, 0), IVec3::splat(i32::MAX)] {
        assert!(catch_unwind(AssertUnwindSafe(|| world.resize(size))).is_err());
        assert_eq!(world.chunks_size, IVec3::new(1, 2, 3));
        assert_eq!(world.chunks_len, 6);
    }
    world.resize(IVec3::new(i32::MAX, i32::MAX, 0));
    assert_eq!(world.chunks_len, 0);
}

/// Releasing two shared roots preserves an independent owner and the vector capacity.
#[test]
fn release_chunks_retires_one_reference_per_chunk() {
    let mut world = VoxWorld::<u8>::with_size(IVec3::new(2, 1, 1));
    let mut store = VoxInterner::with_memory_budget(4096);
    for x in 0..2 {
        let mut chunk = VoxChunk::with_position(1.0, MaxDepth::new(0), x, 0, 0);
        chunk.fill(&mut store, 5);
        world.chunks.push(chunk);
    }
    let id = world.chunks[0].get_root_id();
    store.inc_ref(&id);
    let capacity = world.chunks.capacity();
    assert_eq!(store.get_ref(&id), 3);
    world.release_chunks(&mut store);
    assert!(world.chunks.is_empty());
    assert_eq!(world.chunks.capacity(), capacity);
    assert_eq!(world.chunks_len, 2);
    assert_eq!(store.get_ref(&id), 1);
    world.resize(IVec3::ZERO);
    store.dec_ref_recursive(&id);
    assert!(store.patterns_empty());
}
