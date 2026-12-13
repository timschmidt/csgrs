//! Ownership and VTM payload replay through the public model interface.
#![cfg(all(feature = "vtm", feature = "numeric_voxel_impls"))]

use glam::IVec3;
use voxelis::{
    MaxDepth, VoxInterner,
    spatial::{VoxOpsBulkWrite, VoxOpsRead, VoxOpsWrite},
    world::VoxModel,
};

/// Construct a small model whose interner also has room for incoming roots.
fn model() -> VoxModel<u8> {
    VoxModel::empty(MaxDepth::new(2), 4.0, 8192)
}

/// Two model roots share a branch. A third reference belongs to an outside
/// owner and must survive clear or resize exactly once.
#[test]
fn clear_and_resize_release_only_their_roots() {
    for resize in [false, true] {
        let mut model = model();
        let handle = model.get_interner();
        let mut store = handle.write();
        for p in [IVec3::ZERO, IVec3::X] {
            model.get_or_create_chunk(p).set(&mut store, IVec3::Y, 9);
        }
        let root = model.chunks[&IVec3::ZERO].get_root_id();
        assert_eq!(store.get_ref(&root), 2);
        store.inc_ref(&root);
        drop(store);
        if resize {
            model.resize(IVec3::ONE);
            assert_eq!(model.chunks.len(), 1);
        } else {
            model.clear();
            assert!(model.chunks.is_empty());
        }
        let mut store = handle.write();
        assert_eq!(store.get_ref(&root), 1);
        store.dec_ref_recursive(&root);
        assert!(store.patterns_empty());
    }
}

/// Restore two shared chunks over one existing root and retain a third
/// position in the same destination interner. Reapplying must not leak.
#[test]
fn replay_merges_chunk_roots_into_an_existing_store() {
    let mut source = model();
    let handle = source.get_interner();
    for p in [IVec3::ZERO, IVec3::X] {
        source
            .get_or_create_chunk(p)
            .set(&mut handle.write(), IVec3::Z, 11);
    }
    let mut bytes = Vec::new();
    source.serialize(&mut bytes);
    let mut destination = model();
    let handle = destination.get_interner();
    for p in [IVec3::ZERO, IVec3::Y] {
        destination
            .get_or_create_chunk(p)
            .fill(&mut handle.write(), 3);
    }
    for _ in 0..2 {
        destination.deserialize(&bytes);
        let store = handle.read();
        let root = destination.chunks[&IVec3::ZERO].get_root_id();
        assert_eq!(destination.chunks[&IVec3::X].get_root_id(), root);
        assert_eq!(store.get_ref(&root), 2);
        assert_eq!(
            destination.chunks[&IVec3::X].get(&store, IVec3::Z),
            Some(11)
        );
        assert_eq!(destination.chunks[&IVec3::X].get(&store, IVec3::X), None);
        let retained = &destination.chunks[&IVec3::Y];
        assert_eq!(retained.get(&store, IVec3::Z), Some(3));
        assert_eq!(store.get_ref(&retained.get_root_id()), 1);
    }
    destination.clear();
    assert!(handle.read().patterns_empty());
}

/// Truncating an ordinary writer-produced payload after the pattern records
/// must leave the destination untouched and available for a valid retry.
#[test]
fn failed_replay_leaves_the_store_reusable() {
    let mut source = model();
    let handle = source.get_interner();
    source
        .get_or_create_chunk(IVec3::Y)
        .set(&mut handle.write(), IVec3::X, 5);
    let mut data = Vec::new();
    source.serialize(&mut data);
    let mut destination = model();
    let handle = destination.get_interner();
    assert!(
        std::panic::catch_unwind(std::panic::AssertUnwindSafe(
            || destination.deserialize(&data[..data.len() - 1])
        ))
        .is_err()
    );
    assert!(destination.chunks.is_empty());
    assert!(handle.read().patterns_empty());
    destination.deserialize(&data);
    assert_eq!(
        destination.chunks[&IVec3::Y].get(&handle.read(), IVec3::X),
        Some(5)
    );
}

/// Two branches can point forward or backward in file order. The outer
/// branch has a child in slot 2 and the inner one a leaf in slot 1.
fn forward_reference_fixture() -> Vec<u8> {
    let mut bytes = vec![
        0, 0, 0, 1, 1, 7, // leaf 1 has material 7
        0, 0, 0, 2, 2, 4, 3, 0, 3, 2, 1, 0, // branches 2 -> 3 -> 1
        0, 0, 0, 1,
    ];
    bytes.extend_from_slice(b"VoxTreeChunk");
    bytes.extend_from_slice(&[0; 12]);
    bytes.push(2);
    bytes
}

/// A two-level path and a shared store pin down dependency order, height,
/// child masks and checked branch aggregates independently of the writer.
#[test]
fn checked_graph_replay_and_retry() {
    let bytes = forward_reference_fixture();
    let mut model = model();
    let handle = model.get_interner();
    let unrelated = handle.write().get_or_create_leaf(19);
    for (offset, replacement) in [(12, 4), (12, 0), (12, 2), (13, 7), (17, 7), (14, 2)] {
        let mut invalid = bytes.clone();
        invalid[offset] = replacement;
        assert_eq!(
            model.read_payload(&invalid).unwrap_err().kind(),
            std::io::ErrorKind::InvalidData
        );
        assert!(model.chunks.is_empty());
        assert_eq!(handle.read().get_ref(&unrelated), 1);
    }
    let mut shallow = VoxModel::<u8>::empty(MaxDepth::new(1), 1.0, 4096);
    assert_eq!(
        shallow.read_payload(&bytes).unwrap_err().kind(),
        std::io::ErrorKind::InvalidData
    );
    model.read_payload(&bytes).unwrap();
    for x in 0..4 {
        for y in 0..4 {
            for z in 0..4 {
                let site = IVec3::new(x, y, z);
                assert_eq!(
                    model.chunks[&IVec3::ZERO].get(&handle.read(), site),
                    (site == IVec3::new(1, 2, 0)).then_some(7)
                );
            }
        }
    }
    model.clear();
    handle.write().dec_ref_recursive(&unrelated);
    assert!(handle.read().patterns_empty());
}

/// A miss after partial interning releases scratch roots. A subsequent replay
/// fits exactly, then hits the cache even though there are no vacant slots.
#[test]
fn insufficient_node_slots_roll_back_and_cache_hits_fit() {
    let mut model =
        VoxModel::<u8>::empty(MaxDepth::new(2), 1.0, VoxInterner::<u8>::node_size() * 4);
    let handle = model.get_interner();
    let pin = handle.write().get_or_create_leaf(19);
    let data = forward_reference_fixture();
    assert_eq!(
        model.read_payload(&data).unwrap_err().kind(),
        std::io::ErrorKind::OutOfMemory
    );
    assert!(model.chunks.is_empty());
    assert_eq!(handle.read().leaf_patterns().len(), 1);
    assert_eq!(handle.read().branch_patterns().len(), 1);
    handle.write().dec_ref_recursive(&pin);
    for _ in 0..2 {
        model.read_payload(&data).unwrap();
        assert_eq!(
            handle
                .read()
                .get_ref(&model.chunks[&IVec3::ZERO].get_root_id()),
            1
        );
    }
    model.clear();
    assert!(handle.read().patterns_empty());
}

/// The snapshot must exclude patterns held only by an outside owner. Removing
/// and reinserting a chunk under the same key preserves its serialized bytes.
#[test]
fn serialize_only_the_reachable_model() {
    let mut model = model();
    let handle = model.get_interner();
    let pin = handle.write().get_or_create_leaf(77);
    for p in [IVec3::Y, IVec3::X] {
        model.get_or_create_chunk(p).fill(&mut handle.write(), 3);
    }
    let mut bytes = Vec::new();
    model.serialize(&mut bytes);
    assert_eq!(&bytes[..6], &[0, 0, 0, 1, 1, 3]);
    assert_eq!(&bytes[26..38], &[0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0]);
    let chunk = model.chunks.remove(&IVec3::Y).unwrap();
    model.chunks.insert(IVec3::Y, chunk);
    let mut again = Vec::new();
    model.serialize(&mut again);
    assert_eq!(again, bytes);
    model.clear();
    handle.write().dec_ref_recursive(&pin);
}

/// Dense dimensions and sparse nonnegative positions use the same half-open
/// grid. Older headers storing maxima are expanded from actual chunk records.
#[test]
fn local_dimensions_and_signed_chunk_keys() {
    use glam::UVec3;
    use voxelis::spatial::{VoxOpsChunkConfig, VoxOpsChunkLocalContainer};
    let mut model = model();
    assert_eq!(model.chunk_dimensions(), UVec3::ZERO);
    model.resize(IVec3::new(2, 1, 3));
    assert_eq!(model.chunk_dimensions(), UVec3::new(2, 1, 3));
    let pos = IVec3::new(4, 2, 1);
    model.get_or_create_chunk(pos);
    assert!(model.is_position_in_bounds(pos));
    assert_eq!(model.chunk_dimensions(), UVec3::new(5, 3, 3));
    model.get_or_create_chunk(-IVec3::X);
    model.get_or_create_chunk(IVec3::splat(i32::MAX));
    assert!(!model.has_local_chunk(UVec3::new(u32::MAX, 0, 0)));
    let mut bytes = Vec::new();
    model.serialize(&mut bytes);
    model.clear();
    model.read_payload(&bytes).unwrap();
    assert_eq!(model.world_bounds, IVec3::new(5, 3, 3));
    assert!(model.chunks.contains_key(&-IVec3::X));
    assert!(model.chunks.contains_key(&IVec3::splat(i32::MAX)));
}

/// Invalid or unrepresentable dense dimensions must leave the previous
/// root accessible. A cube with a zero axis has exactly zero cells.
#[test]
fn resize_rejects_invalid_volume_before_release() {
    let mut model = model();
    let handle = model.get_interner();
    model
        .get_or_create_chunk(IVec3::ZERO)
        .fill(&mut handle.write(), 4);
    for bounds in [IVec3::new(-1, 0, 0), IVec3::splat(i32::MAX)] {
        assert!(
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| model.resize(bounds)))
                .is_err()
        );
        assert_eq!(
            model.chunks[&IVec3::ZERO].get(&handle.read(), IVec3::ZERO),
            Some(4)
        );
    }
    model.resize(IVec3::new(i32::MAX, i32::MAX, 0));
    assert_eq!(model.get_bounds_size(), 0);
    assert!(handle.read().patterns_empty());
}

/// Saturation may occur acquiring the cached leaf, a child edge, or a chunk
/// root. Each refusal leaves the outside owner and the chunk map untouched.
#[test]
fn replay_preserves_saturated_reference_counts() {
    let mut model = model();
    let handle = model.get_interner();
    let pin = handle.write().get_or_create_leaf(7);
    for (extra, branch) in [
        (u32::MAX - 1, true),
        (u32::MAX - 2, true),
        (u32::MAX - 2, false),
    ] {
        let mut data = forward_reference_fixture();
        if !branch {
            *data.last_mut().unwrap() = 1;
        }
        handle.write().inc_ref_by(&pin, extra);
        assert!(model.read_payload(&data).is_err());
        assert_eq!(handle.read().get_ref(&pin), 1 + extra);
        assert!(model.chunks.is_empty());
        assert_eq!(handle.read().branch_patterns().len(), 1);
        handle.write().dec_ref_by(&pin, extra);
    }
    handle.write().dec_ref_recursive(&pin);
    assert!(handle.read().patterns_empty());
}

/// Older writers included unrelated live patterns. Validate their structure
/// but spend no destination node slots on unreachable geometry.
#[test]
fn legacy_orphans_and_ambiguous_chunk_records() {
    let mut data = forward_reference_fixture();
    *data.last_mut().unwrap() = 0;
    let mut model = VoxModel::<u8>::empty(MaxDepth::new(0), 1.0, VoxInterner::<u8>::node_size());
    model.read_payload(&data).unwrap();
    assert!(model.get_interner().read().patterns_empty());
    let mut duplicate = data.clone();
    duplicate[21] = 2;
    duplicate.extend_from_slice(&data[22..]);
    for invalid in [
        duplicate,
        {
            let mut trailing = data.clone();
            trailing.push(0);
            trailing
        },
        {
            let mut wrong = data.clone();
            wrong[13] = 5;
            wrong
        },
    ] {
        assert_eq!(
            model.read_payload(&invalid).unwrap_err().kind(),
            std::io::ErrorKind::InvalidData
        );
        assert_eq!(model.chunks.len(), 1);
        assert!(model.get_interner().read().patterns_empty());
    }
}

/// Reject under-release and overflow without changing the counted node.
/// A zero-sized decrement is a no-op even on the empty sentinel.
#[test]
fn bulk_reference_arithmetic_is_checked_in_release() {
    use std::panic::{AssertUnwindSafe, catch_unwind};
    let mut store = VoxInterner::<u8>::with_memory_budget(4096);
    let leaf = store.get_or_create_leaf(3);
    assert!(catch_unwind(AssertUnwindSafe(|| store.dec_ref_by(&leaf, 2))).is_err());
    assert!(catch_unwind(AssertUnwindSafe(|| store.inc_ref_by(&leaf, u32::MAX))).is_err());
    assert_eq!(store.get_ref(&leaf), 1);
    store.dec_ref_by(&voxelis::BlockId::EMPTY, 0);
    store.dec_ref_recursive(&leaf);
    assert!(store.patterns_empty());
}

/// Mutable chunks may move independently of the map key. Two chunks claiming
/// the same wire position must fail before extending the destination buffer.
#[test]
fn snapshot_rejects_duplicate_placements_before_append() {
    use std::panic::{AssertUnwindSafe, catch_unwind};
    let mut model = model();
    let mut bytes = vec![23];
    model.get_or_create_chunk(IVec3::ZERO);
    model.get_or_create_chunk(IVec3::X).set_position(0, 0, 0);
    assert!(catch_unwind(AssertUnwindSafe(|| model.serialize(&mut bytes))).is_err());
    assert_eq!(bytes, [23]);
    model
        .chunks
        .get_mut(&IVec3::X)
        .unwrap()
        .set_position(0, 2, 0);
    model.serialize(&mut bytes);
    model.clear();
    model.read_payload(&bytes[1..]).unwrap();
    assert!(model.chunks.contains_key(&IVec3::new(0, 2, 0)));
    assert_eq!(model.chunks.len(), 2);
}

/// Two unit voxels share an asymmetric site on each possible tile interface. Replay
/// the signed keys and verify the ten exposed unit faces, including their normals.
#[test]
fn neighboring_signed_tiles_replay_with_only_the_exterior_faces() {
    use glam::Vec3;
    use voxelis::{Lod, utils::mesh::MeshData};
    for axis in 0..3 {
        let mut model = VoxModel::empty(MaxDepth::new(6), 64.0, 65536);
        let mut lower = IVec3::new(3, 7, 11);
        lower[axis] = -1;
        let mut upper = lower;
        upper[axis] += 1;
        let side = IVec3::splat(64);
        let store = model.get_interner();
        for cell in [lower, upper] {
            model.get_or_create_chunk(cell.div_euclid(side)).set(
                &mut store.write(),
                cell.rem_euclid(side),
                5_u8,
            );
        }
        let mut payload = Vec::new();
        model.serialize(&mut payload);
        let mut replay = VoxModel::<u8>::empty(MaxDepth::new(6), 64.0, 65536);
        replay.deserialize(&payload);
        let mut mesh = MeshData::default();
        replay.generate_greedy_mesh_arrays(Lod::new(0), &mut mesh);
        let min = lower.as_vec3();
        let max = upper.as_vec3() + Vec3::ONE;
        let mut twice_area = [[0.0; 2]; 3];
        assert_eq!(mesh.indices.len(), 60);
        for &[a, b, c] in mesh.indices.as_chunks::<3>().0 {
            let [p, q, r] = [a, b, c].map(|i| mesh.vertices[i as usize]);
            let n = (q - p).cross(r - p);
            let face = (0..3).find(|&i| n[i] != 0.0).unwrap();
            let positive = usize::from(n[face] > 0.0);
            for index in [a, b, c] {
                let v = mesh.vertices[index as usize];
                assert!(v.cmpge(min).all() && v.cmple(max).all());
                assert_eq!(v[face], [min[face], max[face]][positive]);
                assert_eq!(mesh.normals[index as usize], n);
            }
            twice_area[face][positive] += n.length();
        }
        let mut expected = [[4.0; 2]; 3];
        expected[axis] = [2.0; 2];
        assert_eq!(twice_area, expected);
    }
}

/// Both integer extremes have exterior faces. Halo lookup must neither overflow nor
/// wrap across the address space, including at the coarsest one-cell resolution.
#[test]
fn sparse_mesh_keeps_extreme_chunk_keys_distinct() {
    use voxelis::{Lod, utils::mesh::MeshData};
    let mut model = VoxModel::<u8>::empty(MaxDepth::new(6), 1.0, 8192);
    let store = model.get_interner();
    for x in [i32::MIN, i32::MAX] {
        model
            .get_or_create_chunk(IVec3::new(x, 0, 0))
            .fill(&mut store.write(), 9);
    }
    for lod in [Lod::new(0), Lod::new(255)] {
        let mut mesh = MeshData::default();
        model.generate_greedy_mesh_arrays(lod, &mut mesh);
        assert_eq!(mesh.indices.len(), 72);
        assert_eq!(mesh.vertices.len(), 48);
        for (vertices, x) in mesh
            .vertices
            .as_chunks::<24>()
            .0
            .iter()
            .zip([i32::MIN, i32::MAX])
        {
            assert!(vertices.iter().all(|v| v.x == x as f32));
        }
    }
}

/// On the nonnegative frame, sparse model traversal preserves the local mesher's
/// ordered vertices, normals and indices, including when several chunks share a tile.
#[test]
fn sparse_and_local_mesh_buffers_agree_across_resolutions() {
    use voxelis::{
        Lod,
        utils::mesh::{MeshData, generate_greedy_mesh_arrays_stride},
    };
    let mut model = VoxModel::<u8>::empty(MaxDepth::new(6), 2.0, 65536);
    let store = model.get_interner();
    for pos in [IVec3::Y, IVec3::Z, IVec3::ZERO, IVec3::X] {
        let chunk = model.get_or_create_chunk(pos);
        chunk.fill(&mut store.write(), 4);
        chunk.set(&mut store.write(), IVec3::new(1, 3, 2), 0);
    }
    for lod in [Lod::new(0), Lod::new(1), Lod::new(255)] {
        let mut local = MeshData::default();
        generate_greedy_mesh_arrays_stride(&model, &store.read(), lod, &mut local);
        let mut sparse = MeshData::default();
        model.generate_greedy_mesh_arrays(lod, &mut sparse);
        assert!(!local.indices.is_empty());
        assert_eq!(local.vertices, sparse.vertices);
        assert_eq!(local.normals, sparse.normals);
        assert_eq!(local.indices, sparse.indices);
    }
}
