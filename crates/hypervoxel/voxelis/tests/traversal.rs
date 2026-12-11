//! Verify the exported voxel addressing operations from a downstream crate.

use glam::{IVec3, Vec2};
use std::cell::Cell;
use voxelis::{
    TraversalDepth, child_index_macro, child_index_macro_2, child_index_macro_2d,
    encode_child_index_path_macro,
    spatial::Aabb2d,
    utils::common::{child_index, child_index2, encode_child_index_path},
};

/// A second coordinate evaluation would combine bits from different sites.
#[test]
fn addressing_samples_each_input_once() {
    let calls = Cell::new(0);
    let position = || {
        calls.set(calls.get() + 1);
        if calls.get() == 1 {
            IVec3::X
        } else {
            IVec3::ONE
        }
    };
    let depths = Cell::new(0);
    let depth = || {
        depths.set(depths.get() + 1);
        TraversalDepth::new(0, 1)
    };
    assert_eq!(child_index_macro!(position(), depth()), 1);
    assert_eq!((calls.get(), depths.get()), (1, 1));
    calls.set(0);
    assert_eq!(child_index_macro_2!(position(), 0, 1), 1);
    assert_eq!(calls.get(), 1);
    calls.set(0);
    assert_eq!(child_index_macro_2d!(position(), 0, 1), 1);
    assert_eq!(calls.get(), 1);
    calls.set(0);
    assert_eq!(encode_child_index_path_macro!(position()), 1);
    assert_eq!(calls.get(), 1);
}

/// Each of the ten low bits occupies its own x/y/z lane even on signed inputs.
#[test]
fn morton_and_child_lanes_match_bit_positions() {
    for bit in 0..10 {
        for (axis, unit) in [IVec3::X, IVec3::Y, IVec3::Z].into_iter().enumerate() {
            let site = unit * (1 << bit);
            let expected = 1 << (3 * bit + axis);
            assert_eq!(encode_child_index_path(&site), expected);
            assert_eq!(encode_child_index_path_macro!(site), expected);
            assert_eq!(child_index2(&site, 9 - bit, 10), 1 << axis);
            if bit < 6 {
                assert_eq!(
                    child_index(&site, &TraversalDepth::new(5 - bit as u8, 6)),
                    1 << axis
                );
            }
        }
    }
    assert_eq!(
        encode_child_index_path(&IVec3::new(1024, 0, -1)),
        0x2492_4924
    );
}

/// Missing child levels and unrepresentable shifts must fail even in release.
#[test]
fn child_requires_an_addressable_next_level() {
    let terminal = TraversalDepth::new(1, 1);
    assert!(std::panic::catch_unwind(|| child_index(&IVec3::ZERO, &terminal)).is_err());
    assert!(std::panic::catch_unwind(|| child_index_macro!(IVec3::ZERO, terminal)).is_err());
    for (current, max) in [(1, 1), (2, 1), (0, usize::BITS as usize + 1)] {
        assert!(std::panic::catch_unwind(|| child_index2(&IVec3::ZERO, current, max)).is_err());
        assert!(
            std::panic::catch_unwind(|| child_index_macro_2!(IVec3::ZERO, current, max)).is_err()
        );
        assert!(
            std::panic::catch_unwind(|| child_index_macro_2d!(IVec3::ZERO, current, max)).is_err()
        );
    }
}

/// Empty bounds contribute no points to intersection or the enclosing box.
#[test]
fn empty_bounds_and_closed_boundary_contacts() {
    let unit = Aabb2d::with_position_and_size(Vec2::ZERO, Vec2::ONE);
    for empty in [
        Aabb2d::with_min_max(Vec2::new(0.75, -3.0), Vec2::new(0.25, 4.0)),
        Aabb2d::with_min_max(Vec2::new(-3.0, 0.75), Vec2::new(4.0, 0.25)),
    ] {
        assert!(!unit.intersects(&empty));
        assert!(!empty.intersects(&unit));
        for hull in [empty.union(&unit), unit.union(&empty)] {
            assert_eq!((hull.min, hull.max), (Vec2::ZERO, Vec2::ONE));
        }
        assert!(!empty.union(&empty).intersects(&unit));
    }
    let corner = Aabb2d::with_min_max(Vec2::ONE, Vec2::ONE);
    assert!(unit.contains(Vec2::ONE));
    assert!(corner.intersects(&unit));
    assert!(unit.intersects(&corner));
}

/// Invalid corners remain observable in a hull in either operand order.
#[test]
fn nan_bound_propagates_through_hull() {
    let unit = Aabb2d::with_min_max(Vec2::ZERO, Vec2::ONE);
    let invalid = Aabb2d::with_min_max(Vec2::new(f32::NAN, -3.0), Vec2::splat(4.0));
    for hull in [unit.union(&invalid), invalid.union(&unit)] {
        assert!(hull.min.x.is_nan());
        assert_eq!(hull.min.y, -3.0);
        assert_eq!(hull.max, Vec2::splat(4.0));
        assert!(!hull.intersects(&unit));
    }
}

/// Dense rows and point traversal preserve asymmetric edits and use the
/// majority material when the requested resolution stops above those edits.
#[cfg(feature = "numeric_voxel_impls")]
#[test]
fn dense_and_point_reads_at_two_resolutions() {
    use voxelis::{
        MaxDepth, VoxInterner,
        spatial::{VoxOpsBulkWrite, VoxOpsWrite, VoxTree},
        utils::common::{get_at_depth, to_vec},
    };

    let mut store = VoxInterner::with_memory_budget(4096);
    let mut tree = VoxTree::new(MaxDepth::new(2));
    tree.fill(&mut store, 3_u8);
    tree.set(&mut store, IVec3::new(1, 2, 3), 9);
    tree.set(&mut store, IVec3::new(2, 1, 0), 0);
    let root = tree.get_root_id();
    let mut expected = vec![3; 64];
    expected[45] = 9;
    expected[18] = 0;
    assert_eq!(to_vec(&store, &root, MaxDepth::new(2)), expected);
    for y in 0..4 {
        for z in 0..4 {
            for x in 0..4 {
                let value = expected[(16 * y + 4 * z + x) as usize];
                assert_eq!(
                    get_at_depth(
                        &store,
                        root,
                        &IVec3::new(x, y, z),
                        &TraversalDepth::new(0, 2)
                    ),
                    (value != 0).then_some(value)
                );
            }
        }
    }
    assert_eq!(to_vec(&store, &root, MaxDepth::new(1)), [3; 8]);
    for child in 0..8 {
        let site = IVec3::new(child & 1, (child >> 1) & 1, child >> 2);
        assert_eq!(
            get_at_depth(&store, root, &site, &TraversalDepth::new(0, 1)),
            Some(3)
        );
    }
    tree.clear(&mut store);
}

/// Filled neighbors suppress only exterior interfaces. Every triangle on
/// the six walls of a one-cell cavity must point into the empty cell.
#[cfg(feature = "numeric_voxel_impls")]
#[test]
fn surrounded_chunk_retains_cavity_walls() {
    use glam::Vec3;
    use voxelis::{
        Lod, MaxDepth, VoxInterner,
        spatial::{VoxOpsBulkWrite, VoxOpsWrite},
        utils::mesh::{MeshData, chunk_generate_greedy_mesh_arrays_ext},
        world::VoxChunk,
    };
    for depth in [2, 6] {
        let mut store = VoxInterner::with_memory_budget(65536);
        let mut chunk = VoxChunk::with_position((1 << depth) as f32, MaxDepth::new(depth), 0, 0, 0);
        chunk.fill(&mut store, 1_u8);
        let cell = IVec3::new(1, 2, 1);
        chunk.set(&mut store, cell, 0);
        let mut mesh = MeshData::default();
        chunk_generate_greedy_mesh_arrays_ext(
            &chunk,
            &store,
            &mut mesh,
            Vec3::ZERO,
            Lod::new(0),
            [true; 6],
            #[cfg(feature = "trace_greedy_timings")]
            &mut Default::default(),
        );
        assert_eq!(mesh.indices.len(), 36);
        let mut sides = [[0; 2]; 3];
        for ids in mesh.indices.as_chunks::<3>().0 {
            let [a, b, c] = ids.map(|i| mesh.vertices[i as usize] - cell.as_vec3());
            let normal = (b - a).cross(c - a);
            for v in [a, b, c] {
                assert!(v.cmpge(Vec3::ZERO).all() && v.cmple(Vec3::ONE).all());
            }
            for i in ids {
                assert_eq!(mesh.normals[*i as usize], normal);
            }
            let axis = (0..3).find(|&i| normal[i] != 0.0).unwrap();
            let side = a[axis] as usize;
            assert_eq!(b[axis], a[axis]);
            assert_eq!(c[axis], a[axis]);
            assert_eq!(normal[axis], if side == 0 { 1.0 } else { -1.0 });
            sides[axis][side] += 1;
        }
        assert_eq!(sides, [[2; 2]; 3]);
        chunk.clear(&mut store);
    }
}

/// A full-width tile fits only at zero. Rejected placements leave the
/// reusable builder untouched for the next tile.
#[cfg(feature = "numeric_voxel_impls")]
#[test]
fn mask_tiles_reject_out_of_frame_offsets_before_writing() {
    use glam::{UVec2, UVec3};
    use std::panic::{AssertUnwindSafe, catch_unwind};
    use voxelis::{
        MaxDepth, VoxInterner,
        spatial::{VoxOpsBulkWrite, VoxTree},
        utils::mesh::{
            ExternalPlane, OccupancyDataBuilder, generate_external_occupancy_mask,
            generate_occupancy_masks,
        },
    };
    let depth = MaxDepth::new(6);
    let mut store = VoxInterner::with_memory_budget(4096);
    let mut tree = VoxTree::new(depth);
    tree.fill(&mut store, 3_u8);
    let root = tree.get_root_id();
    let mut builder = OccupancyDataBuilder::default();
    for offset in [UVec3::X, UVec3::Y, UVec3::Z, UVec3::splat(u32::MAX)] {
        assert!(
            catch_unwind(AssertUnwindSafe(|| generate_occupancy_masks(
                &store,
                &mut builder,
                &root,
                depth,
                offset,
                #[cfg(feature = "trace_greedy_timings")]
                &mut Default::default(),
            )))
            .is_err()
        );
        assert!(builder.materials.is_empty() && builder.per_material.is_empty());
        assert_eq!(builder.global_active, [0; 6]);
        assert!(builder.global.iter().all(|&row| row == 0));
    }
    for offset in [UVec2::X, UVec2::Y, UVec2::splat(u32::MAX)] {
        assert!(
            catch_unwind(AssertUnwindSafe(|| generate_external_occupancy_mask(
                &store,
                &mut builder,
                &root,
                depth,
                ExternalPlane::XYPos,
                offset
            )))
            .is_err()
        );
        assert!(builder.external.iter().all(|&row| row == 0));
    }
    generate_external_occupancy_mask(
        &store,
        &mut builder,
        &root,
        depth,
        ExternalPlane::YZPos,
        UVec2::ZERO,
    );
    assert_eq!(&builder.external[..64], &[u64::MAX; 64]);
    tree.clear(&mut store);
}
