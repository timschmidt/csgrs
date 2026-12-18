//! Criterion workloads for octree edits, reads, dense material export and chunk meshing.
//!
//! Each edit workload starts from an empty tree. Patterned direct writes generate their
//! positions inside the timed loop. Batch rows for those patterns time applying
//! two prebuilt patches in turn. Random edits include generating a position
//! and preparing a one-position patch on the batch path. Read rows scan the
//! entire cube, including empty cells. Populated clear rows time repopulation
//! and clearing together.

#[path = "support/workload.rs"]
mod workload;

use std::hint::black_box;
use workload::{BenchType, MATERIALS, SUM_OFFSETS, alternating, lods};

use criterion::{BenchmarkGroup, BenchmarkId, Criterion, measurement::Measurement};
use glam::{IVec3, Vec3};
use rand::{Rng, SeedableRng, rngs::StdRng};

use voxelis::{
    Batch, Lod, MaxDepth, VoxInterner,
    spatial::{
        VoxOpsBatch, VoxOpsBulkWrite, VoxOpsConfig, VoxOpsMesh, VoxOpsRead, VoxOpsState,
        VoxOpsWrite, VoxTree,
    },
    utils::{
        common::to_vec,
        mesh::MeshData,
        shapes::{
            generate_checkerboard_batch, generate_corners_batch, generate_diagonal_batch,
            generate_hollow_cube_batch, generate_perlin_3d_batch, generate_sparse_fill_batch,
            generate_sphere_batch, generate_terrain_batch, generate_terrain_batch_3_mats,
        },
    },
    world::VoxChunk,
};

/// Populate a cube of side 1 through 64 with coordinate sums. Zero leaves the origin empty.
macro_rules! fill_sum {
    ($size:expr, $tree:expr, $interner:expr) => {
        for x in 0..$size as i32 {
            for y in 0..$size as i32 {
                for z in 0..$size as i32 {
                    $tree.set(
                        &mut $interner,
                        black_box(IVec3::new(x, y, z)),
                        black_box((x + y + z) % i32::MAX),
                    );
                }
            }
        }
    };
}

/// Write a constant material at lattice sites within the closed ball of radius
/// `size / 2` centered at `size / 2 - 1` on each axis, clipped to the cube.
fn generate_test_sphere(
    tree: &mut VoxTree<i32>,
    interner: &mut VoxInterner<i32>,
    size: u32,
    value: i32,
) {
    let radius = (size / 2) as i32;
    let r1 = radius - 1;

    let (cx, cy, cz) = (r1, r1, r1);
    let radius_squared = radius * radius;

    for y in 0..size as i32 {
        for z in 0..size as i32 {
            for x in 0..size as i32 {
                let dx = (x - cx).abs();
                let dy = (y - cy).abs();
                let dz = (z - cz).abs();

                let distance_squared = dx * dx + dy * dy + dz * dz;

                if distance_squared <= radius_squared {
                    tree.set(interner, black_box(IVec3::new(x, y, z)), black_box(value));
                }
            }
        }
    }
}

/// Stage the same clipped ball as [`generate_test_sphere`] for later application.
fn generate_test_sphere_for_batch(batch: &mut Batch<i32>, size: u32, value: i32) {
    let radius = (size / 2) as i32;
    let r1 = radius - 1;

    let (cx, cy, cz) = (r1, r1, r1);
    let radius_squared = radius * radius;

    for y in 0..size as i32 {
        for z in 0..size as i32 {
            for x in 0..size as i32 {
                let dx = (x - cx).abs();
                let dy = (y - cy).abs();
                let dz = (z - cz).abs();

                let distance_squared = dx * dx + dy * dy + dz * dz;

                if distance_squared <= radius_squared {
                    batch.just_set(IVec3::new(x, y, z), value);
                }
            }
        }
    }
}

/// Write coordinate sums on the same lattice ball as [`generate_test_sphere`].
/// A selected origin carries the empty material.
fn generate_test_sphere_sum(tree: &mut VoxTree<i32>, interner: &mut VoxInterner<i32>, size: u32) {
    let radius = (size / 2) as i32;
    let r1 = radius - 1;

    let (cx, cy, cz) = (r1, r1, r1);
    let radius_squared = radius * radius;

    for y in 0..size as i32 {
        for z in 0..size as i32 {
            for x in 0..size as i32 {
                let dx = (x - cx).abs();
                let dy = (y - cy).abs();
                let dz = (z - cz).abs();

                let distance_squared = dx * dx + dy * dy + dz * dz;

                if distance_squared <= radius_squared {
                    tree.set(
                        interner,
                        black_box(IVec3::new(x, y, z)),
                        black_box((x + y + z) % i32::MAX),
                    );
                }
            }
        }
    }
}

/// Surface extraction algorithm named in a meshing row.
#[derive(Copy, Clone)]
enum MeshType {
    /// Emit exposed voxel faces independently.
    Naive,
    /// Merge compatible adjacent faces before emission.
    Greedy,
}

impl MeshType {
    /// Stable report label for this mesher.
    fn label(self) -> &'static str {
        match self {
            Self::Naive => "naive",
            Self::Greedy => "greedy",
        }
    }
}

/// Time clearing and repopulating reusable mesh buffers at zero offset for each selected LOD.
fn benchmark_meshing<M: Measurement>(
    group: &mut BenchmarkGroup<'_, M>,
    size: u32,
    depth: MaxDepth,
    max_lod: u8,
    mesh_types: &[MeshType],
    interner: &VoxInterner<i32>,
    chunk: &VoxChunk<i32>,
) {
    for lod in lods(max_lod, depth) {
        for mesh_type in mesh_types.iter() {
            let bench_id =
                BenchmarkId::new(size.to_string(), format!("LOD_{lod}/{}", mesh_type.label()));

            let offset = Vec3::ZERO;
            let mut mesh_data = MeshData::default();

            let lod = Lod::new(lod);

            match mesh_type {
                MeshType::Naive => {
                    group.bench_with_input(bench_id, &depth, |b, _| {
                        b.iter(|| {
                            mesh_data.clear();

                            chunk.generate_naive_mesh_arrays(
                                interner,
                                black_box(&mut mesh_data),
                                black_box(offset),
                                black_box(lod),
                            );

                            #[cfg(feature = "tracy")]
                            tracy_client::frame_mark();
                        });
                    });
                }
                MeshType::Greedy => {
                    group.bench_with_input(bench_id, &depth, |b, _| {
                        b.iter(|| {
                            mesh_data.clear();

                            chunk.generate_greedy_mesh_arrays(
                                interner,
                                black_box(&mut mesh_data),
                                black_box(offset),
                                black_box(lod),
                            );

                            #[cfg(feature = "tracy")]
                            tracy_client::frame_mark();
                        });
                    });
                }
            }
        }
    }
}

/// Time allocating, filling and dropping a dense material vector at each selected LOD.
fn benchmark_to_vec<M: Measurement>(
    group: &mut BenchmarkGroup<'_, M>,
    size: u32,
    depth: MaxDepth,
    max_lod: u8,
    interner: &VoxInterner<i32>,
    tree: &VoxTree<i32>,
) {
    for lod in lods(max_lod, depth) {
        let bench_id = BenchmarkId::new(size.to_string(), format!("LOD_{lod}"));
        group.bench_with_input(bench_id, &depth, |b, _| {
            let lod = Lod::new(lod);

            let max_depth = tree.max_depth(lod);

            b.iter(|| {
                let _ = black_box(to_vec(
                    interner,
                    black_box(&tree.get_root_id()),
                    black_box(max_depth),
                ));
            });
        });
    }
}

/// Register the configured inclusive depth range (0 through 6 supported).
/// The default range covers sides 8 through 64. Environment selectors can
/// restrict the edit path, mesher and number of LOD rows per fixture.
fn benchmark_voxtree(c: &mut Criterion) {
    /// Smallest depth in the default suite.
    const MIN_DEPTH: u8 = 3;
    /// Largest depth in the default suite.
    const MAX_DEPTH: u8 = 6;

    let min_depth_env = std::env::var("VOXTREE_MIN_DEPTH");
    let min_depth = match min_depth_env {
        Ok(val) => val.parse::<u8>().unwrap_or(MIN_DEPTH),
        Err(_) => MIN_DEPTH,
    };
    let max_depth_env = std::env::var("VOXTREE_MAX_DEPTH");
    let max_depth = match max_depth_env {
        Ok(val) => val.parse::<u8>().unwrap_or(MAX_DEPTH),
        Err(_) => MAX_DEPTH,
    };
    let bench_types_env = std::env::var("VOXTREE_BENCHMARK_TYPES");
    let bench_types = match bench_types_env {
        Ok(val) => {
            if val == "single" {
                vec![BenchType::Single]
            } else if val == "batch" {
                vec![BenchType::Batch]
            } else {
                vec![BenchType::Single, BenchType::Batch]
            }
        }
        Err(_) => vec![BenchType::Single, BenchType::Batch],
    };
    let mesh_types_env = std::env::var("VOXTREE_MESH_TYPES");
    let mesh_types = match mesh_types_env {
        Ok(val) => {
            if val == "naive" {
                vec![MeshType::Naive]
            } else if val == "greedy" {
                vec![MeshType::Greedy]
            } else {
                vec![MeshType::Naive, MeshType::Greedy]
            }
        }
        Err(_) => vec![MeshType::Naive, MeshType::Greedy],
    };
    let max_lod_env = std::env::var("VOXTREE_MAX_LOD");
    let max_lod = match max_lod_env {
        Ok(val) => val.parse::<u8>().unwrap_or(max_depth),
        Err(_) => max_depth,
    };

    assert!(
        min_depth <= max_depth,
        "VOXTREE_MIN_DEPTH exceeds VOXTREE_MAX_DEPTH"
    );

    let depths: Vec<(u32, MaxDepth)> = (min_depth..=max_depth)
        .map(|depth| {
            let depth = MaxDepth::new(depth);
            (1_u32 << depth.max(), depth)
        })
        .collect();

    {
        let depth = depths[0].1;
        c.bench_function("voxtree_create", |b| {
            b.iter(|| {
                let _ = black_box(VoxTree::<i32>::new(black_box(depth)));

                #[cfg(feature = "tracy")]
                tracy_client::frame_mark();
            });
        });
    }

    {
        let mut group = c.benchmark_group("voxtree_fill");

        for &(size, depth) in depths.iter() {
            for bench_type in bench_types.iter() {
                let bench_id = BenchmarkId::new(size.to_string(), bench_type.label());
                group.bench_with_input(bench_id, &depth, |b, &depth| {
                    let mut tree = VoxTree::new(depth);
                    let mut interner = VoxInterner::<i32>::with_memory_budget(1024);

                    match bench_type {
                        BenchType::Single => {
                            let mut next_material = alternating(MATERIALS);

                            b.iter(|| {
                                let v = next_material();
                                tree.fill(&mut interner, black_box(v));

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                        BenchType::Batch => {
                            let mut batches = [tree.create_batch(), tree.create_batch()];

                            batches[0].just_fill(MATERIALS[0]);
                            batches[1].just_fill(MATERIALS[1]);

                            let mut next_batch = alternating(batches.each_ref());

                            b.iter(|| {
                                tree.apply_batch(&mut interner, black_box(next_batch()));

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                    };
                });
            }
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_fill_then_set_single_voxel");

        for &(size, depth) in depths.iter() {
            for bench_type in bench_types.iter() {
                let bench_id = BenchmarkId::new(size.to_string(), bench_type.label());
                group.bench_with_input(bench_id, &depth, |b, &depth| {
                    let mut tree = VoxTree::new(depth);
                    let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024);

                    match bench_type {
                        BenchType::Single => {
                            let mut next_material = alternating(MATERIALS);

                            b.iter(|| {
                                let v = next_material();
                                tree.fill(&mut interner, black_box(v));
                                tree.set(
                                    &mut interner,
                                    black_box(IVec3::new(0, 0, 0)),
                                    black_box(v + 1),
                                );

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                        BenchType::Batch => {
                            let mut batches = [tree.create_batch(), tree.create_batch()];

                            batches[0].just_fill(MATERIALS[0]);
                            batches[0].just_set(IVec3::new(0, 0, 0), MATERIALS[0] + 1);

                            batches[1].just_fill(MATERIALS[1]);
                            batches[1].just_set(IVec3::new(0, 0, 0), MATERIALS[1] + 1);

                            let mut next_batch = alternating(batches.each_ref());

                            b.iter(|| {
                                tree.apply_batch(&mut interner, black_box(next_batch()));

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                    };
                });
            }
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_set_single_voxel");

        for &(size, depth) in depths.iter() {
            for bench_type in bench_types.iter() {
                let bench_id = BenchmarkId::new(size.to_string(), bench_type.label());
                group.bench_with_input(bench_id, &depth, |b, &depth| {
                    let mut tree = VoxTree::new(depth);
                    let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024);

                    match bench_type {
                        BenchType::Single => {
                            let mut next_material = alternating(MATERIALS);

                            b.iter(|| {
                                let v = next_material();
                                tree.set(
                                    &mut interner,
                                    black_box(IVec3::new(0, 0, 0)),
                                    black_box(v),
                                );

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                        BenchType::Batch => {
                            let mut batches = [tree.create_batch(), tree.create_batch()];

                            batches[0].just_set(IVec3::new(0, 0, 0), MATERIALS[0]);
                            batches[1].just_set(IVec3::new(0, 0, 0), MATERIALS[1]);

                            let mut next_batch = alternating(batches.each_ref());

                            b.iter(|| {
                                tree.apply_batch(&mut interner, black_box(next_batch()));

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                    }
                });
            }
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_set_uniform");

        for &(size, depth) in depths.iter() {
            for bench_type in bench_types.iter() {
                let bench_id = BenchmarkId::new(size.to_string(), bench_type.label());
                group.bench_with_input(bench_id, &depth, |b, &depth| {
                    let mut tree = VoxTree::new(depth);
                    let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024 * 24);

                    match bench_type {
                        BenchType::Single => {
                            let mut next_material = alternating(MATERIALS);

                            b.iter(|| {
                                let v = next_material();
                                for y in 0..size as i32 {
                                    for z in 0..size as i32 {
                                        for x in 0..size as i32 {
                                            tree.set(
                                                &mut interner,
                                                black_box(IVec3::new(x, y, z)),
                                                black_box(v),
                                            );
                                        }
                                    }
                                }

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                        BenchType::Batch => {
                            let mut batches = [tree.create_batch(), tree.create_batch()];

                            for y in 0..size as i32 {
                                for z in 0..size as i32 {
                                    for x in 0..size as i32 {
                                        batches[0].just_set(IVec3::new(x, y, z), MATERIALS[0]);
                                        batches[1].just_set(IVec3::new(x, y, z), MATERIALS[1]);
                                    }
                                }
                            }

                            let mut next_batch = alternating(batches.each_ref());

                            b.iter(|| {
                                tree.apply_batch(&mut interner, black_box(next_batch()));

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                    }
                });
            }
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_set_uniform_half");

        for &(size, depth) in depths.iter() {
            for bench_type in bench_types.iter() {
                let bench_id = BenchmarkId::new(size.to_string(), bench_type.label());
                group.bench_with_input(bench_id, &depth, |b, &depth| {
                    let mut tree = VoxTree::new(depth);
                    let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024 * 24);

                    let half_size = size / 2;

                    match bench_type {
                        BenchType::Single => {
                            let mut next_material = alternating(MATERIALS);

                            b.iter(|| {
                                let v = next_material();
                                for y in 0..half_size as i32 {
                                    for z in 0..size as i32 {
                                        for x in 0..size as i32 {
                                            tree.set(
                                                &mut interner,
                                                black_box(IVec3::new(x, y, z)),
                                                black_box(v),
                                            );
                                        }
                                    }
                                }

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                        BenchType::Batch => {
                            let mut batches = [tree.create_batch(), tree.create_batch()];

                            for y in 0..half_size as i32 {
                                for z in 0..size as i32 {
                                    for x in 0..size as i32 {
                                        batches[0].just_set(IVec3::new(x, y, z), MATERIALS[0]);
                                        batches[1].just_set(IVec3::new(x, y, z), MATERIALS[1]);
                                    }
                                }
                            }

                            let mut next_batch = alternating(batches.each_ref());

                            b.iter(|| {
                                tree.apply_batch(&mut interner, black_box(next_batch()));

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                    }
                });
            }
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_set_sum");

        for &(size, depth) in depths.iter() {
            for bench_type in bench_types.iter() {
                let bench_id = BenchmarkId::new(size.to_string(), bench_type.label());
                group.bench_with_input(bench_id, &depth, |b, &depth| {
                    let mut tree = VoxTree::new(depth);
                    let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024 * 25);

                    match bench_type {
                        BenchType::Single => {
                            let mut next_material = alternating(SUM_OFFSETS);

                            b.iter(|| {
                                let v = next_material();
                                for y in 0..size as i32 {
                                    for z in 0..size as i32 {
                                        for x in 0..size as i32 {
                                            tree.set(
                                                &mut interner,
                                                black_box(IVec3::new(x, y, z)),
                                                black_box((x + y + z + v) % i32::MAX),
                                            );
                                        }
                                    }
                                }

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                        BenchType::Batch => {
                            let mut batches = [tree.create_batch(), tree.create_batch()];

                            for y in 0..size as i32 {
                                for z in 0..size as i32 {
                                    for x in 0..size as i32 {
                                        let position = IVec3::new(x, y, z);
                                        batches[0].just_set(
                                            position,
                                            (x + y + z + SUM_OFFSETS[0]) % i32::MAX,
                                        );
                                        batches[1].just_set(
                                            position,
                                            (x + y + z + SUM_OFFSETS[1]) % i32::MAX,
                                        );
                                    }
                                }
                            }

                            let mut next_batch = alternating(batches.each_ref());

                            b.iter(|| {
                                tree.apply_batch(&mut interner, black_box(next_batch()));

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                    }
                });
            }
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_set_checkerboard");

        for &(size, depth) in depths.iter() {
            for bench_type in bench_types.iter() {
                let bench_id = BenchmarkId::new(size.to_string(), bench_type.label());
                group.bench_with_input(bench_id, &depth, |b, &depth| {
                    let mut tree = VoxTree::new(depth);
                    let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024 * 25);

                    match bench_type {
                        BenchType::Single => {
                            let mut next_material = alternating(MATERIALS);

                            b.iter(|| {
                                let v = next_material();
                                for y in 0..size as i32 {
                                    for z in 0..size as i32 {
                                        for x in 0..size as i32 {
                                            if (x + y + z) % 2 == 0 {
                                                tree.set(
                                                    &mut interner,
                                                    black_box(IVec3::new(x, y, z)),
                                                    black_box(v),
                                                );
                                            }
                                        }
                                    }
                                }

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                        BenchType::Batch => {
                            let mut batches = [tree.create_batch(), tree.create_batch()];

                            for y in 0..size as i32 {
                                for z in 0..size as i32 {
                                    for x in 0..size as i32 {
                                        if (x + y + z) % 2 == 0 {
                                            batches[0].just_set(IVec3::new(x, y, z), MATERIALS[0]);
                                            batches[1].just_set(IVec3::new(x, y, z), MATERIALS[1]);
                                        }
                                    }
                                }
                            }

                            let mut next_batch = alternating(batches.each_ref());

                            b.iter(|| {
                                tree.apply_batch(&mut interner, black_box(next_batch()));

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                    }
                });
            }
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_set_sparse_fill");

        for &(size, depth) in depths.iter() {
            for bench_type in bench_types.iter() {
                let bench_id = BenchmarkId::new(size.to_string(), bench_type.label());
                group.bench_with_input(bench_id, &depth, |b, &depth| {
                    let mut tree = VoxTree::new(depth);
                    let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024 * 25);

                    match bench_type {
                        BenchType::Single => {
                            let mut next_material = alternating(MATERIALS);

                            b.iter(|| {
                                let v = next_material();
                                for y in (0..size as i32).step_by(4) {
                                    for z in (0..size as i32).step_by(4) {
                                        for x in (0..size as i32).step_by(4) {
                                            tree.set(
                                                &mut interner,
                                                black_box(IVec3::new(x, y, z)),
                                                black_box(v),
                                            );
                                        }
                                    }
                                }

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                        BenchType::Batch => {
                            let mut batches = [tree.create_batch(), tree.create_batch()];

                            for y in (0..size as i32).step_by(4) {
                                for z in (0..size as i32).step_by(4) {
                                    for x in (0..size as i32).step_by(4) {
                                        batches[0].just_set(IVec3::new(x, y, z), MATERIALS[0]);
                                        batches[1].just_set(IVec3::new(x, y, z), MATERIALS[1]);
                                    }
                                }
                            }

                            let mut next_batch = alternating(batches.each_ref());

                            b.iter(|| {
                                tree.apply_batch(&mut interner, black_box(next_batch()));

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                    }
                });
            }
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_set_gradient_fill");

        for &(size, depth) in depths.iter() {
            for bench_type in bench_types.iter() {
                let bench_id = BenchmarkId::new(size.to_string(), bench_type.label());
                group.bench_with_input(bench_id, &depth, |b, &depth| {
                    let mut tree = VoxTree::new(depth);
                    let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024 * 256);

                    match bench_type {
                        BenchType::Single => {
                            let mut next_material = alternating(MATERIALS);

                            b.iter(|| {
                                let v = next_material();
                                for x in 0..size as i32 {
                                    let value = (x + v) % 256;
                                    for y in 0..size as i32 {
                                        for z in 0..size as i32 {
                                            tree.set(
                                                &mut interner,
                                                black_box(IVec3::new(x, y, z)),
                                                black_box(value),
                                            );
                                        }
                                    }
                                }

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                        BenchType::Batch => {
                            let mut batches = [tree.create_batch(), tree.create_batch()];

                            for x in 0..size as i32 {
                                let value1 = (x + MATERIALS[0]) % 256;
                                let value2 = (x + MATERIALS[1]) % 256;
                                for y in 0..size as i32 {
                                    for z in 0..size as i32 {
                                        batches[0].just_set(IVec3::new(x, y, z), value1);
                                        batches[1].just_set(IVec3::new(x, y, z), value2);
                                    }
                                }
                            }

                            let mut next_batch = alternating(batches.each_ref());

                            b.iter(|| {
                                tree.apply_batch(&mut interner, black_box(next_batch()));

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                    }
                });
            }
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_set_hollow_cube");

        for &(size, depth) in depths.iter() {
            for bench_type in bench_types.iter() {
                let bench_id = BenchmarkId::new(size.to_string(), bench_type.label());
                group.bench_with_input(bench_id, &depth, |b, &depth| {
                    let mut tree = VoxTree::new(depth);
                    let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024 * 25);

                    match bench_type {
                        BenchType::Single => {
                            let mut next_material = alternating(MATERIALS);

                            b.iter(|| {
                                let v = next_material();
                                for y in 0..size as i32 {
                                    for z in 0..size as i32 {
                                        for x in 0..size as i32 {
                                            let is_edge = x == 0
                                                || x == (size as i32) - 1
                                                || y == 0
                                                || y == (size as i32) - 1
                                                || z == 0
                                                || z == (size as i32) - 1;
                                            if is_edge {
                                                tree.set(
                                                    &mut interner,
                                                    black_box(IVec3::new(x, y, z)),
                                                    black_box(v),
                                                );
                                            }
                                        }
                                    }
                                }

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                        BenchType::Batch => {
                            let mut batches = [tree.create_batch(), tree.create_batch()];

                            for y in 0..size as i32 {
                                for z in 0..size as i32 {
                                    for x in 0..size as i32 {
                                        let is_edge = x == 0
                                            || x == (size as i32) - 1
                                            || y == 0
                                            || y == (size as i32) - 1
                                            || z == 0
                                            || z == (size as i32) - 1;
                                        if is_edge {
                                            batches[0].just_set(IVec3::new(x, y, z), MATERIALS[0]);
                                            batches[1].just_set(IVec3::new(x, y, z), MATERIALS[1]);
                                        }
                                    }
                                }
                            }

                            let mut next_batch = alternating(batches.each_ref());

                            b.iter(|| {
                                tree.apply_batch(&mut interner, black_box(next_batch()));

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                    }
                });
            }
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_set_diagonal");

        for &(size, depth) in depths.iter() {
            for bench_type in bench_types.iter() {
                let bench_id = BenchmarkId::new(size.to_string(), bench_type.label());
                group.bench_with_input(bench_id, &depth, |b, &depth| {
                    let mut tree = VoxTree::new(depth);
                    let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024 * 25);

                    match bench_type {
                        BenchType::Single => {
                            let mut next_material = alternating(MATERIALS);

                            b.iter(|| {
                                let v = next_material();
                                for y in 0..size as i32 {
                                    for z in 0..size as i32 {
                                        for x in 0..size as i32 {
                                            if x == y && x == z {
                                                tree.set(
                                                    &mut interner,
                                                    black_box(IVec3::new(x, y, z)),
                                                    black_box(v),
                                                );
                                            }
                                        }
                                    }
                                }

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                        BenchType::Batch => {
                            let mut batches = [tree.create_batch(), tree.create_batch()];

                            for y in 0..size as i32 {
                                for z in 0..size as i32 {
                                    for x in 0..size as i32 {
                                        if x == y && x == z {
                                            batches[0].just_set(IVec3::new(x, y, z), MATERIALS[0]);
                                            batches[1].just_set(IVec3::new(x, y, z), MATERIALS[1]);
                                        }
                                    }
                                }
                            }

                            let mut next_batch = alternating(batches.each_ref());

                            b.iter(|| {
                                tree.apply_batch(&mut interner, black_box(next_batch()));

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                    }
                });
            }
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_set_sphere");

        for &(size, depth) in depths.iter() {
            for bench_type in bench_types.iter() {
                let bench_id = BenchmarkId::new(size.to_string(), bench_type.label());
                group.bench_with_input(bench_id, &depth, |b, &depth| {
                    let mut tree = VoxTree::new(depth);
                    let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024 * 25);

                    let radius = (size / 2) as i32;
                    let r1 = radius - 1;

                    let (cx, cy, cz) = (r1, r1, r1);
                    let radius_squared = radius * radius;

                    match bench_type {
                        BenchType::Single => {
                            let mut next_material = alternating(MATERIALS);

                            b.iter(|| {
                                let v = next_material();
                                for y in 0..size as i32 {
                                    for z in 0..size as i32 {
                                        for x in 0..size as i32 {
                                            let dx = (x - cx).abs();
                                            let dy = (y - cy).abs();
                                            let dz = (z - cz).abs();

                                            let distance_squared = dx * dx + dy * dy + dz * dz;

                                            if distance_squared <= radius_squared {
                                                tree.set(
                                                    &mut interner,
                                                    black_box(IVec3::new(x, y, z)),
                                                    black_box(v),
                                                );
                                            }
                                        }
                                    }
                                }

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                        BenchType::Batch => {
                            let mut batches = [tree.create_batch(), tree.create_batch()];

                            for y in 0..size as i32 {
                                for z in 0..size as i32 {
                                    for x in 0..size as i32 {
                                        let dx = (x - cx).abs();
                                        let dy = (y - cy).abs();
                                        let dz = (z - cz).abs();

                                        let distance_squared = dx * dx + dy * dy + dz * dz;

                                        if distance_squared <= radius_squared {
                                            batches[0].just_set(IVec3::new(x, y, z), MATERIALS[0]);
                                            batches[1].just_set(IVec3::new(x, y, z), MATERIALS[1]);
                                        }
                                    }
                                }
                            }

                            let mut next_batch = alternating(batches.each_ref());

                            b.iter(|| {
                                tree.apply_batch(&mut interner, black_box(next_batch()));

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                    }
                });
            }
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_set_terrain_surface_only");

        for &(size, depth) in depths.iter() {
            for bench_type in bench_types.iter() {
                let bench_id = BenchmarkId::new(size.to_string(), bench_type.label());
                group.bench_with_input(bench_id, &depth, |b, &depth| {
                    let mut tree = VoxTree::new(depth);
                    let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024);

                    let mut noise = fastnoise_lite::FastNoiseLite::new();
                    noise.set_noise_type(Some(fastnoise_lite::NoiseType::OpenSimplex2));

                    match bench_type {
                        BenchType::Single => {
                            let mut next_material = alternating(MATERIALS);

                            b.iter(|| {
                                let v = next_material();
                                for z in 0..size as i32 {
                                    for x in 0..size as i32 {
                                        let y = ((noise.get_noise_2d(
                                            x as f32 / size as f32,
                                            z as f32 / size as f32,
                                        ) + 1.0)
                                            / 2.0)
                                            * size as f32;
                                        let y = y as i32;
                                        debug_assert!(y < size as i32);
                                        tree.set(
                                            &mut interner,
                                            black_box(IVec3::new(x, y, z)),
                                            black_box(v),
                                        );
                                    }
                                }

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                        BenchType::Batch => {
                            let mut batches = [tree.create_batch(), tree.create_batch()];

                            for z in 0..size as i32 {
                                for x in 0..size as i32 {
                                    let y = ((noise.get_noise_2d(
                                        x as f32 / size as f32,
                                        z as f32 / size as f32,
                                    ) + 1.0)
                                        / 2.0)
                                        * size as f32;
                                    let y = y as i32;
                                    debug_assert!(y < size as i32);
                                    batches[0].just_set(IVec3::new(x, y, z), MATERIALS[0]);
                                    batches[1].just_set(IVec3::new(x, y, z), MATERIALS[1]);
                                }
                            }

                            let mut next_batch = alternating(batches.each_ref());

                            b.iter(|| {
                                tree.apply_batch(&mut interner, black_box(next_batch()));

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                    }
                });
            }
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_set_terrain_surface_and_below");

        for &(size, depth) in depths.iter() {
            for bench_type in bench_types.iter() {
                let bench_id = BenchmarkId::new(size.to_string(), bench_type.label());
                group.bench_with_input(bench_id, &depth, |b, &depth| {
                    let mut tree = VoxTree::new(depth);
                    let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024 * 14);

                    let mut noise = fastnoise_lite::FastNoiseLite::new();
                    noise.set_noise_type(Some(fastnoise_lite::NoiseType::OpenSimplex2));

                    match bench_type {
                        BenchType::Single => {
                            let mut next_material = alternating(MATERIALS);

                            b.iter(|| {
                                let v = next_material();
                                for z in 0..size as i32 {
                                    for x in 0..size as i32 {
                                        let height = ((noise.get_noise_2d(
                                            x as f32 / size as f32,
                                            z as f32 / size as f32,
                                        ) + 1.0)
                                            / 2.0)
                                            * size as f32;
                                        let height = height as i32;
                                        debug_assert!(height < size as i32);
                                        for y in 0..=height {
                                            tree.set(
                                                &mut interner,
                                                black_box(IVec3::new(x, y, z)),
                                                black_box(v),
                                            );
                                        }
                                    }
                                }

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                        BenchType::Batch => {
                            let mut batches = [tree.create_batch(), tree.create_batch()];

                            for z in 0..size as i32 {
                                for x in 0..size as i32 {
                                    let height = ((noise.get_noise_2d(
                                        x as f32 / size as f32,
                                        z as f32 / size as f32,
                                    ) + 1.0)
                                        / 2.0)
                                        * size as f32;
                                    let height = height as i32;
                                    debug_assert!(height < size as i32);
                                    for y in 0..=height {
                                        batches[0].just_set(IVec3::new(x, y, z), MATERIALS[0]);
                                        batches[1].just_set(IVec3::new(x, y, z), MATERIALS[1]);
                                    }
                                }
                            }

                            let mut next_batch = alternating(batches.each_ref());

                            b.iter(|| {
                                tree.apply_batch(&mut interner, black_box(next_batch()));

                                #[cfg(feature = "tracy")]
                                tracy_client::frame_mark();
                            });
                        }
                    }
                });
            }
        }

        group.finish();
    }

    for (name, varied_material, budget_mib) in [
        ("voxtree_set_random_position_same_value", false, 24),
        ("voxtree_set_random_position_and_value", true, 185),
    ] {
        let mut group = c.benchmark_group(name);
        for &(size, depth) in &depths {
            for &bench_type in &bench_types {
                let bench_id = BenchmarkId::new(size.to_string(), bench_type.label());
                group.bench_with_input(bench_id, &depth, |b, &depth| {
                    let mut tree = VoxTree::new(depth);
                    let mut interner = VoxInterner::with_memory_budget(1024 * 1024 * budget_mib);
                    let mut rng = StdRng::seed_from_u64(0);
                    b.iter(|| {
                        let position = IVec3::new(
                            rng.random_range(0..size as i32),
                            rng.random_range(0..size as i32),
                            rng.random_range(0..size as i32),
                        );
                        let value = if varied_material {
                            rng.random_range(1..i32::MAX)
                        } else {
                            1
                        };
                        black_box(bench_type.set_one(
                            &mut tree,
                            &mut interner,
                            black_box(position),
                            black_box(value),
                        ));

                        #[cfg(feature = "tracy")]
                        tracy_client::frame_mark();
                    });
                });
            }
        }
        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_get_empty");

        for &(size, depth) in depths.iter() {
            group.bench_with_input(size.to_string(), &depth, |b, &depth| {
                let tree = VoxTree::new(depth);
                let interner = VoxInterner::<i32>::with_memory_budget(1024);

                b.iter(|| {
                    for y in 0..size as i32 {
                        for z in 0..size as i32 {
                            for x in 0..size as i32 {
                                let _ =
                                    black_box(tree.get(&interner, black_box(IVec3::new(x, y, z))));
                            }
                        }
                    }

                    #[cfg(feature = "tracy")]
                    tracy_client::frame_mark();
                });
            });
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_get_sphere_uniform");

        for &(size, depth) in depths.iter() {
            group.bench_with_input(size.to_string(), &depth, |b, &depth| {
                let mut tree = VoxTree::new(depth);
                let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024 * 14);

                generate_test_sphere(&mut tree, &mut interner, size, 1);

                b.iter(|| {
                    for y in 0..size as i32 {
                        for z in 0..size as i32 {
                            for x in 0..size as i32 {
                                let _ =
                                    black_box(tree.get(&interner, black_box(IVec3::new(x, y, z))));
                            }
                        }
                    }

                    #[cfg(feature = "tracy")]
                    tracy_client::frame_mark();
                });
            });
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_get_sphere_sum");

        for &(size, depth) in depths.iter() {
            group.bench_with_input(size.to_string(), &depth, |b, &depth| {
                let mut tree = VoxTree::new(depth);
                let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024 * 14);

                generate_test_sphere_sum(&mut tree, &mut interner, size);

                b.iter(|| {
                    for y in 0..size as i32 {
                        for z in 0..size as i32 {
                            for x in 0..size as i32 {
                                let _ =
                                    black_box(tree.get(&interner, black_box(IVec3::new(x, y, z))));
                            }
                        }
                    }

                    #[cfg(feature = "tracy")]
                    tracy_client::frame_mark();
                });
            });
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_get_full_uniform");

        for &(size, depth) in depths.iter() {
            group.bench_with_input(size.to_string(), &depth, |b, &depth| {
                let mut tree = VoxTree::new(depth);
                let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024);

                tree.fill(&mut interner, 1);

                b.iter(|| {
                    for y in 0..size as i32 {
                        for z in 0..size as i32 {
                            for x in 0..size as i32 {
                                let _ =
                                    black_box(tree.get(&interner, black_box(IVec3::new(x, y, z))));
                            }
                        }
                    }

                    #[cfg(feature = "tracy")]
                    tracy_client::frame_mark();
                });
            });
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_get_full_sum");

        for &(size, depth) in depths.iter() {
            group.bench_with_input(size.to_string(), &depth, |b, &depth| {
                let mut tree = VoxTree::new(depth);
                let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024 * 24);

                fill_sum!(size, tree, interner);

                b.iter(|| {
                    for y in 0..size as i32 {
                        for z in 0..size as i32 {
                            for x in 0..size as i32 {
                                let _ =
                                    black_box(tree.get(&interner, black_box(IVec3::new(x, y, z))));
                            }
                        }
                    }

                    #[cfg(feature = "tracy")]
                    tracy_client::frame_mark();
                })
            });
        }

        group.finish();
    }

    {
        c.bench_function("voxtree_is_empty_empty", |b| {
            let depth = depths[0].1;
            let tree = VoxTree::<i32>::new(depth);

            b.iter(|| {
                let _ = black_box(tree.is_empty());

                #[cfg(feature = "tracy")]
                tracy_client::frame_mark();
            });
        });
    }

    {
        c.bench_function("voxtree_is_empty_not_empty", |b| {
            let depth = depths[0].1;
            let mut tree = VoxTree::new(depth);
            let mut interner = VoxInterner::<i32>::with_memory_budget(1024);
            tree.fill(&mut interner, 1);

            b.iter(|| {
                let _ = black_box(tree.is_empty());

                #[cfg(feature = "tracy")]
                tracy_client::frame_mark();
            });
        });
    }

    {
        let mut group = c.benchmark_group("voxtree_clear_empty");

        for &(size, depth) in depths.iter() {
            group.bench_with_input(size.to_string(), &depth, |b, &depth| {
                let mut tree = VoxTree::new(depth);
                let mut interner = VoxInterner::<i32>::with_memory_budget(1024);

                b.iter(|| {
                    tree.clear(black_box(&mut interner));

                    #[cfg(feature = "tracy")]
                    tracy_client::frame_mark();
                });
            });
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_clear_sphere");

        for &(size, depth) in depths.iter() {
            group.bench_with_input(size.to_string(), &depth, |b, &depth| {
                let mut tree = VoxTree::new(depth);
                let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024 * 22);

                let mut batch = tree.create_batch();
                generate_test_sphere_for_batch(&mut batch, size, 1);

                b.iter(|| {
                    tree.apply_batch(&mut interner, black_box(&batch));
                    tree.clear(&mut interner);

                    #[cfg(feature = "tracy")]
                    tracy_client::frame_mark();
                });
            });
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_clear_filled");

        for &(size, depth) in depths.iter() {
            group.bench_with_input(size.to_string(), &depth, |b, &depth| {
                let mut tree = VoxTree::new(depth);
                let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024);

                b.iter(|| {
                    tree.fill(&mut interner, 1);
                    tree.clear(&mut interner);

                    #[cfg(feature = "tracy")]
                    tracy_client::frame_mark();
                });
            });
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_to_vec_empty");

        for &(size, depth) in depths.iter() {
            let tree = VoxTree::new(depth);
            let interner = VoxInterner::<i32>::with_memory_budget(1024);

            benchmark_to_vec(&mut group, size, depth, max_lod, &interner, &tree);
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_to_vec_sphere");

        for &(size, depth) in depths.iter() {
            let mut tree = VoxTree::new(depth);
            let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024 * 14);

            let mut batch = tree.create_batch();
            generate_test_sphere_for_batch(&mut batch, size, 1);
            tree.apply_batch(&mut interner, &batch);

            benchmark_to_vec(&mut group, size, depth, max_lod, &interner, &tree);
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_to_vec_uniform");

        for &(size, depth) in depths.iter() {
            let mut tree = VoxTree::new(depth);
            let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024);

            tree.fill(&mut interner, 1);

            benchmark_to_vec(&mut group, size, depth, max_lod, &interner, &tree);
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_to_vec_sum");

        for &(size, depth) in depths.iter() {
            let mut tree = VoxTree::new(depth);
            let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024 * 24);

            fill_sum!(size, tree, interner);

            benchmark_to_vec(&mut group, size, depth, max_lod, &interner, &tree);
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_to_vec_terrain");

        for &(size, depth) in depths.iter() {
            let mut tree = VoxTree::new(depth);
            let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024);

            let mut noise = fastnoise_lite::FastNoiseLite::new();
            noise.set_noise_type(Some(fastnoise_lite::NoiseType::OpenSimplex2));

            let mut batch = tree.create_batch();

            for x in 0..size as i32 {
                for z in 0..size as i32 {
                    let y = ((noise.get_noise_2d(x as f32 / size as f32, z as f32 / size as f32)
                        + 1.0)
                        / 2.0)
                        * size as f32;
                    let y = y as i32;
                    debug_assert!(y < size as i32);
                    batch.just_set(IVec3::new(x, y, z), 1);
                }
            }

            tree.apply_batch(&mut interner, &batch);

            benchmark_to_vec(&mut group, size, depth, max_lod, &interner, &tree);
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_mesh_sphere");

        for &(size, depth) in depths.iter() {
            let mut chunk = VoxChunk::with_position(1.28, depth, 0, 0, 0);

            let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024);

            let mut batch = chunk.create_batch();

            let half_size = size as i32 / 2;
            let center = IVec3::new(half_size, half_size, half_size);
            let radius = (size / 2) as i32;
            let value = 1;

            generate_sphere_batch(&mut batch, center, radius, value);

            chunk.apply_batch(&mut interner, &batch);

            benchmark_meshing(
                &mut group,
                size,
                depth,
                max_lod,
                &mesh_types,
                &interner,
                &chunk,
            );
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_mesh_terrain_surface");

        for &(size, depth) in depths.iter() {
            let mut chunk = VoxChunk::with_position(1.28, depth, 0, 0, 0);

            let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024);

            let mut batch = chunk.create_batch();

            let offset = Vec3::ZERO;
            let scale = 26.0;
            let voxel_size = 1.28 / size as f32;

            generate_terrain_batch(&mut batch, voxel_size, scale, offset, true);

            chunk.apply_batch(&mut interner, &batch);

            benchmark_meshing(
                &mut group,
                size,
                depth,
                max_lod,
                &mesh_types,
                &interner,
                &chunk,
            );
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_mesh_terrain_full");

        for &(size, depth) in depths.iter() {
            let mut chunk = VoxChunk::with_position(1.28, depth, 0, 0, 0);

            let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024);

            let mut batch = chunk.create_batch();

            let offset = Vec3::ZERO;
            let scale = 26.0;
            let voxel_size = 1.28 / size as f32;

            generate_terrain_batch(&mut batch, voxel_size, scale, offset, false);

            chunk.apply_batch(&mut interner, &batch);

            benchmark_meshing(
                &mut group,
                size,
                depth,
                max_lod,
                &mesh_types,
                &interner,
                &chunk,
            );
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_mesh_terrain_full_3_mats");

        for &(size, depth) in depths.iter() {
            let mut chunk = VoxChunk::with_position(1.28, depth, 0, 0, 0);

            let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024);

            let mut batch = chunk.create_batch();

            let offset = Vec3::ZERO;
            let scale = 26.0;
            let voxel_size = 1.28 / size as f32;

            generate_terrain_batch_3_mats(&mut batch, voxel_size, scale, offset, false);

            chunk.apply_batch(&mut interner, &batch);

            benchmark_meshing(
                &mut group,
                size,
                depth,
                max_lod,
                &mesh_types,
                &interner,
                &chunk,
            );
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_mesh_corners_all");

        for &(size, depth) in depths.iter() {
            let mut chunk = VoxChunk::with_position(1.28, depth, 0, 0, 0);

            let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024);

            let mut batch = chunk.create_batch();

            generate_corners_batch(&mut batch, [true; 8], false);

            chunk.apply_batch(&mut interner, &batch);

            benchmark_meshing(
                &mut group,
                size,
                depth,
                max_lod,
                &mesh_types,
                &interner,
                &chunk,
            );
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_mesh_corners_all_unique");

        for &(size, depth) in depths.iter() {
            let mut chunk = VoxChunk::with_position(1.28, depth, 0, 0, 0);

            let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024);

            let mut batch = chunk.create_batch();

            generate_corners_batch(&mut batch, [true; 8], true);

            chunk.apply_batch(&mut interner, &batch);

            benchmark_meshing(
                &mut group,
                size,
                depth,
                max_lod,
                &mesh_types,
                &interner,
                &chunk,
            );
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_mesh_corners_min");

        for &(size, depth) in depths.iter() {
            let mut chunk = VoxChunk::with_position(1.28, depth, 0, 0, 0);

            let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024);

            let mut batch = chunk.create_batch();

            generate_corners_batch(
                &mut batch,
                [true, false, false, false, false, false, false, false],
                false,
            );

            chunk.apply_batch(&mut interner, &batch);

            benchmark_meshing(
                &mut group,
                size,
                depth,
                max_lod,
                &mesh_types,
                &interner,
                &chunk,
            );
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_mesh_corners_max");

        for &(size, depth) in depths.iter() {
            let mut chunk = VoxChunk::with_position(1.28, depth, 0, 0, 0);

            let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024);

            let mut batch = chunk.create_batch();

            generate_corners_batch(
                &mut batch,
                [false, false, false, false, false, false, false, true],
                false,
            );

            chunk.apply_batch(&mut interner, &batch);

            benchmark_meshing(
                &mut group,
                size,
                depth,
                max_lod,
                &mesh_types,
                &interner,
                &chunk,
            );
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_mesh_checkerboard");

        for &(size, depth) in depths.iter() {
            let mut chunk = VoxChunk::with_position(1.28, depth, 0, 0, 0);

            let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024);

            let mut batch = chunk.create_batch();

            generate_checkerboard_batch(&mut batch);

            chunk.apply_batch(&mut interner, &batch);

            benchmark_meshing(
                &mut group,
                size,
                depth,
                max_lod,
                &mesh_types,
                &interner,
                &chunk,
            );
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_mesh_sparse_fill");

        for &(size, depth) in depths.iter() {
            let mut chunk = VoxChunk::with_position(1.28, depth, 0, 0, 0);

            let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024);

            let mut batch = chunk.create_batch();

            generate_sparse_fill_batch(&mut batch);

            chunk.apply_batch(&mut interner, &batch);

            benchmark_meshing(
                &mut group,
                size,
                depth,
                max_lod,
                &mesh_types,
                &interner,
                &chunk,
            );
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_mesh_hollow_cube");

        for &(size, depth) in depths.iter() {
            let mut chunk = VoxChunk::with_position(1.28, depth, 0, 0, 0);

            let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024);

            let mut batch = chunk.create_batch();

            generate_hollow_cube_batch(&mut batch);

            chunk.apply_batch(&mut interner, &batch);

            benchmark_meshing(
                &mut group,
                size,
                depth,
                max_lod,
                &mesh_types,
                &interner,
                &chunk,
            );
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_mesh_diagonal");

        for &(size, depth) in depths.iter() {
            let mut chunk = VoxChunk::with_position(1.28, depth, 0, 0, 0);

            let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024);

            let mut batch = chunk.create_batch();

            generate_diagonal_batch(&mut batch);

            chunk.apply_batch(&mut interner, &batch);

            benchmark_meshing(
                &mut group,
                size,
                depth,
                max_lod,
                &mesh_types,
                &interner,
                &chunk,
            );
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_mesh_perlin3d");

        for &(size, depth) in depths.iter() {
            let mut chunk = VoxChunk::with_position(1.28, depth, 0, 0, 0);

            let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024);

            let mut batch = chunk.create_batch();

            let offset = Vec3::ZERO;
            let scale = 183.0;
            let voxel_size = 1.28 / size as f32;
            let threshold = 0.51;

            generate_perlin_3d_batch(&mut batch, voxel_size, scale, offset, threshold);

            chunk.apply_batch(&mut interner, &batch);

            benchmark_meshing(
                &mut group,
                size,
                depth,
                max_lod,
                &mesh_types,
                &interner,
                &chunk,
            );
        }

        group.finish();
    }

    {
        let mut group = c.benchmark_group("voxtree_mesh_uniform");

        for &(size, depth) in depths.iter() {
            let mut chunk = VoxChunk::with_position(1.28, depth, 0, 0, 0);

            let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024);

            chunk.fill(&mut interner, 1);

            benchmark_meshing(
                &mut group,
                size,
                depth,
                max_lod,
                &mesh_types,
                &interner,
                &chunk,
            );
        }

        group.finish();
    }
}

/// Run the octree groups selected by the environment and Criterion command-line filters.
///
/// The benchmark reads depth and workload settings after Criterion parses the command line.
pub fn benches() {
    let mut criterion = Criterion::default().configure_from_args();
    benchmark_voxtree(&mut criterion);
}

/// Run the suite, then request Criterion’s final summary with the same command-line options.
fn main() {
    benches();
    Criterion::default().configure_from_args().final_summary();
}
