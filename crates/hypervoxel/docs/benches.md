# Voxelis Benchmarks

The [VoxTree harness](../voxelis/benches/voxtree_bench.rs) times sampled
integer voxel edits, reads, dense exports and chunk meshes. For Hypervoxel
grid classification and exact geometry measurements, see
[the separate performance record](../PERFORMANCE.md).

## Reproducing the workloads

Run the current Criterion2 harness from `crates/hypervoxel`. The first
command runs the full target. The second selects the terrain writes.

```sh
cargo bench --locked -p voxelis --profile final --bench voxtree_bench
cargo bench --locked -p voxelis --profile final --bench voxtree_bench -- voxtree_set_terrain_
```

| Variable | Selection |
| --- | --- |
| `VOXTREE_MIN_DEPTH`, `VOXTREE_MAX_DEPTH` | Inclusive depth range within 0 through 6. Defaults to 3 through 6, or 8 through 64 cells per side. |
| `VOXTREE_MAX_LOD` | Number of levels, starting at zero. Defaults to the maximum selected depth. The count is clamped separately for each tree to at least one and at most its depth, with one level for a depth-zero tree. |
| `VOXTREE_BENCHMARK_TYPES` | `single` for direct writes, `batch` for patch application. Other values select both. |
| `VOXTREE_MESH_TYPES` | `naive` or `greedy` for one mesher. Other values select both. |

For example, at depth three the default LOD rows are 0, 1 and 2. These
produce sides of 8, 4 and 2 cells. The interactive [Bevy
examples](../voxelis-bevy/README.md) also allow the root level.

## What an iteration measures

### Writes

Each callback starts with an empty tree and retains edits between
iterations. Patterned direct writes include position selection and
material generation. Batch rows apply one of two patches prepared
**outside** the timed loop. Direct and batch iterations alternate the
same two material patterns. A short batch time therefore measures reuse
of a prepared edit. Include patch creation when estimating the cost of
a one-off edit.

The two random fixtures instead time **one** edit, including the random
draws and, on the batch path, creating, applying and dropping the patch.
Each callback restarts its random stream from seed zero. The paths can
run different iteration counts. A same-value revisit can leave the
root unchanged.

| Group after `voxtree_` | Edit |
| --- | --- |
| `fill` | Replace the root with a uniform material. |
| `fill_then_set_single_voxel` | Fill, then override the origin with the next material. |
| `set_single_voxel` | Update the origin. |
| `set_uniform`, `set_uniform_half` | Write each site in the cube or the lower half along y. |
| `set_sum` | Write x + y + z plus an alternating offset of 1 or 1000. |
| `set_checkerboard` | Write sites whose coordinate sum is even. |
| `set_sparse_fill` | Step by four on all three axes, starting at zero. |
| `set_gradient_fill` | Write one material per x slice, offset by the current phase. |
| `set_hollow_cube` | Write the outermost layer on each face. |
| `set_diagonal` | Scan the cube and select x = y = z. |
| `set_sphere` | Write the clipped lattice ball described below. |
| `set_terrain_surface_only`, `set_terrain_surface_and_below` | Sample OpenSimplex2 per horizontal site and write either the surface or the whole column through that height. |
| `set_random_position_same_value`, `set_random_position_and_value` | Choose a uniform random address and write 1 or a random positive material below `i32::MAX`. |

For the tree sphere fixtures the radius is half the side rounded down.
The center on each axis is the radius minus one. The squared-distance
comparison includes the boundary and the loops visit only the grid.
At depth zero this selection is empty.

### Reads and state

The `get_` groups read **every** address, including empty cells. They
cover an empty grid, a sphere and a full grid. Sphere and full-grid
materials are uniform or the coordinate sum without a phase offset.
Zero denotes empty space, including at the origin in `get_full_sum`.

`create`, `is_empty_empty` and `is_empty_not_empty` use the first selected
depth. The two queries inspect an empty and a uniformly filled root.
`clear_empty` clears an already empty tree. Each `clear_sphere` iteration
applies a prepared sphere batch before clearing. Each `clear_filled`
iteration fills before clearing. Both population costs are timed.

### Dense export and meshing

The five `to_vec_` fixtures use an empty grid, a sphere, a uniform fill,
coordinate sums and a terrain surface. They time allocation, expansion
and disposal of the dense vector. The [runnable export
example](../voxelis/README.md#edit-a-tree-and-export-a-dense-grid)
shows how to pass the live root and effective depth to
`voxelis::utils::common::to_vec`.

The `mesh_` groups prepare a chunk once per fixture and depth. Each
iteration clears reusable mesh arrays and appends the selected mesh at
zero offset. The groups include sphere, terrain, corner, checkerboard,
sparse, hollow, diagonal, noise and uniform fixtures. The historical
`perlin3d` label uses OpenSimplex2. These measurements exclude conversion
to a Bevy asset, GPU upload and rendering.

## Historical results

The [raw log](benches-raw.md) contains all 289 original intervals,
including 36 naive mesh rows. The recorded environment was an Apple M3
Max with 128 GB RAM, macOS Sequoia 15.4.1 and Rust 1.86.0, using Criterion,
the `final` profile and `RUSTFLAGS="-C target-cpu=native"`. The current
package requires Rust 1.88 or later.

The old direct patterns advanced their material each iteration. The old
random-position-and-value batches could carry clears from earlier
iterations. Uniform mesh rows now follow the same per-tree LOD bound as
the other fixtures. The [comparison tables](benches-tables.md) describe
the archived run. Use a fresh run of both paths on the same completed
workload to support a current performance claim.

The “Uniform Fill” example in section 3.8 of the bundled guide refers
to `set_uniform`. At 32³ the direct loop took 5.1711 ms and the prepared
batch took 23.110 µs. The separate `fill` operation reversed the ranking
at that size, with 8.9841 ns for the direct root replacement and
10.604 ns for the batch.

From the repository root, run `python3 scripts/voxelis_benchmarks.py`
to check the tables. Add `--write` to regenerate them from the raw log.
