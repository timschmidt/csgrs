# Voxelis

`voxelis` is a sparse voxel octree/DAG engine. It interns identical leaves and
branches, path-copies edits through integer voxel addresses, supports batched
updates, and generates naive or greedy surface meshes.

This directory is harvested from the upstream
[Voxelis project](https://github.com/WildPixelGames/voxelis). The surrounding
repository also contains `hypervoxel`, an exact-aware semantic layer; Voxelis
itself remains a high-performance sampled storage and rendering engine.

## Choosing a container

A `VoxTree<T>` holds a root handle and a fixed depth. A `VoxChunk<T>` adds a
signed chunk position and a world-space edge length. Both implement
`VoxOpsRead`, `VoxOpsWrite`, `VoxOpsBulkWrite` and `VoxOpsBatch`. Edits use
local coordinates even on a positioned chunk. Use `VoxOpsMesh` on a chunk
to append naive or greedy display geometry to `MeshData`.

- `VoxWorld<T>` reserves space for caller-placed chunks. Release populated
  chunks with their owning interner before removing them.
- With `vtm`, `VoxModel<T>` maps signed chunk positions to chunks and shares
  an interner across them. Start with `VoxModel::empty` for sparse insertion.
  `VoxModel::new` creates 32³ empty chunks. Call `get_or_create_chunk` and
  edit the returned chunk with the model’s interner.

Keep each tree with the `VoxInterner<T>` that issued its `BlockId`. The
byte budget covers whole node slots, including the empty sentinel. Pattern
tables, release scratch and batches use additional memory. An invalid
budget or a write requiring a new node in a full pool can panic. Before
discarding a tree while keeping its interner, call `clear` to release its root.

## Edit a tree and export a dense grid

This example uses the default integer materials. Each coordinate must be
in `0..2^depth` and the supported depths are 0 through 6. Out-of-range
edits and reads panic. A material’s default value denotes an empty cell.

```rust
use glam::IVec3;
use voxelis::{Lod, MaxDepth, VoxInterner};
use voxelis::spatial::{
    VoxOpsBatch, VoxOpsBulkWrite, VoxOpsConfig, VoxOpsRead, VoxOpsWrite, VoxTree,
};
use voxelis::utils::common::to_vec;

let mut interner = VoxInterner::with_memory_budget(1024 * 1024);
let mut tree = VoxTree::<u8>::new(MaxDepth::new(3));
let position = IVec3::new(2, 1, 0);

assert!(tree.set(&mut interner, position, 7));
assert!(!tree.set(&mut interner, position, 7));
assert_eq!(tree.get(&interner, position), Some(7));

let mut edits = tree.create_batch();
edits.just_set(position, 0);
edits.just_set(IVec3::new(1, 2, 3), 9);
assert!(tree.apply_batch(&mut interner, &edits));
assert_eq!(tree.get(&interner, position), None);

let depth = tree.max_depth(Lod::new(0));
let dense = to_vec(&interner, &tree.get_root_id(), depth);
assert_eq!(dense.len(), 8 * 8 * 8);
assert_eq!(dense[1 + 8 * (3 + 8 * 2)], 9);
tree.clear(&mut interner);
```

`set` on a tree and `apply_batch` report whether the root changed. The
last edit to each address wins. The dense index is
`x + side * (z + side * y)`. Increasing `Lod` reduces the effective depth
down to zero. At coarser levels a branch supplies the representative
material selected by `VoxelTrait::average`. A coarse value can hide fine
features. See the [benchmark guide](../docs/benches.md) for the operations
timed during export.

## Features

- `numeric_voxel_impls` provides `VoxelTrait` and `ByteConversion` for signed
  and unsigned 8-, 16-, 32- and 64-bit integers.
- `vtm` enables model interchange. Use `io::import::read_vtm` to decode
  one record from a reader and handle errors. Set
  `VtmReadOptions::max_payload_bytes` to bound the uncompressed payload
  separately from the node pool. The default leaves this length uncapped.
- `memory_stats` records allocator/interner statistics.
- `tracy` enables Tracy instrumentation.
- `trace_greedy_timings` exposes detailed mesh timings.
- `debug_trace_ref_counts` prints node and reference changes. Set
  `VOXELIS_TRACE_SUBTREES=1` before the first trace to include the former
  recursive subtree dumps during edits. Use this mode on a small filtered
  case. Capturing full tree dumps across the complete test suite can
  consume tens of GiB of memory. Explicit `dump_node` calls always expand
  the subtree.

## Development

Run from the Hypervoxel workspace in `crates/hypervoxel`.

```sh
cargo test -p voxelis --locked --features vtm,memory_stats,trace_greedy_timings
cargo test -p voxelis --locked --all-features --doc
cargo clippy -p voxelis --all-targets --all-features --locked -- -D warnings
cargo bench -p voxelis --locked --bench voxtree_bench
```

## References

The bundled [Voxelis guide v2.3](../docs/The%20Voxelis%20Bible_%20From%20Pixels%20to%20Worlds%20-%20An%20In-Depth%20Guide%20v2.3.pdf)
describes an earlier version. Its column, sector and region streaming
hierarchy is a proposal. This checkout exposes chunks, worlds and models.

- A copied `BlockId` holds no reference. A slot’s generation can recur
  after 32,766 releases and reuses. A lifetime check alone cannot prove
  that a copied identifier still names the original material.
- Branches cache coarse materials. Building that cache and exporting
  a dense array still cost work. Coarsening changes the output resolution.
- Import `VoxOpsBulkWrite` for `fill` and `clear`. Replacing the whole root
  is different from writing every cell in a loop.
- `VoxModel::serialize` appends the model payload. Use `io::export::write_vtm`
  and `io::import::read_vtm` for complete records with headers and checksums.
- The [OBJ voxelizer](../voxelis-voxelize/README.md) uses floating-point
  tolerances to sample surfaces. Occupied cells alone cannot certify
  intersection with the original geometry.

### Further reading

- Viktor Kämpe, Erik Sintorn, and Ulf Assarsson, [“High Resolution Sparse Voxel DAGs”](https://doi.org/10.1145/2461912.2462024), 2013.
- Samuli Laine and Tero Karras, [“Efficient Sparse Voxel Octrees”](https://doi.org/10.1145/1730804.1730814), 2010.
- Mikola Lysenko, [“Meshing in a Minecraft Game”](https://0fps.net/2012/06/30/meshing-in-a-minecraft-game/), 2012.

See the repository-level [HyperVoxel guide](../README.md) for exact grid facts,
proof-bearing classification, and links to the wider Hyper geometry stack.

## Acknowledgements and license

Voxelis was created by Artur Wyszyński and the
[WildPixelGames/Voxelis](https://github.com/WildPixelGames/voxelis)
contributors. This bundled package retains the upstream
[MIT](../LICENSE-MIT) OR [Apache-2.0](../LICENSE-APACHE) license.
