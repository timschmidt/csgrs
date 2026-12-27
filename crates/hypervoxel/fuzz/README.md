# HyperVoxel fuzz targets

These targets exercise grid addressing, exact field intake, voxelization
and the Hypermesh and Voxelis adapters using the local workspace crates.

## Running a target

Run these commands from the repository root with nightly Rust and
`cargo-fuzz` installed. The root `fuzz/` package has its own targets.
Select the HyperVoxel package explicitly. Each run requests 30 seconds
of testing after compilation. An input already under evaluation can take
the run past that limit.

```sh
cargo +nightly fuzz list --fuzz-dir crates/hypervoxel/fuzz
cargo +nightly fuzz run grid_address --fuzz-dir crates/hypervoxel/fuzz -- -max_total_time=30
cargo +nightly fuzz run triangle_solid_voxelization --fuzz-dir crates/hypervoxel/fuzz -- -max_total_time=30
cargo +nightly fuzz run hypermesh_adapter --fuzz-dir crates/hypervoxel/fuzz -- -max_total_time=30
cargo +nightly fuzz run voxelis_adapter --fuzz-dir crates/hypervoxel/fuzz -- -max_total_time=30
```

Check all binaries or build their private documentation without
starting a campaign. The manifest excludes the binaries from the default
documentation selection, so specify `--bins`.

```sh
cargo check --locked --manifest-path crates/hypervoxel/fuzz/Cargo.toml --bins
cargo doc --locked --manifest-path crates/hypervoxel/fuzz/Cargo.toml --bins --no-deps --document-private-items
```

## Targets

- `grid_address` round-trips a cell through Morton codes and child paths,
  compares sparse, paged and compressed storage, checks exposed faces and
  cancels an edit. Separate dense fixtures check field intake and box coverage.
- `continuous_field_materialization` checks complete material batches
  and rejection of missing cells, duplicate addresses and unknown material.
- `triangle_surface_voxelization` uses integer minors to identify collinear
  vertices. A nondegenerate triangle must produce certified boundary cells.
- `triangle_solid_voxelization` checks refusal when the cube lacks a closure
  declaration. For a closed cube, five conversion paths must agree on the
  grid and report fully certified predicates with no unknown cells.
- `hypermesh_adapter` checks a closed tetrahedron and rejection of a
  single face under the approximate policy. Both integer and binary64
  inputs represent the same small integer coordinates.
- `voxelis_adapter` imports a uniform byte tree after up to 64 edits.
  A dense 4×4×4 array checks each material and every oriented exterior
  face across page boundaries. A zero byte clears the cell.
- `hyperreal_representations` repeats the same 64 ordered pairs of
  translations for every input. It checks frame origins, address bounds,
  exact box voxelization and the signs of cell-center displacements.

## References

- [The Rust Fuzz Book](https://rust-fuzz.github.io/book/) documents `cargo-fuzz` workflows and corpus management.
- [HyperVoxel](../README.md) documents the invariants and references exercised by these targets.

HyperVoxel integrates [hyperreal](https://github.com/timschmidt/hyperreal),
[hyperlattice](https://github.com/timschmidt/hyperlattice),
[hyperlimit](https://github.com/timschmidt/hyperlimit), and
[hypermesh](https://github.com/timschmidt/hypermesh).
