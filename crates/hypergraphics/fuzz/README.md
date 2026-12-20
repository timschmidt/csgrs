# Hypergraphics fuzzing

`scene_invariants` derives structured inputs that select Hyperreal structural
representations, predicate policies, valid and invalid triangle indices, cache
reuse and mutation, checked colors, bounded grids, camera projection and
conditioned approximate unprojection, and exact polygon triangulation. This
keeps input mutations coverage-relevant instead of repeating the same full
cross-product for every byte string.

Run from the repository root. The second command uses nightly Rust and
`cargo-fuzz` to start a bounded campaign in this package.

```sh
cargo check --locked --manifest-path crates/hypergraphics/fuzz/Cargo.toml --bins
cargo +nightly fuzz run scene_invariants --fuzz-dir crates/hypergraphics/fuzz -- -max_total_time=30
```
