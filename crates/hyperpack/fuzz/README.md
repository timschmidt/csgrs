# Hyperpack fuzzing

`packing_invariants` crosses every pair of Hyperreal structural
representations through exact dimensions, replay, capacity and incompatibility
bounds, model export, analysis, objectives, snapshots, and all ten constructive
3D heuristics. Each invocation runs the same 64 ordered pairs. The input bytes
do not choose dimensions or proposals. The assertions cover accounting, check
counts, structural kind and snapshot presence.

Run from the repository root. The second command uses nightly Rust and
`cargo-fuzz` to start a bounded campaign in this package.

```sh
cargo check --locked --manifest-path crates/hyperpack/fuzz/Cargo.toml --bins
cargo +nightly fuzz run packing_invariants --fuzz-dir crates/hyperpack/fuzz -- -max_total_time=30
```
