# Hyperphysics fuzzing

`physics_invariants` crosses every pair of Hyperreal structural
representations through exact boxes, support maps, contact, GJK, planes, rays,
segments, triangles, and mesh handoff. Each run uses eight fixed positive
representatives. The first byte sets the GJK iteration cap from one through
eight. The ray meets the plane at parameter one. Passing the single open
triangle to the native mesh conversion must report three boundary edges.

Run from the repository root. The second command uses nightly Rust and
`cargo-fuzz` to start a bounded campaign in this package.

```sh
cargo check --locked --manifest-path crates/hyperphysics/fuzz/Cargo.toml --bins
cargo +nightly fuzz run physics_invariants --fuzz-dir crates/hyperphysics/fuzz -- -max_total_time=30
```
