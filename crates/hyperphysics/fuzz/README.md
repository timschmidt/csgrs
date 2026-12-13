# Hyperphysics fuzzing

`physics_invariants` crosses every pair of Hyperreal structural
representations through exact boxes, support maps, contact, GJK, planes, rays,
segments, triangles, and mesh handoff. Each run uses eight fixed positive
representatives. The first byte sets the GJK iteration cap from one through
eight. The ray meets the plane at parameter one. Passing the single open
triangle to the native mesh conversion must report three boundary edges.

```sh
cargo check --manifest-path fuzz/Cargo.toml --bins
cargo +nightly fuzz run physics_invariants --fuzz-dir fuzz -- -max_total_time=30
```
