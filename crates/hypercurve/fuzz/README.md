# Hypercurve fuzzing

The suite covers Bezier and B-spline evaluation, splitting, arrangements,
regions and Boolean operations, curve-string editing, retained import,
straight skeletons, and SVG input. `hyperreal_representations` additionally
crosses every pair of the eight public Hyperreal structural kinds through
exact similarity transformations and native curve evaluation.

From this directory, build the private documentation for all harnesses with
`cargo doc --locked --bins --no-deps --document-private-items`. The explicit
binary selection includes targets excluded from Cargo's default documentation
set. Each target describes its input family and what its assertions check.

From the parent `crates/hypercurve` directory, check the binaries or run the
scalar representation harness with cargo-fuzz.

```sh
cargo check --manifest-path fuzz/Cargo.toml --bins
cargo +nightly fuzz run hyperreal_representations --fuzz-dir fuzz -- -max_total_time=30
```
