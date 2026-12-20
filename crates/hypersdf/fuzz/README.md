# Hypersdf fuzzing

`dual_contouring` checks endpoint and normal evidence on sampled grids.
`gradient_contouring` checks finite differences, projection and sampled
connectivity blockers.
`hyperreal_representations` crosses every pair of the eight public Hyperreal
structural kinds through arithmetic, CSG, translation, point, interval, batch,
and preview expression paths. This last target repeats a fixed matrix of
six expressions per pair regardless of the input bytes.

Run from the repository root. The second command uses nightly Rust and
`cargo-fuzz` to start a bounded campaign in this package.

```sh
cargo check --locked --manifest-path crates/hypersdf/fuzz/Cargo.toml --bins
cargo +nightly fuzz run hyperreal_representations --fuzz-dir crates/hypersdf/fuzz -- -max_total_time=30
```
