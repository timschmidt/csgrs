# Hyperparts fuzzing

`eda_authoring_intake` uses at least 16 bytes to build an attributed EDA
bundle and check report counts and downstream ownership.
`hyperreal_representations` crosses every pair of the eight
public Hyperreal structural kinds through scalar, interval, and overlap APIs.
With at least five input bytes, it also compares two raw voltage intervals.
One byte chooses a positive scale and four choose signed integer coefficients.
The coefficients determine exact overlap, endpoint contact and reversed bounds
independently of the scalar representation.

Run from the repository root. The second command uses nightly Rust and
`cargo-fuzz` to start a bounded campaign in this package. The first check
generates a local lockfile that Git ignores.

```sh
cargo check --manifest-path crates/hyperparts/fuzz/Cargo.toml --bins
cargo +nightly fuzz run hyperreal_representations --fuzz-dir crates/hyperparts/fuzz -- -max_total_time=30
```
