# Hyperevolution fuzzing

`evolution_invariants` crosses every public Hyperreal structural representation
against every other representation through GP evaluation, fitness ordering,
mutation, crossover, diversity, selection, archive, and replay carriers.
Each invocation checks the same 64 ordered pairs. The first byte modulo
three selects the crossover split, with zero for empty input.

Run from the repository root. The second command uses nightly Rust and
`cargo-fuzz` to start a bounded campaign in this package.

```sh
cargo check --locked --manifest-path crates/hyperevolution/fuzz/Cargo.toml --bins
cargo +nightly fuzz run evolution_invariants --fuzz-dir crates/hyperevolution/fuzz -- -max_total_time=30
```
