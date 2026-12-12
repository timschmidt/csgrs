# Hypertri Fuzz Targets

These harnesses are opt-in and excluded from normal builds. They are run with
`cargo-fuzz` from the `hypertri` repository root:

```sh
cargo install cargo-fuzz
cargo +nightly fuzz run topology_invariants
cargo +nightly fuzz run hyperreal_representations
```

The targets generate exact inputs and call public `hypertri` APIs. They do not
use `earcutr`; that crate remains a dev-only differential oracle in ordinary
integration tests.

`hyperreal_representations` executes all 22 optimized finite Hyperreal
certificate classes on every input, adds four variable-depth computable-opaque
DAG values, and rotates the ordered pairings selected by the byte stream. Each
value crosses earcut, ordinary and spatial Delaunay, crossing-constraint CDT,
D-dimensional Delaunay, and runtime polygon selection. The companion
integration suite also fails if the 22 private certificate tags or the eight
public structural kinds drift without a new fixture.

For a bounded sanitizer smoke run:

```sh
ASAN_OPTIONS=detect_leaks=0 cargo +nightly fuzz run hyperreal_representations \
  --fuzz-dir fuzz -- -runs=128
```

The three 12-byte records in `fixtures/topology_invariants/` run through
the same libFuzzer entry point in CI. From `crates/hypertri`, replay them with

```sh
cargo run --locked --manifest-path fuzz/Cargo.toml --bin topology_invariants -- fuzz/fixtures/topology_invariants/*.bin
```

`collapsed.bin` puts both rectangle rows at the same ordinate and requires the
duplicate-site error. `inverted.bin` puts the scaled row below the base and
requires the exact midpoint and all four protected subsegments. `boundary.bin`
puts the fifth spatial site on a tetrahedron face and requires three incident
cells. The other two inputs put that site inside and require four.

When a minimized input is found, convert it into the closest focused regression
test in `tests/adversarial.rs` or `tests/fuzz_properties.rs`.

## Retained performance offenders

Run `cargo bench --bench retained_fuzz --features all-algorithms,runtime-select`
to time deterministic geometric workloads associated with each fuzz target.
Each seed selects one operation. The timing includes any returned error
and records elapsed time without the predicate certainty or construction outcome.
The libFuzzer targets above run the topology assertions. The benchmark merges each
target/seed pair's worst-ever timing into `slow_performers.txt`, rotates the
worst eligible offender into the 100-case `promoted_slow_offenders.txt`
lexicase set, emits a dedicated Criterion row for every promoted case, and
updates the score, delta, and delta derivative in `benchmarks.md`.
