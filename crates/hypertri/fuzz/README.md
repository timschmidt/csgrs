# Hypertri Fuzz Targets

These harnesses are opt-in and excluded from normal builds. Run the following
commands from `crates/hypertri`.

```sh
cargo install cargo-fuzz
cargo +nightly fuzz run topology_invariants
cargo +nightly fuzz run hyperreal_representations
```

The targets generate exact inputs and call public `hypertri` APIs. They do not
use `earcutr`; that crate remains a dev-only differential oracle in ordinary
integration tests.

`hyperreal_representations` executes all 22 optimized finite Hyperreal
certificate classes on every input. It adds sine and cosine of e, their
exact unit-circle residual and one recursive expression with one to eight
steps. The byte stream selects a rotation of the ordered pairings. Each
value crosses earcut, ordinary and spatial Delaunay, crossing-constraint CDT,
D-dimensional Delaunay, and runtime polygon selection. The companion
integration suite also fails if the 22 private certificate tags or the eight
public structural kinds drift without a new fixture.

Both targets allow the approximate terminal and require certified receipts
on these fixtures. The representation target checks all four triangles
around a rectangle's interior site in both insertion schedules. The crossing
fixtures require the four protected segments and all four incident faces.
The tetrahedral fixtures check the entire set of vertex indices for every
cell. A repeated triangle or tetrahedron cannot stand in for a missing one.

Run a bounded sanitizer smoke test with the following command.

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
Each seed selects one operation. Timing includes input generation,
triangulation and fixture checks. An unexpected error or approximate receipt
fails the run. A collapsed rectangle must produce the duplicate-site error.
These rejection cases remain in the timing population. The elapsed time
alone cannot distinguish them from successful geometry.

The retained generators differ from the libFuzzer inputs. For example,
the retained spatial site can lie beyond the sloping tetrahedron face.
Run the deterministic controls with
`cargo test --features all-algorithms,runtime-select --test retained_cases`.
They include the four collapsed seeds in the default sample and cases on
both sides of the sloping face.

By default the benchmark probes 20,000 cases across the two targets. Set
`HYPERTRI_RETAINED_FUZZ_CASES` to a positive integer to change that total.
For each target/seed pair it takes the fastest of five wall-clock probes.
`slow_performers.txt` keeps up to 1,000 pairs ranked by the maximum of
the saved and current times. A pair that drops out can lose its history.

The benchmark rechecks existing promotions, releases up to one with the
lowest retained time and fills open slots from eligible history. It skips
the released pair for this refresh. Each of the up to 100 pairs in
`promoted_slow_offenders.txt` gets a Criterion row. The combined
`replay_promoted_100` row loops over the actual set, even when it is smaller.

The score in `benchmarks.md` averages fresh five-probe minima. Delta and
change in delta compare published scores, which can use different cases.
If the only eligible pair rotates out, the promotion list can be empty.
The previous score then stays in the report until a new score is published.
Setting `HYPERTRI_SKIP_BENCHMARK_REPORTS` suppresses automatic report writes
and score probes. Sampling and promotion rechecks still run in timing mode.
