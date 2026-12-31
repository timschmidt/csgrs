# Hyperlimit fuzzing

`predicate_invariants` exercises selected public 2D/3D predicates, scalar and
Rayon-batch agreement, retained evidence/report replay, and metamorphic laws.
Four planar and five spatial points use exact rational coordinates with i16
numerators and denominators 1–16. Fixed boundary and separation fixtures extend
those generated cases. Most calls use `APPROXIMATE_512`; planar orientation also
requires both policies to decide and agree. Repeated circle and sphere sites
require a certified zero. Pinned and contradictory halfspaces must decide
and their reports must replay. The unit support DOP requires certified box
and plane relations and certified replay against the supplied sources.
For the five generated spatial points, construction and containment must
also certify. Integer projections scaled by 720720 check the first minimum
and maximum witness on the three coordinate axes and on x+y+z.
For the box spanned by the first two points, all eight scaled corners
give independent extrema for x−2y+4z plus the third point's z coordinate.
Both policies must certify those extrema, their relation and source replay.
Even-odd location, reversal and report replay require certified decisions
at a ring vertex and at the XY coordinates of the first spatial point.
Replay checks both direct and indexed traversal. The lifted coplanar
triangles must produce an exact relation that replays against the
indexed sources, including cases with collinear vertices. Other laws
and report checks are conditional on a decided result, and most assertions
compare values without certainty receipts.

`hyperreal_representations` constructs 20 fixed recipes spanning all eight public
Hyperreal structural kinds, plus four opaque computable graphs. It checks kinds
before nonzero rational scaling; it does not assert every private certificate.
Each normally decoded execution visits all 24 carriers, pairing each with one
rotated partner. Across possible stride values every rotation is available;
this is not a claim that a particular fuzz run visits every pair. The stride
also selects policy and graph depth, so those controls are correlated.
Each scalar, reversed, sequential and Rayon orientation must certify the
sign predicted by the integer edge determinant, with reversal negating it.
The source point must be certified on its line. Separate rational bounds
for the unscaled carriers determine the expected signs and pairwise
orderings. A negative scale reverses both. A zero scale byte selects
positive one half. Uncertainty or approximate decisions fail these checks.

The opaque recipes include sine/cosine of e, a mathematically zero identity,
and a shared graph with 1–8 update rounds. This bounds construction depth, not
total evaluation work or memory. The separate
[representation integration corpus](../tests/real_representations.rs) contains
22 certificate recipes, including `Pow10` and `Pow2`, and serde-gated inventory
checks for 70 node tags and 18 shared-constant tags. Finite recipe/tag coverage
does not establish coverage of arbitrary values or recursive compositions.

Run from `crates/hyperlimit`. The fuzz workspace enables `std` and `parallel`
on Hyperlimit. Compilation checks the targets but does not execute assertions;
fuzz runs need external time and memory containment. Neither target implements
a whole-execution work, memory, or cancellation budget.

```sh
cargo check --manifest-path fuzz/Cargo.toml --bins
cargo +nightly fuzz run predicate_invariants --fuzz-dir fuzz -- -max_total_time=30
cargo +nightly fuzz run hyperreal_representations --fuzz-dir fuzz -- -max_total_time=30
```

The bins have `doc = false` to exclude them from ordinary package documentation.
Private source documentation can still be requested explicitly, for example:

```sh
cargo rustdoc --manifest-path fuzz/Cargo.toml --bin predicate_invariants -- --document-private-items
cargo rustdoc --manifest-path fuzz/Cargo.toml --bin hyperreal_representations -- --document-private-items
```

Nested helpers and the libFuzzer functions generated inside an anonymous
constant are not all exposed as item pages. Their behavior is described in
source/module docs; attached documentation for generated items remains an open
coverage gap tracked in the [audit ledger](../../../docs/research/rustdoc-audit.md).

## Retained performance offenders

`cargo bench --bench retained_fuzz` uses its own deterministic seed generators
under the two registered target names. It does not decode libFuzzer bytes or
execute these targets' invariant checks. By default it probes 20,000 cases total
across both targets and merges current and saved target/seed probe times by
maximum in `slow_performers.txt`. Rotation releases up to one promotion
with the lowest retained time and fills open slots from eligible history.
Each promoted case gets a Criterion row. The aggregate row's fixed name
does not guarantee 100 cases.

With report writes enabled, refresh also updates `promoted_slow_offenders.txt`.
For a nonempty selection it records the arithmetic mean of fresh per-case
minima over five wall-clock probes in `benchmarks.md`. An empty selection
leaves the previous score in place. Delta and change in delta do not establish
comparable workloads or significant speed changes. Writes are best-effort
and can succeed or fail independently.
`HYPERLIMIT_SKIP_BENCHMARK_REPORTS` suppresses persistence and score probes, but
initial collection and promotion re-probes still run. Each new probe and
timed replay requires certified predicate decisions. The symbolic cases
also check the expected orientation, sign and ordering. The rational
determinant cases have no independent sign oracle in this benchmark.
Historical timing records carry no certainty information.
