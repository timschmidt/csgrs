# Comparative benchmarks

[`comparative.rs`](benchmarks/comparative.rs) times public geometry calls.
The unpublished [benchmark package](benchmarks/Cargo.toml) owns the peer
adapters. Selecting it runs Hypercurve with its default features.

Run the default suite from the workspace root on a native host.

```sh
cargo bench --locked -p hypercurve-benchmarks --bench comparative
```

For a smoke run, set one iteration and one sample. Omit both filters below
to exercise all default rows. The mixed-family tiers require a separate opt-in.

```sh
HYPERCURVE_COMPARE_ITERS=1 HYPERCURVE_COMPARE_SAMPLES=1 \
HYPERCURVE_COMPARE_GROUP=star64 HYPERCURVE_COMPARE_IMPL=hypercurve \
  cargo bench --locked -p hypercurve-benchmarks --bench comparative
```

Build private Rustdoc for the runner, fixtures and adapters with

```sh
cargo rustdoc --locked -p hypercurve-benchmarks --bench comparative -- --document-private-items
cargo rustdoc --locked -p hypercurve-benchmarks --test manual_offsets -- --document-private-items
```

## What the rows measure

| Workload | Calls and checks |
| --- | --- |
| Rectangle union and star intersections | Hypercurve regions, Cavalier closed polylines, i_overlay and Geo use the same binary64 rings. Each adapter must produce a boundary before timing. Stars have 64, 256 or 1024 vertices. |
| Capsule Booleans | Hypercurve builds all four regions in a batch. Cavalier makes four calls on matching line and semicircle contours. |
| Inward offsets | The capsule survives a five-unit erosion. The orthogonal neck splits at 1.5 units. The peer polyline and region APIs use opposite signs for inward distance. |
| Algebraic offsets, transforms and Booleans | Hypercurve retains the positive root of x² = 1/2 as the rectangle width. Rows exercise round and miter offsets, repeated offsets, bevels, selected chords, affine images and reuse of Boolean intersections. Cavalier starts from a floating width and uses its own joins. The oblique case uses a rigidly equivalent unrotated peer pair. |
| Open cubic parallel | Hypercurve verifies an approximation at binary64 distance 0.1 with tolerance 0.05 and depth limit 14. Curvo uses distance −0.1 and heuristic normal and knot tolerances of 0.05. The Hypercurve certificate bounds approximation error. |
| Cubic self-contact | Unit and projective weights describe the same image. Both solvers intersect disjoint outer pieces cut at 0.49 and 0.51. Only Hypercurve runs whole-curve self-contact and regularizes the closed loop. Setup checks one crossing and two regularized loops. |
| Rational cubic NURBS evaluation | Both engines evaluate the same controls, weights and knots. Setup checks three finite projections to within 1e-12 per coordinate. Each call advances one parameter, including during warm-up and calibration. |
| NURBS interpolation and editing | Setup checks control counts and the quadratic's interior knot. Hypercurve averages the normalized chord parameters exactly to get 3/14. Curvo rounds 1/14 and 5/14 in binary64 before averaging. For editing, Hypercurve replays retained refinement and degree elevation. Curvo recomputes both edits and clones its curve for refinement. |
| Optional mixed-family tiers | The four polygon adapters run union, intersection, difference and XOR on the same projected cells. Each pair contains a sampled path and its rotated mate. |

For algebraic groups, `hypercurve_exact_evidence` consumes contacts and
overlaps. In `translated_rectangle`, `hypercurve_exact_intersection` also
measures intersection **evidence**. In `correlated_endpoint_reentry` that
label measures a **filled region**. Select both group and implementation
when comparing these rows. Four-result batches consume all four regions.

## Measurement and failure handling

- Shared fixtures and adapter setup precede timing. A selected group may run
  checks for several implementations even when only one row is timed.
  Calls include result construction, consumption and destruction.
- Each selected row runs once to warm up. Unless iterations are fixed, the
  runner increases the batch size up to 2²⁰ calls to reach the sample target.
  The target provides no timeout for an individual call.
- Each sample reports elapsed time divided by its iteration count. The
  summary gives the minimum, upper median and maximum of those means.
- Exact Hypercurve operations run under strict predicates. A failed operation,
  a qualified predicate receipt on a checked callback or incomplete required
  intersection evidence aborts the run. A selection that prints no rows also
  fails. Check the process exit status even if earlier rows printed timings.
- Timed calls XOR a workload-specific count into the checksum. Counts include
  fragments, vertices, coordinates (including Geo's closing copies), evidence
  records, spans, controls or degree. Complete region evidence adds one for
  completion. NURBS evaluation consumes the point and returns the parameter
  index. Equal pairs cancel, so zero can be valid. Checksums alone establish
  neither correctness nor equivalent geometry.

## Environment controls

| Variable | Meaning |
| --- | --- |
| `HYPERCURVE_COMPARE_SAMPLES` | Positive number of timed samples per row, default 7. |
| `HYPERCURVE_COMPARE_SAMPLE_MS` | Calibration target in milliseconds, default 75. Zero ends calibration after the first batch. |
| `HYPERCURVE_COMPARE_ITERS` | Positive fixed iterations per sample. Bypasses calibration and its cap. |
| `HYPERCURVE_COMPARE_GROUP` | Case-sensitive substring of the workload, such as `star64` or `bezier_offset/open_cubic`. |
| `HYPERCURVE_COMPARE_IMPL` | Exact row label, such as `hypercurve` for the polygon groups or `hypercurve_certified` for the cubic parallel. |
| `HYPERCURVE_COMPARE_PATHOLOGICAL_TIERS` | Optional comma-separated `100mb`, `500mb`, `1gb` or the single value `all`. |
| `HYPERCURVE_PATHOLOGICAL_CELL_LIMIT` | Positive cap on cells per selected tier. |

To check one projected pair across the four polygon adapters, run

```sh
HYPERCURVE_COMPARE_PATHOLOGICAL_TIERS=100mb HYPERCURVE_PATHOLOGICAL_CELL_LIMIT=1 \
HYPERCURVE_COMPARE_GROUP=pathological_ HYPERCURVE_COMPARE_ITERS=1 HYPERCURVE_COMPARE_SAMPLES=1 \
  cargo bench --locked -p hypercurve-benchmarks --bench comparative
```

Tier names describe estimated native cell counts. Actual memory depends on
the selected inputs and adapters. Sampling all eight curve families at common
parameters loses source geometry. Hypercurve's exact polygon decisions in
these rows apply to the adopted binary64 vertices.

Geo also uses i_overlay internally. The direct adapter and Geo can select
different versions. Check both entries in the workspace `Cargo.lock`
before attributing a timing difference to conversion overhead. The engines
also differ in numeric, fill, degeneracy, join and output conventions.

## Manual offset comparisons

The five ignored Hypercurve unit tests exercise private exact constructions.
Their [Cavalier counterparts](benchmarks/manual_offsets.rs) use binary64
polylines in the benchmark package. Run the same test filter in each package.
For example, compare first offsets of the lens formed by two unit circles.

```sh
HYPERCURVE_PAIR_MAPPED_LENS_BENCH_MODE=exact_offset \
  cargo test --locked --release -p hypercurve --lib benchmark_pair_mapped_lens_offset_driver -- --ignored --nocapture
HYPERCURVE_PAIR_MAPPED_LENS_BENCH_MODE=cavalier_f64_offset \
  cargo test --locked --release -p hypercurve-benchmarks --test manual_offsets benchmark_pair_mapped_lens_offset_driver -- --ignored --nocapture
```

Use `HYPERCURVE_<fixture>_BENCH_MODE` to select the operation. The same
prefix with `WARMUP` or `ITERS` in place of `MODE` sets the warmup or
timed count. Each driver defaults to one warmup. Timed counts must be
positive. The first listed Cavalier mode is the default for that fixture.

| Fixture | Default iterations | Cavalier modes |
| --- | ---: | --- |
| `MAPPED_CIRCLE` | 64 | `cavalier`, `cavalier_transform`, `cavalier_transformed_offset`, `cavalier_transform_offset` |
| `RATIONAL_MAPPED_CAP` | 32 | `cavalier_f64_offset` |
| `PAIR_MAPPED_LENS` | 32 | `cavalier_f64_offset` |
| `NESTED_CHORD_CAP` | 32 | `cavalier_f64_offset` |
| `OBLIQUE_CHORD_CAP` | 8 | `cavalier_f64_offset`, `cavalier_f64_reoffset` |

Read the exact mode names on the [unit tests](src/bezier_offset/conversion_tests.rs).
Both targets use the [same timing checks](tests/support/offset_bench.rs).
Discard a row with `complete=false`. Completion requires a nonzero preflight
count and the same count on every warmup and timed call. XOR can cancel
on an even number of calls. Counts of loops, fragments or vertices are
specific to the operation and cannot establish agreement between models.
