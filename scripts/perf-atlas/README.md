# Performance atlas

The performance atlas gives reviewers a visual sense of how each operation's
cost changes with its inputs. It shows where cost grows smoothly, where it
jumps (cliffs), where some inputs are unusually cheap (valleys), and where
calls fail or stop. Each participating crate has an `examples/perf_atlas.rs`
built on the [`perf-atlas`](../../crates/perf-atlas) harness. The renderer
combines their results into one self-contained HTML report.

## Running it

```sh
scripts/perf-atlas/run.sh            # full settings for the runner's default crate list
scripts/perf-atlas/run.sh --quick    # short batches and fewer samples
scripts/perf-atlas/run.sh --crates "hyperreal hypersolve" --filter sin
```

Results go to `target/perf-atlas/`: one JSON document per crate and
`index.html`. Open the HTML file in a browser; it needs no network access.
The runner builds selected examples sequentially in release mode with all
features. It skips missing examples and stops at the first failing command.
Existing output files are not cleared, so a failed run can leave an older report
alongside newly written JSON. Use a new `--out DIR` when keeping runs separate.
One crate can also be run directly:

```sh
cargo run --release -p hyperreal --all-features --example perf_atlas -- --out hyperreal.json [--quick] [--filter TEXT] [--seed N]
python3 scripts/perf-atlas/render.py report hyperreal.json
```

The `perf-atlas` workflow runs the same script on demand (Actions → perf-atlas
→ Run workflow). Its resource mode enables counters. Both modes write to
`target/perf-atlas/` in CI. The upload step runs even after a failure and can
retain partial results for 30 days. Hosted runners are shared
machines, so their absolute times are indicative only.

Sweep and fuzz records can carry a successful callback's `Outcome::success_note`
in the same optional text slot as a failure diagnostic. The status and the
resource record's `succeeded` flag identify the outcome. Hypermesh uses the note
to report the local predicate receipt for its union-policy comparison. Timing
mode keeps the probe’s note only if all repeated calls succeed. Resource mode inspects the measured call unless
the warm-up exceeds the time ceiling, in which case it inspects the warm-up
alone. Grid cells retain text only for time stops.

## What is measured

Each operation is swept along one magnitude axis, such as operand bits,
argument exponent, polynomial degree, dimension, horizon, point count or
distance to degeneracy. Each sweep runs for several input kinds: different
representations, backends or input shapes. For each point:

- **Construction:** the input factory runs outside the timer. Work performed
  inside the callback, including rebuilding lazy expressions, is timed. By
  default the factory is invoked for each call; shared caches and
  external factory state are not reset.
- **Batches:** one initial call estimates a fixed number of calls per batch.
  Batches need not reach the target duration. Their average times per call supply
  the minimum, maximum, and upper median. The reported iteration count is calls
  per batch, not the total number of calls.
- A failed probe or repetition marks the point as failed. The first failure
  replaces any success note with its optional diagnostic. Batches include
  status checks up to that failure and the cost of its diagnostic if it
  occurs during repetition. The remaining calls still run. `None`, `Err`
  and `false` mark failures. `Some(Err(...))`, `Ok(false)` and numeric results
  still count as success. Callbacks must check their intended result and
  required evidence. Ordinary failures retain timings and the sweep continues.
- **Ceiling.** A slow initial call ends the sweep after it returns. The report
  retains the duration, any message and the status `ok-ceiling` or
  `error-ceiling`. Historical `ceiling` rows have unknown outcomes.
  Remaining magnitudes are skipped. A timing-growth heuristic can also
  stop a series before attempting a magnitude. Caught unwinding panics stop it
  with an error record.

Fuzz series sample multiple seeded fixtures per magnitude, requesting one timing
batch per fixture and quarter-sized target/budget settings. A ceiling or panic ends the
current magnitude; two consecutive such magnitudes end the series. Grid rows use
at most three samples and half the point budget. Their stopping boundaries block
the affected column and all columns to its right in subsequent rows.
For each grid time stop, `time_ceilings` records the zero-based row and
column followed by an optional message. The cell's error flag marks
failure. Older grids lack this list and can hide time-stop failures.

Point budgets are checked between batches, and later calls are not individually
checked against the ceiling. These settings do not interrupt a stuck callback or
bound input generation, total work, or memory.

| Setting | Full | `--quick` |
| --- | --- | --- |
| target batch | 2 ms | 200 µs |
| maximum samples per point | 7 | 3 |
| point-budget threshold | 250 ms | 25 ms |
| initial-call ceiling | 2 s | 250 ms |
| maximum fuzzed inputs per magnitude | 24 | 6 |

Operation and kind labels select seeded streams; `--seed` changes the base seed.
Matching inputs also require deterministic factories and the same sampling path.
Timing-based stops can change which samples are reached, particularly in fuzz
series and grids. Different kind labels use different streams, so comparable
series do not automatically measure identical inputs.

## Reading the report

- **Line charts** always use logarithmic time. Magnitude is logarithmic when
  its finite values are positive and span at least 16×. A straight line on
  log-log axes can suggest a power law over the measured range; it does not prove
  algorithmic complexity. Lines connect retained non-error measurements across
  gaps. Each panel has at most four kinds; colours cycle after eight kinds.
- **Fuzz scatters** show measured samples with horizontal jitter. Their dashed
  path uses the upper median at each magnitude, including measured errors and
  ceilings. Missing-duration failures have no dot. Spread can reflect input cost,
  scheduling, or other measurement variation.
- **Heatmaps** use logarithmic colour bins and equal-sized cells. Consult the
  colour key: the palette reverses in dark mode. A measured error gets ×, but an
  empty cell can represent a skipped call or a panic without a duration. A grid
  with no durations has no heatmap.
- **Highlight tables** inspect ordinary series only, across all input documents.
  They list the largest 40 cliffs, largest 20 valleys, and first 40 errors or
  ceilings. Fuzz/grid failures are not included in these totals.
  - A **cliff** is a rise of at least 4× between successive retained `ok`/`single`
    rows, which can have failed or missing rows between them.
  - A **valley** is at least 2× faster than both neighbours in that filtered list.

Hover timings are rounded to three significant figures before browser formatting.
Data tables are summaries: ordinary series omit min/max and iteration counts,
fuzz tables aggregate measured durations, and grid tables omit error flags. Keep
the source JSON for recorded details. Duplicate magnitudes use the last row for
line-chart hover but the first row in the ordinary table.

The renderer expects trusted harness documents with finite plotted magnitudes,
positive durations where present, and consistent matrix shapes. The CLI checks the format tag and requires all inputs to use the same
recognized metric. Older documents without a metric are read as timing data. Compare equivalent completed workloads
under matched host, toolchain, and settings; labels and report metadata alone do
not establish those conditions.

## Resource atlases: memory and depth

The same declarations also produce resource atlases, which audit how much
memory and how much evaluation depth each operation needs across its inputs
and intermediate results:

```sh
scripts/perf-atlas/run.sh --resources            # memory and depth atlases
scripts/perf-atlas/run.sh --resources --counters # also per-call diagnostic counters
```

Results go to `target/resource-atlas/`. `index.html` links one page per
measure, each drawn with the same line charts, fuzz scatters, heatmaps,
cliff and valley flags and data tables as the timing report. The index
lists warm-ups that exceeded the time ceiling even when a report has no
measurements. The timer covers the warm-up callback through return,
excluding private stack setup, scanning and result destruction. When the
warm-up stays within the limit, one more call runs on a fresh input.

| Atlas | Measure | Source |
| --- | --- | --- |
| Memory | peak live heap above the call's start | counting allocator |
| Memory | allocations, reallocations, bytes requested | counting allocator |
| Memory | net live-byte growth while the result is held | counting allocator |
| Memory | residue: live bytes left after the result is dropped (caches on the input or global caches, or leaks) | counting allocator |
| Depth | stack high-water mark | private measurement stack |
| Depth | result tree depth, nodes, largest stored scalar in bits | `Shaped` results |
| Counters | change in each registered counter, such as dispatch-trace events | `Atlas::counter`, with `--counters` |

How it works, and why it costs production code nothing:

- **Heap.** Each atlas binary installs `perf_atlas::CountingAllocator` as its
  `#[global_allocator]`. It delegates to the system allocator and keeps atomic
  counters. Residue adds the signed live-byte changes during the measured call
  and during result destruction, with the input still alive. Diagnostic and
  shape collection happens between those windows. A net release reports zero.
  Other threads allocating during either window contribute to the total.
  Only atlas examples install it; library builds are unchanged.
- **Stack.** Each measured call runs on a private stack: an anonymous mapping
  with a guard page, entered through `psm::on_stack`, reset with
  `MADV_DONTNEED` before the call and inspected with `mincore` afterwards.
  The deepest resident page gives a page-rounded extent. The reported depth
  subtracts the extent of an empty calibration call. A failed reset or
  residency query leaves the point’s stack depth unavailable. Transparent huge pages are disabled
  on the mapping. The private stack reserves 1 GiB of address space, so calls
  far deeper than an ordinary 8 MiB thread stack can still be measured; a call
  beyond that hits the guard page and ends the run. Stack depth is measured
  on Linux x86_64 and aarch64 only.
- **Shape.** An operation reports the structure of its result by returning
  `Shaped::new(value, reader)`. The reader runs only in resource atlases and
  only after the measured call; in timing runs wrapping costs one function
  pointer. Readers using `Shape::from_scalars` report independent maxima for
  expression depth and stored rational width. Each reader selects which scalars
  to visit. Its node count can be the largest individual graph, the sum of
  individual graphs (shared references count again), or the number of scalar
  entries. Geometry readers can also report a workload count such as triangles.
  An empty scalar sequence yields three zeros. If any selected graph exceeds
  its per-graph traversal limit, the scalar reader returns no shape. A measured
  call can therefore have `shape: null` and still succeed and report heap or
  stack use. A measured zero is drawn at the logarithmic display floor and
  is excluded as a ratio denominator when detecting cliffs or valleys. Generic tuple and vector outcomes take maxima over the child
  shapes that are available.
- **Counters.** `Atlas::counter(name, read)` records the change of a process
  counter across each call. Recording can allocate inside the call, so
  binaries register counters only when `--counters` is passed. Hyperreal
  registers its dispatch-trace event total when built with `dispatch-trace`
  (as `run.sh` does with `--all-features`). Each registration has its own
  column. Repeated names match across documents by occurrence in registration
  order. Calls that predate a registration have no value for that counter.
- **Ceilings.** A call over the time ceiling, or whose peak heap exceeds 4 GiB
  (1 GiB in `--quick`), triggers the sampling stop for that mode. A measured
  resource record includes the Boolean `succeeded` from the callback. Series
  and fuzz rows keep the `memory-ceiling` status, and a failed measured grid
  cell sets its error flag even above the ceiling. Older heap-stop records
  may lack the callback outcome. The renderer labels those as unrecorded
  unless a saved reason identifies the failure.

Heap and stack figures depend on the host's allocator, toolchain and
optimization settings. Compare resource reports only when they come from the
same host and settings.

## Adding a crate

1. Add `perf-atlas = { path = "../perf-atlas" }` to the crate's
   `[dev-dependencies]`.
2. Write `examples/perf_atlas.rs`, following
   [the Hyperreal atlas](../../crates/hyperreal/examples/perf_atlas.rs):
   - Call `Atlas::from_args("crate")`.
   - For each operation, call `atlas.operation(group, name, axis, description)`,
     then any of `sweep`, `fuzz` and `grid`.
   - Finish with `atlas.finish()`.
3. Make the timed call do the work being claimed. Force lazy values to the stated
   precision or materialization boundary, and return a status that checks the
   intended result and required evidence. `Option` and `Result` check only their
   outer variant; the harness does not validate their payloads or certainty.
4. Install the counting allocator for resource atlases:
   `#[global_allocator] static ALLOCATOR: perf_atlas::CountingAllocator = perf_atlas::CountingAllocator;`
5. Optionally wrap results in `Shaped` to report their structure, and
   register diagnostic counters behind `atlas.config().counters`. Examples
   measuring Hyperreal graphs enable the `hyperreal` feature on the
   `perf-atlas` dev-dependency and select a per-graph limit and count convention.
6. Add the crate to the default list in `run.sh`. The root `csgrs` package
   keeps its atlas at `examples/perf_atlas.rs`. `hypervoxel` is a nested
   workspace with its own lockfile, so `run.sh` builds it from its own
   directory.

The runner lists 23 members of the root workspace and the separately built
`hypervoxel` package. The two remaining root members are the harness itself
and `csgrs-ffi`, the C ABI over the root crate. The separate `comparisons`
workspace uses an external exactCorelib C++ oracle.

## Checking the report

Run `cargo test --locked -p perf-atlas --all-features` for the measurement
harness and `python3 -m unittest discover -s scripts/perf-atlas` for the
renderer. The packing example exercises a result above its own scalar limit
with `cargo test --locked -p hyperpack --example perf_atlas`.

## Evidence

Retain the JSON, source revision, toolchain, host, and workload settings with a
report. Historical run claims and their verification status are recorded in the
[renderer audit](../../docs/research/rustdoc-audit.md#performance-atlas-renderer-and-runner-2026-11-26).
The separate [evidence archive](../../docs/evidence-archive.md) holds published
records; a cited path without a verified artifact is not performance evidence.
