# HyperBRep IO performance

The dated entries describe the source and workloads at each measurement.
See the [STEP mapping](docs/STEP_MAPPING.md) for the current exchange contract.

## Certified coordinates in faceted export (21 December 2026)

At `3f32b2588`, a cuboid of width `(√3 + √2)(√3 − √2)` exported through
the advanced writer, but the faceted writer refused a vertex with
`NonRational`. Both writers now use the same exact geometric recognition.
The [coordinate tests](tests/step_write_geometry.rs) check the stored
source, bit limits before scaling, physical reimport, deterministic output
and a second occurrence whose coordinate cannot be encoded.

Three pairs of fresh processes ran each of [the faceted](benches/export.rs)
and [advanced](benches/analytic_export.rs) benchmarks with Rust 1.95 on
x86-64 Linux, pinned to CPU 5. All existing cases retained their outcomes,
output checksums or receipts, allocation calls and requested bytes.
The first series used unoptimized development builds without debug info.
The second optimized only `hyperbrep-io` at level 3, keeping dependencies
unoptimized. Original ran first in pairs one and three of the first series.
The second series reversed that order.

Ratios compare revised to original median elapsed time per iteration within
each series. The two time columns show the second series. Timings include
allocator instrumentation. These shared-host observations, some concurrent
with builds, cannot establish release performance or isolate code layout
from the cost of checking a coordinate.

| Case | Dev ratio | Level 3 original (ns) | Level 3 revised (ns) | Level 3 ratio |
| --- | ---: | ---: | ---: | ---: |
| `export/box` | 1.012166 | 266,747.90 | 269,900.13 | 1.011817 |
| `export/hole` | 1.004464 | 507,026.92 | 510,032.53 | 1.005928 |
| `export/concave` | 1.006933 | 436,101.45 | 439,399.76 | 1.007563 |
| `export/split` | 1.016036 | 279,065.99 | 282,480.29 | 1.012235 |
| `export/32_bodies` | 1.015293 | 8,213,387.67 | 8,288,116.30 | 1.009098 |
| `export/reject_third` | 1.031295 | 10,193.45 | 10,439.74 | 1.024162 |
| `analytic_export/native_cylinder` | 1.053720 | 506,578.22 | 496,696.24 | 0.980493 |
| `analytic_export/32_bodies` | 1.054733 | 15,928,539.93 | 15,481,649.07 | 0.971944 |
| `analytic_export/closed_imported` | 1.034940 | 422,821.22 | 423,081.03 | 1.000614 |
| `analytic_export/partial_imported` | 1.038830 | 996,942.94 | 1,006,877.89 | 1.009965 |
| `analytic_export/radical_imported` | 1.035532 | 998,587.55 | 1,009,284.33 | 1.010712 |
| `analytic_export/planar_hole` | 1.048453 | 1,155,609.47 | 1,126,749.43 | 0.975026 |
| `analytic_export/edit_roundtrip` | 1.014050 | 1,080,097,865.35 | 1,098,820,142.35 | 1.017334 |
| `analytic_export/reject_third` | 1.042025 | 57,540.34 | 56,349.22 | 0.979299 |

A separate unoptimized probe measured a unit cube after warm-up. With
stored coordinates both revisions made 673 allocations and 12 reallocations,
requesting 17,149 bytes including positive growth. With the symbolic width
above, the revised faceted writer made 865 allocations and 20 reallocations,
requesting 28,253 bytes. The two inputs produced identical STEP text, peaked
at 7,898 additional live bytes and held 5,216 bytes until the result was
dropped, with zero residue on all three calls. The original refusal supplies
no completed comparison for that input. See the [audit record](../../docs/research/rustdoc-audit.md#certified-coordinates-in-faceted-step-export-21-december-2026)
for the raw data and the scope of the dispatch checks.

## 2026-10-23: exchange-continuation recheck, no change

The 2026-10-22 research queue (C06) asked how selected STEP export
handled a third or an irrational coordinate. At `1a279a3f6f` each failed
with a body and entity site and no artifact. The [writer tests](tests/step_write.rs)
reported `NonTerminatingDecimal` for `1/3` and rejected unit factors 0,
-1, `pi` and `1/3`. The [rotated covering cut](tests/support/prism_export.rs)
gave `NonRational` for missing rational evidence. That diagnosis alone
cannot establish irrationality. The [geometry tests](tests/step_write_geometry.rs)
checked the inch grid (`127/5000` m), nearby distinct bodies, selected
points without coordinates and cavity shells. These refusals preserved
the exact source. The later faceted extension above addresses a proved
rational with a symbolic representation.

Neither writer provides a separate per-entity export preflight. Both stop
at the first failure after any applicable encoding alternatives. A future
report would need the same encoders and `WriteLimits`. It should distinguish
a proved nonterminating decimal from missing rational evidence, unavailable
coordinates, unsupported carriers and cavity shells. The proposal was
deferred. The same review corrected AMF's fixed-digit spelling in the
root crate (see the [changelog](../../CHANGELOG.md)).

## 2026-10-17: partial-depth axial shells and continued modeling

Kept for exact capability and downstream consumption. [Admission evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-axial-shells/README.md)
retains the four original blocked result cases, their complete continuations,
and the original shear and periodic failures. Native extrusion carriers and
some native/STEP artifacts intentionally migrate; this is not performance-only
work.

All 184 preceding cases across 21 full benchmark corpora retain original inputs, iterations, assertions and materialization; 6 changed receipts are explicit representation migrations, with deterministic per-revision output and separate semantic acceptance. Eight new complete workflows have absolute cost only. Three alternating pairs per old corpus and three new-corpus processes total 129 fresh processes. Median case ratio 1.000016, range 0.782783–1.753610; 3 rows exceed the 10% review marker and 85 have increased allocation requests. All raw/adverse observations, CPU/wall/RSS, requested allocation bytes and executable sizes remain. Exact capability and continued consumption justify retention as a feature, not an optimization or all-cohort performance admission. Shared-host timings do not establish significance; allocation requests do not bound live heap and harness sizes are not distribution sizes. The NURBS-boundary path-extrusion probe regresses from 0.690851 to 1.211483 ms (1.753610x), with all three candidate samples slower than all three baselines; butt-region exchange regresses by 13.3% and 15.3%. These adverse results require follow-up isolation, not dismissal as timer noise. New complete workflows take about 2.1-3.1 seconds and request about 0.75-1.13 GB cumulatively; eight-row process peak RSS is 23,572-24,036 KiB.

[All adverse rows and new absolute costs](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-axial-shells/costs.md) retain the full
workloads and all raw samples. [Artifact and receipt review](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-axial-shells/migration-review.md)
separates deterministic representation changes from semantic preservation.
Source qualification, resource, package and historical performance obligations
remain open. All 28 work packages remain open/in progress.

## 2026-10-17: axial intersection and cold continuation prerequisites

Kept for exact capability and downstream consumption. [Admission evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-partial-prism/README.md)
retains all original failed cases, the reversed-bore regression and the circular
parameter-map failure. Genuine partial-depth shells remain unsupported.

The matched campaign retains all 180 preceding case receipts across twenty full corpora in three alternating pairs; four new complete workflow rows have absolute costs in three further processes (123 processes total). Median case ratio 1.001813, range 0.801846–1.053511; 0 rows exceed the 10% review marker and 25 have increased allocation requests. All adverse rows, raw logs, process CPU/wall/RSS, allocator requests and executable sizes remain published. The new exact domain and continued consumption justify feature retention; this is not an optimization or an all-cohort performance-gate claim. Shared-host timing, requested allocation bytes and harness sizes do not establish speedup significance, retained-heap bounds or distribution size.

[All adverse rows and new absolute costs](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-partial-prism/costs.md) include the complete
four-workflow native/STEP consumer, with one warmup and three measured iterations
per process. Existing source qualification, resource, package and historical
performance obligations remain open. All 28 work packages remain open/in progress.

## Part 21 syntax — 2026-10-15

Retain flat borrowed syntax and reuse parser/writer frame buffers across records.
Three alternating pairs pinned to CPU 0 compare the initial implementation
(fresh buffers per record) with the retained implementation, including the later
lexical corrections. Both versions accept these valid syntax fixtures; the
initial version fails the new invalid-token regressions. These benchmarks
instrument Rust allocator calls; timings include that instrumentation. All four
case names, iterations, output bytes and checksums match. Expected output is
constructed independently of the production parser/writer.

| Case | Iterations/process | Baseline median | Retained median | Original ratio | Ratio from totals | Allocation requests/cycle, before → after |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Small exact-lexeme record | 1,000 | 3.448 µs | 3.040 µs | 0.881671 | 0.881670 | 21 → 15 |
| 10,000 referenced point records | 20 | 8.898959 ms | 7.371986 ms | 0.828410 | 0.828410 | 20,078 → 74 |
| 20,000 nested aggregates | 20 | 1.128832 ms | 1.089528 ms | 0.965182 | 0.965182 | 64 → 58 |
| Byte-limit rejection | 100,000 | 5 ns | 5 ns | 1.000000 | 1.009602 | 0 → 0 |

The original ratios use the printed medians, truncated to whole nanoseconds
per iteration. The corrected column divides the median retained elapsed time
by the median baseline elapsed time for equal iteration counts. For byte-limit
rejection the totals were 505,035 ns and 500,232 ns respectively. The small
increase is descriptive. Three pairs cannot establish a slowdown.

Requested allocator bytes per cycle are 4,682 → 4,202, 18,508,330 → 16,908,010,
5,857,866 → 5,857,386, and zero respectively. These sum Rust allocation and
reallocation requests; they are not retained heap, foreign allocation or peak
memory measurements. Input/output sizes are respectively 197/207, 377,932/377,941
and 40,152/40,162 bytes. Input construction is outside timing. The byte case
rejects a 1 MiB input before UTF-8/token decoding and performs no allocations.

The release benchmark grows 280 bytes to 656,088. Median process peak RSS is
12,416 versus 13,148 KiB; all three raw samples per side remain available.
These descriptive trials do not prove significance or costs on arbitrary
STEP geometry. Numeric conversion, schema resolution and BREP validation are
separate workloads and are not included in these syntax timings.

The earlier three unpaired prototype trials and the matched comparison before
lexical corrections are retained separately and do not contribute to the final
paired comparison. The upstream-parser probes are correctness
comparisons only: their floating numeric carriers fail the exact-input contract,
so they are not interchangeable performance baselines.

[Reproduction, sources and raw evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-step-syntax/README.md)
include native tests, four restored fault controls and execution of a WASM probe.
The older HyperBRep archive-admission timing issue remains open; this new-crate
comparison does not qualify that historical change.

## Faceted representation import — 2026-10-15

**Kept:** strict faceted mapping through the native builder; iterative cached
unit resolution; exact rational point/edge interning; hash-set membership checks;
and pre-product unit-scale bit admission. This is new functionality with no
equivalent previous importer. The table reports absolute costs, not a speedup.
Three fresh processes run the same allocation-instrumented benchmark on CPU 0.
Every iteration checks dimensional-recipe counts and exact volume. Geometry rows
include parse, header/unit/geometry mapping, full native validation, volume and
exact native JSON serialization, with complete output compared against a first
reference import. That first import and earlier cases can warm scalar caches;
these are repeated-operation costs, not isolated cold timings.

| Case | Iterations/process | Median per iteration | Allocation requests/iteration | Requested bytes/iteration |
| --- | ---: | ---: | ---: | ---: |
| Box | 100 | 1.144366 ms | 3,099 | 598,709 |
| Two boxes | 50 | 2.323810 ms | 6,487 | 1,239,093 |
| Through-hole | 30 | 3.566425 ms | 13,568 | 1,714,770 |
| Oblique tetrahedron | 50 | 925.084 µs | 1,965.68 | 351,216.52 |
| 2,000-link unit chain | 10 | 6.715144 ms | 4,113 | 5,553,196 |
| 20,000-link unit chain | 3 | 66.116269 ms | 40,141 | 55,501,196 |
| Unit-scale bit rejection | 100 | 229.821 µs | 1,523.01 | 74,368.32 |

Fractional counts are per-process averages followed by the median across three
processes. Requested bytes sum allocations/reallocations, not retained memory.
Unit rows include syntax/header/graph resolution and drop; bit rejection starts
from already parsed syntax. The tenfold-depth observation is not a general
linear-time bound. Geometry outputs remain 34,060 / 68,183 / 66,393 / 18,472 bytes
with matching complete output, FNV fingerprints and receipts across all trials.
The benchmark executable is 20,928,888 bytes; process peak RSS samples are
41,400 / 43,268 / 44,108 KiB. The executed WASM probe is 14,721,483 bytes with
zero host imports. The initial costs before the later text-decoding correction
are retained separately and are not a matched optimization baseline.

The unchanged syntax benchmark was also rebuilt from `cd1cc8d42` and the current
IO source in isolated equivalent Cargo contexts, then run in three alternating
CPU-0 pairs. Small/wide/deep/byte-rejection median ratios are
0.992636 / 1.044287 / 1.002761 / 1.020947. All four output receipts and existing
allocation counts are unchanged. Ratios use total elapsed nanoseconds divided
by iterations; the printed integer per-iteration values truncate (4 versus 5 ns
for byte rejection), so their quotient would distort the observed timing.
The isolated syntax executable grows from 656,008 to 3,020,240 bytes with native
geometry dependencies. This is a measured dependency cost, not a code-size win.

[Raw costs, sources, controls and reproduction](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-step-faceted/README.md)
support this selected-domain increment. Generic STEP documents, independent
exporter corpora, all native validation domains and global work/memory admission
remain open. The earlier archive-admission timing gate is unchanged.

## Exact native faceted export — 2026-10-15

**Kept as new functionality:** exact decimal admission, boundary-derived plane
frames with primitive integer direction ratios, native-identity point reuse,
complete directed-use accounting and ASCII metadata append. No equivalent old
geometry writer exists, so the following are absolute costs, not speedups.
Three fresh allocation-instrumented processes run on CPU 0. Native construction
and source-volume assertions are outside timing; each timed iteration includes
export, output/provenance counts, complete text comparison and drop. A first
reference export can warm scalar caches. The rejection row includes creating
then discarding the partial internal buffer, with no returned artifact.

| Case | Iterations/process | Median per iteration | Allocation requests/iteration | Requested bytes/iteration |
| --- | ---: | ---: | ---: | ---: |
| Box | 1,000 | 75.507363 µs | 736 | 21,780 |
| Through-hole prism | 500 | 134.104006 µs | 1,356.002 | 44,732.352 |
| Concave prism | 500 | 117.505948 µs | 1,131.002 | 39,850.352 |
| Split box edge | 1,000 | 79.357272 µs | 770 | 29,000 |
| 32 repeated body occurrences | 30 | 2.2138392 ms | 22,075 | 692,181 |
| Reject coordinate `1/3` | 1,000 | 4.152168 µs | 42 | 2,606 |

All six receipts and all complete output comparisons agree. Geometry output
sizes are 2,965 / 4,396 / 3,620 / 3,021 / 63,172 bytes, with stable recorded FNV
fingerprints. Requested bytes sum allocator requests, not retained/peak heap.
The export benchmark is 21,808,416 bytes; process peak RSS samples are
9,628 / 9,648 / 9,644 KiB, including untimed construction. The executed WASM
probe is 14,514,067 bytes with zero host imports. That probe has different code
coverage from the previous importer probe; its size is not a matched improvement.

The unchanged seven-row importer harness also runs in three alternating CPU-0
pairs against a frozen executable bound to the preceding `25a48c202` evidence.
Box / two bodies / hole / tetrahedron / 2k units / 20k units / scale-rejection
median elapsed-total ratios are 1.000413 / 1.007029 / 1.024714 / 1.005463 /
0.978652 / 0.970498 / 0.987288. Every receipt, output fingerprint and allocation
count is preserved. Importer executable sizes are 20,928,888 → 20,927,880 bytes;
median process RSS is 41,772 → 41,628 KiB. These samples do not establish a
statistically significant speedup or costs on large arbitrary models.

[Sources, raw trials, checks and reproduction](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-step-export/README.md)
bind this increment to its exact code. No additional optimization was benchmarked
and rejected in this increment. The prior archive-admission timing gate remains
open; new IO evidence does not qualify that historical change.

## Exact planar advanced BREP import — 2026-10-15

**Kept as new functionality:** explicit source topology, whole-line agreement
for every supplied pcurve, distinct affine parameter maps and winding-derived
bound roles. Source-ID caches reuse vertices, edges and plane frames within
each body. This does not claim a speedup for previously unsupported input.

Three fresh allocation-instrumented processes run on CPU 0. Each successful
iteration parses and imports the file, completes native validation, checks exact
volume and source counts, serializes a native archive, compares its complete
bytes and drops the result. It does not decode that archive inside timing.
A reference import before timing and earlier cases can warm scalar caches.
The rejection case includes parsing and the partially constructed result's drop.

| Case | Iterations/process | Median per iteration | Allocation requests/iteration | Requested bytes/iteration |
| --- | ---: | ---: | ---: | ---: |
| Box, spatial lines only | 100 | 1.135708 ms | 3,575 | 719,150 |
| Box, both pcurves | 100 | 1.390992 ms | 4,168 | 899,726 |
| Through-hole | 100 | 3.610197 ms | 14,625 | 2,262,375 |
| Two bodies sharing source shell | 100 | 2.584637 ms | 8,231 | 1,533,429 |
| Reparameterized master pcurve | 100 | 1.400135 ms | 4,177 | 900,230 |
| Reject reversed nonmaster pcurve | 1,000 | 278.801875 µs | 392 | 334,504 |

All six receipts and five complete geometry outputs agree across processes.
Output sizes are 34,073 / 34,073 / 66,410 / 68,146 / 34,073 bytes; exact
fingerprints are recorded. Requested bytes sum allocation/reallocation requests,
not retained memory. The new executable is 22,221,000 bytes; peak process RSS
samples are 9,848 / 10,216 / 9,952 KiB. The six-group executed WASM probe is
15,840,629 bytes with zero host imports. Its coverage differs from older probes,
so the size is not a matched optimization comparison.

The existing seven-case faceted harness changes only the public method name to
`import_representation`. Three alternating pairs against frozen `60e789d04`
preserve every receipt, geometry byte count, fingerprint and allocation count.
Box / two bodies / hole / tetrahedron / 2k units / 20k units / scale-rejection
median elapsed-total ratios are 0.997463 / 1.000599 / 1.000610 / 1.000465 /
0.985025 / 1.013510 / 0.832881. These are descriptive samples, not statistically
established speedups. Larger source-provenance records add 1,248 / 2,400 / 2,528 /
608 requested bytes per iteration for the four geometry cases; unit-only rows
are unchanged. The harness executable grows from 20,937,304 to 21,094,504 bytes;
median process RSS grows from 41,252 to 42,508 KiB. These are admitted costs of
the broader exact exchange contract, not a memory optimization.

[Source-bound evidence and reproduction](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-step-advanced/README.md)
include six deliberate implementation faults and three receipt-reader controls.
No further optimization experiment was retained or rejected in this increment.
Global scalar/work/heap limits and the historical archive-admission timing gate
remain open.

## Direct analytic circles and cylinders — 2026-10-15

The exact direct `CIRCLE`/`LINE` import adds a new successful domain. These are
absolute costs over three CPU-0 processes, not speedups over the old unsupported
result. Each import checks independent exact area, volume and membership,
carrier/topology counts, source parameter maps and full native JSON equality.
The edit workflow additionally decodes/revalidates archives, splits both circular
and seam edges, reflects, forms a disconnected union, subtracts to empty and
resumes composition. Preparation and one reference result precede timing;
shared constants are warm, and every native model is freshly constructed.

| Operation | Iterations/process | Median per iteration | Allocation calls/iteration | Requested bytes/iteration |
| --- | ---: | ---: | ---: | ---: |
| Closed circles, fresh document | 100 | 981.635 µs | 3,891.01 | 414,558.76 |
| Closed circles, reused syntax | 100 | 874.617 µs | 3,835 | 342,305 |
| Partial arcs, fresh document | 100 | 2.693032 ms | 11,696 | 990,505 |
| Partial arcs, reused syntax | 100 | 2.642819 ms | 11,640 | 918,253 |
| Edits, replay and Boolean/empty continuation | 25 | 10.175523 ms | 52,617.88 | 4,674,464.28 |
| Exact off-circle rejection | 1,000 | 72.082 µs | 137 | 85,612 |

Native archives are 15,091 and 37,857 bytes for the closed and partitioned
cylinders. Complete bytes, fingerprints and allocation totals agree across all
three processes. Requested allocator bytes include repeated allocation and
reallocation; they are not peak retained heap. The benchmark executable is
25,805,992 bytes. Raw individual timings vary and remain in the evidence.

The unchanged six-case advanced and seven-case faceted corpora preserve every
receipt in three alternating pairs against frozen `6ca4b6531` executables.
Median case ratios are 1.020417 and 1.000277; maxima are 1.045933 and 1.003196.
Allocation-call counts are unchanged. Inline circular cache data adds 14,016
requested bytes per advanced box/reparameterized box, 28,032 per two-body import,
30,400 per holed body and 3,648 per rejected alternate-sense input (about 1–2%).
Faceted allocator requests are unchanged. The advanced/faceted executables grow
by 63,920/64,032 bytes. These observations retain the cost of new representation
support; they are not an optimization or a whole-stack performance claim.

[Admission, final sources, independent readers and all raw observations](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-step-circles/README.md)
include the rejected broad scalar prototype and the separate native/arc repeat.
Curved supplied pcurves, other analytic/spline/assembly mappings, curved STEP
export and internal total-work/memory/cancellation admission remain open.

## Selected analytic export (2026-10-16)

The [admission record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-step-analytic-export/README.md)
and [manifest](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-step-analytic-export/manifest.json)
retain frozen baselines, two complete matched campaigns, all failed/adverse
observations and three trials of each new workload. All 115 existing case
receipts and fixture facts survive. The intermediate shared-header implementation
added allocations; selecting one static prefix restores every measured prior
allocation request and requested-byte total, including all faceted export cases.
Final case-median timing ratios range by workload; the largest is 1.079718.
This shared-host comparison is not a general speedup or complete timing gate.

New export-only medians are 124.763 µs for a native partitioned cylinder,
58.463 µs for a closed imported cylinder, 95.988 µs for a partially split
imported cylinder, 148.599 µs for its radical frame, 236.126 µs for a planar
hole, and 3.743 ms for 32 native body occurrences. Each fully materializes and
compares output text and topology reports; independent graph/reimport preflight
is untimed. The separately named three-frame edit/roundtrip matrix is 75.098 ms;
the unrepresentable-third rejection is 10.825 µs. Outcomes are not interchangeable.
Raw allocation and process RSS evidence remains available; neither establishes
a total retained-memory, scalar-work or cancellation bound. All broader gates stay open.

## Native analytic similarities (2026-10-16)

The [source-bound admission record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-analytic-similarity/README.md) retains the exact metric/chart,
profile-reflection, archive and torus-measurement changes. No surrounding
implementation was changed. All 123 prior case receipts and fixture facts agree
across 60 alternating processes; seven previous STEP files are byte-identical.
The largest case-median candidate/baseline timing ratio is 1.063686;
3 rows have changed allocator observations. Per-case costs,
all unfavorable samples, allocation requests, requested bytes, executable sizes
and process resources remain in the manifest. These are descriptive shared-host
observations, not a statistical performance gate or a general speedup.

Nine separately named new workloads include exact checks and complete archive
materialization/revalidation. Three processes measure rational, reflected and
radical cylinder replay, primitive/clipped/void/profile matrices, repeated
selected subdivision/inverse cycles, periodic near-offsets and rejection/recovery.
A previously failing scale operation is not their performance baseline. Integer
matrix receipts count completed workflows; each operation also asserts exact
formulas, images, provenance or deterministic archive contracts as appropriate.
No total scalar-work, heap, expression-growth or cancellation bound is established.
The source-path WASM consumer and optional OCCT reader do not close release gates.

## Seam-aligned analytic cuts (2026-10-16)

The [source-bound record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-seam-cuts/README.md) qualifies the original full-size seam cuts
and their replay dependencies. The complete final 66-process campaign preserves
131 of 132 prior receipts. One radical-cylinder archive has an explicit exact
expression migration: all 32 changed scalar values prove equal, every non-scalar
field agrees, and both full archives validate. No other receipt is waived.
The largest final case-median timing ratio is 1.150828. One row
exceeds 10%, and 5 rows change allocator observations. All raw
timing, allocation, requested-byte, executable-size and process-resource records
remain. These are shared-host observations, not statistical performance admission.

The first campaign remains intact, including its failed byte comparison and
five spline timing ratios of 1.135–1.241. The optional boundary proof now checks
its native line representation before reconstructing nonlinear pcurves; complete
correctness and all corpora were repeated. Six new workloads have separate
absolute costs over three processes, including exact checks, complete archive
materialization and validation. Previously failing cuts are not a speedup
baseline. The original 70 MB swapped cone archive failure and the 46,077-byte
completed result both remain; the 16 MiB default admission cap is unchanged.
The remaining native NURBS Mobius inverse pcurve partition row has ratio
1.150828; its cause is not isolated. Retain the exact extension as the next
feature baseline for the recorded semantic reason, with the all-cohort timing
gate open. No total-work, retained-heap, expression-growth or cancellation bound
is claimed.
All broader work-package, typed-frontier and delivery gates remain open.

## Repeated curved composition (2026-10-16)

The [source-bound record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-curved-coplanar/README.md) qualifies native recuts, canonical-empty
recovery and complementary reconstruction on three original full-size torus/cone
half cuts, both applicable orders and six exact similarities. All 138 preserved
cases run in twelve complete corpora, three alternating CPU-0 pairs each, without
receipt waivers. The largest case-median ratio is 1.117570; 3 rows
exceed 10%, and 10 rows change allocator observations. Every sample,
allocator request, process resource and executable size is retained. These are
shared-host observations, not statistical performance admission.

Eleven new workloads have separate absolute costs from three processes. Exact
checks and complete archive materialization/revalidation remain inside timing;
each case has one untimed warmup. The matrix hashes all complete outputs and
continues through split/reflection/replay. Existing failures cannot serve as a
speedup baseline. The old NURBS Mobius inverse, archive and cached-arc timing
exceptions remain open, alongside any current over-budget rows. Retain this
increment for its exact completion/correctness extension with all costs visible.
The first complete campaign remains, including six over-budget rows. The native
line-side exclusion reduces the largest focused native ratio from 1.295617 to
1.119734; four focused spline rows remain over budget. The final full campaign
above follows complete requalification and retains every cohort. No total-work,
retained-heap, cancellation or controlled-host claim is made.
The five remaining quarter/band diagnostics and all broader work-package,
resource/provenance and delivery gates remain open.

## Exact ring-torus exchange (2026-10-17)

The [complete admission record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-torus-exchange/README.md) qualifies exact selected torus support, both angular maps, seams and repeated native composition. The [native performance record](../hyperbrep/PERFORMANCE.md#exact-ring-torus-exchange-2026-10-17) lists every adverse timing row and the supporting scalar observations.

The complete 105-process campaign compares 167 preserved cases in seventeen corpora and records three new completed torus workflows separately. 162 old exact receipts are unchanged; five archive receipts have explicitly reviewed exact representation migrations. Their complete artifact comparison is linked in the admission record. The original no-migration gate remains failed. All 54 separately retained STEP/archive artifacts agree byte-for-byte. The maximum preserved-case median latency ratio is 1.807459; 15 rows exceed 10%. 65 rows change allocation observations, including 35 increases in calls or requested bytes. All raw samples, unfavorable results, allocation requests, process resources and executable sizes remain in the evidence. These shared-host observations do not establish a general speedup or close earlier cost gates.

New workflows include exact assertions and full output materialization inside timing. Formerly unsupported operations are not speedup baselines.

| New workflow | Median milliseconds per iteration |
| --- | ---: |
| `torus_exchange/whole_frames_units` | 216.689574 |
| `torus_exchange/halves_reconstruction` | 1780.628593 |
| `torus_exchange/rational_band` | 899.330116 |

Native harness size changes range from 6,880 to 65,176 bytes. The WASM harness changes by 318,775 bytes and now includes 90 probe groups; this is not a matched package-size comparison. Cumulative allocator requests and process RSS do not bound retained heap or total work. Four native subdivision/reload cycles grow the archive from 91,506 to 142,937 bytes and serialized Computable occurrences from 780 to 2,089. Their maximum serialized depth rises from 16 to 18. These five states establish no arbitrary-depth or cancellation guarantee.

Retain this as an exact feature extension with the disclosed adverse costs, not an optimization. Whole-image admission, finite-decimal encoding and typed failures remain authoritative. Optional OCCT checks and source-path WASM execution do not close the shipped-package, MSRV or language-binding gates. The original successful geometry, policies, byte contracts and full-size hard cases remain the baseline for further cost work.


## Exact conical STEP exchange (2026-10-17)

All 175 preceding main benchmark cases retain their exact receipts across 18 preserved corpora. One new complete cone exchange workflow adds absolute cost, for 19 corpora and 111 processes. One existing timing row exceeds a 1.10 ratio at 1.123806. Forty rows increase allocation calls or requested bytes. The dependency supplement preserves all 196 cases in 18 processes, with 2 ratios above 1.10 and maximum 1.223467.

The new completed workflow has median 2850.531 ms per call, 19204391 allocation requests and 1213465037 requested bytes. It includes exact checks, STEP materialization/reimport, source maps, cold native replay, repeated Booleans and empty recovery. The prior unsupported result is not a successful-work comparison.

The unchanged geometric contracts retain their inputs and receipts. Consumer cost also includes additional source-map provenance and the extended graph/formula oracle; this is not a pure-kernel optimization claim. Every adverse timing, allocation and size observation remains in the report. Shared-host timings, allocator requests, process RSS and harness sizes do not prove aggregate speedups or retained-heap/package bounds. See the [admission record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-cone-exchange/README.md), [main costs](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-cone-exchange/benchmark-summary.json) and [dependency costs](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-cone-exchange/dependency-costs-v1/summary.json).


## Public normalized-region extrusion (2026-10-17)

Three fresh benchmark processes each execute one warmup and three measured iterations of all four new complete stroke workflows, with exact checks and STEP/native materialization inside timing. Three further processes execute both multi-component workflows; 24 alternating old-path processes retain every success and unsupported failure. Old successful-process timing observations: Butt-reverse-false ratio 1.019337; Butt-reverse-true ratio 1.029781. All latency, allocator requests, process RSS, artifact checksums and executable sizes remain. These are absolute new-capability costs and short shared-host preservation observations, not a general speedup, retained-heap bound or package-size claim. Private construction and existing callers are unchanged; historical broad benchmark campaigns are not reattributed to this source.

| Completed stroke workflow | Median ms per call | Allocation requests per call | Requested bytes per call |
| --- | ---: | ---: | ---: |
| `Butt-reverse-false` | 13.323994 | 26,919.667 | 4,797,360.333 |
| `Butt-reverse-true` | 13.304208 | 26,941.667 | 4,800,831.333 |
| `Round-reverse-false` | 35.024829 | 94,662.333 | 10,763,923.667 |
| `Round-reverse-true` | 35.053538 | 94,351.333 | 10,763,410.667 |

This exposes the existing native component constructor through a strict model-owning API. It does not add general rational-path area, a new planar arrangement or broader Boolean/analytic closure. A local strict construction does not certify an earlier approximate source intent; complete source-qualification delivery remains open. Solver budgets do not bound total work, expression growth, retained heap or cancellation. Source-path native/WASM consumers and optional OCCT reads do not establish package/MSRV, actual C/Python/JavaScript bindings, formal proofs, coverage, runtime fuzz/ASan/lexicase, release or the full pre-push matrix. All 28 work packages remain open or in progress. No push is included.

See the [source-bound admission record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-17-region-extrusion/README.md) for complete samples and reproduction.
