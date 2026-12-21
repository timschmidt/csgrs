# Performance Record

## Current workloads

Run these commands from the workspace root. Each release run prints
one elapsed interval and its mean per iteration for each workload.
Debug builds execute one iteration per workload for validation.

```sh
cargo bench --locked -p hyperpack --bench replay_micro
cargo bench --locked -p hyperpack --bench feasibility
cargo test --locked -p hyperpack --all-features --test dispatch_trace --test separation_dispatch
```

| `replay_micro` workload | Inventory and expected result | Release iterations |
| --- | --- | ---: |
| Stock and rectangular sheet | 100 touching items, 4,950 pairs per full verification | 100 each |
| Cuboid geometry | 100 placements, 4,950 pairs without quantity accounting | 100 |
| Zero clearance | 100 cuboids, 4,950 pairs satisfying the axis gap | 100 |
| Construct and verify irregular polygons | Three rectangles, three ready obstacles and three pair checks | 1,000 each |
| Bottom-left proposal | Three irregular items placed and replayed | 100 |
| Analyze distinct and repeated sizes | 100 items, 100 classes with a capacity violation or one class within capacity | 1,000 each |
| One-bin search | 12 cuboids, at most 100,000 nodes, complete layout and replay | 1,000 |

The microbenchmark checks the expected results inside the timed loops.
Its running XOR can cancel repeated counters, including every identical
pair of iterations. Use the assertions and integration tests to establish
completion. The separate `feasibility` benchmark times ten passes over
a mixture of operations in release mode. Its aggregate counters cannot
establish the correctness of each result.

## Historical comparisons

The following tables preserve earlier measurements. The first table
reports medians of five runs on the same host. Its percentages describe
elapsed-time changes. Later tables record separate API changes.
The current solver also returns the exact placement vector. Use a
matched build and output contract for any new comparison.

### Retained Changes

| Workload | Baseline median | Retained median | Change |
| --- | ---: | ---: | ---: |
| 3D replay, 100 placements | 1.220 ms | 0.855 ms | 29.9% faster |
| 2D replay, 100 placements | 1.173 ms | 0.770 ms | 34.4% faster |
| 1D replay, 100 placements | 1.176 ms | 0.742 ms | 36.9% faster |
| 3D zero-clearance replay, 100 placements | 4.494 ms | 4.201 ms | 6.5% faster |
| Analyze 100 unique demand classes | 2.463 ms | 0.936 ms | 62.0% faster |
| Analyze 100 repeated-size items | 1.817 ms | 0.750 ms | 58.7% faster |

Replay now resolves each placement's item once, then reuses an aligned item
schedule in the quadratic pair loop. This removes two ordered-map lookups per
pair without changing check counts, evidence order, or exact predicate
semantics. The same schedule is used by clearance replay.

Pair-incompatibility analysis now stops checking axes as soon as one axis
certifies that the pair can be separated inside the bin. The criterion is a
disjunction, so later axes cannot change that pair's classification. This is
the principal analysis win.

Item-map construction also checks map cardinality and returns
`PackError::DuplicateItem` for conflicting declarations. The normal unique-ID
path still performs the same collection followed by one length comparison.

### Immediate 3D API Gate

The 2026-07-27 replacement of the prepared problem/replay protocol keeps
structural summaries in `PackingAnalysis3`, reports deterministic placement
ordering through `PlacementOrder3`, and sends both authored and ordered
placements through the same immediate `verify_packing_3d` query.

| Workload | Before | After | Change |
| --- | ---: | ---: | ---: |
| Analyze 100 unique demand classes | 801.174 us | 787.527 us | 1.7% faster |
| Analyze 100 repeated-size items | 366.984 us | 369.500 us | 0.7% slower |
| 3D replay, 100 placements | 612.221 us | 593.794 us | 3.0% faster |

The recorded repeated-size median increased by 0.7%. The table lacks
per-run samples to estimate dispersion.

### Immediate Irregular 2D API Gate

The irregular no-fit cache is reusable domain state rather than a separate
preparation phase. The 2026-07-27 API change therefore retains it as
`IrregularPacking2`, with immediate `new`, `verify`, and `bottom_left` methods.

| Workload | Before | After | Change |
| --- | ---: | ---: | ---: |
| Construct three-item no-fit cache | 32.526 us | 32.393 us | 0.4% faster |
| Verify three retained irregular items | 5.209 us | 5.272 us | 1.2% slower |
| Propose three-item bottom-left layout | 99.161 us | 99.304 us | 0.1% slower |

These differences are small. The table alone cannot distinguish noise
from a systematic change. The immediate entry points use inline hints.

### Derived Analysis Summary Gate

The 2026-07-28 analysis normalization removes `PackingAnalysisMetadata3`.
Scalar counts, demand-class reduction, and expected replay pairs are immediate
constant-time queries over the retained analysis facts. Demand-class cardinality
likewise comes directly from its retained item identifiers. The analysis pass
streams dimension references into common-scale classification and reuses demand
class volume totals instead of allocating a reference buffer and recomputing
every item volume.

| Workload | Before | After | Change |
| --- | ---: | ---: | ---: |
| Analyze 100 unique demand classes | 781.471 us | 777.493 us | 0.5% faster |
| Analyze 100 repeated-size items | 358.303 us | 349.649 us | 2.4% faster |

## Exactness Check

With `dispatch-trace` enabled, `tests/dispatch_trace.rs` exercises exact
rational 3D replay and pair-incompatibility bounds. It requires nonzero exact
dispatch/reduction activity and zero approximation or unknown-fact events.
The same target checks the two-box face search. The three-box
separation fixture runs in its own process in `tests/separation_dispatch.rs`
to isolate the shared rational cache. Both have fixed node, candidate,
arithmetic and predicate counts. The separation fixture also replays
the returned coordinates after recording stops.

## Rejected Experiments

- Reserving the exact maximum number of clearance pair-evidence records moved
  the median from about 4.067 ms to 4.094 ms (about 0.7% slower). The allocator's
  ordinary growth strategy was retained.
- Sorting items by dimensions before building demand classes regressed
  unique-class analysis from about 2.46 ms to 2.60 ms and repeated-class
  analysis from about 1.82 ms to 2.06 ms. The extra exact comparisons and
  clones outweighed locality benefits.
- Deferring demand-class ID sorting until the end also regressed both measured
  workloads (about 0.7% and 3.2%). Incremental deterministic ordering was
  restored.
- Pairing bounded-search placements with the DFS item prefix instead of looking
  up their IDs appeared simpler, but the 12-item search median moved from about
  288.1 µs to 291.5 µs (about 1.2% slower). The lookup implementation was
  restored and the microbenchmark retained to catch future improvements.

## Reference Connection

The replay schedule preserves Yap's exact-predicate discipline while reducing
administrative lookup work. The incompatibility short circuit follows the
necessary-bound reasoning central to knapsack/bin-packing work by Martello,
Toth, Pisinger, and Vigo. The benchmark deliberately covers 1D, 2D, and 3D
surfaces from Dyckhoff's problem typology, and the rejected universal reorderings
are consistent with the portfolio lesson suggested by the no-free-lunch and
stochastic-local-search references: measure on the relevant workload and keep
only demonstrated improvements.
