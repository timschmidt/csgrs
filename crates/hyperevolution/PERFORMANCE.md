# HyperEvolution performance and reference audit

## Current workloads (2026-12-21)

Run `cargo bench -p hyperevolution --bench fitness` for the
[fixed-count driver](benches/fitness.rs). Each duration covers one loop and
its per-iteration figure is an average. The earlier XOR checksums canceled
identical results in pairs. The new checks contribute to measured time, so
compare revisions with the same driver.

- The aggregate checks totals across 100,000 iterations. Each contributes
  one lexicographic win, one disjoint interval win, four accepted moves
  toward the minimum of x² from 4, selection of the second candidate, one
  child gene, one structurally distinct pair, five validated nodes and
  one promotable oracle report.
- Separate loops require 100,000 overlaps for [1, 2] and [2, 6] and
  100,000 valid five-node trees of depth three for `x₀ × (x₁ + 1)`.
- The 32-gene fixture allows one neighborhood scan. Minimizing the square
  of the first gene accepts the first proposal, from 4 to 3. The driver
  checks the preserved proposal seed, one accepted step, scan exhaustion
  and two evaluations including the initial one. That gives 20,000 calls
  across 10,000 searches. The tail of the neighborhood is never evaluated.

## Historical measurements

The first table reports medians from optimized local runs on 2026-07-15.

| Path | Baseline median | Retained median | Result |
|---|---:|---:|---:|
| overlapping interval comparison | 90 ns | 67 ns | 25.6% less time |
| five-node GP validation | 41 ns | 15 ns | 63.4% less time |
| 32-gene first-improvement hill step | 54.216 us | 3.562 us | 93.4% less time |

The 2026-07-27 candidate API normalization was gated with five serialized
optimized runs before and after the change:

| Path | Baseline median | Retained median | Result |
|---|---:|---:|---:|
| aggregate evolution benchmark | 3.980 us | 3.821 us | 4.0% less time |
| 32-gene seed-preserving hill step | 2.666 us | 2.529 us | 5.1% less time |
| overlapping interval control | 60 ns | 60 ns | unchanged |

The untouched GP-validation control measured 14 ns before and 15 ns after; the
one-nanosecond movement is below the resolution appropriate for attributing a
change to the candidate representation.

Interval comparison now retains the two cross-endpoint orderings used by both
strict separation and overlap/unknown classification. GP validation computes
depth, node count and arity issues together without allocating a child
vector at each node. Checking a constant divisor can revisit its subtree. First-improvement search lazily
constructs neighbors and stops after the first accepted improvement; best
improvement keeps eager full-neighborhood generation because an all-strategy
iterator regressed that aggregate path.

An optional `dispatch-trace` regression evaluates a rational GP expression and
an overlapping rational interval. It records exact dispatch/reducer work with
zero approximation and unknown-fact events.

## Reference mapping

### Yap, Towards Exact Geometric Computation

Genes, supported fitness, GP arithmetic, and interval endpoints remain
`hyperreal::Real`; accepted reports still require domain replay. Sparse GP batch
inputs now resolve directly by key: an absent input returns `MissingInput`
instead of being fabricated as exact zero. Selection also verifies that every
inspected fitness report names the candidate at the same aligned index. These
checks keep exact values attached to the right combinatorial candidate and
prevent a proposal adapter from inventing evidence.

A candidate holds an ID, genome and proposal seed. Archive insertion checks
`FitnessReport::is_promotable`, which requires both accepted replay and
a direct score. The evaluator owns the
evidence for that status. The archive does not rerun the model. The former
replay-policy flag had no effect on admission.

Screening decisions remain separate from domain acceptance. A score
produced by a surrogate carries the stage through archive admission.
The following measurements predate that change. Serialized candidate
runs bracketed the aggregate baseline at 3.823--4.011 us versus 3.868 us;
interval comparison remained 61--63 ns versus 62 ns and GP validation measured
15 ns versus 17 ns.

### Moore, Kearfott, and Cloud, Introduction to Interval Analysis

Fitness intervals validate both enclosures before comparison and classify
strict separation, equality, overlap, invalid bounds, and undecidable endpoint
order separately. Reusing cross-endpoint orderings speeds the common overlap
case without midpoint or primitive-float fallback. Generated tests retain exact
minimize/maximize ordering for arbitrary disjoint integer intervals.

### Holland, Adaptation in Natural and Artificial Systems

The crate retains explicit populations, exact additive mutation, one-point
crossover, tournament index replay, structural diversity, and replay-gated
fitness reports. Random draws remain caller-owned and seed-bearing rather than
hidden inside selection. This audit additionally rejects candidate/report ID
misalignment. A full probabilistic genetic algorithm was not added because the
crate is the shared deterministic mechanics and evidence boundary, not a single
optimizer policy.

### Kirkpatrick, Gelatt, and Vecchi, Optimization by Simulated Annealing

Exact improvements and ties are classified directly. Worse moves remain a
named probabilistic proposal because evaluating the Boltzmann acceptance draw
is not exact replay evidence. The cooling schedule now requires positive
temperature and a ratio in `(0, 1]`; a ratio above one is explicitly invalid
instead of silently acting as heating. Seeded proposal engines can consume that
classification without promoting their draw to domain certification.

### Hoos and Stutzle, Stochastic Local Search

The [hill climber](src/search.rs) bounds neighborhood scans with `max_steps`.
The initial evaluation still runs at zero scans. Each scan can evaluate up
to two neighbors per gene. First improvement constructs neighbors on demand
and can pass an undecided proposal to reach a certified move. Best improvement
builds the neighborhood eagerly and needs enough comparisons to rule out
a better eligible neighbor. An unresolved order can stop the search with
the incumbent intact.

### Koza, Genetic Programming

[Validation](src/gp.rs) reads depth and node count before visiting the
flat prefix sequence. A size violation leaves the diagnostic scan intact.
Each division uses its relative offset to evaluate just its denominator
without bindings. Nested denominators can still lead to quadratic visits.
Each validation or sparse batch shares temporary evaluation storage across
its subtrees or entries. No scalar results are cached between evaluations.
Measure the storage used to build the tree separately from the temporary
buffers used to evaluate it.

### COCO/BBOB

[Oracle evaluation](src/oracle.rs) checks that the returned report names
the requested candidate. `is_promotable` requires accepted replay and no
surrogate stage. The fixture supplies both conditions, charges one call and
keys its report by ID. It neither runs a replay hook nor measures a cache
lookup. Reusing an ID for another genome would require a stronger cache
key. These synthetic workloads do not run the COCO suites.

## Considered but not retained

- Replacing `evaluate_candidate_with_oracle` with a direct trait call moved the
  aggregate benchmark from 3.868 us to 4.054--4.095 us (4.8--5.9% slower).
  The next run after restoration measured 3.823 us. The current wrapper also
  enforces candidate identity.
- One lazy neighbor iterator for both first and best improvement made the
  best-improvement-heavy aggregate about 5% slower. Lazy generation is retained
  only for first improvement; best improvement uses its measured eager path.
- Primitive-float midpoints would totally order overlapping intervals but would
  discard Moore-style enclosure semantics and were not introduced.
- Computing `exp(-delta/T)` internally would mix stochastic proposal policy
  with exact/domain replay. Worse annealing moves remain explicitly routed to a
  seeded probabilistic stage.
- Duplicating COCO's maintained test functions and data archives would create a
  second benchmark-version owner; the oracle/report boundary is sufficient.
