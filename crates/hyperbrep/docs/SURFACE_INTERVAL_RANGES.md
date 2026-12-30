# Native surface interval ranges

Enable `hyperbrep/interval-ranges` to use
`interval_ranges::prepare_rational_bezier_surface_ranges`. The constructor
retains the immutable native `Surface` and prepares one shared coordinate and
Jacobian program. Each `enclose` call consumes a `BoxN<DyadicInterval, 2>`, an
explicit precision, an `ExpressionBudget` and a `DyadicBudget`. The runnable
[surface example](../examples/surface_ranges.rs) evaluates sixteen adjoining
UV cells on the patch `S(u,v) = (u, 2v, uv)`. Each coordinate reaches
its extrema at the lower and upper corners. The example checks these
ranges and both partial vectors `(1, 0, v)` and `(0, 2, u)` before using
each cell's spatial box to exclude a distant cube. These tight ranges
depend on this patch and grid. Other inputs can yield wider enclosures.

## Domain and authority

Preparation requires `SurfaceKind::RationalBezier`. The native constructor
accepts a rectangular net with at least two rows and two columns and one
proved positive weight per control. Columns increase in u and rows in v.
Both degrees may grow subject to the resource limits below. The chart is
the closed unit square.

Preparation checks cancellation before inspecting the carrier. A plane,
cylinder, sphere, cone, torus, extrusion, revolution or NURBS surface
returns `SurfaceRangeError::UnsupportedSurface` with the original kind.
There is no implicit variant of `SurfaceKind` to pass to this API.

The distinction matters after subdivision. For example, represent
`S(u,v) = (u, 2v, uv)` with unit weights as a bilinear Bézier patch and
as a degree-one NURBS patch with knots `[0, 0, 1, 1]` on both axes.
Split both at `u = 1/4`. The right NURBS child keeps `u ∈ [1/4, 1]`.
On the right Bézier child the local parameter `s ∈ [0, 1]` gives
`u = 1/4 + 3s/4`, so the first partial is `(3/4, 0, 3v/4)`.
The [carrier and chart tests](../tests/interval_ranges.rs) check these
bounds and the unsupported NURBS result. Exact coefficients remain
authoritative through supported algebraic splits and affine maps.

The native tensor Bernstein conversion is reused. Hypersolve compiles its
existing bivariate coefficient grids with ordered bindings and one shared
original denominator, then differentiates and certifies the resulting program.
No fitted surface, tessellation or rounded control net replaces the source.
The source's homogeneous-control cache is not populated during preparation:
cold sources use a temporary native carrier, and an existing cache is borrowed.
Shared scalar facts may warm during these exact calculations.

Queries accept a canonical empty Cartesian set or a finite dyadic box contained
in the native UV chart. If either lane is empty, the box is empty even when
the other lane lies outside the chart. For nonempty boxes, strict comparisons
check both corners against the closed parameter intervals.
The returned `SurfaceRangeEnclosure` retains the source, exact parameter box,
three coordinate enclosures, six partial enclosures and original regularity
evidence. `partials()[0]` is the u derivative and `partials()[1]` the v derivative;
each vector is in x,y,z order. Precision chooses an enclosure grid, not a bound
on the final width. Repeated queries can reuse the immutable prepared program
with separate caller-owned budgets, including concurrent queries.

## What the certificate establishes

Successful C1 certification encloses the coordinates and both local partials
throughout the retained parameter set. It does not imply full rank, an injective
chart, trimmed-face membership or valid face/solid topology. Constant and
rank-one patches can therefore have valid C1 range evidence while native normal
construction reports a singular parameter.

`native_bounds` converts outward endpoints exactly to the existing `Aabb` and
returns a wrapper borrowing the range evidence. Empty parameter sets have no
finite box. Projecting an empty report costs one graph work unit and needs
no endpoint slots or arithmetic. A nonempty projection needs six endpoint
slots, ten graph work units and the dyadic work to convert the endpoints.
The native Hyperlimit `ordered_aabb3s_intersect` predicate can use
non-overlap as an exact exclusion; overlap alone does not certify incidence.
The example and corpus consume the certainty receipt rather than a guessed
classification. Touching candidates and exact 2^-80 gaps remain distinct.

The original denominator guard is retained. An interval containing zero refuses
certification and does not prove a pole: dependency overestimation can occur
even with positive native weights. Smaller subboxes can succeed on retry.
Unsupported families, outside-domain inputs, scalar/predicate failures, graph
exhaustion, interval exhaustion and cancellation retain typed diagnostics and
their original error sources. Failed attempts publish no partial success.

## Resources and lifetimes

For U columns, V rows and N=U*V, preparation checks 64*N+2 structural slots and
reserves 32*N*(U*U+V*V+1) conversion units before native conversion. Graph
emission, validation, differentiation, evidence retention and native projection
also charge their supplied budgets. Interval precision/size/work are accounted
separately. Workers must receive explicit allowances; no implicit shared worker
budget is provided.

These are structural reservations, not total CPU or memory bounds. Scalar
refinement, coefficient growth, payload cloning/destruction and total heap
remain exclusions. Cancellation is checked around native conversion and before
publication; it cannot interrupt an ongoing native conversion or scalar call.
An exhausted or cancelled attempt does not become negative geometric evidence
and does not poison a larger-budget retry.

Native caches and shared source identity are checked independently of scalar
cache warming. Complete trace snapshots cover cold/warm native caches, success,
post-conversion exhaustion and pre-cancellation under both policies. On the
bilinear midpoint fixture, the complement of one half reuses the same rational
value. Each evaluation accounts for nine sums, two differences and six
products across word arithmetic and retained results. The first policy
observes one fewer first use after preparation or post-conversion exhaustion
than after baseline or pre-cancellation, for both cold and warm native caches.
Scalar caches can therefore change even when the native cache stays cold.

Cold allocation observations
retain storage after output/source destruction, and repeated fresh-source
queries reach a plateau in the maintained corpus; see the
[measured resource record](../PERFORMANCE.md#native-surface-interval-ranges).

## Evidence and remaining qualification

Focused tests cover asymmetric/ragged coefficient grids, arbitrary-degree
examples, algebraic coefficients and subdivisions, independent exact derivative
expectations, nonuniform weights, denominator overestimation, empty/outside
domains, small budgets, cancellation/retry, precision changes, concurrent
sharing, affine transport, reconstruction and fresh-process native archive
replay. Native bytes and mathematical expectations are checked separately.

An additional scalar oracle exposed a bounded-recognizer limitation: comparing
one fully expanded algebraic partial against its closed form can remain
undecided. The range certificate succeeds; an exact per-node quadratic-field
oracle checks all nine outputs without modifying production normalization or
claiming general scalar-decision closure.

The [completed workload](../benches/surface_ranges.rs) compares independent and
shared preparation with exact analytic extrema, all output evidence, native
exclusion and destruction. Expanded acceptance records 52 focused passes. Full Rust 1.95 release owner
and downstream runs report 2399 and 127 passes across
147 and 28 harness summaries, respectively, with no failures.
These are reported test/doctest results, not a unique coverage denominator.
Strict all-feature/all-target Clippy, strict documentation, the actual example,
disabled-feature checks, WASM library compilation and stable all-target checks
also pass on the fixed implementation revision.

Nine archives are verified. An external consumer builds, runs the unchanged
example and passes strict Clippy using only extracted Hyper archives. The same
archived example completes three sixteen-cell portfolios in WebAssembly with
zero host imports and the default linker stack. This debug Rust test export does
not qualify a public JavaScript binding. A metadata-only followup enables all
features for docs.rs; strict packaged documentation and the rendered API pages
are verified locally. Hosted docs.rs execution is not claimed.

The [existing implementation ledger](IMPLEMENTATION_STATUS.json) and
[interval refactor progress](../../../INTERVAL_REFACTOR_PROGRESS.md) identify
source-specific evidence. Full pre-push workflows, stable runtime suites,
hosted platforms, public bindings and universal algebraic closure remain open.
Local archive qualification is not a published release.
