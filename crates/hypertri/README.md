<h1>
  hypertri
  <img src="./doc/hypertri.png" alt="hypertri logo" width="144" align="right">
</h1>

`hypertri` owns exact-aware triangulation for the Hyper geometry stack. It
provides polygon triangulation, topology-only constrained triangulation,
incremental Delaunay and constrained Delaunay topology, and a small
D-dimensional triangulation data structure and exact Delaunay oracle.

The crate owns straight-edge connectivity decisions. Curved boundaries belong
to Hypercurve, general mesh topology and 3D Booleans belong to Hypermesh, and
solid-model grammar and conversions belong to CSGRS.

## Why exact triangulation?

Triangulators make irreversible local choices: whether a vertex is convex,
whether a point lies inside an ear, whether an edge is legal, or whether a
constraint intersects another segment. A wrong near-collinear or
near-cocircular floating-point classification can invert a triangle, lose a
constraint, or send a repair loop down the wrong branch.

Hypertri keeps those choices on the exact side of the API:

```text
Real points + polygon/constraint facts
                    │
                    ▼
      Hyperlimit orientation, incidence,
       in-circle, and in-sphere predicates
                    │
         ┌──────────┼───────────┐
         ▼          ▼           ▼
      earcut    topology/CDT   D-dimensional TDS
         │          │           │
         └──────────┴───────────┘
                    ▼
       indexed topology + validation
```

Optional `f64` adapters reject non-finite inputs and lift each finite binary
float to its exact represented value before topology is decided.

## Primary types

| Type | Purpose |
| --- | --- |
| `Point2`, `ExactPoint` | Shared Hyperlimit/Hyperlattice exact 2D point used by native triangulators. |
| `PolygonInput` | Owned flat polygon buffer with earcut-compatible hole starts and retained facts. |
| `PolygonInputFacts`, `RingInputFacts` | Policy-independent structural and exact-scalar input facts. |
| `Constraint` | One caller-indexed segment in a planar straight-line graph. |
| `Triangle`, `TriangleIndices` | Indexed triangle and flat earcut-compatible index output. |
| `EarcutReport` | Polygon result plus non-certifying workload diagnostics. |
| `TriangulationContext`, `TriangulationOutcome` | Explicit predicate policy and aggregate certainty for one operation. |
| `cdt::DelaunayTriangulation` | Exact 2D points and Delaunay triangles. |
| `cdt::ConstrainedTriangulation` | Caller constraints, planarized protected edges, exact Steiner points, and triangles. |
| `PointD`, `TriangulationDataStructureD`, `DelaunayComplex` | D-dimensional points, dynamic combinatorial storage, and small exact oracle complex. |
| `Error`, `Result<T>` | Invalid input, unsupported capability, predicate, topology, and validation failures. |

## Quick start

Add hypertri 0.5.0 to a project with `cargo add hypertri`; it requires Rust
1.95 or newer. The examples below are checked in; from the root of a
[CSGRS source checkout](../../readme.md), run:

```sh
cargo run -p hypertri --example basic --no-default-features --features earcut
```

The checked-in example is:

<!-- quickstart:start -->
```rust
//! Triangulate an exact integer triangle through the polygon API.

use hypertri::{Point2, PredicatePolicy, Real, TriangulationContext};

/// Check that Earcut returns one triangle with a certified predicate receipt.
fn main() -> hypertri::Result<()> {
    let points = vec![
        Point2::new(Real::from(0), Real::from(0)),
        Point2::new(Real::from(1), Real::from(0)),
        Point2::new(Real::from(0), Real::from(1)),
    ];

    let context = TriangulationContext::new(PredicatePolicy::APPROXIMATE_512);
    let outcome = hypertri::earcut(&context, &points, &[])?;
    assert_eq!(
        outcome.certainty,
        hypertri::TriangulationCertainty::Certified
    );
    assert_eq!(outcome.value.len(), 3);
    Ok(())
}
```
<!-- quickstart:end -->

The same source is
[`examples/basic.rs`](examples/basic.rs); the test suite compiles it and checks
that it remains identical to this README block.

## API guide

### Describe polygon input

| Task | API |
| --- | --- |
| Construct exact points | `Point2::new` |
| Store vertices, hole offsets, and scheduling facts | `PolygonInput::new` |
| Borrow or consume its buffers | `vertices`, `hole_indices`, `into_parts` |
| Read retained structure | `facts` and `PolygonInputFacts` query methods |
| Interpret hole starts | `polygon::rings_from_hole_indices` |

The exterior ring begins at vertex zero. Each `hole_indices` entry is the
start of a hole in the same flat point buffer.

### Triangulate polygons (`earcut`)

Ear clipping uses a triangle AABB only as a certified rejection filter. An
undecided box proceeds to the final triangle predicate, and the filter does
not consume approximate evidence. The final topology decisions still require
admissible evidence under the selected policy.

| Task | API |
| --- | --- |
| Return flat indices and certainty | `earcut` |
| Include diagnostics and certainty | `earcut_report` |
| Validate one simple ring and retain its winding | `triangulate_simple_ring` |
| The same, fanning around a chosen ring vertex | `triangulate_simple_ring_around` |

The result contains three indices per triangle. Diagnostics count ear
candidates, containment tests, crossing repairs and splits.
`emitted_triangles` counts triangles before subdivision at collinear input
sites, so the returned mesh can contain more triangles. On a self-crossing
walk, a certified receipt covers the predicate decisions used by Earcut.
Use `triangulate_simple_ring` when the input must be a simple boundary.

All four entry points return `Error::ReservationFailed` if Earcut cannot
reserve its polygon, triangle or incidence buffers. The error identifies
the operation and retains the collection's `TryReserveError`. The caller
can retry with the same input. This covers Earcut's own storage. Scalar
arithmetic and predicate evaluation can still allocate independently.

`triangulate_simple_ring` returns `SimpleRingTriangulation`: indices oriented
with the input boundary and its nonzero signed-area winding. It accepts a
repeated closing point and forward collinear boundary vertices. Crossings,
self-touching, backtracking and other repeated coordinates return typed
`InvalidInput`; unresolved validation remains `PredicateUndecided`. It shares
the earcut implementation and aggregates validation and triangulation certainty.
Its edge-pair validation takes quadratic work; total work, heap bytes and
cancellation are not internally bounded. After checking ring lengths and hole starts, general
`earcut` returns no triangles for a hole-free exterior that collapses during
normalization or has zero signed area. A hole on such an exterior returns
`InvalidInput`. A self-crossing exterior can also have zero signed area.

`triangulate_simple_ring_around` validates the same rings and keeps as many
triangles as possible at one ring vertex: it clips the two ears beside that
vertex first and other ears only when neither is valid, so the result fans
around the vertex across everything it sees. The result depends on the cyclic
ring, its direction and the chosen vertex, not on where the ring starts. A
caller that retriangulates pieces of one surface can choose the vertex
consistently, for example the oldest, so long fan edges collect in one place.
Clipping takes cubic work in the ring length at worst.

Every predicate-bearing operation takes a [`TriangulationContext`] selecting
either `PredicatePolicy::STRICT` or `PredicatePolicy::APPROXIMATE_512`.
Successful operations return a [`TriangulationOutcome`]. Its `certainty` is
`Certified` unless at least one decision consumed the policy-authorized
terminal approximation at precision exponent -512. If a required decision
remains unresolved, `Error::PredicateUndecided` records its name and any
available Hyperlimit refinement request. An approximate zero can still
prevent construction of a unique line intersection.

### Build 2D Delaunay topology (`cdt`)

| Task | API |
| --- | --- |
| Preserve caller-order insertion | `cdt::delaunay` |
| Use deterministic spatial insertion | `cdt::delaunay_spatial` |
| Recover constraints | `cdt::constrained_delaunay` |
| Preserve a complete constrained convex-hull topology without Delaunay quality work | `cdt::constrained_triangulation_convex_hull` |
| Inspect a Delaunay result | `points`, `triangles`, `into_parts` |
| Inspect constrained output | `points`, `constraints`, `constraint_edges`, `triangles`, `into_parts_with_constraint_edges` |
| Audit topology | `validate`, `validate_unconstrained_edges_are_delaunay` |

Constraint planarization may append exact Steiner vertices. `constraints()`
retains caller input; `constraint_edges()` returns the protected subsegments
actually present in the triangulation. With `earcut` enabled,
`constrained_delaunay` treats one enclosing constraint cycle and disjoint hole
cycles as a polygon. Interior sites participate in the triangulation. Sites in
holes or outside the polygon remain in the point table. Unprotected shared
edges satisfy local Delaunay legality under the returned certainty. Use
`constrained_delaunay_convex_hull` for a planarized graph when both sides of
every cycle must remain triangulated.

`constrained_triangulation_convex_hull` chooses admissible diagonals in endpoint-pair
order using exact orientation and incidence predicates. Identical protected cells
with the same points and relative vertex order receive identical triangle sets,
including cells with collinear boundary vertices. This corrects an earlier
single-flip local-minimum rule: affected outputs can have different diagonals and
triangle ordering while retaining their exact points, protected edges and represented
regions. Consumers that store deterministic artifacts should regenerate those
artifacts for this triangulation change. No Delaunay quality claim is implied.

`delaunay_spatial` retains caller indices but can select another valid diagonal
on cocircular input because the Delaunay triangulation is not unique.

### Select a polygon algorithm at runtime (`runtime-select`)

| Task | API |
| --- | --- |
| Configure | `TriangulationOptions`, `PolygonTriangulationAlgorithm`, `QualityPolicy` |
| Triangulate an owned input | `triangulate_polygon` |
| Retain selection evidence | `triangulate_polygon_with_report` |
| Use borrowed buffers | `runtime::triangulate_polygon_points` |

Enable `earcut`, `cdt` or both alongside `runtime-select`. Without either
algorithm, all three calls return `Error::UnsupportedFeature` before checking
the rings. With one algorithm, `Auto` uses it for either quality preference.

With both algorithms, `Auto` defaults to ear clipping. `PreferDelaunay` selects
CDT unless an owned input reports a zero-length edge or an edge whose zero
status is unknown. In those cases `Auto` chooses ear clipping. Borrowed
buffers skip this check. An explicit choice overrides the preference.
A successful call returns original vertex indices and the certainty of
the predicates consumed. The report distinguishes the algorithm used
from the requested preference.

The runtime CDT accepts one simple exterior with disjoint interior holes.
It retains the material triangles from the constrained hull, including when
`earcut` is disabled. An explicit closing point may repeat the ring’s first
point. Crossing or touching boundaries are rejected.

### Work in D dimensions (`nd`)

| Task | API |
| --- | --- |
| Construct points and simplexes | `PointD::new`, `Simplex::new` |
| Enumerate all passing simplices | `nd::delaunay_complex` |
| Store unchecked sites and cells | `DelaunayComplex::from_parts` |
| Inspect and validate | `points`, `cells`, `validate` |
| Create mutable storage | `TriangulationDataStructureD::new`, `add_finite_vertex`, `add_infinite_vertex`, `add_cell` |
| Inspect stable handles | `vertex`, `cell`, `facet`, `facet_key`, `vertices`, `cells` |
| Validate the TDS | combinatorial, manifold, and geometric `validate_*` methods and reports |
| Check and wrap combinatorial storage | `TriangulationD::new` |
| Analyze insertion | `insert_point_oracle`, `DelaunayInsertionReportD` |
| Analyze/apply flips | `validate_bistellar_flip`, `flip_oracle`, `BistellarFlipD` and report types |

Use the exhaustive builder for small inputs. It visits every subset of
`d + 1` distinct sites and keeps each affinely independent simplex whose
open sphere is empty under the chosen policy. Cospherical sites can yield
overlapping cells. Validating a supplied list checks its cells individually.
A passing list may still omit cells or repeat them.

`TriangulationD::new` checks table structure and supplied neighbor links.
On `tds()`, use `validate_manifold` for local finite-facet incidence and
`validate_geometric` for finite-cell orientation and empty spheres. Keep
the certainty from each geometric operation. Neither check proves global
coverage.

### Use finite-float adapters (`f64-interop`)

Combine `f64-interop` with `earcut` for `f64::earcut` and with `cdt` for
`f64::delaunay`, `f64::delaunay_spatial` and `f64::constrained_delaunay`.
Without either algorithm the module is empty. The adapters reject
non-finite coordinates and lift finite pairs to their exact binary values
before deciding topology. For example, `0.1_f64` is exactly
`3602879701896397 / 36028797018963968`. For one tenth, construct
the coordinate with `Rational::fraction(1, 10)` and use the exact API.

The adapters check finiteness before reserving the exact site table.
The constrained adapter also checks the endpoint indices first.
Delaunay builders take ownership of the lifted sites. Exact intersections
can extend the table, so use the returned sites when reading faces.

The checked planar builders and validators report refused storage for
site tables, hull construction, insertion, constraint recovery, edge
legalization and runtime CDT polygon buffers. `Error::ReservationFailed`
names the operation and retains the collection error. No partial mesh
escapes. Retry with the original input. A hull retry only addresses
missing geometric coverage. Scalar arithmetic and unchecked record
construction can still allocate independently.
The policy controls predicate decisions and sets no total memory limit.

### Predicate ownership

Hypertri's predicate adapters and operation-local evaluator are private so every
topology path uses the selected policy and contributes to one aggregate
certainty result. Applications call a triangulator; Hyperlimit remains the
public predicate layer.

## Features

| Feature | Default | Effect |
| --- | --- | --- |
| `earcut` | no | Enables exact polygon triangulation. |
| `cdt` | no | Enables 2D Delaunay and constrained Delaunay triangulation. |
| `nd` | no | Enables D-dimensional TDS, validation, insertion, flip, and exact oracle APIs. |
| `all-algorithms` | no | Enables `earcut`, `cdt`, and `nd`. |
| `runtime-select` | no | Enables runtime polygon algorithm selection. |
| `f64-interop` | no | Enables finite-`f64` boundary adapters. |
| `serde` | no | Serializes public exact topology records; retained facts are rebuilt when required. |
| `dispatch-trace` | no | Records Hyperlimit/Hyperreal predicate-dispatch paths for tests and benchmarks. |

Hypertri has no default features. Enable only the algorithm families your
application uses.

## Guarantees and boundaries

- Native topology decisions use `Real` coordinates and Hyperlimit predicates.
- Primitive floats are accepted only by the explicit `f64` adapter module.
- Validation methods check index, orientation, constraint, manifold, and local
  Delaunay invariants appropriate to each result type.
- Retained input facts are policy-independent. They and diagnostics guide work
  but do not replace exact predicates.
- Duplicate points, invalid ring/constraint indices, and unsupported
  configurations return typed errors.
- Curves must be segmented or otherwise converted by their owning crate before
  entering straight-edge triangulation.
- Hypertri returns connectivity; mesh ownership, Boolean classification, and
  solid grammar belong to higher layers.

## Common workflows

From `crates/hypertri/`, the checked-in examples cover each algorithm family:

```sh
cargo run --example basic --features earcut
cargo run --example cdt --features cdt
cargo run --example nd --features nd
```

The browser demonstration is deployed at
<https://timschmidt.github.io/csgrs/hypertri/> and its source lives in
[`examples/hypertri_ui`](examples/hypertri_ui).

## Verification and profiling

The representation gate inventories all 22 optimized finite `Real`
certificate classes, confirms all eight public structural kinds, exercises
every ordered 22-by-22 translation pair, and runs every class through the
earcut, Delaunay, spatial Delaunay, CDT, topology-only CDT, D-dimensional, and
runtime-selection surfaces. It repeats that suite under both Hyperreal cache
layouts and their combination:

```sh
scripts/representation_coverage.sh
```

Production executable-line coverage is measured across the minimal build,
both single-algorithm runtime builds, all features, examples, and benchmark
fixtures. The script rejects coverage below 95% and writes annotated text and
HTML reports under `target/coverage`:

```sh
scripts/coverage.sh
```

The fuzz corpus covers the same finite classes plus variable-depth opaque
expression DAGs. The allocation profiler measures five operations per scalar
recipe. Each row begins after fixture setup and one warm-up and includes
dropping every measured result. The live-byte columns give peak growth and signed
net change in requested heap bytes relative to the start of that row. Later
cache activity contributes to both figures. The terminal-call count records how
many measured results consumed approximate evidence.

```sh
cargo check --manifest-path fuzz/Cargo.toml --bins
cargo +nightly fuzz run hyperreal_representations --fuzz-dir fuzz
scripts/allocation_profile.sh
cargo bench --bench representations --features all-algorithms,runtime-select
cargo bench --bench competitive --features all-algorithms,f64-interop
```

## Further documentation

[`PERFORMANCE.md`](PERFORMANCE.md) records benchmark methodology and retained
optimization evidence. [`benchmarks.md`](benchmarks.md) explains how to
isolate Hypertri’s Criterion results and refresh the catalog. The
`write_benchmarks_md` example reads stored estimates without rerunning
measurements. It can replace the timing tables with an inventory when no
estimates are available.

Build and open the public API reference with all features enabled.

```sh
cargo doc --open --all-features
```

## References

- Amenta, Nina, Sunghee Choi, and Günter Rote. “Incremental Constructions con
  BRIO.” *SoCG 2003*, pp. 211–219.
  [doi:10.1145/777792.777824](https://doi.org/10.1145/777792.777824).
- Boissonnat, Jean-Daniel, et al. “Triangulations in CGAL.”
  *Computational Geometry*, vol. 22, 2002, pp. 5–19.
  [doi:10.1016/S0925-7721(01)00054-2](https://doi.org/10.1016/S0925-7721%2801%2900054-2).
- Bowyer, Adrian. “Computing Dirichlet Tessellations.” *The Computer
  Journal*, vol. 24, no. 2, 1981, pp. 162–166.
  [doi:10.1093/comjnl/24.2.162](https://doi.org/10.1093/comjnl/24.2.162).
- Lee, Der-Tsai, and Arthur K. Lin. “Generalized Delaunay Triangulation for
  Planar Graphs.” *Discrete & Computational Geometry*, vol. 1, 1986,
  pp. 201–217. [doi:10.1007/BF02187695](https://doi.org/10.1007/BF02187695).
- Meisters, Gary H. “Polygons Have Ears.” *The American Mathematical Monthly*,
  vol. 82, no. 6, 1975, pp. 648–651.
  [doi:10.2307/2319703](https://doi.org/10.2307/2319703).
- Pachner, Udo. “P.L. Homeomorphic Manifolds Are Equivalent by Elementary
  Shellings.” *European Journal of Combinatorics*, vol. 12, no. 2, 1991,
  pp. 129–145.
  [doi:10.1016/S0195-6698(13)80080-7](https://doi.org/10.1016/S0195-6698%2813%2980080-7).
- Shewchuk, Jonathan Richard, and Brielin C. Brown. “Fast Segment Insertion and
  Incremental Construction of Constrained Delaunay Triangulations.”
  *Computational Geometry*, vol. 48, no. 8, 2015, pp. 554–574.
  [doi:10.1016/j.comgeo.2015.04.006](https://doi.org/10.1016/j.comgeo.2015.04.006).
- Shewchuk, Jonathan Richard. “Adaptive Precision Floating-Point Arithmetic
  and Fast Robust Geometric Predicates.” *Discrete & Computational Geometry*,
  vol. 18, 1997, pp. 305–363.
  [doi:10.1007/PL00009321](https://doi.org/10.1007/PL00009321).
- Watson, David F. “Computing the n-Dimensional Delaunay Tessellation with
  Application to Voronoi Polytopes.” *The Computer Journal*, vol. 24, no. 2,
  1981, pp. 167–172.
  [doi:10.1093/comjnl/24.2.167](https://doi.org/10.1093/comjnl/24.2.167).
- Yap, Chee K. “Towards Exact Geometric Computation.” *Computational
  Geometry*, vol. 7, 1997, pp. 3–23.
  [doi:10.1016/0925-7721(95)00040-2](https://doi.org/10.1016/0925-7721%2895%2900040-2).

Meisters motivates ear clipping; Bowyer, Watson, Lee, Lin, Amenta, Choi, and
Rote cover the Delaunay/CDT construction families; Pachner motivates bistellar
rewrites; Shewchuk, Brown, and Yap establish robust and exact decision
boundaries.

## Acknowledgements

Hypertri is developed by Timothy Schmidt. Its exact earcut-style algorithm
follows the topology of
[Mapbox Earcut](https://github.com/mapbox/earcut), with numeric decisions
replaced by Hyperlimit predicates. [`earcutr`](https://github.com/frewsxcv/earcutr)
is used only as a development-time differential oracle. The project also
compares behavior and design with [Spade](https://github.com/Stoeoef/spade)
and CGAL's triangulation packages; those projects are not production
dependencies.

## License and contributing

Hypertri is available under either the [MIT License](LICENSE) or the
[Apache License 2.0](LICENSE-APACHE), as declared in [`Cargo.toml`](Cargo.toml).

Changes should preserve exact predicate decisions and validation coverage.
Before submitting a change, run:

```sh
cargo fmt --all -- --check
cargo test --all-targets --all-features --locked
scripts/representation_coverage.sh
scripts/coverage.sh
cargo check --manifest-path fuzz/Cargo.toml --bins --locked
cargo clippy --all-targets --all-features --locked -- -D warnings
RUSTDOCFLAGS="-D warnings" cargo doc --no-deps --all-features --locked
```

## Extension protocol

Extensions follow the stack-wide [admission protocol](../../docs/admission.md).
It defines the exactness, certainty, boundary, cache, validation, and evidence
requirements shared by the Hyper crates.
