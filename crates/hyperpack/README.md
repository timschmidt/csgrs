<h1>
  Hyperpack
  <img src="https://raw.githubusercontent.com/timschmidt/csgrs/main/crates/hyperpack/doc/hyperpack.png" alt="Hyperpack logo" width="144" align="right">
</h1>

Exact-aware packing models, heuristic proposals, bounded search, and
authoritative feasibility replay for the Hyper ecosystem.

Hyperpack covers one-dimensional stock cutting, rectangular and convex
irregular sheet packing, cuboid packing, cardinal orientations, multi-bin
assignment, clearances, support/load policies, local search, and bounded exact
search. Algorithms propose coordinates. Replay checks the supplied placements
against the constraints you request. **A feasible subset can omit items.**

This README describes crate version `0.3.0`.

## Primary types

| Type | Role |
| --- | --- |
| `StockBin1`, `StockItem1`, `StockPlacement1` | Exact one-dimensional stock model |
| `SheetBin2`, `SheetItem2`, `SheetPlacement2`, `Rect2` | Fixed-orientation sheet model |
| `OrientedSheetItem2`, `OrientedSheetPlacement2` | Cardinally oriented sheet items |
| `Bin3`, `Item3`, `Placement3`, `AxisBox3` | Exact cuboid model |
| `OrientedItem3`, `OrientedPlacement3`, `Orientation3` | Six cardinal cuboid permutations |
| `BinInstance3`, `MultiBinPlacement3` | Named-bin assignment and cost |
| `IrregularPacking2`, `IrregularSheetItem2` | Convex line-contour sheet packing |
| `FeasibilityStatus`, verification/report types | Feasible, infeasible, or unknown replay evidence |
| `PackingAnalysis3`, `PlacementOrder3` | Reusable demand, grid, lower-bound, and ordering facts |

## Install

Use Rust 1.95 or newer. For the unreleased 0.3.0 API, run the
example from the root of a [CSGRS source checkout](https://github.com/timschmidt/csgrs).
To use this checkout from another project, run
`cargo add hyperpack --path /path/to/csgrs/crates/hyperpack` in that project.

```sh
cargo run -p hyperpack --example basic
```

There are no default features. `dispatch-trace` enables Hyperreal arithmetic
and Hyperlimit predicate instrumentation.

## Quick start

MaxRects places two fixed-orientation rectangles. Check both the
replay status and the list of rejected rectangles.

<!-- quickstart:start -->
```rust
//! Pack two rectangles on a single sheet and verify that both were accepted.

use hyperpack::{
    FeasibilityStatus, ItemId, Real, Rect2, SheetBin2, SheetItem2, maxrects_best_short_side_fit_2d,
};

/// Run the short-side-fit proposal and check its feasibility replay.
fn main() -> hyperpack::PackResult<()> {
    let bin = SheetBin2::new(Rect2::new(Real::from(10), Real::from(10))?);
    let items = vec![
        SheetItem2::new(ItemId::new("a")?, Rect2::new(Real::from(4), Real::from(4))?),
        SheetItem2::new(ItemId::new("b")?, Rect2::new(Real::from(6), Real::from(3))?),
    ];

    let report = maxrects_best_short_side_fit_2d(&bin, &items)?;
    assert_eq!(report.replay.status, FeasibilityStatus::Feasible);
    assert!(report.rejected.is_empty());
    Ok(())
}
```
<!-- quickstart:end -->

For placements supplied by another optimizer, construct `StockPlacement1`,
`SheetPlacement2`, or `Placement3` values and call the corresponding
`verify_packing_*` function directly. For stock and sheet replay read
`report.status`. For fixed cuboids read `report.feasibility.status`.
To require the whole inventory, also check that
`report.objective.unplaced_items` and
`report.objective.duplicate_placements` are both zero.

## Proposal and replay model

```text
bin + items + policy
         │
 analysis / heuristic / local or bounded search
         │
    placement proposal
         │ exact replay
 containment + overlap + accounting + policy
         │
 feasible / infeasible / unknown
```

Check admission before interpreting a status. Packing predicates use
Hyperlimit’s strict policy. A proved zero or negative extent gives
`PackError::NonPositiveDimension`. If strict input classification
cannot establish its sign, `PackError::UndecidedSign` preserves the
required refinement and last predicate stage.

After admission, an unresolved comparison can leave a placement
`Unknown`. Bounds and objective scores cannot establish feasibility.
For irregular sheets an unavailable pair obstacle can also leave
overlap unknown. Obstacle resource failures propagate separately
through `IrregularPackError2::ExactCurve`.

## API guide

### Models and authoritative replay

- `ItemId::new`, `Rect2::new`, and `AxisBox3::new` validate identifiers and
  positive exact dimensions.
- `StockBin1::new`, `StockItem1::new`, and `verify_packing_1d` cover stock
  intervals.
- `SheetBin2::new`, `SheetItem2::new`, and `verify_packing_2d` cover exact
  rectangles.
- `OrientedSheetItem2::new`, `Orientation2::apply`, and
  `verify_oriented_packing_2d` cover cardinal sheet rotations.
- `Bin3`, `Item3`, `Placement3`, and `verify_packing_3d` cover fixed-orientation
  cuboids. `FeasibilityReplay3::replay` checks containment and pairwise
  interior disjointness alone. It can accept two disjoint copies of the
  same item. `verify_packing_3d` marks that assignment infeasible.
- `OrientedItem3::new`, `Orientation3::apply`, and
  `verify_oriented_packing_3d` cover six dimension permutations.
- `BinId::new`, `BinInstance3::new`, and
  `verify_multi_bin_packing_3d` check named-bin assignment, uniqueness, capacity,
  and exact cost.

Declare each inventory id once. Repeating a declaration is an input
error even when its item has no placement.

### Bounds, objectives, clearance, support, and handoffs

- `capacity_bounds_2d`, `capacity_bounds_3d`,
  `pair_incompatibilities_2d`, and `pair_incompatibilities_3d` provide exact
  necessary infeasibility evidence. Bounds, model export, and 3D analysis return
  `PackResult` and require distinct item IDs and certified positive extents.
- `analyze_packing_3d` retains demand classes, dimension/grid facts, initial
  free space, and lower bounds; `order_placements_3d` records deterministic
  order evidence.
- `height_objective_3d` and `compare_objectives_3d` provide exact objective
  values and lexicographic comparisons. An empty or unresolved height scan
  can leave `used_height` absent. An undecidable policy term stops the
  ranking with `ordering: None`.
- `verify_clearance_2d` and `verify_clearance_3d` require a gap at least as
  large as the nonnegative threshold on one axis. Zero permits contact.
  For example, gaps of 3 and 4 along x and y fail a threshold of 5
  even though the diagonal distance is 5. Verify containment separately.
- `verify_support_3d` supports full-base, area-ratio, and footprint-center
  policies. Check `area_complete` before treating `supported_area` as a
  total. An incomplete lower bound can already prove enough support.
  `verify_direct_stack_load_3d` uses caller-supplied `ItemWeight3`
  and `LoadLimit3` evidence.
- `import_domain_items_3d`, `import_domain_bin_3d`, and
  `summarize_domain_handoffs` keep geometry/manufacturing/physics constraints
  explicit.
- `export_no_overlap_model_2d` and `export_no_overlap_model_3d` retain exact
  placement domains, item extents, and pairwise axis-separation disjunctions.
  The extents supply the coefficients of the inequalities. An undecided axis
  can leave the list incomplete in an `Unknown` report.

### Two-dimensional proposals

- Shelf proposals:
  `shelf_next_fit_decreasing_height_2d`,
  `shelf_first_fit_decreasing_height_2d`, and
  `shelf_best_fit_decreasing_height_2d`.
- Skyline proposals: `skyline_bottom_left_2d` and
  `skyline_minimum_waste_2d`.
- MaxRects proposals: best-short-side, best-long-side, best-area,
  bottom-left, and contact-point functions.
- Guillotine proposals: best-area, best-short-side, and best-long-side
  functions.
- `auto_sheet_portfolio_2d` runs a deterministic, budgeted portfolio and
  retains each evaluation and authoritative replay. Both the sheet and cuboid
  portfolios expose `undecided_rankings`, identifying the two algorithms when
  used area or volume could not settle a comparison.

Each `SheetHeuristicReport2` replays the emitted placements and lists omitted
items. Its `undecided_fit_items` identifies omissions with an unresolved
sheet-size or placement test. Trace counters also retain refusals followed by
a later certified placement. Skyline residuals describe strips at the time of
placement and may overlap the final layout.

### Three-dimensional proposals and search

- Cuboid heuristics include first/best fit by volume, maximum side, or footprint
  area; extreme-point; maximal-space; guillotine best-volume; and LAFF.
- `CuboidHeuristicReport3::rejected` lists every item left unplaced.
  `undecided_fit_items` identifies omissions with an undecided fit at a
  visited site. A later certified site can still place an item. The trace
  counts undecided fits, item orderings, site scores and residual partitions
  separately. Feasibility replay checks the emitted placements.
- `auto_cuboid_portfolio_3d` evaluates a deterministic budgeted portfolio.
- `local_search_order_3d`, `tabu_search_order_3d`,
  `multistart_order_3d`, `reinsert_unplaced_order_3d`, and `empty_bins_3d`
  report why search stopped. Each order records omitted items with an undecided
  fit. The report also counts undecided fits, objective comparisons and
  relocation replays across all trials. The local and tabu neighbor limit
  applies separately to each pass. Bin emptying accepts a relocation only
  after the entire resulting assignment replays as feasible.
- `branch_and_bound_one_bin_3d` is a limit-bearing fixed-orientation solver for
  small one-bin instances. It first tries face-induced origins, then branches
  on axis separations when those proposals run out. Both phases share
  `max_nodes`. The capacity check precedes the item limit and can prove
  infeasibility without visiting a node. The limits do not bound scalar
  work, elapsed time or memory.

A feasible result gives `ExactSearchReport3::placements` and its
`incumbent` replay. Use `report.placements.as_deref()` to borrow the
complete layout for `verify_packing_3d`, clearance or a snapshot.
Match by item id. Search order can differ from declaration order.
Reordering the inventory can change the expression tree for a volume
sum. Compare exact values with a certified comparison when needed.

Empty success returns `Some` with an empty vector. Both fields are
absent on proved infeasibility and on `Unknown`. In the latter case
inspect `blocker` for an item limit, node limit or undecided predicate.

### Irregular convex sheets

- `IrregularPacking2::new` owns a stable inventory. Each unordered pair
  retains either an exact Hypercurve translation obstacle (no-fit region)
  or a geometric blocker. Inspect `ready_pair_count()`,
  `blocked_pair_count()` and `pairs()`. A single item has no pair to check.
- `IrregularPacking2::verify` replays sheet containment, pair contact/overlap,
  and accounting.
- `IrregularPacking2::bottom_left` proposes translations from the sheet corner
  and cached no-fit boundaries, then attaches authoritative replay.

Boundary contact is feasible. The current cache accepts simple convex
line-contour items; concave input reports that decomposition is required, and
native curved contours are unsupported on this surface.

### Snapshots

Use `PackingSnapshot::from_text` or `PackingSnapshot::from_binary` to read
a v1 stock, sheet or cuboid fixture. Each variant contains the bin, items and
placements in their original order. Pass them to `verify_packing_1d`,
`verify_packing_2d` or `verify_packing_3d` to check the proposed layout.
This also lets a regression fixture reproduce an invalid placement.

The text writers preserve signed mixed fractions and escape identifier
delimiters. The binary writers return `PackResult<Vec<u8>>` and store raw
UTF-8 identifiers. HPB1 uses 32-bit unsigned prefixes for the field count
and individual byte lengths. Both readers submit structural scalars to
Hyperreal for certificate validation. Scalar work has no total budget.

## Guarantees and boundaries

- Dimensions, positions, lengths, areas, volumes, costs, weights, and bounds
  use `hyperreal::Real`.
- Containment, non-overlap, support, load, and objective decisions use
  strict comparisons. Reports distinguish absent measurements, undecided
  comparisons and proved violations without an epsilon.
- A heuristic replay can prove feasibility, but a good objective does not prove
  global optimality.
- Orientations are limited to cardinal permutations.
- Footprint-center support is geometric and does not infer a physical mass
  distribution.
- Support/load reports omit friction, deformation, dynamics, and transitive
  load propagation.
- Routing, manufacturing-process, and richer physical rules require explicit
  domain handoffs.

## Feature flags

| Feature | Default | Purpose |
| --- | --- | --- |
| `dispatch-trace` | no | Hyperreal arithmetic and Hyperlimit predicate instrumentation |

## Validation and performance

```sh
cargo fmt --all -- --check
cargo test --locked -p hyperpack --all-features
cargo clippy --locked -p hyperpack --all-targets --all-features -- -D warnings
RUSTDOCFLAGS="-D warnings" cargo doc --locked -p hyperpack --no-deps --all-features --document-private-items
cargo check --locked -p hyperpack --benches --all-features
```

See [PERFORMANCE.md](PERFORMANCE.md) for the benchmark workloads
and historical measurements. The [fuzz guide](https://github.com/timschmidt/csgrs/blob/main/crates/hyperpack/fuzz/README.md)
describes the separate source-checkout target.

## References

These sources describe the cutting/packing taxonomy, proposal algorithms,
bounded search, and exact-replay boundary relevant to Hyperpack:

- Yap, C. K. “Towards Exact Geometric Computation.” *Computational Geometry*
  7(1–2), 1997.
  [DOI: 10.1016/0925-7721(95)00040-2](https://doi.org/10.1016/0925-7721(95)00040-2).
- Dyckhoff, H. “A Typology of Cutting and Packing Problems.”
  *European Journal of Operational Research* 44(2), 1990.
  [DOI: 10.1016/0377-2217(90)90350-K](https://doi.org/10.1016/0377-2217(90)90350-K).
- Martello, S., Pisinger, D., and Vigo, D. “The Three-Dimensional Bin Packing
  Problem.” *Operations Research* 48(2), 2000.
  [DOI: 10.1287/opre.48.2.256.12386](https://doi.org/10.1287/opre.48.2.256.12386).
- Lodi, A., Martello, S., and Vigo, D. “Heuristic Algorithms for the
  Three-Dimensional Bin Packing Problem.” *European Journal of Operational
  Research* 141(2), 2002.
  [DOI: 10.1016/S0377-2217(02)00134-0](https://doi.org/10.1016/S0377-2217(02)00134-0).
- Crainic, T. G., Perboli, G., and Tadei, R. “Extreme Point-Based Heuristics
  for Three-Dimensional Bin Packing.” *INFORMS Journal on Computing* 20(3),
  2008. [DOI: 10.1287/ijoc.1070.0250](https://doi.org/10.1287/ijoc.1070.0250).
- Jylänki, J. “A Thousand Ways to Pack the Bin—A Practical Approach to
  Two-Dimensional Rectangle Bin Packing.” 2010.
  [Report](https://trszdev.github.io/maxrects-bssf-global-demo/RectangleBinPack.pdf).
- Iori, M., de Lima, V. L., Martello, S., Miyazawa, F. K., and Monaci, M.
  “Exact Solution Techniques for Two-Dimensional Cutting and Packing.”
  *European Journal of Operational Research* 289(2), 2021.
  [DOI: 10.1016/j.ejor.2020.06.050](https://doi.org/10.1016/j.ejor.2020.06.050).
- Bortfeldt, A., and Wäscher, G. “Constraints in Container Loading—A
  State-of-the-Art Review.” *European Journal of Operational Research* 229(1),
  2013. [DOI: 10.1016/j.ejor.2012.12.006](https://doi.org/10.1016/j.ejor.2012.12.006).
- Glover, F. “Tabu Search—Part I.” *ORSA Journal on Computing* 1(3), 1989.
  [DOI: 10.1287/ijoc.1.3.190](https://doi.org/10.1287/ijoc.1.3.190).
- Wolpert, D. H., and Macready, W. G. “No Free Lunch Theorems for
  Optimization.” *IEEE Transactions on Evolutionary Computation* 1(1), 1997.
  [DOI: 10.1109/4235.585893](https://doi.org/10.1109/4235.585893).
- Hoos, H. H., and Stützle, T. *Stochastic Local Search: Foundations and
  Applications*. Morgan Kaufmann, 2004.
  [Companion site](https://www.cs.ubc.ca/~hoos/SLS-Book/).

## Acknowledgements

Hyperpack builds on
[Hyperreal](https://github.com/timschmidt/csgrs/tree/main/crates/hyperreal) and
[Hypercurve](https://github.com/timschmidt/csgrs/tree/main/crates/hypercurve). Related constraint,
physical, manufacturing, and search semantics remain in Hypersolve,
Hyperphysics, Hyperpath, Hyperdrc, and Hyperevolution. The research cited above
informs algorithms and report boundaries without implying source-code
derivation.

## License and contributing

Licensed under Apache-2.0 as declared in [Cargo.toml](Cargo.toml).

Bug reports should include exact bins/items/placements, policy inputs, enabled
features, and full replay. Before proposing a change, run formatting, the
focused regression, all-feature tests, and strict Clippy.

## Extension protocol

Extensions follow the stack-wide [admission protocol](https://github.com/timschmidt/csgrs/blob/main/docs/admission.md).
It defines the exactness, certainty, boundary, cache, validation, and evidence
requirements shared by the Hyper crates.
