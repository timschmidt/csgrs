<h1>
  Hyperpath
  <img src="https://raw.githubusercontent.com/timschmidt/csgrs/main/crates/hyperpath/doc/hyperpath.png" alt="Raccoon holding a drawing of toolpaths and circuit traces" width="144" align="right">
</h1>

Exact-aware path, routing, PCB, and CAM carriers for the Hyper ecosystem.

Hyperpath records line, arc, Bézier, offset, tangent, swept-volume, toolpath,
board-routing, source-grid, and solver-handoff evidence. It owns path-domain
semantics while delegating scalars to Hyperreal, exact predicates to
Hyperlimit, and generic equation certification to Hypersolve.

It is not a complete autorouter or freeform CAM kernel. Candidate generation,
imported coordinates, clearance checks, manufacturing policy, and
certification remain separate and inspectable.

This README describes crate version `0.3.0`.

## Primary types

| Type | Role |
| --- | --- |
| `LinePathSegment`, `CircularArc`, `ExplicitCircularArc` | Exact line and circular-arc paths |
| `QuadraticBezier`, `CubicBezier`, `HigherOrderBezier`, `RationalQuadraticBezier` | Exact-aware smooth path carriers |
| `SweptLineSegment`, `PcbTrace` | Width-bearing path and PCB trace |
| `PcbBoardOutline`, pad and via types | Board geometry and fabrication intent |
| `RectangularPocket`, `RectangularRegion` | Checked pocket bounds and caller-ordered corners for scalar replay |
| `TangentSpan`, `G1ChainCertificationReport` | Tangency and continuity evidence |
| `AffineSpanAxisProjection`, `PlannedAxisProjectedMotionLimits` | Exact dense-axis velocity/acceleration/jerk projection plus bottleneck replay |
| `LookaheadFeedPlanningLimits`, `PlannedLookaheadFeedSchedule` | Exact forward/reverse speed-node planning plus replay |
| `PlannedJerkFeasibleLookaheadSchedule` | Component-local exact jerk refinement plus final node/transition replay |
| `PlannedMonotonicJerkTransition` | Exact two-phase nonzero-boundary feed transition plus independent replay |
| `SpecctraRoute`, `SpecctraGridRouteRecords` | In-memory and fixed-grid route exchange |
| `PcbConstraintSet`, `ToolpathConstraintSet` | Domain-owned Hypersolve residual collections |

## Install

Hyperpath 0.3.0 requires Rust 1.95 or newer. For the quick start, add
`hyperpath`, `hyperlimit` and `hyperreal` as direct dependencies.
The package includes the schedule example. Run both examples
from a [CSGRS source checkout](https://github.com/timschmidt/csgrs).

```sh
cargo run -p hyperpath --example basic
```

There are no default features. `dispatch-trace` enables exact-predicate
instrumentation in Hyperlimit and Hyperreal.

## Quick start

This checked example offsets an axis-aligned centerline, creates its swept
width, and assigns it to a PCB net and layer.

<!-- quickstart:start -->
```rust
//! Construct a PCB trace from an exact horizontal segment and check its left offset.

use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    LinePathSegment, NetId, OffsetSide, PcbTrace, SweptLineSegment, TraceLayer,
    offset_axis_aligned_segment,
};
use hyperreal::Real;

/// Offset the original centerline by two units, then sweep the original at full
/// width one on layer zero. Propagate any segment, offset or width failure.
fn main() -> Result<(), String> {
    let centerline = LinePathSegment::new(
        Point2::new(Real::from(0), Real::from(0)),
        Point2::new(Real::from(10), Real::from(0)),
        PredicatePolicy::STRICT,
    )
    .map_err(|error| format!("segment construction failed: {error:?}"))?;
    let offset = offset_axis_aligned_segment(
        &centerline,
        Real::from(2),
        OffsetSide::Left,
        PredicatePolicy::STRICT,
    )
    .map_err(|error| format!("offset failed: {error:?}"))?;
    assert_eq!(offset.segment.start(), &Point2::new(0.into(), 2.into()));

    let swept = SweptLineSegment::new(centerline, Real::from(1), PredicatePolicy::STRICT)
        .map_err(|error| format!("wire sweep failed: {error:?}"))?;
    let _trace = PcbTrace::new(NetId(1), TraceLayer(0), swept, PredicatePolicy::STRICT);
    Ok(())
}
```
<!-- quickstart:end -->

The lookahead example plans two straight spans. The shorter second span
limits the join feed so the route can stop at its endpoint. It replays a
faster schedule and identifies the failing span.

```sh
cargo run -p hyperpath --example certified_schedule
```

## Ownership and workflow

```text
source grid / exact points
            │
       path primitives
            │
 candidate arrangement / offset / route / toolpath
            │
 domain clearance + tangency + manufacturing reports
            │
 certified handoff or explicit blocker
```

Construction functions return completed domain values or reports immediately;
there is no public prepared-object lifecycle. Specctra fixed-grid records keep
their source-grid units and denominator; the exact path values lowered from
them carry no import provenance.

## API guide

### Path primitives and evaluation

- `LinePathSegment::{new, start, end, facts, bounds_min, bounds_max,
  length_squared, euclidean_length, axis_length, start_tangent, end_tangent,
  compare_points_along}` covers directed straight paths. Use `same_endpoints`
  to compare the endpoints in either direction. Check its certainty before
  treating a match as proof. An approximate tie can hide distinct sites.
- `CircularArc` starts and ends on cardinal rays. For authored endpoints,
  use `ExplicitCircularArc` and check `facts().has_certified_endpoints()`
  before relying on the selected sweep. Supporting-circle relations use
  the centers and radii alone. Internal tangency requires proof that
  the circles are distinct.
- `BezierParameter::new` accepts a fraction in `[0, 1]` with positive
  denominator. The accessors retain the supplied pair. Use `to_real()`
  to compare values such as 1/2 and 2/4.
  `QuadraticBezier`, `CubicBezier`, `HigherOrderBezier`, and
  `RationalQuadraticBezier` expose construction, facts, evaluation,
  derivative, and squared speed. `HigherOrderBezier` accepts only quartic
  and quintic spans. A rational quadratic requires a certified
  nonnegative middle weight. Zero removes the middle control's influence.
- `SweptLineSegment::{new, centerline, width, facts, axis_centerline_length}`
  adds exact width to a line centerline.

### Arrangement, intersection, offset, and continuity

- `arrange_line_segments`, `arrange_explicit_arcs`, and
  `arrange_line_segments_with_explicit_arcs` produce retained event,
  breakpoint, fragment, half-edge, and cell-graph reports. For explicit
  arcs, membership and length can resolve a missing structural turn sign.
  These three schedulers require signed area decisions for face walks.
  A failed split reports the source and constructor error
  when segment bounds or an arc cannot be reconstructed.
- Line/Bézier intersection functions cover quadratic, cubic, and rational
  quadratic carriers, including axis-aligned specialized routes and algebraic
  breakpoint evidence. For genuine cubic equations inspect
  `algebraic_support_status`. A represented root can retain a visit
  without producing a native split. For instance, the segment from
  (0, −3/8) to (1, 5/8) meets (t, t³) at 1/2 and (√13 − 1)/4
  on the unit interval. Only the rational visit splits the cubic in
  this case. Check the intersection class and graph successors before
  using any face walks. For an axial overlap check each inverse
  boundary’s `status`. Only `Represented` supplies isolated visits.
  `NoRealRoots` excludes a boundary value. `IdenticallyZero` means
  the entire parameter domain maps to it. An unresolved or rejected
  equation supplies no cuts. At symbolic cuts a polynomial quadratic
  retains any coordinate shared structurally by all three controls.
  A conic with exact rational middle weight one uses the same rule
  and keeps unit homogeneous weights through subdivision. This lets
  the cell graph recognize horizontal and vertical departures.
- Mixed arrangement entry points combine lines with quadratic, rational
  quadratic, cubic, or all supported Bézier families. Two ordered
  contacts on one line inherit its coordinate orders even when a
  direct comparison cannot resolve a small displacement. The graph
  can reuse these orders to place a line ray in its angular half-plane.
  A matching chord proves endpoint bounds. Curve envelopes also account for
  interior extrema. For complete subdivisions of simple, nested or
  disjoint loops, inspect `loop_roles`
  for containment depth and blockers. A horizontal Bézier edge contributes
  no crossings. The witness must still clear its full image, including
  any part that turns back.
- `offset_axis_aligned_segment`, `offset_cardinal_arc`,
  `offset_explicit_arc`, and the `offset_*_bezier_sample` functions return
  local candidates. At zero distance an admitted line or arc retains
  its source facts. A point segment has no normal for a positive step.
  A Bézier sample retains its source point, velocity
  and oriented normal. Check `sample.offset_point` for the displaced
  point or a scalar error. Zero distance preserves a stationary point.
  A positive distance requires a provably nonzero velocity. Joining and
  trimming a complete offset contour remain separate operations.
- `classify_tangent_alignment`, `classify_tangent_join`,
  `classify_tangent_chain`, and `certify_g1_chain` report direction and G1
  evidence. Either component can prove that a tangent is nonzero when
  its squared norm is unresolved. A join can still be unknown if the
  endpoint, parallelism or direction test is inconclusive.
- `CubicPythagoreanHodograph` and `QuinticPythagoreanHodograph`
  integrate polynomial speed. Positive total length allows isolated
  zero speed. For example, the cubic generator with real part
  `2t - 1` and imaginary part zero gives speed `(2t - 1)^2`.
  The midpoint has length 1/6 from the start and zero speed.
  Inverse-length replay can verify this parameter even though the
  usual unit-normal formula divides by zero there.
  Check `all_satisfied()` on the returned report. A proposed parameter
  needs one proved length equality. A quintic G1 join needs nonzero
  endpoint directions and eight proved coordinate and orientation
  constraints. This checks the two joins only. Inspect `certification`
  to distinguish a contradicted constraint from an unresolved one.

### PCB geometry and rules

- `PcbTrace::new`, trace facts, `NetId`, and `TraceLayer` model routed copper.
- Board outlines include rectangular, orthogonal, convex, obround, and circular
  carriers. Pad types include rectangular, cardinal rectangular, oriented
  rectangular, rounded rectangular, orthogonal, convex, obround, and circular
  geometry.
- Disk radii, capsule diameters and wire widths require a certified sign.
  Match `DimensionError::Negative` for an invalid size and
  `DimensionError::Unresolved { needed, stage }` for a missing proof.
  Zero radius gives a point board. Zero capsule diameter retains the spine.
- Rectangular pad constructors report `RectPadError::Invalid` for a
  disproved constraint and `RectPadError::Unresolved` for a missing proof.
  Check the named local dimension, corner fit or unit direction before
  retrying. The unresolved case preserves the requested refinement and stage.
- For polygonal, oriented and obround pads, a proved contact settles the
  no-short check even if another candidate is unresolved. When distances
  cannot be ordered, the individual spacing comparisons may still suffice.
- `check_trace_clearance`, trace-to-pad, trace-to-board, pad-to-board, and
  drill-to-board functions return `ClearanceStatus` plus exact evidence.
- `PcbViaStack` retains drill intent and layer span.
  `certify_via_fabrication_policy` and the via annular-ring, aspect-ratio,
  drill-policy, layer-span, transition, and acceptance reports keep fabrication
  checks distinct.
- For straight traces, `check_trace_clearance` exempts same-net pairs
  and pairs on different layers. `NotApplicable` says nothing about their
  geometric separation. For different nets on the same layer, copper
  contact, including tangency, violates the no-short rule
  (`NoShortViolation`). A strictly positive gap equal to the requested
  clearance passes. `Unknown` means the check could not decide. Use a
  nonnegative clearance and check fabrication requirements separately.
- Straight traces at any angle use closed-segment distance for circular
  pads, via lands and drills. On an orthogonal board, endpoints may touch
  the boundary at zero width and zero clearance. The open segment between
  distinct endpoints must stay strictly inside, even at a notch vertex.
- Circular and obround boards require a nonnegative radius after allowing
  for copper and clearance. Exceeding its squared limit proves a violation
  even when the remaining radius has unresolved sign. For an obround
  board, a center inside an end disk fits even if its closest spine
  point is unknown. The supporting line or spine bounds can also prove
  that the center lies too far away. A point on the edge of the strip
  still needs proof that it fits within the finite capsule.

### CAM and additive planning

- `RectangularPocket::new` accepts closed bounds, including zero width or
  height. A proved reversal on either axis rejects the rectangle.
  `RectangularRegion::new` stores the two corners as supplied. Check
  both axes before using its area expression. Reversing both axes
  still gives a positive product for a rectangle with nonzero extents.
- `rectangular_pocket_rings` and `rectangular_pocket_link_graph` build offset
  rings and links with explicit stop/error status.
- `rectangular_beads` and `rectangular_serpentine_infill_graph` build supported
  additive bead and infill plans.
- `rectangular_support_footprint` reports support coverage.
- `intersect_rectangular_regions` and `subtract_rectangular_region` provide
  exact set-algebra reports. `rectangular_rest_material_graph` retains
  read-only cuts and area certificates. Use `stages()` for the history and
  `remaining()` for the final positive-area cover.

Freeform curved pocket trimming is not inferred from these rectangular APIs.

### Routing and timing

- `length_match_problem` and `certify_length_extension` define and replay a
  length extension.
- `single_detour_meander`, `multi_detour_meander`,
  `alternating_detour_meander`, `nonuniform_detour_meander`,
  `obstacle_aware_detour_meander`, and `keepout_aware_detour_meander` build
  exact structured candidates.
- Placement classifiers report both sides of each window. Contact with
  a closed keepout blocks that side, including tangency. The router can
  emit a proved-clear preferred side even when the opposite side is
  undecided. It switches sides only after proving the preferred side
  blocked and the alternative clear. Check copper width and spacing
  separately from centerline placement.
- `certify_differential_pair_skew`, `certify_constant_feed_time`, and
  `certify_acceleration_limited_feed_time` cover common route/toolpath checks.
- Path-wide feed APIs certify constant, acceleration-limited, symmetric
  jerk-limited, and corner-lookahead schedules with per-join evidence.
  `plan_axis_projected_motion_limits` converts exact constant `|dq_i/ds|`
  values for any number of dense axes and affine spans into route-wide scalar
  velocity, acceleration, and jerk limits. Every span/axis inequality and the
  three selected bottleneck equalities replay through Hypersolve. A tighter
  bound can settle two otherwise unordered limits. Ties require certified
  equality and retain the first span and axis in traversal order. Curved or
  nonlinear kinematics require their higher-derivative terms to be certified
  separately and cannot claim this affine result.
  `plan_lookahead_feed_schedule` applies exact squared-speed forward/reverse
  reachability, caller node ceilings, tangent class, and retained corner radius,
  then independently replays the proposal through Hypersolve. A zero radius at
  a true corner permits only zero feed; an exact G1 join can remain moving, a
  reversal always stops, and callers can impose a stop at any join with a zero
  feed ceiling. A geometric cap can settle a join even if the caller and
  machine caps cannot be ordered against each other.
- Projection, corner and tangent reports retain the expected number of
  rows. Their verdicts reject missing or extra records. Run the original
  classifier or solver again after changing inputs or editing values.
- `certify_jerk_ramp_feed_schedule` checks one constant-jerk proposal per
  route element. `certify_multi_phase_jerk_ramp_feed_schedule` also checks
  the phase length sum and the feed and acceleration at each internal
  boundary. Check continuity between route elements separately. Inspect
  the aggregate verdict before using a returned schedule.
- `plan_monotonic_jerk_transition` constructs a conservative two-phase
  constant-jerk profile across one retained element when at least one boundary
  feed is positive. Feed changes monotonically, endpoint acceleration is zero,
  and the general multi-phase Hypersolve replay must accept the candidate.
  Rest-to-rest motion remains a separate peak-feed policy.
- `plan_jerk_feasible_lookahead_schedule` partitions the acceleration-only
  result at exact zero nodes, then uniformly divides each positive component by
  two until every adjacent monotonic transition independently certifies. The
  caller bounds those refinements separately for each component. A refused
  schedule buffer returns a storage error immediately. The plan preserves
  each stop and relative feed inside a component. A span with two stopped
  endpoints still needs a rest-to-rest profile.

Use the aggregate verdict on the whole report. For example, two individually
valid phases can still disagree on the feed at their shared endpoint.
`first_unsatisfied_phase()` locates a missing, extra or failed phase.
The element's `all_satisfied()` also checks the length sum and continuity.

Verdicts inspect stored evidence. They can detect a missing join between
retained spans, but cannot recover the original route from an edited report
or authenticate changed numbers. After changing inputs or evidence, rerun
the planner or certifier with the original geometry and intended limits.

### Specctra and solver handoffs

- Fixed-grid constructors, serializers, parsers, and import functions cover
  Specctra traces, vias, arc wires, keepouts, and route rules.
- `SpecctraRoute::{new, with_vias, with_vias_and_arcs, with_curves,
  from_records, from_trace_and_via_records,
  from_trace_via_and_arc_records}` retains traces, exact arcs, and cubic
  Béziers.
- Construct arc and cubic widths with `WireWidth::new(diameter, policy)`.
  Borrow the exact diameter with `value()` or consume the width with
  `sweep(line)` for a straight segment. Zero retains the bare centerline.
- Keep the result of `parse_specctra_grid_route_records` for net and layer
  aliases, integer coordinates, grid denominators, keepouts and rules.
  `import_specctra_text_route` returns traces, vias and circular arcs
  with numeric identifiers and exact coordinates. It validates keepout
  geometry but does not check the route against keepouts or apply rules.
- When a wire or via fails admission, inspect `Width(DimensionError)` or
  `Via(ViaError)` on the import or parse error. A via checks the layer
  order first, then the copper land and finally the drill. Zero is a
  valid diameter. `PcbViaStack::classify_layer_transition` checks layer
  indices and classifies the span. Check drill clearance on a rectangular
  board with `check_via_drill_board_clearance`, copper land clearance
  separately and process limits with `certify_via_fabrication_policy`.
- `PcbConstraintSet::push` and `ToolpathConstraintSet::push` retain
  domain-owned constraints.
- Solver helpers cover center clearance, differential-pair skew, length
  matching, constant and jerk-limited feed time, sampled Bézier offset,
  rectangular containment, area, and difference-area equations.

### Checking imported trace spacing

Each path below gives the layer, width and two endpoints in grid units.
Divide the width and coordinates by two. The file requests a clearance
of two model units.

<!-- route:start -->
```text
(routes
  (net 7 "Data out")
  (layer 3 "Top copper")
  (wire (net 7) (path 3 2 0 0 10 0) (grid 2))
  (wire (net 7) (path 3 2 0 0 10 0) (grid 2))
  (wire (net 8) (path 4 2 0 0 10 0) (grid 2))
  (wire (net 8) (path 3 2 0 2 10 2) (grid 2))
  (wire (net 8) (path 3 2 0 4 10 4) (grid 2))
  (keepout (circle 5 0 1) (grid 2))
  (rule (clearance 4) (width 2) (grid 2)))
```
<!-- route:end -->

Compare the first wire with the others using `check_trace_clearance`.
The second shares its net and the third lies on another layer, so both
pairs are exempt. The fourth just touches the first. Even a zero spacing
request gives `NoShortViolation`. The fifth has a centerline separation
of two and a copper gap of one. A caller requesting one gets
`CertifiedClear`, even though the file requires two.

To check the file rule, convert the retained wires and rules with
`specctra_grid_trace_record` and `specctra_grid_route_rule_record`,
then call `audit_specctra_trace_rule_clearances`. The first and fifth
wires give `ClearanceViolation`. The circular keepout lies on the first
wire and needs its own check.

Read `audit.widths().items()` for individual widths and `audit.pairs()`
for spacing. In the five-wire example every width meets the minimum,
but two pairs touch and two more fall short of the required spacing.
A single trace has no pairs to check. Here the wire is half a model
unit wide and the rule requires one unit.

```rust
use hyperlimit::PredicatePolicy;
use hyperpath::{
    SpecctraRouteRuleWidthStatus, audit_specctra_trace_rule_clearances,
    parse_specctra_grid_route_records, specctra_grid_route_rule_record,
    specctra_grid_trace_record,
};

let records = parse_specctra_grid_route_records(
    "(routes
       (wire (net 7) (path 3 1 0 0 10 0) (grid 2))
       (rule (clearance 4) (width 2) (grid 2)))",
).unwrap();
let wires = [specctra_grid_trace_record(records.traces[0]).unwrap()];
let rules = [specctra_grid_route_rule_record(records.rules[0]).unwrap()];
let audit = audit_specctra_trace_rule_clearances(&wires, &rules, PredicatePolicy::STRICT)
    .unwrap();

assert!(audit.pairs().is_empty());
assert!(audit.all_clearances_certified());
assert!(!audit.widths().all_widths_certified());
let wire = &audit.widths().items()[0];
assert_eq!(wire.width_status, SpecctraRouteRuleWidthStatus::Violation);
```

Spacing checks require an applicable rule on each wire before testing
net or layer exemptions. A missing rule gives `NoApplicableRule`.
The report retains one row for every unordered pair, so storage grows
quadratically with the trace count.

The audit selects the most specific matching scope for each wire.
Net and layer together take priority, followed by net, layer and
global rules. Width and clearance can come from different rules at
that scope. Both maxima require proof. An unresolved maximum stops
the audit and identifies the competing sources. An unresolved width
comparison against a known minimum appears in the report with its
refinement need and stage. Neither check accepts a terminal estimate.

## Guarantees and boundaries

- Exact path geometry uses `hyperreal::Real`. Fixed-grid records store
  integer tokens. A retained real expression can still require a
  predicate decision that exceeds the available resources.
- Lift source tokens directly to rationals. Converting a decimal through
  a primitive float preserves only the resulting binary value.
- Clearance, tangency, containment, length, skew, and manufacturing reports
  return certified status, failure, or explicit uncertainty.
- Source-grid records, tangent records, and low-degree residuals stay
  structured to avoid unnecessary symbolic expansion.
- Sampled Bézier offsets, incomplete arrangements, and imported routes remain
  candidates until their required domain reports pass.

General path search, complete curved-offset trimming, freeform CAM pockets, and
full autorouting remain outside the current API.

## Feature flags

| Feature | Default | Purpose |
| --- | --- | --- |
| `dispatch-trace` | no | Hyperlimit/Hyperreal exact-predicate instrumentation |

## Validation and performance

```sh
cargo fmt --all -- --check
cargo test -p hyperpath --all-features --all-targets
cargo test -p hyperpath --all-features --doc
cargo clippy -p hyperpath --all-targets --all-features -- -D warnings
RUSTDOCFLAGS="-D warnings" cargo doc -p hyperpath --no-deps --all-features --document-private-items
cargo check -p hyperpath --examples --benches --all-features
```

The reference-to-implementation audit, benchmark definitions, measured
results, and rejected optimization trials are in
[PERFORMANCE.md](https://github.com/timschmidt/csgrs/blob/main/crates/hyperpath/PERFORMANCE.md).
See the [fuzz guide](https://github.com/timschmidt/csgrs/blob/main/crates/hyperpath/fuzz/README.md)
for driver ownership.

## References

These sources describe the exact-computation, routing, path-smoothing, and
exchange standards relevant to Hyperpath:

- Yap, C. K. “Towards Exact Geometric Computation.” *Computational Geometry*
  7(1–2), 1997.
  [DOI: 10.1016/0925-7721(95)00040-2](https://doi.org/10.1016/0925-7721(95)00040-2).
- Lee, C. Y. “An Algorithm for Path Connections and Its Applications.”
  *IRE Transactions on Electronic Computers* EC-10(3), 1961.
  [DOI: 10.1109/TEC.1961.5219222](https://doi.org/10.1109/TEC.1961.5219222).
- Hightower, D. W. “A Solution to Line-Routing Problems on the Continuous
  Plane.” *Proceedings of the 6th Design Automation Workshop*, 1969.
  [DOI: 10.1145/800260.809014](https://doi.org/10.1145/800260.809014).
- Farouki, R. T., and Sakkalis, T. “Pythagorean Hodographs.”
  *IBM Journal of Research and Development* 34(5), 1990.
  [DOI: 10.1147/rd.345.0736](https://doi.org/10.1147/rd.345.0736).
- Erkorkmaz, K., and Altintas, Y. “High Speed CNC System Design. Part I:
  Jerk Limited Trajectory Generation and Quintic Spline Interpolation.”
  *International Journal of Machine Tools and Manufacture* 41(9), 2001.
  [DOI: 10.1016/S0890-6955(01)00002-5](https://doi.org/10.1016/S0890-6955(01)00002-5).
- Ucamco. *The Gerber Layer Format Specification*.
  [Official downloads](https://www.ucamco.com/en/gerber/downloads).
- KiCad Project. *S-expression PCB File Format*.
  [Official developer documentation](https://dev-docs.kicad.org/en/file-formats/sexpr-pcb/index.html).
- Cadence Design Systems. *SPECCTRA Design Language Reference*.
  [Reference manual](https://cdn.hackaday.io/files/1666717130852064/specctra.pdf).

## Acknowledgements

Hyperpath builds on
[Hyperreal](https://github.com/timschmidt/csgrs/tree/main/crates/hyperreal),
[Hyperlimit](https://github.com/timschmidt/csgrs/tree/main/crates/hyperlimit), and
[Hypersolve](https://github.com/timschmidt/csgrs/tree/main/crates/hypersolve). The cited research and
format owners define algorithms and exchange semantics; they do not imply
source-code derivation or vendor endorsement.

## License and contributing

Licensed under Apache-2.0 as declared in [Cargo.toml](Cargo.toml).

Bug reports should include exact path inputs, source-grid records,
the requested check, enabled features, and the complete result. Before
proposing a change, run formatting, focused tests, all targets/features, and
strict Clippy.

## Extension protocol

Extensions follow the stack-wide [admission protocol](https://github.com/timschmidt/csgrs/blob/main/docs/admission.md).
It defines the exactness, certainty, boundary, cache, validation, and evidence
requirements shared by the Hyper crates.
