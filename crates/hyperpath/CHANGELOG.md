# Changelog

## [0.3.0] - Unreleased

[Specctra audits](https://github.com/timschmidt/csgrs/blob/main/docs/MIGRATIONS.md#specctra-audit-reports-2026-12-31)
expose read-only width and spacing findings. They report a proved negative
diameter even after an unresolved input and return typed errors for
unaddressable or refused audit buffers.

Route length and nonuniform extension sums now balance long expressions.
This prevents stack overflow when releasing long radical walks. The
grouping can affect bounded proofs. A later negative height can reject
an undecided proposal, and a refused rectangle copy returns
`MeanderError::StorageUnavailable`.

Motion validation now reports a proved invalid feed, limit, radius, length
or time even when an earlier input sign is unknown. This includes errors
in later jerk proposals. Both policies still require certified input signs.

Large rectangular difference equations retain a logarithmic-depth
solver expression. Failed rest-material area checks preserve their
solver report and identify the affected cutter or final balance.
See the [caller changes](https://github.com/timschmidt/csgrs/blob/main/docs/MIGRATIONS.md#hyperpath-area-replay-2026-12-31).

Rectangular rest-material graphs release their area sums iteratively.
Long sequences of cuts could previously overflow the stack while
releasing the total area constraint.

`BoardContourError` implements `Display` and `std::error::Error`. Board and
pad construction failures can propagate through `?` into a boxed error
while retaining the original variant.

`ExplicitCircularArc::midpoint` selects the directed bisector from the
chord even when the cached sweep class is unknown. Qualified inputs
return their original decisions. Arithmetic failures retain their cause.

Line contacts and cubic ray tests retain a denied root isolation.
A refused split while recovering a rational parameter stops the
visit before the candidate can be used.

Ordering Bézier contacts now reports `WorkDenied` on a stopped
scope even when point witnesses or disjoint bounds would suffice.
Retry the same selections in a fresh scope.

Read the contact class once from each line or line/arc event.
Line pair errors distinguish an outstanding refinement request, a scalar
failure and a missing witness for a decided contact. See the
[arrangement migration](https://github.com/timschmidt/csgrs/blob/main/docs/MIGRATIONS.md#supporting-line-construction-and-arrangement-events-2026-12-26).

Cubic support and inverse contacts now report refused solver analysis
tables and image matrices as storage failures. The cubic ray test keeps
a refused analysis as a blocker on the optional loop classification.

Handle the new `StorageUnavailable` error when assembling native
line, Bézier and arc splits, mixed separation records and cell
graphs. A failed required reservation stops the arrangement.
The mixed scheduler can return the line/arc error even with no arcs.
An optional interior probe keeps its own loop blocker.

Line/Bézier schedules now report failed reservations for native
visits, events, fragments and retained sources. A quadratic overlap
keeps storage failures separate from unresolved comparisons. Cubic
and conic contact errors also cover solver table reservations.

Cubic and rational quadratic schedules check storage for algebraic
visits, order evidence, promotions, sequences, spans and envelopes.
Lookups use the original visit indices. Ties still block sorting
and the report retains both visits.

Cubic ray tests now compare selected roots at overlapping bounds.
Loop reports distinguish solver refusals from an unsuccessful search
for an interior point. A lone bounded face can retain depth zero
with a blocker on its optional representative.

Cubic contacts and conic inverse visits use selected-root order when
an enclosure straddles a boundary. Read domain labels as membership
of the selected value. Cubic projections can use a coordinate image
when the rational map solver cannot accept the segment coefficients.

Line contacts with cubics and rational quadratics now report
`ContactFailure(BezierContactFailure)` when a selected root proof
runs out of work or checked storage. Handle this case in exhaustive
intersection and arrangement matches. Retry the original curves in a
fresh scope. Mixed schedules preserve the affected family.

Cubic ray comparisons preserve image storage failures and report
`CurveArrangementLoopRoleBlocker::BudgetExhausted` when the image
runs out of work. Add the new variant to exhaustive matches.

Mixed schedules split cubics at stationary returns to an endpoint
and align the limits of the retraced spans. Use the original curve
and parameter interval to track a visit across schedules.

Mixed schedules retain repeated endpoint visits at a shared corner.
Handle `RepeatedCorner` in exhaustive separation matches and use
`endpoint_relations()` to read every turn, including unresolved ones.

Mixed schedules now accept quadratic pairs whose shared box boundary
can only be reached at endpoints. The new `QuadraticBoundary` variant
records every matching pair and its outgoing turn. Update exhaustive
matches on `MixedCurveFragmentSeparationClass`.

Quadratic and rational quadratic line predicates retain exact chord
endpoints and can certify gaps beyond the turn of a retracing curve.
Mixed conic envelopes can recover interior extrema when the leading
power coefficient is undecidable. Check `unresolved_walks` separately
for missing face areas.

Tangent, affine projection and feed schedule verdicts now check the structure
of retained evidence. Removing a required continuity check, reversal stop or
moving-span transition can no longer turn those reports into a success.

Conic and mixed cell graphs now expose `unresolved_walks`. An unavailable
area decision can no longer make a nested hole look like an isolated
material loop. Schedulers requiring complete areas report an undecided
sign as `UndecidableCellArea`.

`PcbBoardOutline::new` now returns `BoardBoundsError`. A reversed
interval and an unresolved comparison identify the affected axis
separately. An unresolved order retains the predicate's reason and stage.

Retraced Bézier fragments keep separate visits even when another source
contributes the span first. Coincident edges between distinct vertices
now reverse order at the opposite endpoint, preserving face walks around
a cap with a shared chord.

After an exhausted square-root sign check, `LinePathSegment::euclidean_length`
retries the two-component norm. This can recover tiny rational displacements
in either traversal direction. Axis classification is unchanged.

Curve cell walks now order tangent branches by their local geometry.
Externally tangent circles retain both disks, and a tangent line stays
outside the disk. Horizontal rays through mixed vertices now count
incident branches consistently across lines, arcs and Béziers.

Direct Bézier predicates now distinguish regular tangencies from
transverse contacts at stationary parameters and from contacts with
point segments. Diagonal overlaps support zero-weight conics. Conic
overlap reports can convert their retained derivative coefficients
to Bernstein controls. Subdivision reports mismatched event counts
separately from empty input.

Line and Bézier arrangements can now order close algebraic visits and
recognize equal selections even with overlapping isolators. Cubic contacts
and axial cubic or conic inverse boundaries recover verified rational
parameters before clipping. This can add native splits at segment endpoints.

Conic split sequences now exclude extrapolated and undecided inverse
roots while preserving their original indices. Axial cubic overlap
checks account for interior turns. Unresolved cubic and conic events
can leave endpoint incidence without face successors. Mixed corners
use the first nonzero outgoing direction at stationary endpoints.

Quadratic and conic edges now contribute the full oriented Green integral
to doubled face area. Closed cubic loops survive without a split, and a
stationary cubic can use its third difference for outgoing order. The
nesting check excludes smaller loops that cover the parent's test point.
Horizontal ray tests retain unresolved incidence and count the seam of a
full circle once.

Direct line contacts keep separate Bézier parameter visits to one point.
Both policies require certified arrangement decisions. An unresolved
line/quadratic event suppresses the mixed graph while retaining split records.

Zero-extension detours check the retained segment for contact with closed
keepouts. An undecided rectangle order now reports `ObstacleDecisionUnknown`.
Orthogonal pads and keepouts can certify distinct symbolic endpoints even
when the displacement lacks a structural zero test.

Length reports check the extension's nonnegative sign explicitly. Detour
target reports also measure the current segment list, so editing a route
can invalidate a previously satisfied target.

Affine axis projection now requires certified signs for its inputs and a
certified comparison to select each limiting row. Planning and replay return
`PredicateUnresolved` when only a terminal approximation is available.

PCB board-clearance reports retain an independently proved violation when
another endpoint or edge is undecided. Circular boards can certify both trace
endpoints inside the eroded disk even when their distances cannot be ordered.
An orthogonal board rejects a trace that overlaps a complete board edge in
either direction, including at zero requested clearance. Its containment test
also rejects chords across a concave notch and crossings at subdivided edges.

Specctra interchange preserves quoted parentheses in names and accepts the
canonical empty route list. Arc import requires a certified width sign under
either input policy. Straight-trace rule audits classify copper tangency as
a short and use squared Euclidean separation for disjoint diagonal traces.

### Breaking

- Constructors and importers take an explicit `hyperlimit::PredicatePolicy`:
  `LinePathSegment::new`, `SweptLineSegment::new`, `PcbTrace::new`,
  `CircularArc::cardinal`, `ExplicitCircularArc::new`,
  `RationalQuadraticBezier::new`, `RectangularPocket::new`, the board-outline
  and pad constructors, `PcbCardinalRectPad::effective_rect`,
  `PcbViaStack::{new, with_drill, with_drill_intent}`,
  `SpecctraRoute::{from_records, from_trace_and_via_records}`, and
  `import_specctra_{text_route, trace_record, via_record}`.
- `LinePathSegment::new` returns
  `Result<LinePathSegment, LinePathSegmentError>`, and
  `LinePathSegment::prepared_bounds` is replaced by `bounds_min` and
  `bounds_max`.
- The `build_` prefix is dropped from the routing and tangent constructors.
  For example, `build_length_match_problem` is now `length_match_problem` and
  `build_g1_join_problem` is now `g1_join_problem`.
- CAM planners return immediate reports: `build_rectangular_pocket_plan` is
  now `rectangular_pocket_rings`, `build_rectangular_bead_plan` is now
  `rectangular_beads`, `build_rectangular_support_plan` is now
  `rectangular_support_footprint`, and
  `build_rectangular_serpentine_infill_graph` is now
  `rectangular_serpentine_infill_graph`. The `*Plan` result and error
  types become `PocketRingReport`, `RectangularBeadReport`,
  `RectangularSupportReport`, `PocketRingError`, `RectangularBeadError`, and
  `SupportFootprintError`. `PocketPlanStopReason` becomes
  `RectangularScheduleStop`, whose `LimitReached` replaces `MaxRingsReached`.
- `RectangularInfillGraph` exposes its region, axis, bead width, spacing, beads,
  and stop reason directly instead of a `plan` field, and
  `InfillGraphError::EmptyBeadPlan` is now `EmptyBeads`.
- Error enums gain variants, including `PredicateUnresolved` on the offset,
  arc, Bézier, meander, route-certification, infill, and Specctra errors.
  `SpecctraGridRouteRecords` gains `arcs`, `keepouts`, and `rules` fields.

### Added

- Exact arrangements with event, breakpoint, fragment, half-edge, and cell
  reports: `arrange_line_segments`, `arrange_explicit_arcs`,
  `arrange_line_segments_with_explicit_arcs`, quadratic, cubic, and rational
  quadratic Bézier arrangements, and mixed line/curve arrangements
  (`arrange_line_segments_with_mixed_curves` and related functions).
- Line/Bézier intersection for quadratic, cubic, and rational quadratic
  curves, and curve arrangement cell graphs with loop-role classification.
- PCB rounded, oriented, orthogonal, convex, and obround pads, circular and
  obround board outlines, their clearance checks, and via fabrication policy
  certification (`certify_via_fabrication_policy`).
- Pythagorean-hodograph cubic and quintic curves with exact inverse-length
  certification, and quintic PH G1 smoothing.
- Feed and motion certification for acceleration- and jerk-limited feed time
  and corner lookahead limits. The planners `plan_lookahead_feed_schedule`,
  `plan_monotonic_jerk_transition`, `plan_jerk_feasible_lookahead_schedule`,
  and `plan_axis_projected_motion_limits` replay their proposals before
  returning them.
- Keepout-aware meanders, rectangular pocket link graphs, and staged
  rectangular rest-material graphs.
- Specctra arc wires, keepouts, and route rules, with route-rule width and
  trace-clearance audits.
- `PcbConstraintSet`, `ToolpathConstraintSet`, and residual-equation helpers
  for Hypersolve handoff.
- `dispatch-trace` feature, which forwards the exact-dispatch instrumentation
  of `hyperreal` and `hyperlimit`.

### Changed

- Feed-time reports, corner limits and lookahead planning require certified
  signs and orderings under both predicate policies. An undecided acceleration
  profile returns `UnknownFeedProfile`. Segment construction requires certified
  endpoint bounds. Parameter comparison returns `Unknown` on a collapsed
  segment or an undecided order.

- Single-span and multi-phase replay now check the feed over the full phase,
  including extrema between the endpoint and midpoint samples. Phases with
  nonzero endpoint accelerations can carry two additional whole-phase rows.
  Schedule input signs and the monotonic transition planner now require
  certified decisions under either predicate policy.

- Direct tangent and G1 join classifications require certified comparisons
  under both predicate policies. Corner lookahead and feed schedule planning
  and replay return `PredicateUnresolved` when a join cannot be decided.

- Declares a minimum supported Rust version (MSRV) of 1.95.0; 0.2.1 declared
  none.
- Development moved to the
  [csgrs repository](https://github.com/timschmidt/csgrs), which the
  `repository` field now names.

### Removed

- The `provenance` module (`PathProvenance`, `SourceGrid`,
  `ConstructionStamp`, `PathSourceFormat`, `SourceLengthUnit`), the
  `with_provenance` and `provenance` methods, and the `provenance` fields of
  the facts and Specctra record types.
- The empty placeholder `hyperpath` binary target.

For 0.2.1 and earlier, see [crates.io](https://crates.io/crates/hyperpath/versions).
