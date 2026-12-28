# hyperdrc Geometry

This folder contains the geometry helpers that make `hyperdrc` checks readable.
The rest of the crate should describe PCB concepts; this module handles the
repeatable polygon and profile mechanics underneath those concepts.

## Geometry Choices

`Polygon` retains an authoritative `CurveRegion2` and finite report rings.
`circle_polygon` imports its finite center/radius exactly and constructs a native
circle; its segment count controls only the report ring. KiCad vias construct
their native circles directly from exact decimal source values. `rect_polygon`
imports its finite center, dimensions and degree angle before arithmetic and
uses native rotation and translation. Zero dimensions are certified empty;
invalid inputs and exhausted construction remain failures. Finite report corners
are separate, even when they collapse or exceed their representable range.
Other parser primitives and token-to-float paths still need source-fidelity work.

Rounded/chamfered rectangles and trapezoids also build their native outlines
before computing report corners. Rounded rectangles retain exact line/arc
boundaries regardless of report sampling. Native clamping preserves subnormal
dimensions and limiting capsules, circles and chamfer diamonds. Trapezoid
deltas follow KiCad's half-delta convention; excessive deltas remain failures.

## Straight strokes and KiCad coordinates

`line_polygon` constructs a native strip between two finite points.
The side offsets use the exact half-width and unit normal, including
irrational components. The strip ends at the perpendicular through
each point. Check `try_exact_region` for construction failure and
`try_area` for the native area. The drawing walks the four native
corners starting at the left side of the start cap. Each coordinate
rounds to nearest binary64 with ties to even. A failed projection
or a repeated corner leaves the drawing unavailable. Successful
rounding alone gives no topology guarantee.

Footprint and custom-pad lines retain decimal endpoints and widths.
Filled circles use the source center and the distance to the specified
point. The footprint transform acts on local geometry and its anchor
in the same direction as pad placement. Some local shapes, including
text boxes, still start with finite coordinates.

The [KiCad track loader](../kicad/tracks.rs) validates the endpoints
and width before omitting a zero-width segment. A positive width at
coincident endpoints gives a disk. For distinct endpoints, the native
butt stroke consumes the parsed endpoints and width directly, even when
the distance or half-width cannot be represented in binary64.
Its perpendicular ends omit any round cap beyond the endpoints.

## Decimal outlines and source grids

The KiCad reader joins straight `Edge.Cuts` segments by equality
of their rational coordinates. Reversed edges and different spellings
of the same endpoint can meet. A gap that disappears in the drawing
still breaks the chain. A closed walk must have at least three links
and use every edge in its connected component. Other components are
handled independently. An incomplete walk and its branches become
individual 0.05 mm strips.

A source polygon retains its original traversal for contact checks.
The native region uses nonzero winding. Multiple material outlines
can overlap or nest, so use the individual contours for cutout
review. Arcs and Bézier graphics on the board still use chords.

`SourceGridFacts` describes the input resolution. The token
`1.20e-1` has a denominator of 1000 even though its value reduces
to 3/25. A missing common grid can mean that the denominator did
not fit. Use `SourceScalar::parse` to import a token directly.
Lifting a finite `f64` preserves its exact binary value.

## Sampling and measurements

A circle or rounded pad keeps its native curves when the requested
drawing cannot be allocated. The exterior can then have no vertices.
Use `PcbRegionExt::try_to_multipolygon` for a checked report. An absent
or nonfinite drawing prevents publication. Native review still sees
each source profile, even if several cover the same material.

`arc_line_polygons` and `bezier_line_polygons` generate rectangular
strokes from projected chords. The normal and corners use binary64.
Distinct samples use a native straight strip if the squared length
or half-width is zero, subnormal or nonfinite, a corner becomes
nonfinite or adjacent corners coincide. For example, halving a width
of three binary64 subnormal units rounds up to two units. The native
strip keeps the exact half-width even when its display corners round.
Size overflow, a refused reservation or a nonfinite sample returns
one failed polygon. Assemble the result
with `polygons_to_profile` and check `try_into_native` before using it.
Individual collapsed chords add no stroke. A nonconstant span whose
samples all coincide fails the whole request. A constant cubic, a
zero-radius or zero-sweep arc, and invalid inputs can give an empty vector.
These adapters provide no certified bound on the difference between
the strokes and the original curve.

## Drawing area

For the signed area of stored vertices, call
`polygon.exterior().signed_area()`. It sums exact dyadic products,
closes the last edge implicitly and counts repeated windings. A ring
can have zero signed area and still enclose material in separate lobes.

For the drawing area in square millimeters, use `polygon.report_area()?`
or `multipolygon.report_area()?`. Each contribution is the absolute
exterior area less the absolute area of each hole. The collection
counts repeated profiles and overlaps repeatedly. All terms use the
exact values of the stored binary64 vertices. Only the final sum
rounds to binary64, with ties going to the even neighbor. Two tiny
profiles can therefore have a nonzero total even if each rounds to zero.

An empty collection gives zero. An absent exterior or hole, a failed
projection, nonfinite vertices, exhausted work or final overflow returns
an error. A present point or segment has zero area. No topology check
is implied, so a misplaced or oversized hole can invalidate the meaning
of a result. A single drawing can reuse its completed measurement
across copies. Its rounded value never enters a collection sum.

For example, the square joining the four axis points of a unit circle has area
2. The native disk has area π and passes a strict minimum of 3. The
resulting violation still reports 2 for its drawing.

## Native queries and reports

`Polygon::try_area` and `try_bounds` measure the retained region under STRICT
policy and preserve source, measurement and shared-budget failures. Only
certified empty geometry has no bounds. Completed values may be cached, but
warm caches still respect source and budget failures. Required area, bounds and
dimension consumers propagate uncertainty to readiness records.

Check profile aggregation before using a region. Failure to reserve
owner, rectangle run or contour tables survives on the failed owner.
Rebuild from the original inputs after such a failure. For a valid
region, `try_to_multipolygon` checks storage for polygons, holes and
vertices. A refused copy can leave a complete shared report ready for
retry. Violation filtering checks native area before reserving output
for each qualifying polygon. These checks leave upstream projection,
native arrangement and individual contour allocations outside their scope.

`transform_polygon` transforms the retained native carrier under the same
STRICT and shared-budget guard. Source or transform failures remain attached
to its result, including identity and empty fast paths. Retry from the original
polygon in a fresh scope. Report rings are transformed separately and cannot
replace unavailable native geometry or measurements.

Profile construction combines native bounds; report samples cannot establish a
conservative curve bound. The layer-polygon grid uses certified native
enclosures and retains unknown or oversized boxes for exact predicates.
`bounding_rect` remains a diagnostic report view with a finite-ring fallback.
Stencil native point candidates share that grid and retain unrepresentable
centers or radii for checked native distance predicates. Other point/feature
indices, report-chord width shortcuts and finite source adapters
still need a conservative-enclosure and source-fidelity audit.

Drill spacing also uses this enclosure grid, with native circular bounds and a
checked signed edge gap. Native point queries preserve IPC/drill source indices
even when report coordinates are unavailable. Hardware selection and spacing
retain unresolved comparisons, and castellation selection uses the authoritative
outline boundary. Other drill checks and point/copper indices still need audit.

IPC net annotation stages native center matches and diameter updates, then
publishes only after the shared guard succeeds. Failures leave metadata intact
and retain their typed cause. Native IPC coverage distinguishes an unresolved
candidate from certified absence and accepts any certified matching center.

This split keeps geometry helpers small and predictable:

- Geometry functions should be deterministic for degenerate, tiny, signed, or
  rotated inputs.
- Source-specific interpretation belongs in parser modules, not here.
- Filtering is caller-controlled so checks can choose their own reportable-area
  thresholds.
- Metadata should survive profile conversion whenever a helper accepts a full
  profile instead of plain polygons.

## Module Map

- [`../geometry.rs`](../geometry.rs) is the public module facade. It exposes the
  helpers from this folder and keeps the external API compact.
- [`primitives.rs`](primitives.rs) builds circles, native straight strips,
  chord approximations, transforms and polygons from point lists.
- [`pad.rs`](pad.rs) constructs native rounded/chamfered rectangles and
  trapezoids under the shared guard. [`pad/report.rs`](pad/report.rs) holds their
  separate finite drawing calculations.
- [`rectangle.rs`](rectangle.rs) constructs native rectangles before generating
  their separate finite report corners, under the STRICT/shared-budget guard.
- [`circle.rs`](circle.rs) constructs native circles under STRICT policy and
  retains construction or budget failures for source adapters to report.
- [`region.rs`](region.rs) combines exact-backed polygon inputs into native
  [Hypercurve](https://github.com/timschmidt/csgrs/tree/main/crates/hypercurve) filled regions while
  preserving layer metadata.
- [`violations.rs`](violations.rs) projects exact-backed multipolygons into
  reportable violation shapes, including exact area filtering and hole
  preservation.

## Responsibilities

Geometry code is deliberately low-level. It should not know about KiCad nets,
Gerber file roles, waivers, reports, or CLI flags. It should provide predictable
operations that higher-level modules can compose into design-readiness checks.

The geometry tests are intentionally antagonistic. They cover degenerate line
segments, signed dimensions, tiny nonzero features, closed and open rings,
holes, rotations, trapezoid corner deltas, clamped rounded-rectangle radii,
selected chamfered-rectangle corners, clockwise and counterclockwise arcs,
Bezier sampling, zero-radius circles, and property-generated shapes. This is
important because PCB data frequently contains small fragments and
vendor-specific geometry edge cases.

## Working With Profiles

`hyperdrc` uses `PcbRegion`, an exact
[Hypercurve](https://github.com/timschmidt/csgrs/tree/main/crates/hypercurve) filled-region carrier
with PCB metadata, as the common geometry container.
[CSGRS](https://github.com/timschmidt/csgrs) remains an explicit import and
adapter boundary. Parser modules build regions, check modules combine them with
offsets and booleans, and report modules convert finite boundary views into
stable violation records.

When adding geometry helpers:

- Keep functions deterministic and unit-test edge cases directly.
- Prefer structured geometry operations over string or coordinate hacks.
- Preserve metadata where the helper accepts or returns a full profile.
- Filter only when the caller supplies an explicit threshold.

Return to the [source tree README](../README.md).
