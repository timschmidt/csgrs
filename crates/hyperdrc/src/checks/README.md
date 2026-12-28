# hyperdrc Checks

This folder contains the design-readiness checks that turn parsed geometry,
board context, and sidecar data into `hyperdrc` violations. Checks are grouped
by the data model they need.

## Check Design Choices

Checks are intentionally scoped as review gates rather than authoritative CAM
signoff. They should be deterministic, explainable, and conservative:

- Prefer a specific warning with source context over silently ignoring ambiguous
  package evidence.
- Use parser summaries and sidecar diagnostics when evidence quality matters;
  do not require every check to rescan raw source text.
- Keep broad-phase culling private to the owning module. Public check behavior
  should be described in PCB terms, not spatial-index implementation details.
- Emit stable `Violation` records with enough geometry or point context for
  waivers, baselines, SVG overlays, and CI reports.
- Split checks by the data model they need. A layer-only check should not learn
  about KiCad nets; a KiCad/Excellon/IPC-D-356 check belongs with board or drill
  context.

## Module Map

- [`mod.rs`](mod.rs) exposes the check modules and documents the broad grouping.
- [`layer.rs`](layer.rs) contains checks over already-flattened 2D layer
  geometry, whether that geometry came from Gerber or from KiCad copper
  aggregation. [Coverage checks](layer/coverage.rs) compare paste and mask
  openings with copper and each other. Signed inward margins apply to
  joined copper so touching lands share an interior.
  [Opening checks](layer/openings.rs) measure profile dimensions, full
  opening ratios, registration relief and slivers. [Spacing checks](layer/spacing.rs)
  distinguish directed paste findings from unordered mask pairs.
  [Board contours](layer/cutouts.rs) alternate cutouts and material
  islands by exact containment. [Duplicate warnings](layer/duplicates.rs)
  use a separate area tolerance to flag likely repeated exports.
- [`drill.rs`](drill.rs) contains hole, slot, castellation, drill-spacing,
  drill-to-copper, annular-ring, aspect-ratio, and drill-table checks across
  KiCad, Excellon, and IPC-D-356 sources.
- [`board.rs`](board.rs) contains checks that need richer board context:
  KiCad nets, pads, vias, panel graphics, Excellon drills, and
  IPC-D-356 points. [Net layer checks](board/net_layers.rs) review
  transitions, zone presence and uncovered signal copper.
  [Contact checks](board/fingers.rs) review vias, edge placement and drills.
  [Edge checks](board/edge.rs) share native intrusion queries, including
  the high-voltage check exported by `safety.rs`. [Inferred pair checks](board/pairs.rs)
  review mate presence, via symmetry and spacing.
- [`safety.rs`](safety.rs) exports the high-voltage edge check and contains voltage-clearance, ESD
  protection, and TVS/ESD return-path checks.
- [`mechanical.rs`](mechanical.rs) contains chassis and mounting-hole checks
  that use KiCad drill/copper context but answer mechanical release questions.
- [`power.rs`](power.rs) contains switch-node, inductor keepout, and
  power-converter EMC geometry checks.
- [`thermal.rs`](thermal.rs) contains thermal relief, thermal via, thermal pad,
  hot copper spacing, and mechanical thermal keepout checks.
- [`constraints.rs`](constraints.rs) checks selected KiCad copper against
  net classes. [`constraints/stackup.rs`](constraints/stackup.rs) checks
  layer declarations, process metadata and fabrication limits.
- [`impedance.rs`](impedance.rs) contains first-pass single-ended and equal-width
  edge-coupled outer-layer microstrip and centered stripline estimates used by
  config-driven impedance-readiness checks.
- [`net_class.rs`](net_class.rs) resolves inherited `net_classes` policy
  defaults before config-driven checks consume the flat rule set.
- [`net_scope.rs`](net_scope.rs) evaluates exact-name, wildcard, and optional
  rectangular region scopes for config-driven net-class checks.
- [`continuity.rs`](continuity.rs) contains same-net continuity checks for
  geometry that can sever routed copper before bare-board electrical test.
- [`differential.rs`](differential.rs) contains inferred differential width,
  neck-down, skew, via-proximity/return, pair-to-pair coupling, and spacing
  checks using common net suffixes.
- [`assembly.rs`](assembly.rs) contains component, fiducial keepout,
  testpoint, tooling, mouse-bite, and process-specific assembly-readiness
  checks.
- [`dense_pad.rs`](dense_pad.rs) contains dense fine-pitch/BGA cluster checks
  for local fiducials, escape vias, pad/via spacing, and mask-web review.
- [`rf.rs`](rf.rs) contains RF launch, via-fence, and antenna copper keepout
  checks.
- [`signal.rs`](signal.rs) contains sensitive-net, mixed-signal partition, and
  quiet-return/guard proximity checks.
- [`artifacts.rs`](artifacts.rs) exposes the package review and table diagnostics.
  [Part checks](artifacts/bom.rs) and [placement and connectivity checks](artifacts/placement.rs)
  supply reference and component evidence. [Release notes](artifacts/readme.rs)
  and [drawing and filename checks](artifacts/release.rs) cover the handoff.
  [Readiness tests](artifacts/tests.rs) share the public input types.
- [`artifact_table.rs`](artifact_table.rs) reads single-line BOM, centroid
  and netlist records. [Inspection reports](../app/inspection.rs) reuse its
  delimiter selection and cell decoder after gathering logical records.
- [`artifact_handoff.rs`](artifact_handoff.rs) contains package-level README
  handoff vocabulary used by `production-artifact-readiness`.
- [`surface_finish.rs`](surface_finish.rs) contains README/order-note surface
  finish compatibility heuristics used by `production-artifact-readiness`.
- [`excellon.rs`](excellon.rs) contains Excellon-sidecar readiness checks that
  validate tool tables, unit declarations, and drill hit integrity.
- [`manifest.rs`](manifest.rs) contains package-level readiness checks over the
  discovered input manifest and inferred Gerber roles.
- [`distance.rs`](distance.rs) exposes certified queries over regularized native
  material and hole boundaries. Preparation, distance, inclusive clearance,
  point clearance, and nearest-candidate comparisons retain typed uncertainty.
  Optional outward finite bounds only schedule candidates. Missing bounds keep
  candidates in the query. Report chords cannot supply an exact metric.

The [spatial index](spatial/envelope.rs) stores source positions in a
two-dimensional grid. A box spanning more than 256 cells stays in a
fallback list. A query that large starts with every position. Missing
bounds keep the same conservative behavior. Closed contacts survive
outward axis refinement. The result is sorted in source order with
duplicate cell hits removed. Repeated source positions remain distinct.

A reservation error during construction rejects the index. During a
query it rejects that candidate list, including any hits already found.
[Pair searches](spatial.rs) can stop at a decisive witness. A failed
search that was actually requested blocks any conclusion based on a
prefix. Independent checks can still report their own findings.
The cell limit bounds one grid rectangle. It does not bound memory,
fallback work or the number of exact tests.

The [native distance queries](distance/native.rs) require line or circular
arc contours. They validate the input regions before treating an empty
boundary as having no minimum and no close pairs. A nonempty clearance query
needs the sign of the distance limit. Negative limits exclude contact.
A single certified hit at or below the limit proves proximity even if
an earlier projection or comparison was undecided. Without a witness
the first unresolved decision blocks a clear result. For a minimum,
a certified crossing proves zero despite an earlier undecided pair.
A positive upper bound alone cannot do that. Invalid geometry,
unsupported operations and exhausted resources remain blocking.

The [binary-coordinate fixtures](distance/finite_legacy.rs) walk the
supplied straight rings exhaustively. They can include internal seams
that disappear during regularization. Their infinity sentinel for a
missing pair is confined to tests.

Metric gateways append an attributed `geometry-uncertainty` finding when a
required query cannot be certified. The shared readiness runner serializes that
execution as `Uncertain`, with a reason, and excludes it from complete coverage.
Check implementation version 4 includes fallible report projection and
component extraction; the registry schema remains version 1. Generated report
polygons retain certified native component identities, while parser-owned
report profiles retain authored decomposition and sample counts. Both cache
paths obey STRICT and shared-budget guards. Required projection errors become
readiness uncertainty; they cannot trigger reconstruction from display chords.
Region searches use outward bounds on native material, independent of the
authored anchor. Point searches use native centers. Unavailable bounds
keep candidates eligible. Heuristics and non-metric `Option` consumers
remain under audit. The
[projection evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-08-hyperdrc-projection/manifest.json)
records those remaining boundaries and the full validation run.

Required copper/drill marker conversions also return typed uncertainty instead
of asserting that every exact center fits binary64. Copper markers reject
retained source failures. Net-class windows compare native anchors against
native bounds; aggregation keeps the source features and requests finite
markers only when it emits a finding. Missing finite query anchors retain
spatial candidates. These changes do not certify the remaining finite narrow
predicates or complete the legacy index audit. The
[pad-source evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-kicad-pad-sources/manifest.json)
records the boundary coverage.

Native Boolean/offset operations and point classification also use the shared
STRICT/source/budget guard. `classify_xy` preserves boundary as a decided location;
unknown membership cannot become inside/outside. Circle callers propagate
construction errors, including negative or unresolved radii. Checked native
envelope dimensions replace origin/zero placeholders and failed optional
measurements in the migrated board, differential, assembly, power and thermal
consumers. Offset bounds belong to the resulting set, including empty erosion.
The [operation evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-08-hyperdrc-operations/manifest.json)
records coverage and the remaining measurement/threshold and source-adapter audit.

```mermaid
flowchart TB
    gerber["Gerber / flattened layer geometry"]
    board["KiCad board model"]
    drills["KiCad, Excellon, IPC-D-356 drills"]
    sidecars["BOM, centroid, netlist, drawings, README"]
    config["Config: stackup, net classes, policies"]

    gerber --> layer["layer.rs"]
    gerber --> manifest["manifest.rs"]
    board --> board_checks["board.rs"]
    board --> safety["safety.rs"]
    board --> signal["signal.rs"]
    board --> rf["rf.rs"]
    board --> power["power.rs / power_integrity.rs"]
    board --> continuity["continuity.rs"]
    board --> differential["differential.rs"]
    board --> thermal["thermal.rs"]
    board --> mechanical["mechanical.rs"]
    board --> assembly["assembly.rs / dense_pad.rs"]
    drills --> drill["drill.rs / excellon.rs"]
    sidecars --> artifacts["artifacts.rs and helpers"]
    config --> constraints["constraints.rs"]

    layer --> violations["Violation records"]
    manifest --> violations
    board_checks --> violations
    safety --> violations
    signal --> violations
    rf --> violations
    power --> violations
    continuity --> violations
    differential --> violations
    thermal --> violations
    mechanical --> violations
    assembly --> violations
    drill --> violations
    artifacts --> violations
    constraints --> violations
```

## Layer Checks

[`layer.rs`](layer.rs) owns:

- `mask-island-keepout`
- `copper-overlap`
- `board-edge-clearance`
- `board-outline-cutout-clearance`
- `paste-overhang`
- `paste-aperture-coverage`
- `paste-aperture-ratio`
- `minimum-paste-aperture`
- `paste-aperture-spacing`
- `paste-mask-alignment`
- `exposed-copper`
- `solder-mask-opening-coverage`
- `solder-mask-opening-ratio-readiness`
- `solder-mask-annular-ring-readiness`
- `solder-mask-expansion`
- `solder-mask-overlap-clearance`
- `solder-mask-board-edge-clearance`
- `silkscreen-overlap`
- `silkscreen-clearance`
- `silkscreen-board-edge-clearance`
- `silkscreen-min-width`
- `silkscreen-text-height-readiness`
- `minimum-copper-neck-width`
- `solder-mask-sliver`
- `minimum-mask-opening`
- `solder-mask-opening-spacing`
- `acid-trap-candidate`
- `acid-trap-trace-junction`
- `layer-sanity`
- `copper-balance-readiness`
- `local-copper-density-readiness`
- `mechanical-layer-geometry`
- `board-outline-sanity`
- `board-outline-fragments`
- `board-outline-self-intersection-readiness`
- `board-outline-notch-readiness`
- `board-outline-duplicate-readiness`
- `board-outline-nesting-readiness`

The two [outline area checks](layer.rs) count profiles whose native
area strictly exceeds `--min-area` in square millimeters.
`board-outline-sanity` warns at zero qualifying profiles and
`board-outline-fragments` warns at two or more. A missing KiCad
outline has a separate sanity warning. Both checks require a finite
report for a supplied outline. Repeated and overlapping profiles retain
their own report polygons, so their summed display area can exceed the
area of the board. The count alone cannot establish connectivity.

`silkscreen-min-width` and `minimum-copper-neck-width` screen individual
polygons, which can overlap in an authored layer. A convex island can
clear the rule through a lower bound on its width between parallel
supporting lines. The proof uses native lines and circular arcs. Changing
the number of samples in a report cannot establish that a feature is wide
enough. Otherwise the checks look for material lost by erosion followed
by dilation at half the rule width, subject to the report area threshold.

[Width and apparent text height](layer/width.rs) use native profiles in
source order. A clear or area-excluded island needs no report drawing.
If measurement, opening or projection fails for one profile, its
`geometry-uncertainty` carries the zero-based profile index. Read those
errors alongside any warning for the other material. Width warnings group
polygons in source order. Text warnings identify individual profiles and
use the larger axis extent as a proxy for height. A long, thin stroke
can pass this test.

Failure to enumerate profiles or denial of shared work invalidates the
whole review. Copper layers with at least 64 profiles may use up to four
threads, including the caller. A solver budget, growth limit or cancellation
frame keeps the review on the calling thread.

An undersized positive axis extent can flag a whole copper island directly
or flag a legend stroke when opening yields no reportable loss. Copper
islands still awaiting opening with more than 256 native boundary fragments
across all loops are retained for review. The finding reports how many
exceeded this limit. Such a candidate may have no actual neck.

[Copper balance and density](layer/density.rs) compare the regularized
fill of selected Gerber layers or the copper layers on one KiCad board.
Repeated or overlapping flashes contribute their shared area once.
Both rules use `--max-copper-imbalance-ratio` as an inclusive limit.

- `copper-balance` compares the largest and smallest positive layer
  areas strictly above `--min-area`.
- `local-copper-density-readiness` first selects material components
  strictly above that cutoff. At least two layers must contribute.
  A participating layer can have zero fill in an individual window.
  The grid starts at the lower left of the selected material bounds.
  Each side spans 100 minimum widths with a minimum of one input unit.
  Trim the last row and column to the bounds. Skip windows whose area
  is at or below the cutoff.

Local density is the fraction of a window covered by selected material.
The check clips native curves and retains holes. A warning requires
a difference of at least 50 percentage points and a ratio above the
limit. For example, 75% versus 25% passes a ratio limit of three, and
75% versus zero exceeds any finite limit. A warning marks the entire
window. The marker rounds the native center. The rectangle rounds its
corners independently, so its midpoint can differ from the marker.
The report subtracts those displayed coordinates and multiplies the
differences as exact binary fractions, then rounds the area once to
binary64. For example, an exact width of three starting at 2^53
displays as four. A window one unit high then reports four square
units. The density calculation still uses three.

A collapsed edge, a final area rounding to zero or area overflow
blocks the spatial warning. A width outside binary64 can still yield
a valid area when the corners and final product are representable.

A required source or grid failure blocks the comparison. Refusal to
reserve the layer table, component list, grid spans, queue, candidate
list, totals or result list discards the batch, including any earlier
warnings. Retry from the same layers when resources permit. The grid
queues one position per component and skips gaps. There is no cap
on visited cells. Scalar storage, native geometry, diagnostic strings
and reporting failures can allocate separately.

A failed window measurement or display conversion produces geometry uncertainty
for that window. Other windows can still report unless the shared
work budget fails. These rules screen for manufacturing risk and
cannot predict plating thickness or etch compensation.

[Coverage and board insets](layer/coverage.rs) subtract permitted material.
[Paired intersections](layer/intersections.rs) test exposed copper, the
outer band of mask openings and legend conflicts. Both measure individual
components of the resulting filled set before requesting report coordinates.
Two adjacent flashes can make one reportable component. Repeated flashes
do not multiply its area. For signed silkscreen clearance, blockers up to
the absolute distance away can contribute even during erosion. A disk
centered on the legend may cross an internal blocker seam.

[Copper overlap](layer/copper.rs) groups reportable components by the set
of distinct, trimmed IPC-D-356 net names strictly inside each one. A point
on a boundary or in a hole contributes nothing. An overlap without evidence
remains an error even when another overlap on the same layers contains a
single net. A single name warrants review and cannot prove connectivity.

[Opening dimensions and ratios](layer/openings.rs) and
[spacing](layer/spacing.rs) preserve profile identities where required.
The native spatial index prunes only certified gaps. Missing enclosures
keep candidates eligible. A failed required measurement or report yields
geometry uncertainty alongside independent findings. Shared work denial
invalidates the review. Silkscreen text height uses individual islands as
proxies for flattened markings.

`acid-trap` checks [copper boundary joins](layer/contours.rs) on
Gerber layers and selected KiCad copper. The unsigned angle between the
reversed incoming tangent and the outgoing tangent must be positive and
strictly below `--acid-trap-angle` (30 degrees by default). Smooth joins
open by 180 degrees. The check includes hole boundaries and treats tips
and recesses alike. A curved span contributes its endpoint tangents.
Changing display sampling cannot create extra corners.

The `acid-trap-candidate` warning retains repeated occurrences in traversal
order, even when distinct corners round to the same report point. The first
refused join on each ring adds a blocking diagnostic alongside independent
markers. A failed source enumeration or shared work denial blocks the layer.

`acid-trap-trace-junction` uses KiCad segment identities before aggregation.
[Trace review](board/traces.rs) intersects assigned same-net segments
on the same selected layer. At least one overlap component must strictly
exceed the area cutoff. The two rays run from the midpoint of the full
native overlap bounds to the segment anchors. Their unsigned angle must
be positive and strictly below the configured limit. A zero arm gives no
warning. This midpoint can fall outside the intersection. The angle
estimates a junction and cannot predict etching. Only warnings need
finite polygons and markers.

[Outline contacts and recesses](layer/contours.rs) inspect each
input ring before fill regularization can split a crossing into
simple faces. Generated profiles supply native boundary curves.
An ordinary shared endpoint is allowed. A retraced edge, a crossing
or a second visit away from a join is an error. Contact between
different rings is outside this check.

The notch warning covers reflex openings up to 60° and retains
the earlier shallow reflex turns up to 60°. Each ring supplies
its own orientation. A zero signed area prevents angle review.
An undecided test or missing required marker yields geometry
uncertainty. Separate rings can still produce findings.

[Layer sanity](layer/sanity.rs) reviews finite artwork for missing
bounds, invalid coordinates and ring crossings. It compares the
regularized material area against an optional maximum. Repeated flashes
can contribute several report shapes while adding material only once.

Tiny and skinny features use native area and axis extents. A selected
feature needs a finite report shape. Up to eight available box centers
serve as markers. A failed profile can leave other warnings visible.
Geometry uncertainty still blocks the review.

[Duplicate checks](layer/duplicates.rs) examine individual profiles
within a layer and compare regularized fills between layers. A
whole-layer match requires comparable bounds and areas and at least
99.9999% coverage of each layer by the other. The first layer in
lexical order supplies optional markers. Report only connected overlap
components above the area cutoff. A proved match can have no report
polygons.

These checks mostly work by combining
[Hypercurve](https://github.com/timschmidt/csgrs/tree/main/crates/hypercurve) exact Boolean operations
with small role-specific heuristics, with
[CSGRS](https://github.com/timschmidt/csgrs) retained at named import/adaptation
boundaries. Morphological checks use an erode-and-grow pattern to detect thin
copper, mask, and silkscreen features. Paste checks also compare paired
paste/copper islands for basic aperture coverage and area ratio.

## Stencil Checks

[`stencil.rs`](stencil.rs) owns paste-printing checks that need stencil process
heuristics or KiCad via context:

- `thermal-pad-paste-windowpane-readiness`
- `stencil-area-ratio-readiness`
- `paste-aperture-aspect-ratio-readiness`
- `tombstone-paste-imbalance-readiness`
- `paste-via-exposure-readiness`

Stencil checks keep authored profiles in source order, including duplicates.
Generated geometry supplies regularized material components with their holes.
Both use native measurements. Finite report rings are needed only for
findings. A local measurement or report failure leaves independent results
in place. Invalid source layers, failed enumeration and shared work denial
block the whole review.

The area ratio divides filled aperture area by the estimated wall area
of its bounding rectangle at the configured thickness. A nonpositive
thickness disables that check. Aspect ratio measures elongation of the
same axis-aligned box. Neither measure captures local neck widths.

Windowpane, tombstone and via checks index native apertures and keep
candidates without finite bounds. Windowpane counts the union of whole
openings whose overlap with the pad exceeds the area threshold. A copper
hole can split an overlap without creating a second opening. Tombstone
review uses box centers and accepts pairs within the distance limit whose
areas differ by a factor of at most 1.5. It computes the covered fraction
once per participating pad. Repeated paste contributes its union area.

Via exposure uses the first plated drill with the same optional net and
a center distance at most the larger of its diameter and 0.05 mm. The
disk itself has half that diameter as radius. If no drill matches, the
warning identifies via copper as a proxy. An undecided earlier match
blocks that via. Only overlap components strictly above the area cutoff
require finite rings, and a warning also needs a finite via anchor.

## Drill Checks

[`drill.rs`](drill.rs) owns fabrication checks where the primary geometry is a
hole, slot, castellation, or drill-table record:

- `annular-ring-readiness`
- `annular-ring-tolerance`
- `plating-intent`
- `routed-slot-readiness`
- `castellation-intent`
- `castellation-hole-readiness`
- `drill-to-copper-clearance`
- `board-outline-drill-clearance`
- `drill-spacing`
- `drill-aspect-ratio`
- `drill-table-consistency`
- `drills_to_region` shared geometry adapter for panel and drill keepout checks

Drill records describe circular openings. A slot can extend beyond
that circle. Annular ring checks compare the drill radius with the
area-equivalent radius of the nearest matching copper feature. This
proxy cannot establish minimum ring width. The first equally near
anchor wins a certified tie. Plating intent uses native copper centers
and requires pad or via evidence for a plated hole.

`drill-to-copper-clearance` schedules native copper enclosures around
each drill center. Unavailable finite bounds retain candidates. The
rule checks regularized intersection area, while gold-finger keepout
review also counts touching. `board-outline-drill-clearance` skips
difference only after establishing containment of the complete disk
in a native rectangle with lossless finite extrema. A diamond with
vertices on the bounding box still needs the native difference.

`drill-spacing` uses native circle enclosures before measuring signed
edge gaps. `drill-table-consistency` compares KiCad with Excellon and
Excellon with IPC-D-356 in source order. Required comparison and
projection failures remain attached to their drill or pair. A shared
budget failure rejects a check guarded by a single evaluation scope.

## Board Checks

[`board.rs`](board.rs) owns board-context electrical, mechanical, and
pre-production checks that need nets, component-like copper, zones, outlines, or
panel features:

`copper-width-readiness` uses parsed feature bounds as a conservative trace-width
proxy and emits trace counts for selected, measured, and violating copper.
`copper-net-intent` reports copper left unnetted after KiCad parsing and any
IPC-D-356 annotation pass, with trace counts after layer filtering.
`different-net-spacing` also screens each unnamed feature against nearby
named copper on the same layer, with the named feature first in either
input order. Assign missing nets before interpreting these conservative
findings. Two unnamed features alone do not trigger this spacing check.

- `copper-width-readiness`
- `copper-net-intent`
- `via-in-pad-readiness`
- `teardrop-readiness`
- `thermal-relief-readiness`
- `plane-clearance-readiness`
- `board-edge-exposure`
- `high-speed-edge-readiness`
- `edge-copper-pullback-readiness`
- `edge-stitching-readiness`
- `controlled-impedance-readiness`
- `differential-pair-readiness`
- `differential-pair-spacing-readiness`
- `differential-pair-width-readiness`
- `differential-pair-neckdown-readiness`
- `differential-pair-skew-readiness`
- `differential-pair-to-pair-spacing-readiness`
- `differential-pair-via-proximity-readiness`
- `differential-pair-via-return-readiness`
- `differential-pair-via-symmetry-readiness`
- `differential-pair-return-readiness`
- `reference-plane-readiness`
- `reference-plane-void-readiness`
- `split-plane-crossing-readiness`
- `return-path-proximity-readiness`
- `orphaned-zone-readiness`
- `same-net-island-readiness`
- `same-net-drill-break-readiness`
- `different-net-short-readiness`
- `return-path-readiness`
- `high-current-readiness`
- `power-via-array-readiness`
- `power-via-return-readiness`
- `thermal-via-readiness`
- `thermal-via-distribution-readiness`
- `power-plane-readiness`
- `high-current-neck-readiness`
- `power-pad-entry-readiness`
- `protective-earth-spacing-readiness`
- `surge-protection-keepout-readiness`
- `rf-keepout-readiness`
- `antenna-copper-keepout-readiness`
- `rf-via-fence-readiness`

RF keepout, antenna copper-free-region, and via-fence checks use the shared
layer-aware copper spatial index as a broad phase before exact geometry or
center-distance review, keeping sparse RF layouts bounded during full suite
runs.

The five outline checks in `board/edge.rs` review selected copper in
board order. Missing outlines skip review. A rectangular outline can
exclude proven interior features before native subtraction. Other
features are compared with the permitted region, including its cutouts.
Positive clearances shrink the region and negative ones expand it.
A component must strictly exceed `min_area` in square millimeters to
appear in the drawing. Each row below uses the CLI rules in millimeters.

| Check | Permitted region | Additional marker condition when no component qualifies |
| --- | --- | --- |
| Board-edge exposure | Original outline | None |
| High-speed edge | Inset by twice `net_clearance` | None |
| High-voltage edge | Inset by four times `net_clearance` | None |
| Copper pullback | Inset by `net_clearance` | Original boundary gap at most `net_clearance` |
| Edge stitching | Inset by `net_clearance` | Original boundary gap at most `net_clearance` |

Pullback includes unassigned copper and skips inferred fast signals,
high voltage, edge contacts and chassis nets. Stitching reviews fast
signals and RF copper. Either edge condition still requires a missing
ground via within six times `net_clearance` on the selected layers.
An exterior feature can qualify even when far from the edge. These
screens cannot certify creepage, return paths or shielding.

Only a warning needs finite report coordinates. A failed difference,
boundary query, required search or drawing blocks its feature and keeps
independent findings. A failed common offset or shared work exhaustion
blocks the board review.

`gold-finger-readiness` emits selected feature, inferred finger feature, and
finger-via counts so fixture runs can distinguish naming coverage from actual
via-intent findings.
`gold-finger-edge-readiness` emits selected, inferred finger, and measured
feature counts when an outline is available so edge-placement triage is visible
in large package runs.
- `chassis-stitching-readiness`
- `gold-finger-readiness`
- `gold-finger-edge-readiness`
- `gold-finger-spacing-readiness`
- `gold-finger-drill-keepout-readiness`
- `component-edge-clearance-readiness`
- `component-hole-clearance-readiness`
- `component-spacing-readiness`
- `connector-rework-clearance-readiness`
- `pad-pair-asymmetry-readiness`
- `connector-return-path-readiness`
- `decoupling-proximity-readiness`
- `switch-node-keepout-readiness`
- `inductor-copper-keepout-readiness`

Switch-node and inductor keepout checks use the shared layer-aware copper
spatial index before exact CSG intersection, avoiding all-copper scans on sparse
power-converter layouts.

The checks in `board/points.rs` compare authored centers at inclusive
Euclidean limits. The point index schedules candidates conservatively.
Missing finite bounds can require a full scan. A certified match settles
a search even after an undecided candidate. Otherwise a required search
or marker failure yields uncertainty alongside independent warnings.
Shared exhaustion blocks the board. An empty layer list selects all
layers. Net hints can overlap.

- Connector return requires a native gap to the outline of at most
  twice `clearance` for connector, fast or RF copper of any kind.
  A missing outline skips review. A failed gap blocks the feature even
  when ground is nearby.
- Decoupling reviews likely high-current pads and vias. Both decoupling
  and connector return accept any same-layer ground copper within six
  times `net_clearance`. Neither measures capacitor loop area.
- Chassis stitching accepts a ground via on any selected layer within
  four times `net_clearance` of each inferred chassis or shield feature.


- `thermal-pad-via-readiness`
- `thermal-copper-area-readiness`
- `hot-component-spacing-readiness`
- `thermal-mechanical-keepout-readiness`

Thermal relief and exposed-pad support use same-layer, same-net copper
overlap. A pad with one proved overlapping via has support even if another
candidate was undecidable. Hot-component spacing expands each eligible
source once for its selected neighbors. If no overlap component clears the
area filter, the original boundary distance can still establish proximity.
The copper-area screen measures distance between authored centers. None
of these screens estimates temperature or heat flux.

Via count and distribution select same-layer, same-net records for each
likely power zone. An interior anchor, a regularized copper overlap or a
boundary gap within tolerance suffices. The index encloses both the via
anchor and its copper. Unknown bounds keep candidates and large queries
can still visit every record. Coincident records count separately.
A distribution screen requires a positive spread limit and a minimum
count of at least two. A zone meeting that count warns only when the
maximum center distance falls strictly below the limit. The warning
lists all matched anchors in board order.

A failed required decision or report projection produces uncertainty
alongside other independent findings. Shared solver exhaustion blocks
the check as a whole.

- `different-net-spacing`
- `layer-registration-tolerance`
- `panelization-clearance`
- `ipc356-coverage`
- `ipc356-drill-diameter`
- `stackup-readiness`
- `net-constraint-readiness`

Board checks use the parsed KiCad model and sidecars. They can reason about
same-net versus different-net copper, nearby IPC-D-356 test records,
gold-finger edge, spacing, and drill keepout risk, connector return-path
signals, bucketed component-hole/component/connector/fiducial/process/probe/pad-pair spacing review, power
decoupling proximity, switching-node and inductor copper keepout risk, differential-pair return/guard proximity, RF keepout,
antenna copper-free-region, and via-fence proximity, thermal via count and
distribution, thermal copper-area support, hot-component spacing,
thermal/mechanical hole keepouts, likely thermal-pad via coverage, and panel
geometry that is not visible from a single Gerber layer alone. Companion checks
such as antenna keepout, inductor keepout, thermal-via distribution, ESD return
path, mixed-signal partitioning, and dense-pad via/mask review are independently
selectable from the CLI even when they belong to the same module and design
review family.

Reference-plane void review subtracts the union of nearby ground zones
across all selected layers from each inferred high-speed feature except
vias. It reports uncovered components strictly above the area cutoff.
Without selected ground zones, use `reference-plane-readiness` to flag
absence. Projected coverage alone cannot establish a return path.

Names containing GOLD, FINGER or EDGE in any ASCII case suggest a contact.
Via review flags every selected via on such nets. Edge review flags pads
and segments whose boundary gap exceeds the band. It skips boards with
no outline. Drill review includes every kind of selected contact copper
and checks board drills followed by supplied drills. The center may be
inside or on copper, or within the combined radius and keepout of its
boundary. Tangency counts regardless of the area cutoff.

[Board clearance](board/clearance.rs) schedules copper using outward native
bounds. Missing bounds keep candidates eligible, so dense or unbounded
searches can still require every pair. Different-net spacing compares
same-layer features on selected layers. At least one feature needs a net
name. It comes first when the other feature is unassigned. Registration
compares different layers regardless of net and orders markers by layer name.
Gold-finger spacing checks same-layer pads and segments on distinct
inferred contact nets. Each hit includes both anchors in source order,
even when intersection polygons qualify.

Panel clearance reviews artwork, supplied drills of either plating and
non-plated board drills in separate groups. Each drill group uses its own
union. A warning lists only layers with confirmed hits in that group.

These four clearance rules test material intersection first. For a nonnegative limit,
containment counts as zero separation. With disjoint interiors the native
boundary distance must be at most the limit. Each hit shows the connected
intersection components strictly above the area cutoff in square millimeters.
If none qualify, report both copper markers or just the copper marker for
panel review. A negative limit permits only qualifying polygons. Local
failures produce blocking diagnostics alongside independent findings.
Shared work exhaustion replaces the entire review with a diagnostic.

IPC-D-356 annotation, coverage, and drill-diameter checks use point/drill
spatial indexes before exact tolerance matching so large electrical-test
sidecars do not scan every parsed KiCad feature.
Plane-clearance readiness intersects non-plated drill disks with selected
zones. Only connected overlap components strictly above the area cutoff
qualify. A zone may contain the center while covering only part of the hole.
The location pair identifies the drill and the zone anchor. The polygons
show the qualifying overlap.

Component-hole, thermal, solder, press-fit and mounting reviews also
schedule native disks against outward copper bounds. An unavailable
finite radius or center keeps candidates eligible. Sparse grids can
reduce the work, but a review may still need every pair. Local failures
retain other findings. Exhaustion rejects the review.

| Rule | When no overlap component exceeds the area cutoff |
| --- | --- |
| Plane clearance and press-fit | No warning |
| Component-hole, thermal-mechanical and selective wave solder | Warn on boundary contact |
| Mounting-hole copper keepout | Warn within a second keepout distance from the expanded boundary |

Solder and press-fit skip pads on the same known net. Mounting review
excludes ground and chassis copper. It needs finite markers only for a
boundary-only warning. The separate grounding and plating checks compare
native anchor distances and keep each hole's diagnostics in board order.

[Via-in-pad and teardrop review](board/lands.rs) use native copper bounds
to find candidates on the same selected layer with the same assigned net.
An unavailable enclosure keeps the pair eligible. Via-in-pad compares via
copper with pads. A warning alone cannot establish whether the bore is
inside the pad or how it will be filled. Teardrop review compares segments
with pads and vias. The shorter axis-aligned segment span must be positive
and strictly below the width limit. This can miss narrow diagonal entries.

Both checks require at least one connected component of the regularized
intersection strictly above the area limit. They measure each native
component before projecting its rings. Warnings include every qualifying
polygon and both markers, source first. A failed width decision blocks a
segment. A failed intersection, area decision or required projection blocks
one pair. Shared work exhaustion blocks the entire review.

## Signal Checks

[`signal.rs`](signal.rs) owns mixed-signal and sensitive-net checks:

- `sensitive-net-spacing-readiness`
- `sensitive-return-readiness`
- `mixed-signal-partition-readiness`

These checks use net-name intent plus same-layer copper proximity to make
analog/RF/sensor segregation visible before release. They report sensitive nets
near noisy nets, sensitive nets missing nearby ground guard/return copper, and
quiet analog/RF/sensor copper near digital/control copper without a local
ground guard. Noisy, digital, and ground candidates use the shared layer-aware
copper spatial index before exact geometry or guard-distance review, keeping
sparse mixed-signal layouts bounded in full check runs.

## Safety Checks

[`safety.rs`](safety.rs) owns voltage and system-ESD readiness checks:

- `high-voltage-edge-readiness`
- `voltage-clearance-readiness`
- `protective-earth-spacing-readiness`
- `surge-protection-keepout-readiness`
- `esd-protection-readiness`
- `esd-return-path-readiness`

These checks keep high-voltage and protective-interface heuristics separate
from the broader board-context module. They use net-name intent, board outline
geometry, same-layer copper proximity, and protection/return net hints to flag
edge creepage, high-voltage spacing, missing edge-interface ESD protection, and
protective-earth/chassis spacing, and TVS clamp return-path inductance review
items. Surge keepout checks report ordinary copper crowding likely MOV, GDT,
spark-gap, TVS, or fuse copper while allowing intended high-voltage,
protective-earth, ground, and same-net adjacency. High-voltage edge review
shares the rectangular-outline edge-band predicate with board checks before
exact outline CSG. Voltage, protective-earth, surge, ESD-protection, and
ESD-return proximity checks use the shared layer-aware copper spatial index
before exact geometry or center-distance review so sparse safety layouts remain
bounded.

## Mechanical Checks

[`mechanical.rs`](mechanical.rs) owns checks for mounting-hole and chassis
release intent:

- `mounting-hole-grounding-readiness`
- `mounting-hole-copper-keepout-readiness`
- `mounting-hole-edge-clearance-readiness`
- `mounting-hole-plating-intent-readiness`
- `mounting-hole-distribution-readiness`
- `mounting-hole-spacing-readiness`
- `panel-feature-outline-readiness`
- `edge-plating-intent-readiness`
- `castellation-pitch-readiness`

These checks classify likely large non-plated mounting holes from parsed KiCad
drill data. Grounding readiness looks for nearby ground/chassis copper as
evidence of bonding intent; copper keepout readiness builds a circular
screw/standoff keepout and reports intruding non-ground copper. Both mounting
hole grounding and copper keepout use the shared copper spatial index before
exact center-distance or keepout-overlap review.

Edge-clearance readiness adds the signed clearance to the radius of each
non-plated hole whose diameter reaches both 1 mm and the clearance. A negative
result produces uncertainty. A zero radius gives empty material. A certified
rectangle can prove containment of the closed disk, including tangency.
Otherwise the check subtracts the native board, including cutouts. It reports
outside components strictly above `min_area` and marks the drill center.
For example, a unit disk centered midway along an edge of a 10 mm square
has π/2 mm² outside. It warns at 1 mm² and passes at 2 mm².

Mounting-hole grounding, copper keepout, plating-intent, spacing, panel-feature,
and castellation-pitch traces now separate broad spatial candidates or parsed
feature counts from exact distance, keepout, outline-distance, or edge-spacing
checks so fixture runs can expose pathological mechanical packages directly.
Panel-feature outline readiness compares each retained route, tab, V-score
or rail profile with the native outline. A boundary gap equal to the limit
is allowed. A farther profile must exceed the area cutoff to produce a
warning. Repeated profiles keep their source order. Panel data without
an outline produces a registration warning.

Plating-intent readiness reports large plated
mounting-style holes without ground/chassis bonding evidence, also using the
shared copper spatial index before exact center-distance review. Distribution
readiness flags a lone eligible board hole or a maximum center distance
strictly below the requested spacing. Like thermal-via distribution, it
uses a native convex hull and rotating calipers with checked ordering,
turns, support changes and distances. Only warnings require finite markers.
For tied diameters the first pair in counterclockwise hull order wins,
starting at the least XY point. Coincident holes have no distinct pair.
Spacing readiness reports hardware holes whose edge-to-edge gap is below
the mechanical review clearance, using the shared drill spatial index before
exact pair review.

Edge-plating intent readiness reports outside copper above the area cutoff
on any selected net. A nearby castellation or plating label can also trigger
a marker-only warning. Rectangular bounds can exclude interior features.
The native boundary query decides proximity, including equality.
For mounting-hole edge, panel-feature and edge-plating checks, a local
geometry or display failure stays visible alongside independent warnings.
Shared work denial blocks the board review.

Castellation pitch readiness selects plated holes by native center distance
to material and cutout edges, including the drill radius in the search.
The shared drill index schedules pairs for the signed edge-gap comparison.

## Constraint Checks

The configuration supplies two independent checks, `stackup-readiness`
and `net-constraint-readiness`.

`stackup-readiness` compares the optional JSON `stackup` section against parsed
KiCad copper layers. It reports declared layer-count mismatches, listed copper
layers that are missing from parsed copper, copper layers with no
`copper_weight_oz`, and finished-thickness declarations that have no
dielectric/core/prepreg thickness entries. It also checks process metadata for
material family, surface finish, soldermask process/color, target IPC class, and
fabricator profile, including a warning when HASL-style finish is paired with
controlled-impedance handoff. Built-in `prototype-fab`, `standard-fab`,
`advanced-fab`, `jlcpcb-*`, `pcbway-*`, and `eurocircuits-*` capability
thresholds, plus custom `fabrication_capability` overrides, check finished
thickness, copper layer count, copper weight, and dielectric thickness against
hard limits, preferred service limits, and cost-escalation review thresholds.
Controlled-impedance stackups also require laminate dielectric constant and loss
tangent metadata, and custom capability ranges can validate Dk, Df, and Tg.
A controlled stack requires positive Dk and nonnegative Df. A service
limit allows equality. A preference or cost warning requires a strict
excursion and evidence that the service bound on that side permits it.
An undecided scalar comparison produces `geometry-uncertainty`, identifying
the affected field and layer when applicable.

Inferred pairs use ASCII case folding. After trimming whitespace, remove
a trailing `D+` or `D-`, or a `DP`, `DM`, `P` or `N` token preceded by
`_`, `-` or `.`. Trim these separators, slashes and spaces from both ends
of the remaining name and reject an empty result. For example, `/usb.dp`
and `USB_D-` share the key `USB`. This convention can group unrelated
nets. Explicit pair roles in net classes are independent.

`differential-pair-readiness` compares the selected layer sets of both
sides and warns about missing mates. `differential-pair-via-symmetry-readiness`
compares those sets for vias only and checks total via entry counts.
Repeated centers count separately. Matching totals can hide unequal
counts on particular layers.

`differential-pair-width-readiness` reports inferred differential segments below
the width review threshold and compares the two side minima. Width means
the shorter axis-aligned span. A failed measurement prevents a comparison
of partial sides. `differential-pair-neckdown-readiness` reports inferred differential
segments that are both narrower than the width review threshold and longer than
the neck-down length limit. `differential-pair-skew-readiness` reports inferred
differential pairs whose positive and negative sides have approximate parsed
segment-length skew above the review threshold. `differential-pair-spacing-readiness`
reviews each pair and layer with both sides present. One native boundary
gap at or below the limit suffices. The CLI uses four times `net_clearance`.
The region index schedules close candidates. A loose-pair warning requires
a measured nearest gap strictly above the limit. The fallback can inspect
all opposite-side combinations. `differential-pair-to-pair-spacing-readiness`
reports one warning per layer and pair of distinct inferred names when
non-via boundary separation is at or below the review threshold. The native
region index retains candidates with unknown bounds. A radius outside the
finite index range can require a full scan.
`differential-pair-via-proximity-readiness` reports inferred differential
layer-change vias without a nearby opposite-side via. Opposite-side via centers
use a point spatial index before exact center-distance review so dense escape
fields avoid pair-side all-pairs scans.
`differential-pair-via-return-readiness` reports inferred differential
layer-change vias without nearby parsed ground stitching vias. Ground-stitching
via centers use the same point-index broad phase before exact distance review.
`differential-pair-return-readiness` reports likely differential-pair copper
without nearby same-layer ground copper. Ground candidates use the shared copper
spatial index before exact guard-distance review.

The layer checks infer likely high-speed and power nets from names.
`controlled-impedance-readiness` flags a multilayer signal without a
selected same-net via. It does not estimate impedance. A multilayer power
net needs two selected via entries for `high-current-readiness`.
`reference-plane-readiness` looks for a valid ground-zone entry anywhere
in the selection. `power-plane-readiness` requires a zone on each power
net. Neither proves plane coverage. The trace summaries report feature,
net or pair, selected-layer and finding counts.

These layer checks and the inferred mate, symmetry and spacing checks
project markers only for warnings. A failed marker blocks that finding
and preserves independent results. Shared work exhaustion blocks the
whole check for the board.

`power-via-array-readiness` groups likely high-current nets with at
least two selected via occurrences. A neighbor needs a distinct same-net
center within four times `net_clearance` on any selected layer. Coincident
copies retain separate markers when isolated. Nets and layers appear in
lexical order, markers in board order. The first local uncertainty per net
identifies the net and precedes any proved isolation on that net.
`power-via-return-readiness` reports likely high-current vias whose same-layer
parsed copper lacks a nearby ground return feature, making large loop-area
review visible alongside the via-array capacity check. `power-pad-entry-readiness`
and `power-via-return-readiness` schedule candidates by native region
enclosures. Missing bounds or a radius outside finite binary64 range can
require scanning the entire selection. The traces count scheduled candidates
and exact boundary queries separately. A certified support or return settles
the question even after an undecided candidate. Without a witness, a required
query failure produces uncertainty for that pad or via.
Switch-node and inductor keepouts review each source direction separately.
Switch-node review excludes ground neighbors. Inductor review includes them,
and a nonpositive limit disables it. Both require two finite markers even
when a polygon shows the overlap. Differential return review accepts any
certified same-layer ground contact, including a later candidate after an
unresolved comparison.
`split-plane-crossing-readiness` selects ground zones by native boundary
distance to a fast segment. If two selected zone boundaries are farther apart
than the search distance, the check subtracts the exact union of all selected
zones. An unresolved selection blocks the segment because the missing zone
could cover the gap. The report shows uncovered components above the area
threshold. Separation alone cannot establish disconnected ground islands.
`return-path-proximity-readiness` checks for a same-layer ground boundary
within the closed distance of fast non-via copper. Containment alone provides
no such witness. The grid may exclude remote conductors, so the report makes
no global nearest-distance claim.
`return-path-readiness` reviews each selected high-speed via occurrence
as a possible transition. A ground via on any selected layer within
`net_clearance` of the authored center suffices. The check cannot infer
actual current flow or establish a change of layer.
RF keepout, antenna copper keepout, RF via fence, sensitive-net spacing,
sensitive return, mixed-signal partition, voltage clearance, protective-earth
spacing, surge keepout, ESD protection, and ESD return traces distinguish
candidate visits from exact checks. The spacing reviews share one signed
offset per eligible source. When no displayed overlap survives the area
filter, a closed boundary-gap test can still require two finite markers.
RF fences and ESD checks index authored anchors. One certified match suffices
even after an unresolved candidate. Without a witness, a required failed
comparison produces uncertainty. Independent findings survive a local
failure, while shared exhaustion invalidates the review.
`same-net-island-readiness` groups named copper by net and layer. Each
regularized material component is a separate vertex. Filled overlap or
a closed boundary gap within the configured tolerance connects two
vertices. An unresolved edge blocks an exact island count only when
its endpoints lack another certified path. Failed groups leave other
nets and layers intact. `orphaned-zone-readiness` checks every zone
component for direct contact with a same-net non-zone feature. Empty
material contributes no vertex. A split feature uses component box
centers for report markers. They may coincide or fall inside holes.
`same-net-drill-break-readiness` checks unplated board and sidecar disks
against named segments and zones. It uses the native diameter even when
the value exceeds the finite report range. A cut signals possible damage
and does not prove that the net is severed. `different-net-short-readiness`
checks each distinct named pair on the same layer. Both rules require
nonempty regularized overlap and two report markers. The area threshold
only filters displayed polygons. Shared work denial blocks the review.
`net-constraint-readiness` applies optional JSON
`net_classes` entries. It
first resolves optional `extends` parent classes so repeated policy defaults can
be shared without inheriting parent `nets`, `net_patterns`, or rectangular
`regions`. It matches names case-sensitively. The first `*` in a pattern
separates independent prefix and suffix tests. They can overlap and later
asterisks are literal. A window selects a feature by its anchor, including
the boundary. The check applies
configured minimum width, current-carrying minimum width, minimum clearance, voltage-class
clearance, maximum layer count, minimum via count for layer-changing nets,
maximum via count, explicit differential-pair positive/negative side presence,
pair layer agreement, pair spacing bounds, approximate parsed copper length,
approximate pair skew, reference-plane intent, and impedance-control handoff
metadata. Missing parents, duplicate class names, inheritance cycles, and
conflicting inherited parent defaults are reported as non-fatal readiness
warnings. A parent link within a cycle supplies no defaults. A member
can still import defaults from a parent outside the cycle.

An unresolved anchor window blocks the dependent class and net totals
or pair comparison. Other classes remain eligible. The first selected
same-net via at a plated drill's exact center supplies the land. An
undecided earlier match blocks association. A refused land measurement
leaves the matched drill diameter independently checkable. Failed marker
projection blocks that finding and leaves other findings in the report.

Configured clearance and voltage-clearance rules sweep native
bounds before measuring same-layer boundary distances. Differential-pair
spacing indexes the opposite side and uses the nearest same-layer gap for
the upper limit. A conservative search radius can exceed the governing
limit. A required comparison that remains undecided produces uncertainty.

For controlled nets, supply positive `target_impedance_ohms` and
`impedance_tolerance_ohms` values. The latter is an absolute tolerance.
The estimate requires `impedance_controlled=true`, a unique signal copper
name after trimming, a positive laminate Dk and intervening dielectric
thicknesses. The outer microstrip model assumes the adjacent copper entry
is the reference. For a centered stripline the two trace-to-plane heights
must differ by at most 10% of their mean.

The coupled screen uses the nearest negative segment on the positive
segment's layer. It uses the mean of the two shorter envelope spans if
their difference is at most `0.000001 × larger span + 0.000000001` mm.
A diagonal trace can have a larger envelope span than its physical width.
The Lattice HB1011 and TI SLLA311 coupling screens use width and gap
ratios from 0.1 through 10 relative to trace-to-plane height, with Dk
from 1 through 18. Outside these ranges the check warns that the model
does not apply. The models assume zero conductor thickness and omit mask, roughness and
frequency effects. Passing the screen does not certify plane coverage or
electrical performance.

Length and skew checks sum the longest exterior endpoint chord per segment,
using the longer axis-aligned span if no line or arc view is available.
This can differ from routed length. A skew limit on either role includes
both sides. Overlapping classes contribute each source segment once per
pair and role. The tightest applicable skew limit governs.

## Assembly Checks

[`assembly.rs`](assembly.rs) owns:

- `component-edge-clearance-readiness`
- `component-hole-clearance-readiness`
- `component-spacing-readiness`
- `connector-rework-clearance-readiness`
- `pad-pair-asymmetry-readiness`
- `testpoint-coverage-readiness`
- `testpoint-accessibility-readiness`
- `testpoint-copper-clearance-readiness`

Component-hole, component-spacing, and connector-rework readiness checks emit
broad-phase candidate, exact-pair, and violation counters so large sparse
assembly fixtures can be triaged without enabling per-feature dumps.
Pad-pair asymmetry and process keepout checks expose the same broad/exact split
for tombstoning, wave/selective-solder, press-fit, and conformal-coating
triage.
Testpoint copper clearance, fiducial keepout, local-fiducial, dense-pad escape,
dense-pad via-spacing, and dense-pad mask-bridge traces also split broad
candidates from exact distance, CSG, or copper-clearance work so fixture and
fine-pitch package runs identify expensive geometry directly.
- `tooling-hole-readiness`
- `mouse-bite-readiness`
- `fiducial-readiness`
- `local-fiducial-readiness`
- `fiducial-keepout-readiness`
- `dense-pad-escape-readiness`
- `dense-pad-via-spacing-readiness`
- `dense-pad-mask-bridge-readiness`
- `selective-wave-solder-keepout-readiness`
- `press-fit-keepout-readiness`
- `conformal-coating-keepout-readiness`

These checks use KiCad pads, drills, board outlines, and IPC-D-356 points to
review assembly edge clearance, mechanical keepouts, large-pad component spacing
proxies, two-terminal land-pattern symmetry, fixture probe access, panel
tooling, fiducials, and dense fine-pitch escape signals. Dense-pad checks live
in [`dense_pad.rs`](dense_pad.rs) so BGA cluster geometry stays separate from
general DFA checks.

Global and local fiducial reviews use the same native box dimensions for
pads without nets. Each span must lie in [0.5, 2.5] and reach at least
three quarters of the other. Check each inequality directly. A proved
exclusion suffices even if another comparison is undecided. A remaining
uncertainty cannot establish a target count or make a pad eligible for
component review. Global review expects two targets on each represented
and selected outer copper layer. With neither outer layer present it
reviews layers with likely targets. Tooling review counts non-plated
board and sidecar holes together, including both diameter limits.

Component and fiducial edge checks can exclude interior pads using a
certified rectangular outline margin. The remaining boundary gaps are
strict comparisons. A gap alone cannot establish containment. Component
spacing requires two pads meeting the minimum dimensions. Rework requires
exactly one qualifying connector pad. Area balance includes the limiting
gap and requires a ratio strictly above its threshold. These pair queries
use native enclosures and can still visit all pairs on dense layouts.

Dense-pad checks group all pads on a selected layer. At least sixteen
records and one pair within a positive pitch limit qualify the group.
Local registration excludes targets from the mean and requires two
nearby targets on that layer. An uncertain role blocks that layer’s
mean. Escape and via spacing include every pad and search all selected
via layers. The center tests include equality. The mask and via gap
checks use strict boundary distances. A failed via query leaves
independent via warnings intact. Native point indexes schedule center
queries. Shape indexes schedule boundary queries independently of the
authored anchors.

Testpoint coverage matches trimmed names ignoring ASCII case and reports
missing nets by original spelling with at most three markers. Probe
spacing uses the supplied diameters and warns strictly below the gap
limit. Missing sizes prompt review. Side, outline and unrelated copper
checks use the larger of the minimum and supplied diameters, or the
minimum alone for a missing size. Edge and copper checks include
tangency. Copper clearance uses distance and point classification, so
the minimum overlap area does not apply. A failed comparison leaves
independent metadata and spacing findings intact. Spatial indexes
schedule probe pairs, side checks and nearby copper.

Mouse-bite review considers non-plated board and sidecar drills up to
the maximum diameter. A possible neighbor with an unresolved diameter
can block an isolation claim. Only a certified pair can establish a
pitch shortfall. A point grid schedules nearby centers. Each drill
can report a diameter and a pitch warning.

Optical and coating keepouts use native region bounds for scheduling.
Optical review includes boundary contact with the offset target when
no overlap component clears the area filter. Coating review skips known
same-net pairs and requires an overlap component strictly above the
filter. Only findings need finite markers. A failed local query coexists
with independent findings. Shared solver exhaustion blocks the check.

Assembly thresholds come from `assembly_profile` and the field-level
`assembly` rule-deck section so prototype, production SMT,
double-sided SMT, fixture-focused, hand-assembly, selective-solder, wave-solder,
press-fit, and conformal-coating reviews can use different defaults without
changing check code.

For boards supplied to the file runner, the combined solder check uses
the larger of `assembly.selective_solder_keepout` and
`assembly.wave_solder_keepout`. Both are distances in millimeters.
If the required comparison is undecided or refused, the runner records
geometry uncertainty before reviewing any pad. With no boards the
check has no target and skips the comparison. Direct callers of
`selective_wave_solder_keepout_readiness` supply one distance.

## Artifact Checks

[`artifacts.rs`](artifacts.rs) owns `production-artifact-readiness`.
Use `text_artifact_parser_diagnostics` to locate malformed headers,
ragged rows and invalid centroid numbers by source and physical line.
Use `production_artifact_readiness` to compare the supplied files and
review assembly instructions. Both APIs return warnings. A clean result
alone cannot certify the package or its geometry.

### Tables and reference matching

The reader accepts comma, tab, semicolon and simple whitespace tables.
It handles quoted separators on a single line. It recognizes generic
`Ref/X/Y/Rotation/Side` headings and common KiCad position, Altium and
JLCPCB placement aliases. A header without rows still establishes a
table for comparison when the reference column is recognized. Missing
files are a manifest concern.

The file runner converts structured inputs to one physical line per row.
Diagnostics count lines in this table, including any formula comments.

- JSON tables accept an object, an array of objects or a matrix with a
  header row. Named arrays such as `components` and `placements` can sit
  inside wrappers. Nested object fields become dotted headers. Supply
  distinct keys and avoid collisions such as a literal `position.X` beside
  the field `X` of `position`. Numbers retain their original decimal and
  exponent spellings. The reader admits up to 127 nested containers.
- Workbook formulas use cached results. Numeric checks on floating cells
  are exact relative to the binary64 values returned by the workbook
  reader. For example, binary64 `0.1` is
  `3602879701896397/36028797018963968`. Use a text cell containing `0.1`
  or `1/10` for an exact tenth. The file reader cannot recover prior
  rounding or the original display precision.
- By default, the first populated sheet sets the column order and later
  compatible sheets add rows. Explicit worksheet flags select populated
  tabs by name, ignoring ASCII case. Selected sheets can have different
  headers. Columns align by normalized name and occurrence. Resolve
  duplicate headers before relying on the selected coordinate column.

- BOM checks cover quantity, fitted status, variant, part number, value,
  footprint, maker, supplier, lifecycle, approved alternate, optional cost
  and conflicting procurement data. A placeholder such as `TBD` gives no
  comparison key. Grouped references include same-prefix ranges of at
  most 501 entries. For example, `R009-R011` includes `R010`. An unfitted
  part may have a netlist pin, but placing it produces a warning.
- Centroid checks ask for units, origin and rotation convention. A
  coordinate or component height can carry one `mm` suffix and an angle
  one `deg` suffix. The checker compares exact rational coordinates
  within a single file and angles modulo 360 degrees. It assumes
  compatible export conventions across inputs and does not convert
  between file units or origins. A repeated row for one designator is
  distinct from several designators sharing a point on one face.
- Netlist checks cover repeated pin rows, conflicting assignments and
  unexpected single-pin nets. Only complete triples establish connections.
  A reference match across files does not establish correct wiring.

### Assembly and manufacturing instructions

The checker looks for BOM and README evidence of orientation, polarity,
moisture handling, reflow profile, low-standoff cleaning, thermal review
and assembly variants. Height-sensitive parts above 5 mm need mechanical
clearance notes and an assembly drawing. Other cues cover through-hole
soldering, inspection, programmable devices, firmware identity, test
acceptance, traceability, compliance and source control. Press-fit and
wire-bond parts prompt checks for process notes and both drawing roles.

Release notes are checked for fabrication order choices, conflicting
instructions, coating, panel routing, double-sided assembly, first-article
approval, lot records, marking zones, serialization, packaging and surface
finish compatibility. Preflight checks include output regeneration,
independent viewing, overlays, waiver and baseline review and archive
evidence. A claimed review packet prompts checks for a summary, stackup,
rules, plots, reports, part and placement review and open questions.

The checker compares revision and date markers from file stems and note
text. It reviews drawing extensions, role names and byte counts without
decoding drawings. Vocabulary matches can miss vendor terms and cannot
reliably interpret negation. Review findings against the source files.

## Manifest Checks

[`manifest.rs`](manifest.rs) owns `file-manifest-readiness`. It classifies
Gerber-like input names and Gerber X2 `.FileFunction` attributes into core
manufacturing roles, then warns when a package is missing recognizable copper,
outline/profile, drill data, or matching solder mask, paste, and silkscreen
layers. `package_profile` sets the default
deliverable set for `full-production`, `fabrication-only`, `assembly-only`, or
`electrical-test` handoffs; `required_layers` can then override outline, drill,
mask, paste, or silkscreen expectations field-by-field. Duplicated core roles
are still reported because they make the upload ambiguous. In addition,
`file-manifest-readiness` validates pre-production package artifacts from
explicit sidecar flags and from `--gerber-dir` sidecar discovery. It expects one
of each BOM, centroid, netlist, fabrication drawing, assembly drawing, readme,
and rout drawing under the full-production profile. The rule deck can mark
these artifacts optional or required through `required_artifacts`; duplicates
are still reported because multiple copies usually mean an ambiguous upload
package. If KiCad input is provided the check also compares the count of KiCad copper layers and an
optional declared manifest copper count against Gerber-recognized copper roles
to catch probable layer-stack mismatches before downstream checks. It also
extracts conservative filename layer-count tags such as `4layer`, `4-layer`, or
`4L` and compares them with the recognized copper-role count, while mixed
filename layer-count tags are reported as package conflicts. It reports
inner copper without both outer copper layers, odd recognized copper layer
counts, side-specific mask/paste/silkscreen files without matching copper,
single-copper packages that also contain opposite-side outputs, paste files
without matching same-side mask files, and filenames whose side tokens conflict
with their inferred Gerber role. When X2 `.FilePolarity=Negative` appears on a
recognized copper layer, it raises an explicit CAM polarity review warning
instead of silently treating the geometry as positive copper. Partial
`.FilePolarity` coverage is also surfaced, and mixed polarity evidence is
reviewed across copper roles while ordinary positive artwork plus negative
soldermask packages stay clean. X2
`.SameCoordinates` evidence is also checked for partial layer coverage and
mixed identifiers so origin/alignment attestations do not silently conflict
inside one upload. It also compares
recognizable revision and generated-date tokens across Gerber and package
artifact filenames, warns when generated-date tags are older than the package
freshness window or later than the current run date. The freshness window
defaults to 90 days and can be set with `generated_date_stale_days` or
`--generated-date-stale-days`. It also warns when files appear to mix project/job
name prefixes, and warns on stale-looking backup/archive filename tokens.

## Excellon Checks

[`excellon.rs`](excellon.rs) owns `excellon-readiness`. It consumes parsed Excellon
reports and reports parser-level and data-integrity issues before geometry checks
consume drill hits. Unit conflicts, unsupported zero-suppression declarations,
unsupported unit-like declarations, tool definition problems, unresolved tool
selections, invalid coordinates, routed-slot commands, duplicate drill geometry
across files, drill-diameter outliers, filename-declared plated/non-plated split
conflicts, and empty drill sets are surfaced as readiness warnings.

- `excellon-readiness`

## Waiver Governance

[`../waiver.rs`](../waiver.rs) owns `waiver-governance`. It is selected by
default and can be requested explicitly from the CLI. Governance findings are
created after normal findings are matched against waiver files, so waiver
metadata warnings cannot be suppressed by the same waiver policy under review.
The check requires every durable production waiver to carry a scope plus
`reason`, `owner`, `review_date`, `source`, and `geometry_hash` metadata.

## Adding A Check

When adding a new `hyperdrc` check:

1. Put the implementation in the module matching its required data model.
2. Add focused passing and failing tests in the same module.
3. Add a variant to [`../cli.rs`](../cli.rs) and wire it into
   [`../app.rs`](../app.rs).
4. Add rule thresholds to [`../config.rs`](../config.rs) if the check needs
   tunable values.
5. Update this README, the root [README](../../README.md), the design readiness
   plan in [`../../docs`](../../docs/README.md), and the
   [test guide](../../docs/testing.md) so check ownership and coverage stay
   discoverable.

Return to the [source tree README](../README.md).
