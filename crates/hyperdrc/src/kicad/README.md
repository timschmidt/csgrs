# hyperdrc KiCad Parser

This folder contains the KiCad-specific model and graphics helpers used by the
top-level [`../kicad.rs`](../kicad.rs) loader. The loader parses common
`.kicad_pcb` S-expression objects into a simplified board model for
design-readiness checks.

## Parser Choices

The KiCad loader is intentionally semantic and partial. It does not attempt to
round-trip a `.kicad_pcb` file. Instead, it extracts the objects that current
readiness checks can use: copper features, nets, pads, drills, vias, zones,
board outline geometry, and panel graphics.

Important consequences:

- Copper is stored as independent features with layer, net, kind, region, and
  location so checks can filter and report without returning to raw
  S-expressions.
- Via copper retains its exact decimal center and diameter as a native circle
  on every expanded copper layer. Invalid diameters retain a source-construction
  error so geometry checks can diagnose them. Report tessellation does not define
  the via boundary. A valid via position or pad drill offset outside
  binary64 range still contributes its exact coordinates. A check that
  needs to display an unrepresentable anchor reports uncertainty.
- Primitive pad centers, sizes, angles, trapezoid deltas, and rounding/chamfer
  ratios are parsed as exact source decimals. Diameter halving, ratio products,
  oval decomposition and placement precede any report projection. A nonzero
  source dimension outside binary64 range remains native geometry. A present
  malformed numeric field retains a source failure instead of selecting an
  absent-field default.
- Pad positions are footprint-relative; their angles are absolute in the
  board frame, with zero when omitted. KiCad positive rotation maps `(x, y)`
  to `(y, -x)` at 90 degrees. Selected chamfers replace their corners while
  the remaining corners keep their rounding. The pinned source references
  and independent regression witnesses are in the
  [pad-source record](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-09-hyperdrc-kicad-pad-sources/reference-sources.json).
  These exact source formulas do not reproduce KiCad's integer-unit rounding.
- Wildcard copper layers are expanded from the board layer table when that
  evidence is present, because readiness checks need the fabricated copper
  picture rather than only the source token.
  `F&B.Cu` selects the two faces. `*In.Cu` selects declared `InN.Cu`
  layers with positive indices. Without a table, `*.Cu` selects both
  faces and `*In.Cu` selects none. Overlapping selectors contribute
  each layer once per source primitive, in first-use order.
- Text boxes and sampled strokes estimate artwork for readiness checks.
  They have no certified containment or distance bound. Following the
  [KiCad 9.0.5 parser](https://github.com/KiCad/kicad-source-mirror/blob/9.0.5/pcbnew/pcb_io/kicad_sexpr/pcb_io_kicad_sexpr_parser.cpp#L3270-L3287),
  footprint text uses a local insertion point and an absolute angle
  (zero if omitted). The loader rotates the justified box about the
  [text origin](https://github.com/KiCad/kicad-source-mirror/blob/9.0.5/pcbnew/pcb_text.cpp#L319-L328).
  Custom-pad text uses a local position and angle before pad placement.
  Both paths keep decimal placement even when a display coordinate
  would overflow. Font metrics still use binary64. Mirroring, automatic
  upright adjustments and newer affine footprint conventions are outside
  this estimate. For a usable box, malformed placement fails the selected
  footprint copper load or leaves a failed custom pad.
- Unsupported KiCad semantics should be documented as limits and added with
  focused tests when a readiness check needs them.

## Module Map

- [`../kicad.rs`](../kicad.rs) is the parser facade. It reads a `.kicad_pcb`
  file, parses S-expressions, extracts nets, footprints, pads, drills, tracks,
  vias, zones, board outlines, and panel features, then returns a `BoardModel`.
- [`model.rs`](model.rs) defines the semantic data model used by checks:
  `BoardModel`, `CopperFeature`, `CopperKind`, and `DrillFeature`.
- [`pads.rs`](pads.rs) retains pad source fields and constructs native pad
  regions with board-frame placement. An oval keeps its body and two cap
  features, or one circle when its axes are equal.
- [`arcs.rs`](arcs.rs) reconstructs circular arcs from KiCad start/mid/end
  points for board, footprint, and custom-pad graphics.
- [`custom_pad.rs`](custom_pad.rs) parses additive custom-pad graphics such as
  polygon, rectangle, circle, line, arc, Bezier, and estimated text bounding
  primitives.
- [`footprint_graphics.rs`](footprint_graphics.rs) parses copper-layer
  footprint graphics into unnetted copper features for checks that need the
  complete fabricated copper picture.
- [`graphic_primitives.rs`](graphic_primitives.rs) keeps shared filled versus
  stroked rectangle, circle, and polygon interpretation in one place.
- [`text.rs`](text.rs) estimates text bounding boxes shared by
  custom-pad and footprint-graphics parsing.
- [`graphics.rs`](graphics.rs) parses KiCad graphical objects for `Edge.Cuts`
  and panel-related layers such as V-score, tab-route, castellated, and
  edge-plating style names.

## Parsed Board Data

The current `hyperdrc` KiCad loader handles the common objects needed by the
implemented checks:

- Nets and net names.
- Board-level copper layer declarations for expanding `"*.Cu"` pad, via, and
  footprint-graphics wildcards across inner copper layers when a KiCad layer
  table is present.
- Footprint pads, including circular, rectangular, trapezoid,
  rounded-rectangle, chamfered rounded-rectangle, oval, and common custom pad
  primitives such as polygon, rectangle, circle, line, arc, Bezier strokes, and
  estimated text bounding boxes. Explicit unfilled rectangle, circle, and
  polygon primitives are preserved as stroked outlines instead of solid copper
  fills.
- Copper-layer footprint graphics, including line, rectangle, circle, arc,
  polygon, Bezier/curve aliases, and estimated text bounding primitives.
  Explicit unfilled rectangle, circle, and polygon graphics are preserved as
  stroked outlines.
- Pad drill declarations, including offset drill centers and conservative
  handling of oval and rectangular drill declarations.
- Tracks, vias, and zones.
- `Edge.Cuts` lines, arcs, rectangles, circles, polygons, and Bezier strokes.
- Panel graphics on common panelization-related layer names.
- Legacy `(width ...)` and newer `(stroke (width ...))` graphical width
  declarations on stroked graphics.

A direct width takes precedence over a nested width. At the selected level
the loader requires one declaration with one nonnegative scalar. Only missing
widths use defaults. Copper strokes default to 0.01 mm. Panel lines and
sampled board curves default to 0.05 mm and use a minimum of 0.01 mm.
Stitched `Edge.Cuts` lines and filled figures ignore the width field.

Malformed widths on consumed strokes leave a failed profile. So do positive
widths that overflow or round to zero in a required binary64 chord sampler.
Check the region before using it. Straight source strokes can retain a
width such as `1e-400` mm without that projection.

A filled graphic polygon needs at least three positions before closure.
Two positions can define a single open stroke on unfilled artwork.
Too few positions leave a failed profile, including on custom pads.
Zone outlines have a separate rule that skips lists shorter than three.

The model intentionally stores copper as independent features with layer, net,
kind, region, and location. This keeps board-level checks simple: they can
filter by layer, compare nets, aggregate copper by layer, and report point
locations without returning to raw KiCad syntax.

## Sampled graphics

Board curves request 24 chords per span. Custom pads and footprint
copper request 16. These finite strokes can overlap or leave gaps.
There is no certified chord error or topology guarantee.

A cubic chain needs four controls followed by three more for each
additional span. Every control must project. A nonconstant span with
four identical projected controls fails the chain. Footprint placement
uses the first source control as the anchor before rounding.

An arc uses the three exact source points to decide the turn. Board
graphics omit a proved collinear triple. Copper needs a unique circle.
A nonzero turn must survive projection and agree with the signed sweep
of the reconstructed circle. The footprint anchor bisects the exact
endpoint chord.

Invalid defining points or failed reconstruction on selected footprint
copper block loading with a path and `PcbGeometryUncertainty`. Board and
custom-pad curves retain a failed profile so a pad cannot silently use
its size rectangle. Invalid stroke widths also retain failed profiles.

## Current Limits

The parser is not a lossless KiCad implementation. It focuses on readiness data
used by the checks. Known limits include exact routed-slot geometry,
subtractive custom pad primitive semantics, glyph-accurate text rendering,
remaining non-copper KiCad graphical variants, full material stackup/rule
parsing beyond copper-layer wildcard expansion, and schematic/PCB parity.
Footprint graphics and custom pads use their parsed placement frames.
Straight tracks with distinct endpoints keep the exact source rectangle,
including algebraic corners on oblique tracks. Their native area, bounds
and membership remain available when the report cannot show all four
corners. Round end caps remain outside this model. Malformed drill fields
can still be skipped or defaulted.
A failed pad placement retains failed copper geometry and does
not emit a drill with a fabricated center. Complete source diagnostics and
exact routed-slot geometry remain open.

Required copper/drill marker projections return typed uncertainty when no
finite location exists. Copper markers also reject retained shape/placement
failures; placeholder metadata cannot become an ordinary origin finding.
Net-class windows compare exact anchors, and net-class aggregation retains
source features until a finding needs markers. These boundaries do not certify
the remaining finite narrow predicates or legacy spatial-index heuristics.

For typed or lossless KiCad support, the roadmap in
[`../../docs/design-readiness-plan.md`](../../docs/design-readiness-plan.md)
tracks possible future integrations such as `kiutils-rs`, `kiutils_kicad`, and
`kicad-cli`.

Return to the [source tree README](../README.md).
