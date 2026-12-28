# Changelog

## [0.3.0] - Unreleased

Initial release.

HyperDRC is a Rust library and command-line design-readiness reviewer for
printed-circuit-board release packages. It loads Gerber, KiCad, Excellon,
IPC-D-356, archives, and manufacturing sidecars, runs an explicit set of
fabrication, assembly, test, package, and policy checks, and reports findings
for local review or CI. It is a preflight layer, not a fabricator-certified
CAM engine: a passing report does not guarantee manufacturability.

- Use one name per check across the CLI and built-in profiles. Remove
  ignored area arguments from two contact checks. See the
  [caller changes](../../docs/MIGRATIONS.md#hyperdrc-check-names-and-distance-arguments-2026-12-27).
- Preserve sampled stroke widths when the squared chord length or
  half-width is subnormal. Report refused profile and drawing buffers
  with their allocation cause. See the
  [version 25 migration](../../docs/MIGRATIONS.md#hyperdrc-sampled-widths-and-report-allocation-2026-12-27).
- Report failed spatial index and candidate reservations as geometry
  uncertainty. Reject incomplete groups of uncovered shapes and preserve
  repeated profiles on retry.
- Preserve source order and multiplicity when aggregating KiCad layers.
  Report buffer reservation failures before publishing the aggregate.
- Admit exact straight tracks independently of report range. Preserve
  exact footprint anchors and reject unusable curve controls. See the
  [version 24 migration](../../docs/MIGRATIONS.md#kicad-track-range-and-sampled-graphics-2026-12-27).
- Required native point markers use checked nearest-even binary64
  rounding. Projection and reservation errors retain typed causes.
  The paste and mask feature checks accept borrowed region iterators.
  See the [caller changes](../../docs/MIGRATIONS.md#hyperdrc-report-coordinates-and-copper-features-2026-12-27).
- Finding exports no longer repeat display IDs under geometry-hash labels.
  Baseline fingerprints and waiver metadata are unchanged. Write a fresh
  SQLite file if the existing report tables have different definitions.
- KiCad import retains via centers and pad drill offsets beyond binary64
  range, including both copper lands and the drilled center.
- Stencil checks measure native profiles before projecting report rings.
  Independent findings survive failed measurements and missing markers.
  Windowpane warnings require one physical opening. Via exposure labels
  the copper proxy when no plated drill matches.
- Same-net and orphaned-zone reviews distinguish disjoint material
  inside a single feature. Isolation, drill and power checks retain
  independent findings after a failed query. Oversized drill diameters
  remain eligible for exact overlap review.
- RF, signal, safety and return-path checks retain independent copper
  findings after a local geometry failure. ESD reviews distinguish an
  undecided distance from a missing protector. Split-plane review keeps
  native ground geometry through subtraction. Recompute past reports to
  include these corrections.
- Fixture and dense-pad checks retain independent findings when an
  individual probe, drill, pad group or via cannot be certified. A
  zero-distance offset in a check now validates the source and shared
  work budget before reuse.
- Assembly checks now classify unnamed fiducial pads from native spans,
  including decimal sizes near a cutoff. Undecided diameters and pad
  roles remain explicit. A failed pair or marker leaves independent
  assembly warnings intact.
- Hardware and thermal-via distribution now report undecidable hull and
  threshold comparisons as uncertainty. Passing fields need no finite
  markers. Thermal checks retain independent findings on local failure.
- Plane clearance now filters the actual hole and zone intersection.
  Assembly, thermal and mounting checks preserve independent findings
  on local failure. Oversized native search radii disable finite culling
  across board, assembly, mechanical, thermal, safety, RF, signal and
  return-path checks.
- Drill clearance and gold-finger keepouts use native center and radius
  enclosures. Extreme finite values no longer require a binary64 grid
  coordinate. Unresolved hole, ring and slot decisions retain uncertainty
  alongside independent drill findings.
- Strict emptiness and aggregation reject inherited approximate topology.
  Native handoff preserves that qualification. Aggregation reuses a single
  nonempty owner or a certified covering rectangle while retaining authored
  report occurrences. Aligned rows of overlapping rectangles can merge
  before arrangement. Board checks verify native rectangular outlines before
  skipping interior features.
- Copper and legend width checks use native geometry for convex width
  proofs. Long edges can no longer hide a narrow island removed by opening.
  Copper opening counts native boundary fragments independently of report
  sampling. PCB region clones share successful component and report views.
- Power pad and via searches handle exact radii beyond binary64 range.
  Power and teardrop checks preserve independent findings and report
  undecided required measurements on the affected layer.
- Differential pair and net-class checks retain unresolved width, skew
  and spacing decisions. Pair spacing uses native bounds even when the
  search radius exceeds binary64 range. Skew limits on one side cover
  both roles, and overlapping class selectors no longer double-count a
  segment in the same role.
- File checks distinguish absent targets from completed checks without
  findings. Incomplete pairings and missing required board outlines can
  produce uncertain coverage. Text reports include coverage gaps and JSON
  retains per-check explanations. Waiver governance now records the outcome
  of the post-match audit.
- Checks using KiCad layer filters report missing feature evidence. Gerber
  role fallback excludes recognized or individually assigned artwork.
  Duplicate same-side masks require explicit silkscreen pairing.
- Copper width and high-current neck checks preserve other features'
  findings when a width comparison or report coordinate is unavailable.
- JSON rule thresholds retain their numeric spelling through exact parsing,
  including decimal differences below binary64 resolution.
- Conversion now fingerprints input before running the tool and rejects
  incomplete inventories. Only KiCad DRC accepts status 5 alongside zero.
  Each converter log keeps a bounded prefix of each output stream. Unix
  cancellation stops workers that ignore termination within the converter
  group. See the [migration notes](../../docs/MIGRATIONS.md).
- `CapabilityProfile::validate` returns a typed `CapabilityProfileError`.
  It checks enforcement lists and stackup overrides and distinguishes
  undecided comparisons and denied work from invalid limits. See the
  [migration notes](../../docs/MIGRATIONS.md).
- KiCad `*In.Cu` selects declared inner layers. Overlapping selectors
  contribute each layer once per primitive, in first-use order.
- `AuthoredKeepoutScope::All` includes component envelopes on both faces.
  `Copper(Vec::new())` continues to cover all copper layers.
- Routed slots and decoupling roles report unresolved comparisons as
  source-attributed geometry uncertainty. Slot diagnostics average the
  endpoints before projecting the midpoint to binary64.
- Differential-pair maximum-spacing warnings identify the nearest same-layer
  pair even when its gap exceeds the configured search radius.
- JUnit reports zero skipped cases in its active-finding suite. The waived
  property retains the waiver count. Display strings replace characters
  excluded by XML 1.0 with U+FFFD.
- Workbook diagnostics name unreadable tabs and XML parts. A failed
  worksheet scan contributes no partial feature counts. A single base
  format plus a single cell format no longer triggers a style warning.
- Unknown JSON keys in waiver files and entries now stop loading before
  matching. Check selector spelling, particularly `layers`.
- Unscoped waivers, including blank-only selectors, leave findings active.
  Waiver governance reports an unverified review date when the system cannot
  supply a current UTC day.
- Baseline diffs count every occurrence of a check and geometry fingerprint.
  When multiplicities differ, matching IDs pair first, then remaining rows pair
  in source order. Imported keys may contain literal pipe characters.

- The KiCad S-expression reader rejects an unterminated quoted string,
  including one that ends in an escape. Previously it took the rest of the
  file as the string's text. A quoted `"("` or `")"` is now an atom; before,
  it was read as a list delimiter.

- `run` executes the same discovery, parsing, policy, waiver, baseline, and
  reporting pipeline as the `hyperdrc` binary without exiting the process.
  `ReadinessRunner` runs an ordered check plan for native authoring systems
  that already own their input model.
- Every selected check receives a `CheckExecutionStatus` (`Passed`, `Failed`,
  `NotApplicable`, `Uncertain`, or `Skipped`), so a check does not silently
  disappear when an input lacks data.
- Inputs include Gerber with X2/X3 metadata, KiCad board files with rule
  context, Excellon drill programs, IPC-D-356 test data, ZIP, TAR, TAR.GZ,
  and TGZ release packages, and BOM, centroid, netlist, stackup, material,
  drawing, and manifest sidecars.
- A completed `Report` can be written as text, JSON, JSON Lines, GeoJSON,
  SARIF, GitHub annotations, HTML, JUnit, SQLite, Arrow IPC, or Parquet, with
  SVG, Gerber, Excellon, DXF, PDF, KiCad, IPC-D-356, GenCAD, and IPC-2581
  review companions.
- Rule configurations, capability profiles (`opinionated_prototype_profile`,
  `mainstream_profile`, and `hdi_profile`), waivers, and baselines are
  explicit inputs; profiles are validated and digested so a report names the
  policy it used.
- Geometry decisions use Hyperreal, Hyperlimit, Hypercurve, and Hyperpath
  under a strict predicate policy and a shared work budget. A required
  decision that cannot be certified produces a `geometry-uncertainty` finding
  and an `Uncertain` check status rather than a pass.
- The binary exits with status 1 for malformed input and status 2 for active
  findings; `--allow-findings` suppresses the latter. The KiCad loader
  rejects malformed straight-track fields with `kicad::TrackLoadError` and
  returns no partial board.
- Full ODB++ and IPC-2581 import, glyph-accurate text, general custom-pad
  Booleans, and electromagnetic or thermal field solving are not supported.
  Some checks use documented proxies: circular proxies for drill and slot
  inputs that lack complete geometry, and an endpoint-span proxy instead of
  routed net length.
- XML and spreadsheet sidecars are read with quick-xml 0.42 and calamine
  0.37, which include the fixes for the quick-xml advisories
  RUSTSEC-2026-0194 and RUSTSEC-2026-0195.
- Requires Rust 1.95.0 or later.
