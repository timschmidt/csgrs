# hyperdrc Source Tree

This folder contains the Rust implementation of `hyperdrc`. The code is kept
shallow on purpose: top-level modules own the CLI, IO, parsers, reports, and
application orchestration, while subfolders hold the larger semantic areas.

## Architectural Choices

The source tree follows a few explicit boundaries:

- Parsers recover useful manufacturing evidence and diagnostics; they do not
  decide whether a design is acceptable.
- Checks consume normalized geometry, board models, sidecar summaries, and
  resolved policy. They emit violations but do not own output formatting.
- Reports are stable data contracts. Output renderers translate the same report
  into text, JSON, JSON Lines, GeoJSON, SARIF, HTML, JUnit, GitHub annotations,
  and SVG overlays.
- The CLI layer maps user intent into library inputs and process exit status.
  It does not contain separate checking behavior.
- Module boundaries follow PCB concepts where possible: layer geometry, drill
  fabrication, board context, assembly, artifacts, stackup constraints, and
  source-format parsing.

## Entry Points

- [`main.rs`](main.rs) is the thin binary entry point. It parses the CLI and
  calls `hyperdrc::run_cli`; all substantive loading, checking, reporting, and
  exit-status decisions live in the library.
- [`lib.rs`](lib.rs) exposes the docs.rs-facing library API, crate-level
  documentation, shared PCB region aliases, parser/check/report modules, and
  crate-root re-exports such as `run`, `run_cli`, `Cli`, and `Report`.
- [`region/operations.rs`](region/operations.rs) owns shared STRICT/budget guards,
  native Boolean and offset operations, classified points and fallible bounds.
- [`checks/measurements.rs`](checks/measurements.rs) shares checked native
  envelope dimensions across readiness proxies.
- [`region/projection.rs`](region/projection.rs) owns fallible report projection,
  successful component caches, and optional conservative native envelopes.
  Projection errors retain their operation and source through check findings.
- [`app.rs`](app.rs) is the runtime pipeline. It loads configuration, converts
  requested input packages, discovers and parses inputs, applies IPC-D-356 net
  annotations, validates explicit layer roles, runs selected checks, applies
  waivers, collects parser diagnostics, emits summaries, writes SVG overlays,
  and returns a `RunOutcome`. Its `run_cli` wrapper is the only layer that turns
  active findings into a non-zero process exit.
- [`app/json_table.rs`](app/json_table.rs) selects a JSON sidecar table and
  keeps number tokens intact until the field-specific checks parse them.
- [`app/mechanical.rs`](app/mechanical.rs) reports mechanical file evidence.
  It shares the JSON reader's duplicate-key and nesting checks for glTF.
- [`app/drawing.rs`](app/drawing.rs) selects a file reader for each drawing.
  [`app/coordinates.rs`](app/coordinates.rs) compares source decimal tokens
  for both drawing and mechanical reports.

## User-Facing Configuration

- [`cli.rs`](cli.rs) defines all `hyperdrc` command line flags and check names.
  New checks should be added to the `Check` enum and `DEFAULT_CHECKS` here when
  they are intended to run by default.
- [`config.rs`](config.rs) defines JSON rule-deck loading and merge behavior
  between config-file values, CLI overrides, and built-in defaults. It also
  defines the optional stackup and net-class sections consumed by config-driven
  readiness checks, plus manifest freshness settings such as
  `generated_date_stale_days`.
- [`assembly_policy.rs`](assembly_policy.rs) defines assembly profiles and
  resolved thresholds for component clearance, connector rework, testpoint
  access, tooling holes, mouse bites, fiducials, and dense-pad escape checks.
  Profiles cover prototype, production SMT, double-sided SMT, fixture,
  hand-assembly, selective/wave solder, press-fit, and conformal-coating review
  assumptions, including process-specific keepout thresholds.
- [`constraint_policy.rs`](constraint_policy.rs) defines the stackup and
  net-class rule-deck structures consumed by config-driven checks. Stackup
  config carries process metadata such as material, finish, soldermask,
  laminate Dk/Df/Tg, IPC/fabricator class, fabrication capability thresholds,
  and impedance handoff. Net classes can carry width, clearance, current-width,
  voltage-clearance, reference-plane, via-count, layer-count, differential-pair,
  approximate length/skew, and impedance-control target/tolerance intent.
  Target metadata failures, unsupported analytical applicability, and
  out-of-tolerance single-ended or equal-width edge-coupled
  outer-microstrip/centered-stripline estimates use the stable
  `net-impedance-target-readiness` check identity so consuming release
  orchestrators can apply severity policy without matching diagnostic text.
- [`authoring_intent.rs`](authoring_intent.rs) accepts source-addressable native
  CAD keepout profiles, exact routed-slot centerlines/widths, and side-aware
  placed courtyard/body envelopes when parsed board or drill formats would
  otherwise flatten that authoring intent; missing envelopes, same-side
  collisions, and component-keepout intersections fail readiness explicitly.
- [`package_policy.rs`](package_policy.rs) defines named package profiles
  (`full-production`, `fabrication-only`, `assembly-only`, and
  `electrical-test`) and resolves those profiles with `required_artifacts` and
  `required_layers` field overrides for manifest-readiness checks.
- [`date.rs`](date.rs) contains day-level Gregorian parsing/comparison helpers
  shared by waiver governance and manifest freshness checks.
- [`waiver.rs`](waiver.rs) defines JSON waiver parsing, matching by stable
  violation ID, check name, layer list, and message text, plus governance
  validation for waiver metadata completeness and freshness (reason, owner,
  ISO `YYYY-MM-DD` review date, source, and geometry hash). Unrecognized
  fields in the file or an entry stop loading before any suppression.
  A misspelled selector could otherwise broaden a waiver.

## Input And Conversion

- [`io.rs`](io.rs) centralizes input discovery and provenance. It records which
  adapter loaded each input, the input role, the path, and optional conversion
  origin. Report manifests use these records. `--gerber-dir` now discovers
  common package sidecars in the same directory, including Excellon, IPC-D-356,
  BOM, centroid, netlist, README, fabrication drawing, assembly drawing, and
  rout/panel drawing files.
- [ODB++ review](app/odb.rs) inventories job files and counts noncomment
  lines in selected text files. Supply an archive with `odb` in its name
  or an unpacked job with `matrix/matrix` and `steps`. The reader reports
  incomplete text totals separately and imports no fabrication geometry.
- [`gerber_metadata.rs`](gerber_metadata.rs) exposes the metadata report and
  its file-level projection. [The scanner](gerber_metadata/stream.rs) follows
  commands through `M02*`, recording source lines, coordinate grids, raw
  `D01`/`D02`/`D03` fields, interpolation and quadrant modes, region boundaries
  and aperture use. A region segment has coordinate evidence even when there
  is no aperture. A failed selection clears the previous aperture.
- [Declaration handling](gerber_metadata/declarations.rs) checks units,
  coordinate format, polarity, transforms, step-and-repeat blocks, macros,
  aperture definitions, attribute deletes and selected X2/X3 attributes.
  Manifest checks receive `.FileFunction`, `.Part`, `.FilePolarity`,
  `.SameCoordinates`, `.CreationDate`, `.GenerationSoftware`, `.ProjectId`
  and `.MD5`. The report also records `.AperFunction` and object-level
  `.N`, `.C` and `.P`. The first supplied file value can carry a warning.
  Use [the parser tests](gerber_metadata/tests.rs) for examples of the
  supported forms and diagnostics. Geometry loading is independent.
- Production manifest-sidecar flags are now tracked through the same provenance model:
  `--bom`, `--centroid`, `--netlist`, `--fab-drawing`, `--assembly-drawing`,
  `--readme`, and `--rout-drawing` are surfaced in the report input list and
  `file-manifest-readiness`; discovered directory sidecars use the same path.
  BOM, centroid, netlist, README, fabrication drawing, assembly drawing, and
  rout drawing files are also consumed by `production-artifact-readiness` for
  assembly-sidecar structure, reference parity, grouped BOM references, DNP/DNI
  handling, drawing role, and release-note/order-preflight checks.
  XLS/XLSX/XLSM/XLSB/ODS sidecars merge matching headers by default.
  If the reader cannot open a workbook in that mode, the loader retains
  a best-effort text view and workbook diagnostics report the failure.
  With `--bom-sheet`, `--centroid-sheet` or `--netlist-sheet`, each requested
  tab must supply rows in each workbook for that role. Selected sheets
  merge by normalized name and column occurrence. See the
  [numeric input boundaries](checks/README.md#tables-and-reference-matching).
- [Workbook metadata](app/xlsx.rs) checks conventional XLSX and XLSM
  package parts independently of selected tabs. Unreadable XML parts
  produce warnings with member names. Worksheet feature totals include
  only complete scans. Cached ranges, formulas and merged regions have
  separate diagnostics, so a range can lack cached values even when
  other worksheet evidence survives.
- [GenCAD](app/gencad.rs) counts compact rows and named declarations.
  Placement, pin and route details can supply numeric evidence without
  becoming extra components, signals or routes. A malformed record
  withholds the totals.
- [IPC-2581](app/ipc2581.rs) inventories selected elements and attributes
  in the root namespace. Its [XML reader](app/xml.rs) also checks SVG
  documents. A failed scan publishes no partial inventory. The readers
  load UTF-8 files in memory and do not validate exchange schemas.
- [SVG](app/drawing/svg.rs) counts elements in the SVG namespace, also
  accepting unqualified names in namespace-free drawings. Only the root
  supplies the viewport. Counts include definitions. No styles, links or
  transforms are evaluated.
- [DXF](app/drawing/dxf.rs) pairs groups 10 through 18 with 20 through 28
  by suffix and occurrence within one entity. The bounds cover the paired
  decimal fields. They exclude radii, block expansion and transforms.
  Broken groups, unmatched components and numeric failures suppress bounds.
- Binary CAD files get a presence warning. PDF, PostScript/EPS and HPGL
  counts are substring matches and can include comments or label text.
  [Raster evidence](app/raster.rs) reports encoded pixel counts and the
  exact width/height ratio for drawings and previews. A recognized header
  that disagrees with the suffix gets a separate warning. The reader
  skips pixel decoding and display transforms.
- Automatic discovery excludes known
  drawing and raster suffixes from Gerber and IPC-D-356 keyword matching.
  A drawing role or review hint is still required for sidecar discovery.
- [Inspection reports](app/inspection.rs) distinguish physical line hints,
  terminated SVF statements and delimited result records. A table can span
  quoted lines. Malformed records and competing result columns withhold
  the tally. Unknown nonempty labels count as `other-results`. These warnings
  cannot establish test coverage or a passing board.
- Mechanical extensions take precedence over layer and inspection keywords
  during package discovery. STEP counts matching lines. STEPZ and U3D report
  presence only. GLB reports header lengths. glTF counts object arrays.
- ASCII STL, OBJ and ASCII PLY bounds compare decimal position tokens
  exactly, before any units, weights or transforms. An invalid position
  or unavailable exact coordinate withholds the box and adds a warning.
  PLY reports header declarations and reads one row per element instance.
  Binary STL counts require a matching file size. These warnings do not
  validate the mesh or establish mechanical clearance.
- Manifest checks also flag side-role filename conflicts, single-copper packages
  with opposite-side outputs, and paste exports without a matching same-side
  solder mask layer.
- [`conversion.rs`](conversion.rs) runs TransJLC or a sequence of KiCad
  CLI exports and DRC. The application discovers Gerber layers in each
  destination. `--conversion-arg` goes to TransJLC or the Gerber export.
  Other KiCad stages have their own flags. Use a fresh destination to
  avoid attributing files from an earlier run to the current conversion.
  Discovered sidecars carry the same input fingerprint and rendered
  commands as the converted layers.
- [KiCad JSON reports](app/kicad_reports.rs) supply diagnostics. A DRC
  entry keeps its affected item descriptions and the line where the
  entry starts. Excluded entries become warnings. Statistics count
  matching fields, so a single `tracks` field with value 300 contributes
  one match. The reader accepts unique decoded keys and at most 127
  nested containers.
- [`process_lifecycle.rs`](process_lifecycle.rs) owns child cleanup and
  pipe capture. On Unix the standalone CLI registers a single active
  converter group for interrupt handling. Embedders using `run` retain
  their own process signal policy.
- [`excellon.rs`](excellon.rs) parses common Excellon drill files into drill
  features and parser diagnostics, including `METRIC`/`INCH` plus `M71`/`M72`
  unit commands, `M48`/`%`/`M30` program-structure evidence, unsupported
  unit-like declarations, zero-suppression/tool, unit-declaration summary
  evidence, tool-table summary evidence, routed-command summary evidence,
  drill-hit and drill-geometry summary evidence, routed-slot
  command warnings, and filename-inferred PTH/NPTH plating intent
  used by spacing, clearance, aspect-ratio, panel, and table checks.
- [`ipc356.rs`](ipc356.rs) parses common IPC-D-356 electrical-test records into
  point reports. Parsed points can annotate nearby KiCad copper and drills,
  support coverage checks, cross-check drill diameters, and carry optional
  access-side, feature-type, and soldermask hints for fixture-access readiness.
  Report-level record-code and sidecar-metadata counts preserve recognized
  `317`/`327`/`367` dialect evidence, access-side coverage, feature-class
  coverage, soldermask-access coverage, net-name coverage,
  reference-designator/pin coverage, diameter-field coverage, and coordinate
  envelope coverage; malformed recognized test records are surfaced as parser
  diagnostics with report-level diagnostic summary counters instead of being
  silently dropped.
- [`sexp.rs`](sexp.rs) is a small S-expression parser used by the KiCad loader.

## Reports And Artifacts

- [`baseline.rs`](baseline.rs) renders proposed waiver-stub JSON,
  active-finding baseline JSON, and baseline comparison JSON. Baseline
  comparison buckets current findings into new, resolved, and unchanged groups so
  release review can track drift without using baselines as suppressions.
- [`github_annotations.rs`](github_annotations.rs) renders GitHub Actions
  workflow-command annotations so CI logs can surface active findings without a
  separate upload step.
- [`html_report.rs`](html_report.rs) renders a self-contained browser report
  with the SVG overlay, summary table, input manifest, and finding cards.
- [`jsonl.rs`](jsonl.rs) renders JSON Lines output with one run, input,
  diagnostic, or violation record per line for streaming analytics and long-term
  trend stores.
- [`junit.rs`](junit.rs) renders a conservative JUnit XML subset for CI systems
  that expose test report publishers but not SARIF ingestion.
- [`kicad_dru.rs`](kicad_dru.rs) renders generated KiCad custom-rule decks and
  merged project-rule copies with stale HyperDRC rules replaced.
- [`kicad_markers.rs`](kicad_markers.rs) renders standalone KiCad review boards
  and marked-up board copies with active finding polygons, point markers, and
  labels on user layers.
- [`report.rs`](report.rs) defines violation data, parser diagnostics, stable
  violation IDs, summaries, and GeoJSON conversion.
- [`sarif.rs`](sarif.rs) renders SARIF 2.1.0 output for CI and code review
  systems, keeping PCB coordinates and polygons in result properties because
  DRC findings are geometric rather than line-based.
- [`svg_overlay.rs`](svg_overlay.rs) renders active findings into SVG review
  overlays for local review or CI artifacts.

## Subfolders

- [checks](checks/README.md) contains the design-readiness checks, now split
  across generic layer, drill fabrication, board-context, mechanical, stencil,
  assembly, manifest, artifact, stackup/net-constraint, and surface-finish
  helper modules.
- [geometry](geometry/README.md) contains exact
  [Hypercurve](https://github.com/timschmidt/csgrs/tree/main/crates/hypercurve) construction plus
  finite report and [CSGRS](https://github.com/timschmidt/csgrs) interchange
  adapters.
- [kicad](kicad/README.md) contains the KiCad board model and parser helpers.

## Development Notes

Most `hyperdrc` behavior is covered by focused unit tests in the module that
owns the behavior. Parser fuzz/property regressions are persisted under
[`../proptest-regressions`](../proptest-regressions/README.md). The
[test guide](../docs/testing.md) explains what each suite looks for and how the
tests exercise the crate. The root [README](../README.md) covers user-facing
commands and repository navigation.
