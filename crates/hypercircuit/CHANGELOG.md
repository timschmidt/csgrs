# Changelog

## [0.3.0] - Unreleased

### Breaking

- Handle [`CircuitError::ReplayStorageUnavailable`](../../docs/MIGRATIONS.md#dense-replay-storage-2027-01-01)
  when either real MNA replay vector cannot be reserved.
- Stream selected copper regions into HyperDRC for paste overhang
  and solder-mask expansion. Retain board order and bare surfaces.
- Gerber Job export requires positive, correctly rounded dimensions.
  Undecided linear extents retain the comparison failure. CAM replay checks
  thickness consistency and release verification checks the semantic PCB.
  See the [caller changes](../../docs/MIGRATIONS.md#gerber-job-dimensions-2026-12-27).
- Fabrication verification rechecks retained manifest headers. CAM
  replay preserves typed inventory issues and reports profile counts,
  units and test-point totals separately. Release verification checks
  the fabrication board, catalog and blocker counts. See the
  [caller changes](../../docs/MIGRATIONS.md#hypercircuit-fabrication-inventory-and-cam-replay-2026-12-27).
- KiCad PCB export splits full copper turns into two arc tracks. It
  rejects unproved midpoints and lost or reversed projected turns.
  Handle `ArcMidpoint`, `ProjectedArc` and `NetClassResolution`.
  Removed the KiCad circular track omission and the unused LCEDA and
  KiCad PCB `NonFiniteScalar` errors. See the
  [caller changes](../../docs/MIGRATIONS.md#hyperpath-midpoints-and-hypercircuit-board-arcs-2026-12-27).
- Read only semantic documents v30, editor histories v15 and fabrication
  manifests v10. Removed migration readers, reports, retired csgrs claims
  and unused drill and schematic conversion errors. See the
  [migration notes](../../docs/MIGRATIONS.md#hypercircuit-native-schemas-2026-12-27).
- Board construction and containment queries now return certainty receipts
  under their direct names. Placement and phase tuning identify unresolved
  board checks and phase tuning keeps construction and query errors.
  See the [migration notes](../../docs/MIGRATIONS.md#hypercircuit-board-receipts-2026-12-26).
- Handle `KiCadExportError::DegenerateDimension` when a required nonzero
  size or scale rounds to zero. The `semantic_edit` example reports
  projection and omission evidence and rejects extra arguments.
  See the [migration notes](../../docs/MIGRATIONS.md#hypercircuit-kicad-dimensions-and-semantic-edits-2026-12-20).
- Handle `Search` on length tuning, phase tuning and synthesis failures.
  Cycle counts retain their full range. Large rational requests can skip
  directly to the first possible count. See the
  [migration notes](../../docs/MIGRATIONS.md#hypercircuit-tuning-search-2026-12-17).
- Pin and pad distance rules reject incomplete and ambiguous anchors
  after edits. See the [migration notes](../../docs/MIGRATIONS.md#hypercircuit-placement-anchors-2026-12-17).
- Pair and tuning checks preserve missing proofs and work refusals.
  Phase declarations recheck edited member rules. Standalone tuning
  rejects invalid patterns even when the target length already matches.
  See the [migration notes](../../docs/MIGRATIONS.md#hypercircuit-pair-and-tuning-checks-2026-12-17).
- Handle `Dimension` in structural, placement, routing and materialization
  diagnostics. Layer, via, style and class checks preserve missing proofs
  and solver refusals. See the
  [migration notes](../../docs/MIGRATIONS.md#hypercircuit-layout-dimensions-2026-12-17).
- Recheck live keys before connecting, slicing or applying rules after
  direct edits. Module instantiation now checks both local interfaces
  and reserved subcircuit names. See the
  [migration notes](../../docs/MIGRATIONS.md#hypercircuit-handles-after-direct-edits-2026-12-17).
- Handle `RouteGeometry` in layout, placement, routing and materialization
  diagnostics. Strict route checks now distinguish missing proofs and
  denied work from proved defects. After direct edits, recheck definition
  handles and generated keys before placing a part. See the
  [migration notes](../../docs/MIGRATIONS.md#hypercircuit-route-checks-and-reusable-parts-2026-12-17).
- Board validation now checks pad and drill dimensions, conductor
  references and copper keepouts. Handle new pad and builder errors
  and check name collisions before adding inline parts. See the
  [migration notes](../../docs/MIGRATIONS.md).
- Handle `DrcReadinessError` from both native readiness methods and
  `ReleaseError::Readiness` during release. Invalid or undecidable
  capability profiles now stop the run before checks begin. See the
  [migration notes](../../docs/MIGRATIONS.md) for replay limits.
- Native DRC now reports uncertainty when a selected check lacks a
  required image. Preserve the new source policy, certainty and
  process role fields described in the [migration notes](../../docs/MIGRATIONS.md).
- Regenerate zone pours and stackup previews for corrected hatch,
  thermal and Z coordinates. Check the new missing-pattern omission
  and projection behavior in the [migration notes](../../docs/MIGRATIONS.md).
- Regenerate fabrication files for checked six-place rounding and
  projected tool numbering. Handle the new inventory and projection
  errors and review the stricter CAM replay requirements in the
  [migration notes](../../docs/MIGRATIONS.md).
- Regenerate KiCad schematics to correct pin connections, library
  coordinates, placement rotations and shared references. Review
  legacy frame receipts and new export errors in the
  [migration notes](../../docs/MIGRATIONS.md).
- Require logical pin bindings for schematic wires. Regenerate SVG
  previews for corrected decimal coordinates and arc sweeps. Handle
  the new predicate and projection errors in the
  [migration notes](../../docs/MIGRATIONS.md).
- Recompose rear-mounted layout modules to carry local copper, masks and
  rules onto the correct physical layers. Check hatch orientation and
  handle the new span, direction and route construction errors in the
  [migration notes](../../docs/MIGRATIONS.md).
- LCEDA mapping 6 rounds once to decimal and preserves distinct editor
  identifiers. See the [migration notes](../../docs/MIGRATIONS.md)
  for the new errors and guidance on regenerating archives.
- LCEDA mapping 5 validates the complete stored archive, preserves
  editable decimal inputs and projects local copper by stack position.
  Regenerate rotated schematic drawings and handle the new layer,
  polygon extent and automatic layout diagnostics described in the
  [migration notes](../../docs/MIGRATIONS.md).
- KiCad board exchange now converts footprint and pad rotations,
  rear offsets and footprint-defined board edges. Standalone footprint
  import converts pad and text angles. Reimport older files and check
  shared pattern IDs using the [migration notes](../../docs/MIGRATIONS.md).
- Rear pad lands and copper artwork now follow stack order across
  routing, preview, materialization and KiCad exchange. Handle
  `RoutingAdapterError::UnknownPadLayer` and review older imported
  boards using the [migration notes](../../docs/MIGRATIONS.md).
- KiCad import checks copper declarations and distinguishes inner,
  outer and all-layer masks. Export preserves drilled pad selections,
  checks routing indices and reports unsupported class policy even
  without a rule file. See the [migration notes](../../docs/MIGRATIONS.md)
  for layer naming and typed export and library errors.
- KiCad import distinguishes quoted net names from integer codes, rejects
  conflicting connections and reports duplicate library symbols. Board
  export preserves shared pin numbers. See the [migration notes](../../docs/MIGRATIONS.md)
  for new errors and physical pad ID omissions.
- KiCad project import preserves dimension tokens, rejects duplicate
  keys and skips rules targeting different nets. The writer checks
  fixed-point rounding and reports scalar errors. See the
  [migration notes](../../docs/MIGRATIONS.md) before regenerating files.
- KiCad board import rejects broken line and arc chains, checks the
  selected sweeps when assigning exterior and cutout roles, and reports
  empty footprint identifiers. Update thickness and structural validation
  error matches using the [migration notes](../../docs/MIGRATIONS.md).
- History loading checks reversible write sets and revision order. Board
  attachment and anchor moves check all affected component origins.
  See the [migration notes](../../docs/MIGRATIONS.md).
- Native replay preserves validation findings and refuses ambiguous JSON
  and uncertified board arcs. Undo and redo retain distinct symbol
  drawings. Handle undecided placement and transient checks using the
  [migration notes](../../docs/MIGRATIONS.md).
- Electrical checks retain invalid graphs, unexpanded children and the
  identity of each regulator occurrence. Native release and CLI checks
  include semantic supply and role findings. Update diagnostic matches,
  source paths and release reports using the
  [migration notes](../../docs/MIGRATIONS.md).
- Hierarchy flattening records root net aliases, escapes path segments and
  preserves ground and signal types through joins. Bundle binding checks
  the complete proposed edge before mutation. Handle new hierarchy,
  bundle and intent diagnostics in [migration notes](../../docs/MIGRATIONS.md).
- AC promotion checks solver-issued evidence and rechecks the receiving
  circuit's bias equations. Obtain Newton reports from the solver. Handle
  new AC and MNA failures and preserve the positions of optional device
  terminals. See the [migration notes](../../docs/MIGRATIONS.md).
- Waveform, rail, passive-device and transient checks distinguish undecided
  predicates from invalid inputs. Update diagnostic matches and handle
  missing models after direct edits. Manual circuit stamps accept the
  declared ground by name. See the [migration notes](../../docs/MIGRATIONS.md).
- Incremental sessions retain pending events at a delivery limit and report
  unfinished work as `TransientRunStatus::InProgress`. Handle session work
  denial and agenda drift, and inspect `first_behavior_failure` on audit
  reports. Resume fixed and adaptive proposals after short boundaries.
  See the [migration notes](../../docs/MIGRATIONS.md).
- Agenda decoding checks the pending queue, clock, phase, identity sequence,
  replacements and bulk admissions. Bulk snapshots need lifecycle ranges.
  Update `CircuitEventReplayIssue` matches and regenerate v2 agenda and
  session fingerprints as described in the [migration notes](../../docs/MIGRATIONS.md).
- Restored stochastic streams must reproduce their samples and continuation
  state. Breakpoint lookup checks the current public schedule for strict order.
- Routing and event replay stop at an undecided sort comparison. A coordinate,
  region or visibility distance needs proved equality before tie breaking.
- Placement checks anchor distances using accepted flips and rotations.
  Match the new constraint, clearance and board query failures on
  `PlacementSolveIssue`. See the [migration notes](../../docs/MIGRATIONS.md).
- Tuning checks the whole replacement against the closed tuning polygon
  and applicable routing regions. Handle both new `LengthTuningIssue`
  variants. Rejected phase groups include the failed member report.
- Placement and routing now report undecided comparisons separately for
  constraint bounds and satisfaction, direct probe dimensions, preferred
  via fit and effective trace width. Update exhaustive matches as described
  in the [migration notes](../../docs/MIGRATIONS.md).
- Placement leaves cyclic origins and their dependents unchanged. Search
  reports unusable pad geometry and undecided envelopes. Routing respects
  inherited minimum widths and rejects preferred drills larger than the
  effective land when no named style overrides the pair.
- Stitching and returned ts-circuit vias require every conductor in
  the inclusive span. Stitching checks copper keepouts on each land.
- Handle `TscircuitRoutingError::Scalar`, `Undecided` and
  `CollapsedDimension`. Export computes line directions before finite
  projection and records the JSON spelling of emitted values.
  Import preserves decimal tokens and checks continuity between vias.
  Conductor names and indices must identify layers unambiguously.

- Handle `DrcHandoffOmission::NetClassResolution`, `DrcHandoffOmission::TestAccess`
  and `TestIntentIssue::UndecidedProbeDiameter`. Unspecified slot plating
  now blocks release. Readiness requires zero blocking coverage records.
  Mask and paste checks select outer copper by physical stackup order.
- Test access uses the declared axes and units in DRC and panel output.
  Panelization scales probe diameters and rejects invalid frames. Generated
  scan claims avoid collisions with authored access IDs.
- An empty copper keepout selection affects no layers in routing or DRC.
  All-feature keepouts also apply to component envelopes.

- Exchange package digests, catalog and release core bytes and digests,
  and pretty manifest inspection now return `Result`. Catalogs reject
  malformed or unsupported artifact digests with `InvalidDigest(path)`.
  Exchange verification checks path order, media labels and source
  digest syntax. IPC-2581 inspection checks the root namespace binding,
  attribute references and placement of CDATA.

- Rebuild test target and generated scan claim IDs from the original
  plan. Circuit, instance and chain names now escape percent signs and
  slashes to prevent coverage claims from matching a different target.

- Handle `RoutingQualityIssue::SegmentLength` when a straight segment
  cannot be measured. It retains the route, segment index and scalar error.
  Empty route records alone now leave a multi-terminal net unrouted.
  Route and terminal distances can recover small rational displacements
  after the squared length exhausts sign refinement.

- Search reports exclude the first state denied by the expansion limit
  from the per-pass, peak and total counts for both single nets and pairs.

- Dielectric evidence includes the measurement scope. Handle per-layer and
  board-wide condition mismatches and undecided board-wide comparisons in
  `DrcHandoffOmission`. A sign refusal now retains its strict predicate receipt.

- PCB material handoff reports expose malformed intervals, incompatible assertion
  scopes and undecided strict comparisons through `PcbMaterialPropertyIssue`.
  A dielectric scalar excluded by a numeric source band blocks the handoff.

- `NonlinearDeviceKind::MosfetPlaceholder` and
  `NonlinearDeviceReport::mosfet_placeholder` are replaced by
  `NonlinearDeviceKind::Mosfet` and the level-one square-law model
  (`SquareLawMosfet`, `solve_square_law_mosfet_newton`).
- `Circuit` gains the public fields `buses`, `bus_slices`, `rails`, `ports`,
  `port_types`, `module_parameters`, `source_stimuli`, and `subcircuits`, and
  `DeviceModel` gains `pins`. Struct literals must set them; `Circuit::new` and
  the builder methods are unaffected.
- `LinearMnaSystem::from_stamps` returns `CircuitError::DuplicateUnknown` when
  an unknown is declared twice. It previously kept the later slot.
- `CircuitError` gains `DuplicateUnknown`, `MissingInstance`,
  `MissingConnectionNet`, `DuplicatePinBinding`, `SingularLinearSystem`,
  `IndeterminateLinearPivot`, and `LinearSolveArithmetic`, and
  `DeviceModelKind` gains `Diode` and `Mosfet`. Both enums are exhaustive, so
  `match` expressions over them must handle the new variants.

### Added

- Opt-in `interval-residuals` retains circuit input identity, component-parameter
  provenance and equation labels with Hypersolve full-domain residual/Jacobian
  enclosures. `LinearMnaSystem::residual_program` snapshots existing exact MNA
  equations into the same carrier. Root exclusion is distinct from unresolved
  zero-containing ranges and empty input domains.

- Exact dense MNA solving: `LinearMnaSystem::solve_exact` eliminates with
  certified pivots and replays its own candidate, and
  `Circuit::linear_mna_from_devices` lowers device instances. `CircuitError`
  implements `Display` and `std::error::Error`.
- Transient simulation with exact source waveforms and breakpoints
  (`transient_step`, `transient_run`, `TransientSession`), a deterministic
  event agenda, and a behavior runtime. The `behavior-async` feature adds
  cooperative asynchronous behaviors.
- Nonlinear DC and AC analysis: piecewise-linear devices, Shockley diode and
  square-law MOSFET Newton solves whose results are replayed against the device
  law, and AC MNA systems and sweeps (`AcMnaSystem`).
- Hierarchy and reuse: `CircuitLibrary`, subcircuit instances and flattening,
  module parameters, typed signal bundles, and package catalogs and locks.
- Electrical rule checking (`Circuit::electrical_rule_check`), schematic
  layouts with automatic placement (`Circuit::auto_schematic`), SVG rendering,
  and KiCad schematic import and export.
- `layout` feature: PCB authoring (`PcbLayout`, stackups, land patterns,
  placement, routes, vias, zones, length and phase tuning, panels, and
  design-for-test intent), Hyperpath routing handoff, bounded negotiated
  autorouting, BOM and pick-and-place outputs, KiCad PCB import and export,
  and a tsCircuit `SimpleRouteJson` adapter.
- `geometry` and `drc` features: CSGRS materialization, fabrication outputs
  (Gerber X3, Gerber Job, Excellon, IPC-D-356), and HyperDRC readiness
  reports. Enabling both `drc` and `interchange` adds deterministic
  manufacturing release bundles.
- `interchange` and `lceda` features: versioned `SemanticDocument` JSON,
  project manifests, edit history with undo and redo, KiCad library import,
  IPC-2581 inspection, and an EasyEDA/LCEDA Pro adapter.
- `hypercircuit` command-line tool (requires `drc` and `interchange`) with
  `check`, `snapshot`, `bom`, `export-kicad`, `export-svg`, and
  `release` subcommands for building, verifying, inspecting, comparing and
  signing bundles.
- `dispatch-trace` feature, which forwards `hyperreal`'s exact-dispatch
  instrumentation.

### Changed

- The intelligent PCB exchange timeout now covers inherited pipes as
  well as direct child exit. Redirect background workers' standard
  streams as described in the
  [migration notes](../../docs/MIGRATIONS.md#hypercircuit-exchange-deadline-2026-12-21).
- Use `terminal_mst_length()` on routing quality reports and per-net
  evidence. The former field name overstated the guarantee for routes
  with shared junctions. See the
  [migration notes](../../docs/MIGRATIONS.md#hypercircuit-terminal-tree-length-2026-12-20).
- DC and AC solve and replay now reject repeated column identities
  after public edits. See the [migration notes](../../docs/MIGRATIONS.md#hypercircuit-mna-column-identities-2026-12-20).
- Shockley replay preserves tiny forward and reverse currents at rational
  normalized voltages. The convergence tolerances and proposal arithmetic
  are unchanged. See the [migration notes](../../docs/MIGRATIONS.md#hypercircuit-shockley-current-replay-2026-12-20).
- Pulse samples and breakpoint queries preserve cancellation across exact
  cycle reduction. Exponential ramps retain the sign of tiny rational
  transitions. See the [migration notes](../../docs/MIGRATIONS.md#hypercircuit-pulse-timing-and-exponential-sources-2026-12-20).

- Inline symbol definitions retain declaration sites after removal of
  their placements. Generated wires retain distinct IDs after rewiring.
  Drawing diagnostics now distinguish the two endpoints of a wire.
  See the [migration notes](../../docs/MIGRATIONS.md#hypercircuit-schematic-source-history-2026-12-17).
- Negotiated routing counts distinct grid coordinates and can traverse
  sparse edges longer than its expansion allowance. It preserves undecided
  grid, refinement, direction and pair measurements. Escape rules retain
  near-endpoint hits on long segments.
- Traces and placement probes inside copper keepouts are blocked. Via
  lands respect copper keepouts on both incident layers.

- XML parsing under `interchange` uses quick-xml 0.42, and the `drc` feature's
  HyperDRC dependency uses quick-xml 0.42 and calamine 0.37. These versions
  address RUSTSEC-2026-0194 and RUSTSEC-2026-0195 (quadratic duplicate-attribute
  checks and unbounded namespace allocation). Invalid UTF-8 in an XML name or
  attribute value is still reported as an XML error.
- Declares a minimum supported Rust version (MSRV) of 1.95.0; 0.2.0 declared
  none.
- Development moved to the
  [csgrs repository](https://github.com/timschmidt/csgrs), which the
  `repository` field now names (the previous release named none).

For 0.2.0 and earlier, see [crates.io](https://crates.io/crates/hypercircuit/versions).
