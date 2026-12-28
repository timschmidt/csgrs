# Declarative circuit and PCB capability matrix

Use this ledger to identify the retained model, the checks a workflow
performs and what remains for the caller to verify. Start with the
[feature guide](README.md#features). The [completion gates](#completion-gates)
give the acceptance criteria and executable witnesses.

The comparison columns preserve the 24 July 2026 assessment of
[tscircuit](https://github.com/tscircuit/tscircuit) and
[via-rs 0.1.1](https://docs.rs/crate/via-rs/0.1.1). They describe the
scope selected for that review. They are historical observations.
Use the Hypercircuit column and supporting tests for this checkout.

- **Implemented** means a tested representation or lowering exists
  within the stated limits. Individual inputs may still fail.
- **Partial** identifies a workflow with outstanding coverage.
- **Adapter boundary** identifies work requiring external tools or data.

## Ownership boundaries

| Concern | Authoritative crate | Boundary |
| --- | --- | --- |
| Circuit hierarchy, instances, typed pins, nets, buses, ports, simulation intent | `hypercircuit` | Retained semantic source of truth |
| Footprints, pin-to-pad maps, placement, stackup, net classes, PCB feature identity | `hypercircuit` | Retained layout source of truth |
| Trace/via path primitives and route certification | `hyperpath` | Receives stable net aliases and exact route carriers |
| Net scheduling, placement and negotiated PCB route search | `hypercircuit` | Owns electrical intent, fixed-feature policy and audited proposal/application |
| Profile/solid construction, booleans, offsets and tessellation | `csgrs` | Materializes geometry for the circuit layer |
| Constraint decks, geometric DRC and release-readiness evidence | `hyperdrc` | Consumes source-addressable features and authored rules |
| Parts and material libraries | `hyperparts`, `hyperphysics` | Resolve stable handles to catalog and material data |

## Capability matrix

| Workflow | tscircuit | via-rs 0.1.1 | Hypercircuit status | Evidence and limits |
| --- | --- | --- | --- | --- |
| Stable circuit/component/net identities | Yes | Yes | Implemented | Use the typed IDs when joining circuit, placement and report records. An ID alone cannot establish that a reference resolves in a particular design. |
| Deterministic manufacturing release | Limited | Project output | Implemented | Directory and ZIP bundles include an exact-byte catalog, SHA-256 identities, schemas, selected HyperDRC coverage and optional evidence dispositions. Readers apply size and path checks. Compare semantics, metadata, artifacts and signatures separately. Signing is optional. Reproducibility excludes external signer behaviour. |
| Factory profile and selected DRC checks | Limited | Rules | Implemented | HyperDRC records the versioned factory profile, digest, evidence IDs and disposition of each selected check. Inspect blocking skips and uncertainty. Coverage of a selected profile cannot certify all fabrication rules. |
| Panel, assembly, and DFT release intent | Partial | Draft export | Implemented | Typed frames and transforms feed assembly v2, CSV sidecars and panel SVG/JSON. Stable identities connect parts and test requirements to physical, boundary-scan, functional, waived, untestable, missing or invalid access. |
| Attributed fabrication package | Gerber output | Draft export | Implemented | Gerber X2, supported X3 component layers, Gerber Job JSON, plating-separated Excellon and IPC-D-356 carry manifest revisions. CAM replay checks whether the rounded layer thicknesses and total can agree. Release replay checks the [Job dimensions](docs/manufacturing-release.md#gerber-job-dimensions) against the semantic board. Curved exteriors omit size. Third-party conformance remains open. |
| IPC-2581C and ODB++Design | IPC-2581 | No | Adapter boundary | Versioned subprocess contracts check crashes, timeouts, size, versions and content digests. IPC XML preinspection uses caller policy. Full mapping and reimport require official schemas and appropriate adapters. |
| Fluent declarative authoring | Yes | Yes | Implemented | `Design::define_part` shares the electrical model, multipart symbols, footprint and pin map. `instantiate` adds reference, values, waveform, unit transforms and placement. One-off parts, wires, mixed routes, transitions, pours and scoped keepouts lower to the same circuit, schematic and PCB validators. |
| Typed device pins and instance bindings | Yes | Yes | Implemented | Retain pin roles and instance bindings through lowering. Model-specific pin requirements still apply. |
| Ground, rails, named signals | Yes | Yes | Implemented | Explicit ground and rail declarations carry connectivity. Supply-source and scope checks use authored intent. |
| Buses, named slices and boundary ports | Yes | Limited | Implemented | `Design::bus`, `bus_slice` and `port` retain ordered members and reversed slices. Invalid ranges and duplicate or foreign handles fail atomically. |
| Reusable hierarchical modules | Yes | Yes | Implemented | `DesignModule::instantiate` checks port bindings and parameter overrides. `CircuitLibrary` and `LayoutAssembly` preserve scope maps, mounted-face transforms, routes, vias, zones, keepouts and classes. Local constraints apply after placement groups and before parent transforms. |
| Structural connectivity validation | Yes | Yes | Implemented | `DesignSourceMap` keeps Rust call sites outside the semantic graph. `DesignDiagnostic` associates findings with available source locations. Direct mutations can limit attribution. |
| Electrical-rule checking | Yes | Yes | Implemented | Review flat ERC and the hierarchy, supply and role checks exposed by `CircuitLibrary::coppertrace_erc`. Structural validity alone cannot establish solvability. |
| Exact linear MNA solve and replay | Limited | Out of scope | Implemented | `LinearMnaSystem` and `AcMnaSystem` reject malformed shapes and duplicate identities even after edits. Elimination requires certified nonzero pivots. Replay checks the stored equations. Reassemble to check the original circuit. |
| Primitive-device simulation | Limited | Out of scope | Partial | See [simulation limits](#simulation-limits) for the distinction between exact linear replay, imported Newton proposals, nonlinear tolerance checks and transient error control. |
| Reusable land patterns and pads | Yes | Yes | Implemented | Shared patterns retain pad shapes, independent package models and optional fallback body envelopes. |
| Pin-to-pad maps | Yes | Yes | Implemented | Explicit mappings relate electrical pins to physical pads. Unmapped copper can still obstruct a proposed route. |
| Component placement | Yes | Draft export | Partial | Design-scoped rules cover fixed, relative, aligned, regional, rotational and side constraints. Bounded search uses conservative package clearance. Optional cardinal access probes report blocked and indeterminate directions per mapped terminal and layer. They reuse route, pad, board, keepout and escape predicates. Global, thermal and large-board optimization remain open. |
| Board outline and cutouts | Yes | Draft export | Implemented | `BoardContour` stores lines, circular arcs and cubic Béziers. `BoardBoundaryGeometry` selects the exterior minus cutouts. Check query certainty before using an inset or clearance. Cubic offsets may be indeterminate. See [projection boundaries](#projection-boundaries). |
| Physical stackup/material handles | Partial | Rules | Partial | Authored material handles resolve through HyperPhysics. Homogeneous, dimensionless Dk and Df feed supported microstrip and stripline screens. Reports distinguish unavailable, invalid, conflicting and uncertain properties. These estimates omit general field solving, anisotropy, asymmetric coupling and frequency-dependent losses. |
| Net classes and differential-pair intent | Yes | Electrical classes | Implemented | Typed rules bind nets, routes, inheritance, via styles, minimum and preferred widths, clearance, length, via limits, reference planes, pair targets, spacing, bounded neck-down transitions, skew and phase groups. |
| Traces and vias with retained net identity | Yes | Out of scope | Partial | Ordered lines, arcs and cubic Béziers pass through Hyperpath and semantic JSON. SVG, KiCad and CAM have distinct projection contracts. |
| Copper zones and keepouts | Yes | Out of scope | Implemented | Retain clearance, priority, solid or hatch fill, land connection, thermal, keepout and island policy. Inspect the stitching grid budget, rejected candidates and fabrication evidence. |
| Routing and router handoff | Capacity autorouter plus solver protocol | Out of scope | Partial | `RoutingSolution::quality_report` compares straight centerline lengths with `terminal_mst_length()`. Shared junctions can give stretch below one. See [routing evidence](#routing-evidence) for search, interchange and measurement limits. |
| Routing reproducibility and exact pad certification | Pipeline diagnostics | Out of scope | Implemented | Reports retain policy, grid counts, pass and connection limits, total and peak expansions and typed exhaustion. The 19-net corpus checks work ceilings, reruns, JSON connections and applied layouts. Benchmark timings have no acceptance threshold. |
| Routing iteration visualization | Pipeline visualization state | Out of scope | Implemented | `NegotiatedRouteReport::iteration_svg` renders a selected pass and layers. `replay_html` embeds frames, navigation, conflict and failure metrics, status and finite projection evidence. Retained nodes and typed conflicts remain authoritative. |
| Automatic tuning-intent synthesis | Manual tuning declarations | Out of scope | Implemented | `PcbLayout::synthesize_phase_tuning` tries bounded excursions on both sides of selected spans. It publishes intent only after checking the candidate group. Inspect considered work, obstacles, skew, pair translation and candidate limits before applying intent or copper. |
| `csgrs` materialization | Internal render IR | Out of scope | Partial | Materialization retains source owners for mixed contours, pads, routes, vias, pours, artwork and process layers. Line-only routes use exact round strokes. A geometric blocker can permit a transformed capsule after radius and length checks. A curved segment selects a binary64 stroke for the whole route. Inspect projections separately from predicate certainty. |
| Source-addressable DRC handoff | Internal checks | External KiCad | Partial | Review authored keepouts, slots, component envelopes and process layers alongside board rules. Unsupported impedance estimates and out-of-tolerance results have source-addressable evidence and an advisory or blocking policy. Unresolved offsets can yield `geometry-uncertainty`. |
| Checked release workflow | Yes | Validation/export | Implemented | `CheckedDesign::release_report` and `CheckedProject::release_report` combine resolved placement, ERC, materialization, DRC, fabrication integrity, CAM replay and assembly reconciliation. Inspect `ReleaseReport::release_blockers` on success. Construction failures return typed stage errors. |
| Project CLI | Dev/render/export commands | Manifest providers, `check` / `snapshot` / `bom` / exports / `release` | Implemented | `hypercircuit.toml` selects named designs, providers and optional material declarations. Direct JSON inputs have no implicit material catalog. Inspect check and release status separately from emitted artifacts. See the [command guide](README.md#useful-api). |
| Schematic layout/rendering | Yes | Yes | Partial | Reusable multipart definitions carry pins and graphics. Placements reference units. Fluent wiring, automatic schematic generation, atomic edits, SVG and hierarchical KiCad exchange preserve the circuit as connectivity authority. Layout optimization and broader third-party graphics remain open. |
| KiCad import/export | Export | Draft export | Partial | Board, library, project, rule and schematic adapters support selected subsets. See [projection boundaries](#projection-boundaries) for decimal, slot, curve, rule and hierarchy limitations. |
| LCEDA export/import | No | Draft export | Partial | Pro `.epro2` export and baseline-relative import cover selected placement, track, via, zone, outline, symbol, label, junction and wire edits. Retain libraries, assignments, stackup, constraints, keepouts, curves and connectivity from the baseline. Native editor conformance and broader archives remain open. |
| Gerber X2, Excellon and IPC-D-356 | Yes | Out of scope | Partial | Replay checks selected X2 attributes and nonempty geometry, Excellon 4:6 scaling, tooling, plating, hits and slots, IPC net and pin records, manifest hashes and counts. These checks cannot establish identity of every emitted shape. |
| BOM and pick-and-place | Yes | Partial | Implemented | Parse and reconcile fitted BOM, position, rotation, side and DNP CSV by logical reference. Missing fitted placements block review. Hyperparts owns procurement. |
| 2D/3D preview | Yes | Review artifacts | Partial | PCB SVG and routing replay retain source fields and checked binary64 inputs. Angles follow the board coordinates. Placement and bounds can lose small separations. Exact-Z stackup reports retain source identities. Drill, slot and mask operations report failures. OBJ, VRML and self-contained glTF/GLB support selected triangle scenes. STEP and unsupported scene features remain omissions. The named glTF preview uses binary32 coordinates. |
| JSON/editor interchange | Circuit JSON | JSON snapshots | Partial | Only semantic JSON v30 and editor history v15 are accepted. See [semantic replay](#semantic-replay) for version boundaries, validation, undo and conflicts. Distributed session transport remains open. |
| Library/registry workflow | Yes | Parts crates | Partial | Semver catalogs, lockfiles, source pins and digests support local verification. `PartLibraryArtifact` joins electrical, symbolic, footprint and mapping records. `CircuitPackageStore` checks schema, identity and version on load. Authenticated network transport remains external. |
| End-to-end representative-board tests | Yes | Yes | Implemented | See [completion gates](#completion-gates) for the separate fixtures and their feature requirements. |
| Local routing-capacity refinement | Adaptive capacity depth | Out of scope | Implemented | `NegotiatedGridMode::LocallyRefined` combines coarse crossings with active nodes inside validated rectangular regions. Search skips inactive axes and preserves diagonal conflicts. The channel fixture uses 59 active nodes versus 169 on its global fine grid. |
| Automatic routing-capacity synthesis | Adaptive capacity depth and pipeline diagnostics | Out of scope | Implemented | `PcbLayout::adaptive_negotiated_autoroute` expands and merges conflict or failure regions on a fine lattice. Each round retains its report and proposals. Review refinement, region and no-progress limits. The channel fixture completes after one refinement. |
| Bounded any-angle routing | Pipeline visibility routing | Out of scope | Implemented | `NegotiatedPlanarTopology::AnyAngle` bounds visible neighbours. Exact segment clearance can find crossings without a shared grid resource. A completed candidate still needs board validation and materialization. |

## Simulation limits

For DC and AC, inspect both the solve result and residual evidence.
The dense solver stores a square matrix and performs up to cubic
scalar work. A net voltage and a branch current can share a spelling.
Repeated identities within either family are invalid. Accepted replay
certifies the equations as stored, including any edits made by the
caller. A singular system, an unresolved pivot and a denied work
request have different outcomes.

Linear models include resistors, independent sources, controlled
current sources and reactive companions. AC uses rectangular phasors
and positive angular frequencies. Independent sources without a
specified AC excitation have zero small-signal amplitude. A sweep
retains the frequency order, complex replay and squared magnitudes.

Constant, step, piecewise-linear, pulse, damped sine and exponential
stimuli feed transient analysis. Source events can shorten a step.
Linear runs support backward Euler and trapezoidal companions with
fixed steps or bounded step doubling. Piecewise-linear models have a
bounded active-region solver.

For Shockley diodes, Newton proposals use imported coefficients from
a lossy linearization. Exact solution of a proposal alone cannot
certify the nonlinear operating point. Inspect true-law replay and
the chosen voltage and current tolerances at each accepted endpoint.
A mixed R/C/L and diode run uses fixed steps. Body-tied three-terminal
N/P MOSFETs use the square-law cutoff, triode and saturation regions.
An accepted DC point can feed small-signal AC. Keep the provenance of
the imported diode coefficients or the MOSFET region and derivatives
with the AC result. A residual within tolerance may be nonzero.

Arbitrary expression stimuli, dynamic MOSFET capacitance, body effect,
subthreshold and reverse-channel behaviour, adaptive nonlinear steps,
higher-order BDF and sparse large-system integration remain open.

## Routing evidence

Start with `RoutingProblemReport::from_layout`. Preserve the aliases
between logical nets and Hyperpath IDs. Review handoff omissions,
including any loss of grouping or via process intent on reconstruction.

- Negotiated A* routes selected nets over a bounded grid. Uniform,
  feature-aligned and locally refined grids differ in which terminals
  and crossings are searchable. The feature-aligned grid adds coordinates
  from terminals, boundaries, copper and rules, with bounded fine-pitch
  neighbourhoods and differential-pair translations.
- Orthogonal, equal-span 45-degree and bounded any-angle searches have
  different edge sets. Opposing diagonals can claim a crossing cell.
  Exact segment-distance checks can expose additional conflicts.
  Retain the failed passes, expansion counts and policy with the result.
  The expansion allowance limits states per connection. A pair shares
  one allowance. It does not bound total work or memory. Queue costs
  saturate at the maximum unsigned 64-bit value.
- Board boundaries, cutouts, scoped keepouts, fixed lines, vias and
  placed pads constrain the search. Pad tests account for the mounting
  face and local and placement rotations for circles, rectangles,
  rounded rectangles, obrounds and polygons. Unmapped pads can obstruct
  copper. Regional widths and clearances can split emitted routes.
  Layer, direction, escape and via-style policies further restrict edges.
- Paired lanes use translated bends and synchronized vias. Bounded
  neck-down transitions use the emitted widths and terminal spacing.
  Length tuning checks the retained target and excursion region.
  Atomic phase tuning checks the group, obstacles and skew before
  publication. With geometry enabled, a candidate repour can supply
  realized-zone evidence. An unresolved clearance can prevent acceptance.
- The [tscircuit router](https://github.com/tscircuit/tscircuit-autorouter)
  handoff projects terminals and rectangular obstacles to finite
  SimpleRouteJson. Rounding can shift or shrink an enclosing box.
  Review the global width, multilayer terminal choices and obstacle
  reductions. Import preserves the decimal values in the reply.
  Layer changes require explicit via process policy. Check the candidate
  and the resulting board separately.

### Measuring a candidate

`RoutingSolution::quality_report` sums straight centerline lengths.
For each net with at least two terminals, `terminal_mst_length()`
returns the Euclidean minimum spanning tree length using just the
terminal centers. The report returns their sum.

For example, take terminals (2,5), (8,5), (5,2) and (5,8). The tree
uses three sides of length √18. Four spokes meeting at (5,5) have
total length 12, less than 3√18. Excess can be negative and stretch
can be below one. Stretch requires a positive tree length and a
successful division. A missing route, an unsupported curve or an
unresolved length can withhold totals. Even a complete measurement
cannot establish connectivity or clearance.

The [retained corpus](tests/routing_corpus.rs) checks deterministic
completion and work ceilings. The [benchmark](benches/routing.rs)
times the router separately from the quality check. Larger public
datasets, standardized history, incremental and memory metrics and
dense BGA workloads remain open.

## Projection boundaries

- **Board and route geometry.** Exact lines, circular arcs and cubic
  Béziers can survive semantic replay. A display path or a finite CAM
  file is a projection. Check the operation's certainty receipt and
  the source history separately. `PcbLayout::materialize` unions exact
  round strokes for a line-only route. An arc or cubic segment switches
  the entire route, including straight neighbours, to a binary64 polyline
  and polygonal stroke. Inputs round to nearest with even ties. A
  failed conversion retains the field and Hyperreal error. A vanished
  half-width or radial vector blocks the stroke. Arc sampling uses a
  finite sagitta target. Cubic subdivision tests the distance of both
  rounded interior controls to each closed chord, including the end
  caps. Ambiguous floating-point comparisons use a strict predicate on
  those binary64 values. Each polygonal cap has twelve edges between
  side contacts. A native zero-length outline edge can trigger a retry
  as rectangles with sixteen-sided joints. Undecided predicates and
  resource failures stop admission. The report and fabrication manifest retain the
  requested targets without identifying which stroke succeeded.
  Neither the targets nor `MaterializationContext::STRICT`
  certify the final copper outline against the original route. Input
  rounding, midpoint arithmetic, joins and caps can change the result.
- **Straight strokes.** Line-only routes, straight artwork edges and
  routed slots use a disk sweep with radius half the full width.
  If the direct stroke is blocked, a transformed capsule requires a
  positive radius and nonzero chord under the selected policy.
  Work and storage refusals stop that attempt. Inspect the outer
  work receipt for cancellation. If the capsule also fails, inspect
  `GeometryMaterializationError::StrokeRetry` for the first blocker
  and follow the source chain for the second failure.
- **Profile failures.** For a failed polygon, straight stroke or
  rounded pad, inspect `GeometryMaterializationError::Profile` for the
  feature and follow its source chain.
  A native edge failure and an exact construction
  blocker require different remedies. A 3D review can omit an
  individual body and keep its instance and profile error in
  `Pcb3dAssemblyOmission::ComponentBodyProfileFailed`. A missing
  cutter appears as `DrillProfileFailed`. Review layers may still
  contain material where that opening was intended.
- **Zone realization.** For solid pours without thermals or pruning,
  drop a cutter only after a decided empty regularized intersection.
  A geometric blocker leaves it in the signed fill. A resource
  refusal stops the operation. Disconnected-island removal needs
  a same-net intersection test when candidate copper is present.
  With a minimum area, each component needs a supported integral
  and a decided comparison. Equality retains the component.
- **Layer images.** A requested copper or process union can fail
  independently of its source features. Inspect `LayerImageError`
  on the image and in 3D, DRC or fabrication diagnostics. A missing
  profile or a populated blocker prevents use of the union. An
  empty profile with no blocker is a completed result.
- **Drill subtraction.** Thermal vias and 3D review use the same
  planar difference. A blocked round cutter can retry as four quarter
  disks. A routed slot uses the complete cutter. Work or storage
  refusal stops the affected cut. Inspect the enclosing work receipt
  for cancellation. A failed thermal cut aborts materialization.
  A failed review cut leaves an omission on its layer. If a later
  tool requires rebuilding copper from individual features, replay
  only the successful earlier cuts and the new tool. The report
  records planar success even if the cut removes no material,
  empties the profile or leaves a shape that fails extrusion.
- **KiCad PCB.** Copper lines and directed arcs, placements,
  vias, zones, stackup and model references have subset round trips.
  Inspect decimal projections on dimensions, positions, rotations and
  model transforms. A required nonzero size or scale rounding to zero
  returns `KiCadExportError::DegenerateDimension`. Retry the original
  layout at higher precision. Copper and outline arcs require certified
  endpoints and chord order. A full copper turn emits two half turns
  with a shared antipode and imports as two routes. A decimal triple
  that collapses or changes direction fails with `ProjectedArc`.
  Check radius, tangency, clearance and connectivity separately.
  Centered horizontal and vertical oval drills have slot mappings.
  Other slot orientations or offsets may reduce to a round cutter
  diameter with a report. Cubic tracks are omitted and cubic edges
  become chords. Both produce omission records.
- **Rules and schematics.** The project companion carries class defaults
  and exact-name assignments. The rules companion can enforce minimum
  width and clearance and maximum length and via count. Inspect losses
  for inheritance, wildcard matches, via styles, impedance and regional
  intent. Standalone libraries and multipart sheets preserve supported
  records. Reconcile projected graphics, coalesced wires, labels, sheet
  links and ports against circuit truth. An import cannot certify the
  original geometry from decimal coordinates.
- **Manufacturing.** Gerber profiles support lines and circular arcs.
  Cubic profiles require an explicit positive chord-error policy.
  The same local cubic test precedes six-place CAM rounding. The
  manifest records contour, segment, requested distance and leaf
  count. Export checks that each line and generated chord moves on
  the metric 4.6 grid. Arcs must retain their full-turn status and
  both radial vectors must have the same nonzero squared length
  relative to the encoded center. For partial turns, the strict
  radial cross sign must agree with the integer grid, preserving
  minor, half and major sweeps. The radius and angle can still
  change and new intersections remain possible. Inspect independent
  parse results, assembly reconciliation,
  DRC dispositions and omissions before release. Clean evidence under
  one profile cannot certify a factory process.
- **Review.** LCEDA uses stable identities against the baseline. 3D model
  resolution records model index, content digest and scene evidence.
  Unsupported assets can leave an omission or a fallback envelope.
  Inspect projection loss separately from geometric validation.

## Semantic replay

Use `SemanticDocument::from_json` for version 30 and
`DesignHistory::from_json` for version 15 with a version 30 document.
Both reject duplicate keys and validate the retained design. Write
explicit symbol definitions, typed bundle members, model references,
pad rotations and directed board spans. A symbol placement selects its
drawing by identity. A package body describes its envelope separately
from the land pattern's model references.

Supply a design revision even for a new document. Histories carry an
explicit replay base and log, including an empty log after compaction.
`FabricationManifest::from_json` requires version 10 with the recorded
Gerber revisions, test points and connectivity omissions. Decoding a
manifest alone does not establish that its files match those claims.
Recheck edited inventories with `verify_files`. Package integrity
requires one canonical copy. [Release replay](docs/manufacturing-release.md#fabrication-evidence)
also checks the semantic PCB identity, bundled fabrication paths,
catalog roles and integrity, omission and CAM issue counts.

Keep the document revision distinct from the schema version. Atomic
edit batches can attach or remove containers and edit circuit, schematic
and board records. Complete-definition writes conflict with narrower
writes to that definition. Container presence conflicts with stale
nested writes. Independent edits can rebase. Inverse batches preserve
positions while undo and redo advance the revision. Replay requires
contiguous history and can refuse compacted revisions.

## Workspace ownership audit

Use `hypercircuit` for the electrical model and layout.
Author the device model, terminal bindings, land pattern and pin-to-pad
mapping explicitly. Mesh metadata cannot establish any of those relations.

## Vocabulary placement

These are public Hypercircuit names with all features enabled.
Use the [feature guide](README.md#features) to select a subset.

### Circuits and simulation

`Circuit`, `DeviceModel`, `DevicePin`,
`CircuitInstance`, `Net`, `RailIntent`, `Bus`, `BusSlice`, `CircuitPort`,
`SourceStimulus`, `SourceWaveform`, `SourceWaveformPoint`,
`CircuitModuleParameter`, `CircuitModuleParameterTarget`,
`CircuitModuleParameterOverride`,
`ShockleyDiode`, `DiodeNewtonPolicy`, `DiodeNewtonIteration`,
`DiodeResidualReplayReport`,
`MosfetPolarity`, `SquareLawMosfet`, `MosfetRegion`,
`MosfetNewtonPolicy`, `MosfetOperatingPoint`,
`MosfetResidualReplayReport`, `AcOperatingPoint`,
`AcOperatingPointDeviceKind`, `AcOperatingPointProvenance`,
`AcNonlinearLinearization`,
`AcSmallSignalSweepReport`.

### Authoring and symbols

`Design`, `CheckedDesign`, `DesignCheckReport`, `PartDefinition`,
`PartDefinitionHandle`, `PartInstance`, `PartSymbolUnit`,
`SymbolUnitPlacement`, `PortablePartDefinition`, `PartLibraryArtifact`,
`CircuitPackageStore`, `PublishedPartLibrary`,
`KiCadPartLibraryImportOptions`, `KiCadPartLibraryImportReport`,
`KiCadLibraryImportOmission`, `NetHandle`, `BusHandle`,
`BusSliceHandle`, `PortHandle`, `InstanceHandle`,
`PinHandle`, `Part`, `PartPin`, `Footprint`, `SourceLocation`,
`AuthoringTarget`, `AuthoringAction`, `AuthoringTrace`, `DesignSourceMap`,
`DesignValidationIssue`, `DesignDiagnostic`, `Symbol`, `SymbolPin`,
`SchematicSymbolDefinitionId`, `SchematicSymbolDefinition`,
`SchematicSymbolUnit`, `SchematicGraphic`, `SchematicGraphicFill`.

### Layout and manufacturing

`Route`, `RouteHandle`, `Via`, `ViaHandle`, `Zone`, `ZoneHandle`, `Keepout`,
`KeepoutHandle`, `PlacementRule`, `PlacementConstraintHandle`,
`ViaStyleRule`, `ViaStyleHandle`, `NetClassRule`, `NetClassHandle`,
`DifferentialPairRule`, `DifferentialPairHandle`, `LengthTuningRule`,
`LengthTuningPatternHandle`, `PhaseTuningGroupRule`, `PhaseTuningGroupHandle`,
`DesignModule`, `DesignModuleInstance`, `CheckedProject`, `ModuleBuildError`,
`LandPattern`, `LandPatternBody`, `LandPatternPad`, `PadPinMap`, `PcbPlacement`, `BoardOutline`,
`BoardContour`, `BoardContourSegment`,
`PcbStackup`, `NetClass`, `ResolvedNetClass`, `DifferentialPair`,
`DifferentialPairNeckdown`, `PcbRoute`, `PcbVia`,
`CopperZone`, `PcbKeepout`, `RouteConstraintRegion`, `RouteRuleRegion`, `EscapePolicy`,
`ViaStyle`, `ViaStyleSpan`, `LengthTuningPattern`, `PhaseTuningGroup`,
`PlacementPinAccessPolicy`, `PlacementPinAccessDirection`,
`PlacementPinAccessStatus`, `PlacementPinAccessProbeEvidence`,
`PlacementPinAccessTerminalEvidence`, `PlacementPinAccessIssue`,
`PlacementPinAccessScore`, `PlacementPinAccessReport`,
`PhaseTuningReport`, `PhaseTuningStatus`, `PhaseTuningIssue`,
`PhaseTuningObstacle`, `Pcb3dModelFormat`,
`Pcb3dModelReference`, `Pcb3dModelTransform`, `Pcb3dModelResolver`,
`Pcb3dComponentModel`, `Pcb3dModelResolutionEvidence`, `Pcb3dAssemblyReport`,
`Pcb3dSubtractionEvidence`, `Pcb3dSubtractionKind`, `Pcb3dSceneObject`,
`Pcb3dSceneObjectKind`, `Pcb3dGltfReport`, and `Pcb3dCoordinateEncoding`.

### Routing and measurement

`NegotiatedGridMode`, `NegotiatedGridRefinementRegion`,
`NegotiatedPlanarTopology`, `RouteDirection`, `NegotiatedGridEvidence`,
`NegotiatedAdaptiveRoutePolicy`, `NegotiatedAdaptiveRouteStatus`,
`NegotiatedAdaptiveRouteRound`, `NegotiatedAdaptiveRouteReport`,
`NegotiatedRoutePolicy`, `NegotiatedRouteIteration`,
`NegotiatedRouteNodeState`, `NegotiatedRouteNetState`,
`NegotiatedRouteConflictGeometry`, `NegotiatedRouteConflictState`,
`NegotiatedRouteIterationState`, `NegotiatedRouteWorkEvidence`,
`NegotiatedRouteFailure`, `NegotiatedDifferentialPairEvidence`,
`NegotiatedDifferentialPairNeckdownEvidence`,
`NegotiatedRouteConstraintEvidence`, `NegotiatedRouteRuleRegionEvidence`,
`NegotiatedEscapePolicyEvidence`, `NegotiatedViaStyleEvidence`, and
`NegotiatedRouteReport`. Deterministic comparison additionally uses
`RoutingQualityStatus`, `RoutingQualityIssue`, `RoutingQualityNetEvidence`, and
`RoutingQualityReport`.

These types belong to `hypercircuit`. A pad profile can become a
`hypercurve::CurveRegion2` during materialization. The circuit layer
retains its source and net.

### Editing and hierarchy

`DesignEdit`, `DesignEditBatch`,
`DesignEditId`, `EditTarget`, `EditAddress`, `EditReplayReport`,
`ConcurrentCommitReport`, `DesignRevision`, `ReversibleDesignEdit`,
`DesignHistory`, `DesignHistoryReplayReport`, `LayoutModule`, `LayoutModuleInstance`,
`LayoutTransform`, `PlacementGroup` and `LayoutAssembly`.
For candidate repours inspect `PhaseTuningZoneCollisionMode`,
`PhaseTuningRealizedZoneEvidence` and `PhaseTuningRealizedZoneStatus`.

## Completion gates

These six requirements define the practical workflow target. Use
separate fixtures to locate failures. Passing several fixtures cannot
demonstrate that one model passes the entire sequence.

1. Author a hierarchical board with typed pins, buses, rules, footprints,
   placements, mixed contours, routes, zones and keepouts. Check
   [authoring](tests/authoring.rs), [layout modules](tests/layout_module.rs)
   and [curved outlines](tests/curved_outline.rs).
2. Preserve source and net identity through structural ERC, Hyperpath,
   materialization and HyperDRC. Check the flat and hierarchical reports
   in [workflow](tests/workflow.rs) and the [routing corpus](tests/routing_corpus.rs).
3. Export and reimport the supported KiCad and fabrication subsets with
   explicit losses. Reconcile Gerber, Excellon, BOM and pick-and-place
   results. The [representative board](tests/release_workflow.rs),
   [curved routes](tests/curved_routing.rs), [stitching](tests/stitching.rs)
   and [LCEDA](tests/lceda.rs) exercise different boundaries.
4. Simulate a mixed linear, nonlinear and transient circuit with retained
   stimuli. Check every accepted endpoint against the retained equations
   in [simulation](tests/simulation.rs). The [MOSFET tests](tests/mosfet.rs)
   separately exercise a square-law common-source stage.
5. Generate reviewable schematic, PCB and 3D outputs from one retained
   design. See the [review bundle](examples/review_bundle.rs) and the
   representative board. The [CLI tests](tests/cli.rs) also run the
   compiled executable through project discovery, checks, snapshots,
   review and release.
6. Keep these checks in CI and keep electrical meaning out of the
   geometry kernel. The workspace runs the default suite and selects
   all features for the board tests. The [interchange tests](tests/interchange.rs)
   reject geometry claims as a substitute for an authored circuit.
   Review the ownership boundary separately when
   changing dependencies or public types.

From the workspace root, run the board suites with the same features
as the CI step. The default suite alone omits feature-gated tests.
Test and example links in this document refer to the source checkout.

```sh
cargo test --locked -p hypercircuit --all-features \
  --test authoring --test layout_module --test release_workflow --test workflow \
  --test cli --test interchange --test curved_outline --test curved_routing \
  --test edit --test fabrication --test kicad_schematic --test readme --test routing_corpus --test autoroute \
  --test stitching --test lceda --test simulation --test mosfet \
  -- --format pretty --color never --test-threads=2
```

## Practical-equivalence verdict

The July 2026 review recorded a pass for the workflows selected at
that time. The fixtures above exercise specific subsets on the current
revision. They do not establish parity with later external releases,
universal exact interchange, manufacturing sign-off or coverage of
every combination of features. A regression in any gate reopens the
workflow assessment.
