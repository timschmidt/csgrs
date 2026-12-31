# HyperCircuit

HyperCircuit is the semantic circuit and PCB layer of the Hyper workspace. It
keeps electrical identity, hierarchy, interfaces, simulation intent,
schematics, layout intent, fabrication evidence, and release policy connected
without treating a solver matrix, drawing, or mesh as the source of truth.

Core circuit values use `hyperreal::Real`. Numerical solvers and external tools
are proposal adapters: accepted circuit results retain exact residual replay or
an explicit uncertainty boundary.

The crate ranges from a small exact-aware Modified Nodal Analysis (MNA) model
to optional PCB authoring, routing, KiCad exchange, manufacturing release, and
HyperDRC handoff. Features let applications select only the layers they need.

During materialization, profile construction and placement transforms
use the selected predicate policy. Inspect the consumed certainty and
handle `GeometryMaterializationError::Construction`,
`DrcHandoffOmission::ProfileConstruction` and
`FabricationPackageError::Construction` before interpreting an empty
result. Each retains its native cause.

## Circuit residual enclosures

The opt-in `interval-residuals` feature adds `residual::CircuitResidualProgram`.
It associates a validated Hypersolve expression source with ordered net-voltage,
branch-current and component-parameter inputs, retaining nominal values, units,
provenance and equation labels. Input domains are native dyadic Cartesian products;
repeated parameter occurrences share a symbol. Express correlated tolerances through
shared latent inputs instead of declaring independent lanes.

`LinearMnaSystem::residual_program` snapshots its exact matrix/RHS and unknown order
into that same carrier. It cannot recover the stamps that produced the matrix.
`enclose` retains the circuit association and Hypersolve's full-domain regularity,
residual and derivative evidence. Its Jacobian includes every input, so parameter
columns expose sensitivities. The evidence's `matrix` projection feeds existing
Hyperlattice operations. Hypersolve and Hyperinterval remain the numerical authority.

`Excluded` proves that one residual cannot vanish anywhere in the input product.
`NotExcluded` proves neither existence nor uniqueness of a circuit operating point.
`Empty` denotes an empty product; it is separate from invalid input, insufficient
regularity evidence, arithmetic/resource failure and cancellation. Domain guards
use sufficient enclosures and can reject a mathematically valid dependent expression.
The expression grammar is Hypersolve's existing grammar; this feature does not add
an exponential node, automatic device lowering, or a nonlinear/DAE root solver.

Graph work/structural entry limits and native arithmetic budgets are explicit and
shared through each operation. Precision is grid spacing, not a final-width bound.
Scalar payload/refinement, metadata strings, total heap bytes and cancellation
within scalar/native operations are not wholly bounded by these budgets. Definitions,
ordered metadata and domains must be replayed through validated constructors;
serialized proof flags and cached derivatives do not establish a certificate.

## What HyperCircuit is for

A circuit design has several related representations:

```text
parts + models + nets + hierarchy + intent
                    │
          ┌─────────┼───────────┐
          ▼         ▼           ▼
     simulation  schematic   PCB layout
          │                     │
          ▼                     ▼
    exact replay       routing / geometry / DRC
                                │
                                ▼
                  fabrication + assembly release
```

HyperCircuit keeps stable typed identities across those branches. A net remains
the same semantic net when lowered into MNA unknowns, schematic wires,
Hyperpath routing carriers, CSGRS copper geometry, HyperDRC findings, Gerber
attributes, and assembly outputs.

Ownership is deliberately separated:

- HyperCircuit owns circuit, schematic, PCB, and release semantics.
- [Hyperpath](https://github.com/timschmidt/csgrs/tree/main/crates/hyperpath) owns routed-path geometry and exact path
  predicates.
- [CSGRS](https://github.com/timschmidt/csgrs) composes profiles and solids for materialization.
- [HyperDRC](https://github.com/timschmidt/csgrs/tree/main/crates/hyperdrc) owns readiness policy and findings.
- [Hyperphysics](https://github.com/timschmidt/csgrs/tree/main/crates/hyperphysics) owns physical property models.
- [Hypersolve](https://github.com/timschmidt/csgrs/tree/main/crates/hypersolve) accepts coupled residual systems.

## Primary types

- `Circuit` is the retained electrical model: nets, buses, ports, rails,
  device models, instances, manual stamps, stimuli, module parameters, and
  child circuits.
- `CircuitId`, `NetId`, `ComponentId`, `DeviceModelId`, `CircuitInstanceId`,
  `PortId`, and the other ID wrappers prevent accidental cross-domain identity
  mixing.
- `DeviceModel` and `DeviceModelKind` describe supported electrical behavior;
  `CircuitInstance` binds model pins to nets and supplies exact parameters.
- `LinearStamp`, `MnaProblem`, `LinearMnaSystem`, and `MnaUnknown` are the
  executable linear MNA layer.
- `ResidualReplayReport`, `LinearSolveReport`, and nonlinear/AC/transient
  reports distinguish a proposal from its checked result.
- `CircuitLibrary`, `SubcircuitInstance`, and `CircuitModuleParameter` model
  reusable hierarchy and parameter forwarding.
- `SchematicLayout` and its symbol/wire/sheet types retain presentation
  without duplicating logical connectivity.
- With `layout`, `PcbLayout` and its land-pattern, placement, route, via, zone,
  stackup, rule, tuning, and test-intent types retain board semantics.
- With `interchange`, `SemanticDocument` is the versioned deterministic
  persistence boundary.
- With `drc`, `ReleaseReport` and `HyperDrcReadinessReport` connect design
  semantics to release blockers and evidence.

## Installation

This guide targets hypercircuit 0.3.0 and Rust 1.95 or newer.
Run the commands below from the root of a
[CSGRS source checkout](../../readme.md). The core has no default features.
Use `-p hypercircuit` to select this workspace package.

```sh
cargo check -p hypercircuit
cargo check -p hypercircuit --features layout,interchange
```

## Quick start

This one-node conductance problem lowers to exact MNA, solves it, and replays
the residual:

<!-- quickstart:start -->
```rust
//! Solve and replay a single shunt conductance with no source.

use hypercircuit::{
    AdapterKind, Circuit, CircuitId, CircuitResult, ComponentId, LinearStamp, Net, NetId, Real,
    TransientPolicy,
};

/// Stamp the two-unit conductance to ground and check that its sole voltage is zero.
fn main() -> CircuitResult<()> {
    let output = NetId::new("out")?;
    let circuit = Circuit::new(
        CircuitId::new("conductance")?,
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
    .with_net(Net {
        id: output.clone(),
        is_ground: false,
    })
    .with_stamp(LinearStamp::Conductance {
        component: ComponentId::new("g1")?,
        part: None,
        pos: Some(output),
        neg: None,
        conductance: Real::from(2),
    });

    let system = circuit.linear_mna_system()?;
    let solution = system.solve_exact()?;
    assert!(solution.replay.accepted);
    assert_eq!(solution.candidate, vec![Real::zero()]);
    Ok(())
}
```
<!-- quickstart:end -->

Run the repository copy with:

```sh
cargo run -p hypercircuit --example basic
```

The example uses a manual stamp. For a circuit built from `DeviceModel`
and `CircuitInstance` values, call `Circuit::linear_mna_from_devices`.
It samples independent sources at time zero.

## Useful API

The generated Rust documentation contains full signatures and report fields.
The groups below cover the useful public surface.

### Circuit identity, models, and validation

- core model: `Circuit`, `Net`, `Bus`, `BusSlice`, `CircuitPort`,
  `RailIntent`, `CircuitInstance`, `DeviceModel`, `DeviceModelKind`,
  `DevicePin`, `PinBinding`, `CircuitParameter`;
- identity: the types in `identity`, including circuit, component, net, pin,
  port, layout, package, event, route, via, zone, and tuning IDs;
- policy: `TransientPolicy`, `AdapterKind`, `PortDirection`,
  `PinElectricalKind`, `PortSignalType`, `RailKind`, `MosfetPolarity`;
- validation: `Circuit::validate`, `CircuitValidationReport`,
  `CircuitValidationIssue`, and `CircuitCertificationReport`;
- intent: `DesignIntent`, `NetIntent`, `FunctionalRole`,
  `FunctionalBinding`, `PartSelectionIntent`, `ResolvedPartEvidence`,
  `SourceSpan`, and their validation reports.

Builder methods on `Circuit` add nets, buses, ports, rails, models, instances,
stamps, stimuli, module parameters, and subcircuits while preserving stable
identity.

### Linear MNA and exact replay

- `Circuit::linear_mna_system` lowers authored `LinearStamp` values.
- `Circuit::linear_mna_from_devices` lowers supported device instances.
- `LinearMnaSystem::solve_exact` performs certified-pivot dense elimination
  and replays its own candidate.
- `LinearMnaSystem::replay_candidate` evaluates exact `A*x-b` residuals for an
  external proposal.
- `MnaProblem`, `LinearStamp`, `MnaUnknown`, `LinearSolveReport`, and
  `ResidualReplayReport` expose the equation and evidence model.

Supported stamps include conductance, current and voltage sources,
voltage-controlled current sources, and transient capacitor and inductor
companions. Assembly, solve and replay require distinct unknowns in
both real and AC systems. A net and a branch can share a name. If you
edit the columns, keep candidate values in the same order. Replay
certifies only the stored equations. Reassemble to check against the
original circuit. The solver requires a certified nonzero pivot at
each step. Inspect `solution.replay.accepted` before using the candidate.

### Transient, events, and behavior

- sources: `SourceStimulus`, `SourceWaveform`, `SourceWaveformPoint`;
- one-step simulation: `transient_step`, `transient_step_at`,
  `TransientStepReport`, `ReactiveState`;
- bounded series: `transient_run`, `TransientRunPolicy`,
  `TransientAdaptation`, `TransientRunReport`, `TransientRunStatus`;
- stateful execution: `TransientSession`, `TransientSessionStep`,
  `TransientSessionAuditReport`;
- exact breakpoints: `ExactBreakpointProvider`, `ExactBreakpointSchedule`,
  `earliest_exact_breakpoint_after`;
- events: `CircuitEventAgenda`, `CircuitEventRequest`, `CircuitEvent`,
  phase/kind/target/cause types, lifecycle records, counters, replay, and
  deterministic fingerprints;
- behavior: `BehaviorRuntime`, `CircuitEventHandler`, `BehaviorContext`,
  `BehaviorQueue`, and `SelectiveEventMailbox`;
- asynchronous cooperative behavior behind `behavior-async`:
  `AsyncBehaviorRuntime` and `AsyncCircuitBehavior`;
- reproducible randomness: `StochasticStream`, `StochasticSample`, and
  `RandomDrawId`.

Constant, step, piecewise-linear, periodic pulse, damped-sine, and dual-edge
exponential stimuli keep exact timing parameters. Adaptive linear runs compare
replayed full and half steps under caller-authored bounds.

### Nonlinear DC and AC

- piecewise-linear: `PiecewiseLinearDevice`, `PiecewiseLinearSegment`,
  `solve_piecewise_linear`, and its bounded active-region report;
- diodes: `ShockleyDiode`, `DiodeNewtonPolicy`,
  `solve_shockley_diode_newton`, diode transient step/run reports;
- MOSFETs: `SquareLawMosfet`, `MosfetRegion`, `MosfetNewtonPolicy`,
  `solve_square_law_mosfet_newton`, `Circuit::solve_mosfet_dc`;
- AC: `AcMnaSystem`, `AcStamp`, `Phasor`, `AcExcitation`,
  `AcOperatingPoint`, `AcSolveReport`, and sweep reports.

Diode Newton steps use binary64 tangents for proposals. The solver
imports those coefficients as exact dyadics and replays the Shockley
law at the damped candidate. Check `DiodeNewtonSolveReport::status`.
A converged point may still have `replay.exact_zero == false`.
`AcOperatingPoint::from_diode_newton` checks the solver evidence and
retains this qualification. The body-tied-source Shichman–Hodges MOSFET
uses exact regional derivatives and excludes dynamic capacitance, body
effect, subthreshold and reverse-channel behavior.

### Hierarchy, interfaces, and packages

- hierarchy: `CircuitLibrary`, `SubcircuitInstance`,
  `SubcircuitPortBinding`, `flatten`, `flatten_with_scopes`,
  `CircuitFlatteningReport`;
- parameters: `CircuitModuleParameter`,
  `CircuitModuleParameterTarget`, and overrides;
- typed bundles: `SignalBundle`, `SignalBundleMember`, `Modport`,
  `SignalBundleEndpoint`, `SignalBundleLibrary`;
- design modules with `layout`: `DesignModule`, `DesignModuleInstance`,
  `CheckedProject`;
- package resolution: `CircuitPackageCatalog`, `PackageRequirement`,
  `CircuitPackageLock`, `PackageDigest`, and, with `interchange`,
  `CircuitPackageStore`;
- portable library artifacts with `interchange`: `CircuitLibraryArtifact`,
  `PartLibraryArtifact`, and portable part definitions.

Hierarchy validation rejects recursion and missing or incompatible bindings.
Flattening produces stable path-qualified identities and deterministic scope
maps.

### ERC and semantic authoring

- ERC: `electrical_rule_check`, `ErcRuleDeck`, `ErcReport`,
  `ConfiguredErcReport`, `ErcFinding`, `ErcRuleId`, and severity types;
- high-level authoring with `layout`: `Design`, `CheckedDesign`, `Part`,
  `PartDefinition`, `PartInstance`, typed handles, authoring traces, and source
  maps;
- reusable symbols and footprints with `layout`: `PartSymbolUnit`, `SymbolUnitPlacement`,
  `Footprint`, `LandPattern`, and pin-to-pad maps.

ERC covers driven-net conflicts, undriven inputs, power-source evidence,
no-connect misuse, ground/signal role mismatches, and copper-trace handoff
issues. It is electrical-intent review, not analog stability proof.

### Schematics and KiCad schematic exchange

- drawing model: `SchematicLayout`, `SchematicSymbolDefinition`,
  `SchematicSymbol`, `SchematicWire`, labels, sheets, sheet ports/links,
  graphics, presentation, and validation reports;
- generation: `auto_schematic`, `SchematicAutoLayoutPolicy`,
  `SchematicAutoLayoutReport`;
- rendering: schematic SVG options, reports, and numeric projections;
- KiCad: schematic import/export reports, book import/export, numeric
  projection/import evidence, and typed omissions.

Schematic objects point back to circuit identities. They do not create a
second connectivity model.

### PCB layout, placement, and routing

Available with `layout`:

- board model: `PcbLayout`, `BoardOutline`, `BoardContour`,
  `BoardBoundaryGeometry`, `PcbStackup`, and stackup-layer types;
- libraries and placement: `LandPattern`, pads, graphics, 3D model references,
  `PcbPlacement`, placement constraints, `PlacementSolvePolicy`, and reports;
- routing: `PcbRoute`, `PcbRouteSegment`, `PcbVia`, `ViaStyle`, `NetClass`,
  `DifferentialPair`, `RouteConstraintRegion`, `RouteRuleRegion`,
  `EscapePolicy`;
- zones and finishing: `CopperZone`, fill/island/stitching policy and evidence;
- tuning: `LengthTuningPattern`, `PhaseTuningGroup`, synthesis/realization
  policies and reports;
- hierarchy: `LayoutModule`, `PlacementGroup`, `LayoutAssembly`, and composed
  layout reports;
- panels and tests: `PanelDefinition`, rails, coupons, fiducials, tooling,
  separation features, `DesignForTestIntent`, test access, boundary scan,
  programming, and power-domain requirements.

`BoardOutline::boundary_geometry(policy)` builds the filled substrate and
returns a Hypercurve `Provisional<Result<BoardBoundaryGeometry, _>>`.
Use `classify_point`, `inset`, `contains_disc`, `contains_segment`, or
`contains_axis_aligned_box` on the board. Each takes a
`hyperlimit::PredicatePolicy` and returns a
`Provisional<Result<Classification<_>, _>>`.

Call `certified()` to require that the operation consumed no approximate
terminal. Handle the inner error or uncertain classification separately.
Use `Provisional::map` to keep a construction or inset receipt while
querying the result. A strict query on its own describes only that step.

`RoutingProblemReport::from_layout` lowers placed-pad terminals, path rules,
keepouts, fixed copper, and aliases into Hyperpath. Keep the problem's net
aliases for `RoutingSolution::from_hyperpath`. It restores logical nets,
assigns a fresh route ID per segment and reuses each matching source via
at most once, in source order. A new via gets a fresh ID and the default
mask. Check the omissions for missing mask intent, then validate the
resulting layout before accepting the proposal.

`PcbRoute::to_hyperpath` checks one common `WireWidth` for lines, arcs
and cubics. A zero-width centerline can be exchanged, but board copper
requires positive width.

`PcbLayout::negotiated_autoroute` and
`adaptive_negotiated_autoroute` provide bounded deterministic proposal
engines. Their policies and reports retain grid topology, refinements, passes,
expansions, conflicts, failures, differential-pair evidence, via styles,
and regional rules. `iteration_svg` and `replay_html` render that evidence.

For board SVGs and routing previews, inspect `PcbSvgProjection` to see
the binary64 inputs to drawing arithmetic. The requested decimal places
control only the audit text. Placement and bounds use binary64, so keep
the native layout for measurements and clearance checks.

Use `RoutingSolution::quality_report` for straight centerline measurements.
Both the report and its per-net entries offer `terminal_mst_length()`.
The Euclidean minimum spanning tree uses only terminal centers.
A shared junction can shorten the route below this baseline, so stretch
can be below one. Check connectivity and clearance separately.

The tsCircuit adapter rounds coordinates and sizes to binary64 and then
to a fixed number of decimal places for SimpleRouteJson. Inspect
`TscircuitSimpleRouteJsonReport` for the emitted numbers and omissions.
Pass the router's original reply text to the importer so it can read
each decimal exactly. Review `TscircuitRoutingImportReport` and check
connectivity and clearance on the board before accepting the candidate.

KiCad PCB import and export require `layout`. Inspect
`KiCadImportReport` for assumptions and omissions and
`KiCadExportReport` for decimal projections and omissions. A required
nonzero size or scale that rounds to zero produces
`KiCadExportError::DegenerateDimension`. Retry the retained layout
with more decimal places. Check the projected board separately for
changes in connectivity and clearance.

### Geometry, fabrication, DRC, and release

- `layout` enables `coordinates` and `assembly`. The former supplies
  manufacturing coordinate frames, orientations and transforms. The latter
  handles BOM, pick-and-place, DNP, variants and CSV round-trip audit.
- `geometry` enables `materialize` for copper and process features, layer
  images, drill hits, projection evidence and 3D assembly and glTF reports.
- `geometry` also enables `fabrication` for Gerber/X3, Gerber Job,
  Excellon, IPC-D-356, version 10 manifests and contour policy.
- `drc` adds CAM round-trip checks, `HyperDrcHandoff`, material-property
  evidence, `HyperDrcReadinessReport` and the `workflow` types `ReleaseOptions`,
  `ReleaseReport` and `ReleaseBlocker`.
- `drc` and `interchange` together enable `manufacturing_release` for
  directory and ZIP bundles, signatures, verification and comparison.

See [manufacturing release](docs/manufacturing-release.md) for the CLI and
bundle contract. A line-only route uses exact round strokes. An arc or
cubic segment selects a binary64 polyline and polygonal stroke for the
whole route. Even with `MaterializationContext::STRICT`, review the
materialization report's `projections` alongside `predicate_certainty`.
A certified predicate on projected copper cannot certify its fidelity
to the source.

### Interchange, editing, and external tools

Available with `interchange` unless noted:

- `SemanticDocument`, schema constants and deterministic JSON;
- `ProjectManifest`, named design providers, project/material metadata;
- `DesignEdit`, `DesignEditBatch`, `DesignHistory`, revisions, undo/redo,
  optimistic rebasing, merge conflicts, and replay reports;
- KiCad symbol/footprint library import;
- `IntelligentPcbExchangeAdapter`, subprocess adapter, IPC-2581 inspection,
  manifests, packages, and limits;
- release-artifact catalogs and portable paths;
- `LcedaProExportReport` and baseline-relative import with `lceda`.

The `hypercircuit` binary requires `drc` and `interchange`. It reads
a direct `SemanticDocument` or selects a provider via `hypercircuit.toml`.
Use `check` for validation and `snapshot` to write the resolved semantic
document as JSON. Use `bom`, `export-kicad` and `export-svg` for individual
outputs. Build a bundle with `release build`. Run the built-in help for
arguments and the other release subcommands.

```sh
cargo run -p hypercircuit --features drc,interchange --bin hypercircuit -- --help
```

Read semantic JSON v30 with `SemanticDocument::from_json` and history v15
with `DesignHistory::from_json`. Both require a current document with
an explicit design revision. Histories also require a replay base and log.
Author electrical connectivity and pin-to-pad mappings in HyperCircuit.

### Multiphysics handoffs

- `PhysicalElectricalPort`, `ElectromechanicalPort`, and `ThermalPort`;
- `CoupledResidualBlock` and `to_hypersolve_problem`;
- `ElectrothermalRcReport`;
- `CircuitAdapterReport` and `ElectrothermalTraceFixture`.

These are boundary records. HyperCircuit does not embed a general field solver.

## Features

| Feature | Adds |
|---|---|
| default | circuit model, exact dense MNA/replay, transient, nonlinear DC, AC, events, hierarchy, ERC, schematic, package resolution |
| `behavior-async` | cooperative asynchronous behavior callbacks |
| `interval-residuals` | residual and Jacobian enclosures over dyadic input boxes |
| `dispatch-trace` | Hyperreal computation-path evidence |
| `layout` | PCB authoring, placement, routing, tuning, panel, assembly, KiCad PCB and tsCircuit exchange |
| `geometry` | CSGRS materialization, fabrication geometry, 3D scene reports |
| `drc` | HyperDRC and Hyperphysics property handoff; implies `geometry` |
| `interchange` | semantic JSON, project manifests, edit history, KiCad library import, packages and release artifacts |
| `lceda` | EasyEDA/LCEDA Pro adapter; implies `interchange` |

Features are cumulative where shown in `Cargo.toml`: `geometry` and
`interchange` include `layout`, `drc` includes `geometry`, and `lceda` includes
`interchange`.

## Guarantees and boundaries

- Stable typed identities connect circuit, schematic, PCB, fabrication,
  assembly, and report records.
- Exact MNA rows, unknown order, parameters, source times, domains, and
  residuals remain structured and replayable.
- A numerical tolerance or finite projection is never presented as an exact
  proof. Adapter omissions and uncertainty remain typed.
- The built-in dense solver is intended for small systems and certification
  paths. Sparse matrices, general DAE solving, dynamic MOSFET effects,
  adaptive nonlinear multistep integration, and field solvers are external
  adapter territory.
- Layout geometry belongs to Hyperpath/Hypercurve/CSGRS; readiness policy
  belongs to HyperDRC. HyperCircuit retains semantic source identity through
  those calls.
- KiCad, Gerber, IPC-D-356, SVG, glTF, EasyEDA, and tsCircuit cannot represent
  every retained concept. Import/export reports enumerate numeric projection
  and semantic omissions.
- Manufacturing release is deterministic evidence packaging, not fabrication
  certification.
- Performance measurements and machine-neutral routing
  work units have separate evidence. [PERFORMANCE.md](PERFORMANCE.md)
  covers dense MNA. The [routing corpus](CAPABILITY_MATRIX.md#routing-evidence)
  checks expansion limits.

The [capability matrix](CAPABILITY_MATRIX.md) lists the tested workflow
subsets, projection limits and commands for exercising the board release gates.

## Examples

Choose the feature set in the left column when running these examples.

| Features | Examples |
|---|---|
| default | `basic`, `analytic_sources`, `transient_run`, `diode_transient`, `mosfet_dc`, `mixed_signal_session`, `parameterized_module`, `signal_bundles`, `hierarchical_schematic`, `kicad_schematic` |
| `layout` | `ac_sweep`, `nonlinear_ac`, `auto_schematic`, `declarative_board`, `layout_module`, `advanced_routing`, `phase_tuning`, `kicad_roundtrip`, `tscircuit_router_handoff` |
| `interchange` | `kicad_library_import`, `semantic_edit` |
| `geometry` | `review_bundle` |
| `drc` | `curved_fabrication` |
| `drc,interchange` | `easyduino_nano`, `easyduino_uno`, `easyduino_esp32`, `easyduino_esp32s3`, `easyduino_rp2040`, `easyduino_stm32f103` |
| `lceda` | `lceda_pro_export` |

```sh
cargo run -p hypercircuit --features layout --example advanced_routing
cargo run -p hypercircuit --features interchange --example semantic_edit -- --help
cargo run -p hypercircuit --features drc,interchange --example easyduino_nano
```

`advanced_routing` writes replay files under `target/advanced-routing-replay`.
The Easyduino examples exclude zones and aggregate layer images and
report readiness findings and handoff omissions. The full-pipeline
benchmark retains zones and aggregate images.

To exercise exact editing, use a fresh output path for the board and
its optional project and rule files. Existing files can be overwritten.
This example changes the first imported segment to 1/3 mm, undoes the
edit, reloads the history from JSON in memory and redoes it. The output
board stores 0.333333333 mm. Review the reported projection and omissions.

```sh
cargo run -p hypercircuit --features interchange --example semantic_edit -- crates/hyperdrc/tests/fixtures/rule-export.kicad_pcb edited.kicad_pcb kicad-segment-0 1 3
```

## References

Circuit analysis and simulation:

- C.-W. Ho, A. Ruehli, and P. Brennan,
  [“The Modified Nodal Approach to Network Analysis”](https://doi.org/10.1109/TCS.1975.1084079),
  *IEEE Transactions on Circuits and Systems*, 1975.
- Laurence W. Nagel,
  [*SPICE2: A Computer Program to Simulate Semiconductor Circuits*](https://www2.eecs.berkeley.edu/Pubs/TechRpts/1975/9602.html),
  UCB/ERL M520, 1975.
- D. A. Calahan,
  [“Computer-Aided Network Design—Modified Nodal Analysis”](https://doi.org/10.1109/TCT.1967.1082701),
  *IEEE Transactions on Circuit Theory*, 1967.
- H. Shichman and D. A. Hodges,
  [“Modeling and Simulation of Insulated-Gate Field-Effect Transistor Switching Circuits”](https://doi.org/10.1109/JSSC.1968.1049902),
  *IEEE Journal of Solid-State Circuits*, 1968.
- Lawrence Livermore National Laboratory,
  [SUNDIALS IDA](https://computing.llnl.gov/projects/sundials/ida), the
  DAE/BDF adapter family named by `TransientPolicy::IdaDaeAdapter`.

Geometry, routing, and coupled systems:

- Chee K. Yap,
  [“Towards Exact Geometric Computation”](https://doi.org/10.1016/0925-7721(95)00040-2),
  *Computational Geometry* 7, 1997.
- Larry McMurchie and Carl Ebeling,
  [“PathFinder: A Negotiation-Based Performance-Driven Router for FPGAs”](https://www.cs.cmu.edu/~440/Pathfinder.pdf),
  FPGA 1995. HyperCircuit adopts the bounded negotiation pattern, not the FPGA
  resource model.
- Sebastian Cortes Garcia, Herbert De Gersem, and Sebastian Schöps,
  [“A Structural Analysis of Field/Circuit Coupled Problems Based on a Generalised Circuit Element”](https://doi.org/10.1007/s11075-019-00686-x),
  *Numerical Algorithms*, 2020.

Interchange and manufacturing:

- KiCad,
  [official file-format documentation](https://dev-docs.kicad.org/en/file-formats/).
- Ucamco,
  [Gerber Layer and Job Format specifications](https://www.ucamco.com/en/gerber/downloads).
- IPC,
  [IPC-D-356B bare-board electrical test format](https://shop.electronics.org/ipc-d-356/ipc-d-356-standard-only).
- IPC,
  [IPC-2581C manufacturing-description transfer standard](https://shop.ipc.org/ipc-2581/ipc-2581-standard-only).
- Khronos Group,
  [glTF 2.0 specification](https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html).
- tsCircuit,
  [SimpleRouteJson protocol](https://github.com/tscircuit/tscircuit-autorouter#input-format-simpleroutejson).

## Acknowledgements

HyperCircuit is built on the Hyperreal, Hypersolve, Hyperlattice, Hyperlimit,
Hypercurve, Hyperpath, CSGRS, HyperDRC, and Hyperphysics crates. Its exchange
layers also depend on the work of the KiCad, Ucamco, IPC, Khronos, tsCircuit,
EasyEDA/LCEDA, serde, and Rust communities.

The EasyDuino regression fixtures preserve their upstream licensing and
provenance in `tests/fixtures/easyduino/UPSTREAM_LICENSE.txt`. Thanks to the
authors of the circuit-analysis, routing, exact-geometry, and coupled-system
references above for making the implementation boundaries reviewable.

## Development

```sh
cargo fmt --all -- --check
cargo test -p hypercircuit --all-features --all-targets
cargo clippy -p hypercircuit --all-features --all-targets -- -D warnings
RUSTDOCFLAGS="-D warnings" cargo doc -p hypercircuit --all-features --no-deps --document-private-items
cargo check -p hypercircuit --all-features --benches
```

## License

HyperCircuit is licensed under Apache-2.0 as declared in `Cargo.toml`.

## Extension protocol

Extensions follow the stack-wide [admission protocol](../../docs/admission.md).
It defines the exactness, certainty, boundary, cache, validation, and evidence
requirements shared by the Hyper crates.
