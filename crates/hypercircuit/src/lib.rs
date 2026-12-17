//! Circuit modeling, electrical checks and exact residual replay.
//!
//! Start with [`Circuit`] for a flat graph or [`CircuitLibrary`] for reusable
//! definitions. Check [`Circuit::validate`] for structural and scalar issues.
//! Use [`CircuitLibrary::coppertrace_erc`] to include declared global nets,
//! source counts and functional roles. Validation does not imply solvability.
//!
//! Modified nodal analysis (MNA) lowers supported devices into equations.
//! [`LinearMnaSystem::solve_exact`] supplies a candidate and replay evidence.
//! Inspect the producing solver's status and tolerances before reusing a
//! result. A nonlinear operating point may satisfy a residual tolerance
//! without proving an exact zero. Exhaustion and unresolved comparisons
//! can prevent a decision.
//!
//! Feature `layout` adds PCB authoring and assembly. `geometry` adds
//! materialization and fabrication. Materialization has its own explicit
//! predicate policy. With `drc`, review all release blockers and coverage.
//! `interchange` enables native semantic documents. Projected manufacturing
//! and display formats can lose precision or omit unsupported data.
//! `behavior-async` enables asynchronous event handlers, `interval-residuals`
//! exposes interval checks in `residual` and `lceda` adds the LCEDA adapter.
//!
//! # Check a supply before and after connecting its external source
//!
//! A structurally valid graph can still lack a required power source.
//!
//! ```
//! use hypercircuit::{
//!     AdapterKind, Circuit, CircuitId, CircuitLibrary, CircuitPort, CopperTraceErcIssue,
//!     DesignIntent, Net, NetId, NetIntent, NetKind, NetScope, PortDirection, PortId,
//!     TransientPolicy,
//! };
//!
//! let root = CircuitId::new("board").unwrap();
//! let rail = NetId::new("VCC").unwrap();
//! let board = Circuit::new(root.clone(), TransientPolicy::Static, AdapterKind::Dc)
//!     .with_net(Net { id: rail.clone(), is_ground: false });
//! let mut library = CircuitLibrary { root: root.clone(), circuits: vec![board] };
//! let intent = DesignIntent {
//!     nets: vec![NetIntent {
//!         circuit: root, net: rail.clone(), kind: NetKind::PowerSupply,
//!         scope: NetScope::Local, net_class: None, nominal_value: None,
//!     }],
//!     ..DesignIntent::default()
//! };
//! assert!(library.validate().is_valid());
//! assert!(matches!(library.coppertrace_erc(&intent).issues.as_slice(),
//!     [CopperTraceErcIssue::PowerSupplySourceCount { net, sources }]
//!         if net == &rail && sources.is_empty()));
//!
//! library.circuits[0].ports.push(CircuitPort {
//!     id: PortId::new("external").unwrap(), net: rail,
//!     direction: PortDirection::PowerInput, optional: false,
//! });
//! assert!(library.coppertrace_erc(&intent).is_valid());
//! ```

// Rustdoc follows router borrows into selected polynomial fields to render auto traits.
#![cfg_attr(doc, recursion_limit = "256")]

/// Strict policy for circuit-owned scalar comparisons, including net and
/// rail validation. Geometry materialization carries a separate context.
pub(crate) const PREDICATE_POLICY: hyperlimit::PredicatePolicy =
    hyperlimit::PredicatePolicy::STRICT;

pub mod ac;
pub mod adapter;
#[cfg(feature = "layout")]
pub mod assembly;
#[cfg(feature = "layout")]
pub mod authoring;
#[cfg(feature = "layout")]
pub mod autoroute;
pub mod behavior;
#[cfg(feature = "layout")]
pub mod coordinates;
pub mod coupling;
#[cfg(feature = "drc")]
pub mod drc;
#[cfg(feature = "interchange")]
pub mod edit;
pub mod erc;
pub mod error;
pub mod event_simulation;
#[cfg(feature = "geometry")]
pub mod fabrication;
pub mod hierarchy;
pub mod identity;
#[cfg(feature = "interchange")]
pub mod intelligent_exchange;
pub mod intent;
#[cfg(feature = "interchange")]
pub mod interchange;
pub mod interface;
#[cfg(feature = "layout")]
mod json;
#[cfg(feature = "layout")]
pub mod kicad;
#[cfg(feature = "layout")]
pub mod kicad_import;
#[cfg(feature = "interchange")]
pub mod kicad_library;
pub mod kicad_schematic;
#[cfg(feature = "layout")]
pub mod layout;
#[cfg(feature = "layout")]
pub mod layout_module;
#[cfg(feature = "lceda")]
pub mod lceda;
#[cfg(feature = "geometry")]
pub mod legacy_csgrs;
#[cfg(all(feature = "drc", feature = "interchange"))]
pub mod manufacturing_release;
#[cfg(feature = "geometry")]
pub mod materialize;
pub mod mna;
pub mod model;
pub mod mosfet;
pub mod nonlinear;
pub mod package;
#[cfg(feature = "layout")]
pub mod panel;
#[cfg(feature = "layout")]
pub mod placement;
mod predicate;
#[cfg(feature = "layout")]
pub mod preview;
#[cfg(feature = "layout")]
pub mod project;
#[cfg(feature = "interchange")]
pub mod project_manifest;
#[cfg(feature = "interchange")]
pub mod release_artifact;
#[cfg(feature = "interval-residuals")]
pub mod residual;
#[cfg(feature = "layout")]
pub mod route_constraints;
#[cfg(feature = "layout")]
pub mod routing;
pub mod schematic;
pub mod schematic_auto;
mod sexp;
pub mod simulation;
#[cfg(feature = "layout")]
pub mod stitching;
#[cfg(feature = "layout")]
pub mod test_intent;
#[cfg(feature = "layout")]
pub mod tscircuit_routing;
#[cfg(feature = "drc")]
pub mod workflow;

/// Linearize supported devices around a checked bias and replay complex equations at the
/// requested frequencies.
pub use ac::{
    AcAnalysisError, AcDeviceLoweringIssue, AcDeviceLoweringReport, AcExcitation, AcMnaSystem,
    AcNonlinearLinearization, AcOperatingPoint, AcOperatingPointDeviceKind, AcOperatingPointError,
    AcOperatingPointProvenance, AcResidualReplayReport, AcSmallSignalSweepReport, AcSolveReport,
    AcStamp, AcSweepPoint, AcSweepReport, Phasor,
};
/// External solver proposals retain the declared tolerance and whether residual replay was
/// recorded.
pub use adapter::{AdapterKind, CircuitAdapterReport, ElectrothermalTraceFixture};
/// Group fitted parts for assembly and compare parsed placement and BOM data with the
/// retained design.
#[cfg(feature = "layout")]
pub use assembly::{
    ASSEMBLY_DATA_SCHEMA, ASSEMBLY_DATA_VERSION, AssemblyComponentV2, AssemblyCsvDialect,
    AssemblyCsvDocument, AssemblyCsvField, AssemblyDataV2, AssemblyDnpRow, AssemblyEvidence,
    AssemblyInputIssue, AssemblyOutputs, AssemblyPartOverride, AssemblyRoundTripIssue,
    AssemblyRoundTripReport, AssemblyVariant, AssemblyVariantIssue,
    AssemblyVariantValidationReport, BomLine, PickAndPlaceRow,
};
/// Built-in parts supply reusable starting definitions for the fluent authoring API.
#[cfg(feature = "layout")]
pub use authoring::parts;
/// Construct circuits and boards with typed handles, then use checked designs and source
/// maps for diagnostics.
#[cfg(feature = "layout")]
pub use authoring::{
    AuthoringAction, AuthoringTarget, AuthoringTrace, BusHandle, BusSliceHandle, CheckedDesign,
    Design, DesignBuildError, DesignCheckReport, DesignDiagnostic, DesignSourceMap,
    DesignValidationIssue, DifferentialPairHandle, DifferentialPairRule, Footprint, InstanceHandle,
    Keepout, KeepoutHandle, LengthTuningPatternHandle, LengthTuningRule, NetClassHandle,
    NetClassRule, NetHandle, Part, PartDefinition, PartDefinitionHandle, PartInstance, PartPin,
    PartSymbolUnit, PhaseTuningGroupHandle, PhaseTuningGroupRule, PinHandle,
    PlacementConstraintHandle, PlacementRule, PortHandle, Route, RouteHandle, SourceLocation,
    Symbol, SymbolPin, SymbolUnitPlacement, Via, ViaHandle, ViaStyleHandle, ViaStyleRule, Zone,
    ZoneHandle, pin,
};
/// Negotiated routing reports conflicts, remaining work and the status of the proposed
/// paths.
#[cfg(feature = "layout")]
pub use autoroute::{
    NegotiatedAdaptiveRoutePolicy, NegotiatedAdaptiveRouteReport, NegotiatedAdaptiveRouteRound,
    NegotiatedAdaptiveRouteStatus, NegotiatedDifferentialPairEvidence,
    NegotiatedDifferentialPairNeckdownEvidence, NegotiatedEscapePolicyEvidence,
    NegotiatedGridEvidence, NegotiatedGridMode, NegotiatedGridRefinementRegion,
    NegotiatedPlanarTopology, NegotiatedRouteConflictGeometry, NegotiatedRouteConflictState,
    NegotiatedRouteConstraintEvidence, NegotiatedRouteFailure, NegotiatedRouteIteration,
    NegotiatedRouteIterationState, NegotiatedRouteNetState, NegotiatedRouteNodeState,
    NegotiatedRoutePolicy, NegotiatedRouteReport, NegotiatedRouteRuleRegionEvidence,
    NegotiatedRouteStatus, NegotiatedRouteWorkEvidence, NegotiatedRouterError,
    NegotiatedViaStyleEvidence,
};
/// Poll asynchronous handlers against the retained event protocol.
#[cfg(feature = "behavior-async")]
pub use behavior::{AsyncBehaviorRuntime, AsyncBehaviorStatus, AsyncCircuitBehavior};
/// Schedule handlers and selectively consume messages while keeping the event record
/// authoritative.
pub use behavior::{
    BehaviorContext, BehaviorError, BehaviorQueue, BehaviorRuntime, CircuitEventHandler,
    SelectiveEventMailbox,
};
/// Carry units, axes, viewing side and handedness across manufacturing coordinate frames.
#[cfg(feature = "layout")]
pub use coordinates::{
    AxisDirection, CoordinateFrame2, CoordinateTransformError, Handedness, LengthUnit,
    PanelToBoardTransform, RigidTransform2, RotationConvention, ViewConvention,
};
/// Bind electrical and physical ports to shared residuals and inspect the electrothermal
/// response.
pub use coupling::{
    CoupledResidualBlock, ElectromechanicalPort, ElectrothermalRcReport, PhysicalElectricalPort,
    ThermalPort,
};
/// Project board, material and process evidence into native checks and inspect omissions
/// separately from violations.
#[cfg(feature = "drc")]
pub use drc::{
    DrcCopperLayerImage, DrcDielectricMaterialEvidence, DrcHandoffOmission, DrcProcessLayer,
    DrcReadinessError, DrcReadinessPolicy, HyperDrcHandoff, HyperDrcReadinessReport,
    ImpedanceTargetPolicy, PCB_LOSS_TANGENT_PROPERTY, PCB_RELATIVE_PERMITTIVITY_PROPERTY,
    PcbDielectricProperty, PcbMaterialPropertyIssue, PcbMaterialPropertyLibrary,
};
/// Replay revision-checked changes to circuit and layout state using the recorded history
/// schema.
#[cfg(feature = "interchange")]
pub use edit::{
    ConcurrentCommitReport, DESIGN_HISTORY_MIN_MIGRATABLE_VERSION, DESIGN_HISTORY_SCHEMA,
    DESIGN_HISTORY_VERSION, DesignEdit, DesignEditBatch, DesignEditError, DesignHistory,
    DesignHistoryAction, DesignHistoryError, DesignHistoryMigrationReport,
    DesignHistoryReplayReport, DesignRevision, EditAddress, EditReplayReport, EditTarget,
    ReversibleDesignEdit,
};
/// Check electrical connections and authored roles, preserving endpoint evidence and
/// failures of admission.
pub use erc::{
    ConfiguredErcReport, CopperTraceErcIssue, CopperTraceErcReport, ErcEndpoint, ErcFinding,
    ErcIssue, ErcReport, ErcRuleDeck, ErcRuleId, ErcSeverity, RoleNetKind, SupplySource,
};
/// Inspect the circuit failure before consuming a result, including any denied solver work.
pub use error::{CircuitError, CircuitResult};
/// Order events and breakpoints deterministically and retain the lifecycle and stochastic
/// draw evidence for replay.
pub use event_simulation::{
    CircuitEvent, CircuitEventAgenda, CircuitEventAgendaError, CircuitEventCause,
    CircuitEventCounters, CircuitEventKind, CircuitEventLifecycleAction,
    CircuitEventLifecycleRecord, CircuitEventPhase, CircuitEventReplayIssue,
    CircuitEventReplayReport, CircuitEventRequest, CircuitEventTarget, CircuitEventValidationIssue,
    CircuitEventValue, CircuitSimulationFingerprint, ExactBreakpointError, ExactBreakpointProvider,
    ExactBreakpointSchedule, LogicValue, StochasticSample, StochasticStream, StochasticStreamError,
    earliest_exact_breakpoint_after,
};
/// Produce fabrication files and a manifest with the declared unit and projection choices.
#[cfg(feature = "geometry")]
pub use fabrication::{
    FABRICATION_MANIFEST_SCHEMA, FABRICATION_MANIFEST_VERSION, FabricationContourProjectionPolicy,
    FabricationExportOptions, FabricationFile, FabricationFileKind, FabricationIntegrityIssue,
    FabricationLengthUnit, FabricationManifest, FabricationManifestError, FabricationManifestFile,
    FabricationPackage, FabricationPackageError, FabricationTestPoint, FabricationTestPointKind,
    GERBER_JOB_FORMAT_REVISION, GERBER_JOB_SCHEMA_REVISION, GERBER_LAYER_FORMAT_REVISION,
};
/// Compare independently parsed production files to the exported copper, drill and
/// connectivity evidence.
#[cfg(feature = "drc")]
pub use fabrication::{
    FabricationCamRoundTripIssue, FabricationCamRoundTripReport,
    FabricationExcellonRoundTripEvidence, FabricationGerberRoundTripEvidence,
    FabricationIpc356RoundTripEvidence,
};
/// Validate reusable definitions and flatten them while retaining original paths and local-
/// to-flat maps.
pub use hierarchy::{
    CircuitFlatteningReport, CircuitLibrary, CircuitLibraryValidationIssue,
    CircuitLibraryValidationReport, FlattenedCircuitScope, HierarchyError, IntentHierarchyError,
    SubcircuitInstance, SubcircuitPortBinding,
};
/// Use exact scalar expressions for circuit quantities. A strict comparison may remain
/// undecided.
pub use hyperreal::Real;
/// Keep exact authored spellings in distinct identity types so pins, nets, routes and
/// events cannot be interchanged.
pub use identity::{
    AssemblyVariantId, BoardId, BranchId, BundleEndpointId, BundleMemberId, BusId, BusSliceId,
    CircuitEventId, CircuitId, CircuitInstanceId, CircuitPackageName, ComponentId, DesignEditId,
    DeviceModelId, DifferentialPairId, EscapePolicyId, KeepoutId, LandPatternGraphicId,
    LandPatternId, LayoutModuleId, LengthTuningPatternId, ModportId, NetClassId, NetId, PadId,
    PartRef, PhaseTuningGroupId, PinRef, PlacementConstraintId, PlacementGroupId, PortId,
    RandomDrawId, RouteConstraintRegionId, RouteId, RouteRuleRegionId, SchematicLabelId,
    SchematicSheetId, SchematicSheetLinkId, SchematicSheetPortId, SchematicSymbolDefinitionId,
    SchematicSymbolId, SchematicWireId, SignalBundleId, SubcircuitInstanceId, ViaId, ViaStyleId,
    ZoneId,
};
/// Inspect bounded IPC-2581 XML and exchange packages through declared external adapter
/// contracts.
#[cfg(feature = "interchange")]
pub use intelligent_exchange::{
    INTELLIGENT_EXCHANGE_SCHEMA, INTELLIGENT_EXCHANGE_VERSION, IntelligentPcbExchangeAdapter,
    IntelligentPcbExchangeAdapterIdentity, IntelligentPcbExchangeError, IntelligentPcbExchangeFile,
    IntelligentPcbExchangeFormat, IntelligentPcbExchangeManifest, IntelligentPcbExchangePackage,
    IntelligentPcbExchangeRequest, Ipc2581XmlInspection, Ipc2581XmlPolicy,
    SubprocessIntelligentPcbExchangeAdapter, inspect_ipc2581_xml,
    intelligent_exchange_adapter_available,
};
/// Retain source spans, functional roles, exact quantities and part resolution evidence
/// across elaboration.
pub use intent::{
    DesignIntent, DesignIntentIssue, DesignIntentValidationReport, DimensionedValue,
    FunctionalBinding, FunctionalBindingTarget, FunctionalRole, FunctionalRoleAssignment,
    FunctionalRoleTarget, NetIntent, NetKind, NetScope, PartClass, PartSelectionIntent,
    QuantityDimension, ResolvedPartEvidence, SemanticOrigin, SemanticTarget, SourcePosition,
    SourceSpan,
};
/// Read versioned native JSON through validation and inspect any migrations before reusing
/// the document.
#[cfg(feature = "interchange")]
pub use interchange::{
    SEMANTIC_SCHEMA, SEMANTIC_SCHEMA_MIN_MIGRATABLE_VERSION, SEMANTIC_SCHEMA_VERSION,
    SemanticDocument, SemanticInterchangeError, SemanticMigrationReport, SemanticMigrationStep,
};
/// Bind a complete directional view of a named signal bundle to ordinary hierarchy ports.
pub use interface::{
    BundlePortBinding, Modport, ModportMember, SignalBundle, SignalBundleBindingError,
    SignalBundleEndpoint, SignalBundleLibrary, SignalBundleMember, SignalBundleValidationIssue,
    SignalBundleValidationReport,
};
/// Review rounding, projected rules and omissions when exporting KiCad board geometry.
#[cfg(feature = "layout")]
pub use kicad::{
    KiCadDesignRuleProjection, KiCadExportError, KiCadExportOmission, KiCadExportOptions,
    KiCadExportReport, KiCadNumericProjection, KiCadProjectNetClassProjection,
};
/// Inspect imported PCB geometry and numeric assumptions before adopting the supported
/// KiCad subset.
#[cfg(feature = "layout")]
pub use kicad_import::{
    KiCadImportError, KiCadImportOmission, KiCadImportOptions, KiCadImportReport,
    KiCadNumericImport,
};
/// Build portable part definitions from supported standalone KiCad symbols and footprints.
#[cfg(feature = "interchange")]
pub use kicad_library::{
    KiCadLibraryImportError, KiCadLibraryImportOmission, KiCadLibraryNumericImport,
    KiCadPartLibraryImportOptions, KiCadPartLibraryImportReport,
};
/// Exchange schematic drawings and sheet links with KiCad while retaining circuit-owned
/// electrical identities.
pub use kicad_schematic::{
    KiCadSchematicBookExportOptions, KiCadSchematicBookExportReport, KiCadSchematicBookFile,
    KiCadSchematicBookImportReport, KiCadSchematicExportError, KiCadSchematicExportOmission,
    KiCadSchematicExportOptions, KiCadSchematicExportReport, KiCadSchematicImportError,
    KiCadSchematicImportOmission, KiCadSchematicImportReport, KiCadSchematicNumericImport,
    KiCadSchematicNumericProjection, KiCadSchematicSheetImport, KiCadSchematicSheetProjection,
    KiCadSchematicSymbolProjection, KiCadSchematicWireProjection,
};
/// Declare board topology, stackup and routing rules before resolving placement and
/// materializing geometry.
#[cfg(feature = "layout")]
pub use layout::{
    BoardBoundaryGeometry, BoardBoundaryGeometryError, BoardContour, BoardContourSegment,
    BoardOutline, BoardSide, CopperZone, CopperZoneConnection, CopperZoneFill,
    CopperZoneIslandPolicy, CopperZoneStitchingPolicy, DifferentialPair, DifferentialPairCheck,
    DifferentialPairNeckdown, DrillShape, EscapePolicy, KeepoutScope, LandPattern, LandPatternBody,
    LandPatternGraphic, LandPatternGraphicPrimitive, LandPatternPad, LayerRole, LayoutDimension,
    LayoutDimensionError, LayoutValidationIssue, LayoutValidationReport, LengthTuningPattern,
    LengthTuningSide, NetClass, NetClassCheck, NetClassResolutionError, PadDimension,
    PadGeometryError, PadGeometryIssue, PadPinMap, PadShape, Pcb3dModelFormat, Pcb3dModelReference,
    Pcb3dModelTransform, PcbDesignRules, PcbKeepout, PcbLayout, PcbPlacement, PcbRoute,
    PcbRouteSegment, PcbStackup, PcbVia, PhaseTuningGroup, PlacementAnchor, PlacementConstraint,
    PlacementConstraintKind, PlacementResolutionIssue, PlacementResolutionReport, Plating,
    ResolvedNetClass, RouteCheck, RouteConstraintRegion, RouteDirection, RouteGeometryError,
    RouteRuleRegion, RoutingNetAliases, StackupLayer, StackupLayerKind, TuningCheck, ViaCheck,
    ViaMaskDisposition, ViaMaskIntent, ViaStyle, ViaStyleSpan,
};
/// Compose repeated board modules against the selected hierarchy paths and electrical
/// identities.
#[cfg(feature = "layout")]
pub use layout_module::{
    ComposedLayoutModule, LayoutAssembly, LayoutCompositionError, LayoutCompositionReport,
    LayoutModule, LayoutModuleInstance, LayoutModuleValidationIssue, LayoutTransform,
    PlacementGroup,
};
/// Review finite numeric projection and omissions at the EasyEDA Pro project boundary.
#[cfg(feature = "lceda")]
pub use lceda::{
    LCEDA_PRO_EXPORT_SCHEMA, LCEDA_PRO_EXPORT_VERSION, LcedaExportError, LcedaExportOmission,
    LcedaImportError, LcedaImportOmission, LcedaNumericImport, LcedaNumericProjection,
    LcedaProExportOptions, LcedaProExportReport, LcedaProImportReport, LcedaSchematicImportReport,
    LcedaSourceLengthUnit,
};
/// Inspect retired electronics handoffs for recoverable claims and explicit migration
/// omissions.
#[cfg(feature = "geometry")]
pub use legacy_csgrs::{
    LEGACY_CSGRS_ELECTRONICS_REMOVAL_VERSION, LEGACY_CSGRS_ELECTRONICS_SCHEMA,
    LEGACY_CSGRS_ELECTRONICS_VERSION, LegacyCsgrsElectronicsImport,
    LegacyCsgrsElectronicsImportError, LegacyCsgrsElectronicsOmission, LegacyCsgrsTerminalClaim,
};
/// Package deterministic release evidence and check manifests, archive limits and optional
/// signatures.
#[cfg(all(feature = "drc", feature = "interchange"))]
pub use manufacturing_release::{
    Ed25519ReleaseSigner, Ed25519ReleaseVerifier, MANUFACTURING_RELEASE_JSON_SCHEMA_PATH,
    MANUFACTURING_RELEASE_MANIFEST_PATH, MANUFACTURING_RELEASE_SCHEMA,
    MANUFACTURING_RELEASE_SEMANTIC_DOCUMENT_PATH, MANUFACTURING_RELEASE_VERSION,
    ManufacturingReleaseBundle, ManufacturingReleaseCore, ManufacturingReleaseDifference,
    ManufacturingReleaseError, ManufacturingReleaseManifest, ManufacturingReleaseOptions,
    ManufacturingRequirement, ManufacturingRequirementKind, OptionalEvidenceStatus,
    ReleaseArchiveLimits, ReleaseSignatureVerifier, ReleaseSigner, SignatureEnvelope,
    manufacturing_release_json_schema,
};
/// Lower retained board geometry under an explicit policy and inspect layer, process and 3D
/// omissions.
#[cfg(feature = "geometry")]
pub use materialize::{
    CopperFeatureKind, DrillHit, GeometryMaterializationError, LayerImage, MaterializationContext,
    MaterializationOptions, MaterializationProjection, MaterializedCopperFeature,
    MaterializedCopperIdentity, MaterializedProcessFeature, Pcb3dAssemblyOmission,
    Pcb3dAssemblyReport, Pcb3dComponentBody, Pcb3dComponentBodyMetadata, Pcb3dComponentModel,
    Pcb3dComponentModelMetadata, Pcb3dCoordinateEncoding, Pcb3dGltfError, Pcb3dGltfReport,
    Pcb3dLayer, Pcb3dLayerKind, Pcb3dLayerMetadata, Pcb3dModelResolutionEvidence,
    Pcb3dModelResolver, Pcb3dSceneObject, Pcb3dSceneObjectKind, Pcb3dSubtractionEvidence,
    Pcb3dSubtractionKind, PcbMaterializationReport, ProcessFeatureKind, ProcessLayerImage,
    ProcessLayerRole, ProcessMaterializationOmission, ProductionTextEvidence, ProductionTextPolicy,
    ZoneMaterializationEvidence,
};
/// Assemble voltage and branch-current equations and replay a proposed linear solution.
pub use mna::{LinearMnaSystem, LinearSolveReport, LinearStamp, MnaUnknown, ResidualReplayReport};
/// Describe circuit connectivity, model parameters and source timing before validation and
/// solver lowering.
pub use model::{
    Bus, BusSlice, BusSliceOrder, Circuit, CircuitCertificationReport, CircuitInstance,
    CircuitModuleParameter, CircuitModuleParameterOverride, CircuitModuleParameterTarget,
    CircuitParameter, CircuitPort, CircuitPortType, CircuitState, CircuitValidationIssue,
    CircuitValidationReport, DeviceModel, DeviceModelKind, DevicePin, MnaProblem, MosfetPolarity,
    Net, PinBinding, PinElectricalKind, PortDirection, PortSignalType, RailIntent, RailKind,
    SourceStimulus, SourceWaveform, SourceWaveformPoint, TransientPolicy,
};
/// Evaluate the three-terminal square-law model and retain the operating region and
/// residual evidence.
pub use mosfet::{
    MosfetLinearizationEvidence, MosfetNewtonIteration, MosfetNewtonPolicy, MosfetNewtonSolveError,
    MosfetNewtonSolveReport, MosfetNewtonStatus, MosfetOperatingPoint, MosfetRegion,
    MosfetResidualReplayReport, SquareLawMosfet, solve_square_law_mosfet_newton,
};
/// Distinguish nonlinear iteration status and tolerance acceptance from exact replay of the
/// device law.
pub use nonlinear::{
    DiodeLinearizationEvidence, DiodeNewtonIteration, DiodeNewtonPolicy, DiodeNewtonSolveError,
    DiodeNewtonSolveReport, DiodeNewtonStatus, DiodeResidualReplayReport, EventPolicy,
    NonlinearDeviceKind, NonlinearDeviceReport, PiecewiseLinearDevice, PiecewiseLinearSegment,
    PiecewiseLinearSolveError, PiecewiseLinearSolveReport, ShockleyDiode, SwitchState,
    solve_piecewise_linear, solve_shockley_diode_newton,
};
/// Portable library artifacts, verified store access, publication receipts and filesystem diagnostics.
#[cfg(feature = "interchange")]
pub use package::{
    CIRCUIT_LIBRARY_ARTIFACT_SCHEMA, CIRCUIT_LIBRARY_ARTIFACT_VERSION, CircuitLibraryArtifact,
    CircuitPackageStore, PART_LIBRARY_ARTIFACT_SCHEMA, PART_LIBRARY_ARTIFACT_VERSION,
    PackageFileError, PartLibraryArtifact, PortablePartDefinition, PublishedCircuitLibrary,
    PublishedPartLibrary,
};
/// Resolve versioned package dependencies into a reproducible lock with source and digest
/// records.
pub use package::{
    CIRCUIT_PACKAGE_LOCK_SCHEMA, CIRCUIT_PACKAGE_LOCK_VERSION, CircuitPackageCatalog,
    CircuitPackageExport, CircuitPackageExportKind, CircuitPackageLock, CircuitPackageRelease,
    LockedCircuitPackage, PackageDigest, PackageRequirement, PackageResolutionError, PackageSource,
};
/// Place boards and manufacturing features in a panel while retaining child identities and
/// test access.
#[cfg(feature = "layout")]
pub use panel::{
    PanelBoardInstance, PanelCoupon, PanelDefinition, PanelEdgeRequirement, PanelFiducial,
    PanelIssue, PanelMarkingRegion, PanelRail, PanelSeparationFeature, PanelTestAccess,
    PanelToolingHole,
};
/// Review candidate scores, body envelopes and pin accessibility before accepting proposed
/// placements.
#[cfg(feature = "layout")]
pub use placement::{
    PlacementCandidateScore, PlacementEnvelopeSource, PlacementMove, PlacementPinAccessDirection,
    PlacementPinAccessIssue, PlacementPinAccessPolicy, PlacementPinAccessProbeEvidence,
    PlacementPinAccessReport, PlacementPinAccessScore, PlacementPinAccessStatus,
    PlacementPinAccessTerminalEvidence, PlacementSolveIssue, PlacementSolvePolicy,
    PlacementSolveReport,
};
/// Render board and negotiated routing previews with projection and omission reports.
#[cfg(feature = "layout")]
pub use preview::{
    NegotiatedRouteHtmlOptions, NegotiatedRouteHtmlReport, NegotiatedRouteSvgError,
    NegotiatedRouteSvgOptions, NegotiatedRouteSvgReport, PcbSvgError, PcbSvgOptions,
    PcbSvgProjection, PcbSvgReport,
};
/// Compile reusable circuit and board modules into a checked project and composed flat
/// layout.
#[cfg(feature = "layout")]
pub use project::{CheckedProject, DesignModule, DesignModuleInstance, ModuleBuildError};
/// Resolve named design providers and material metadata from versioned project manifests.
#[cfg(feature = "interchange")]
pub use project_manifest::{
    HYPERCIRCUIT_PROJECT_SCHEMA, HYPERCIRCUIT_PROJECT_VERSION, ProjectDesignProvider,
    ProjectManifest, ProjectManifestError, ProjectMetadata, ProjectPcbMaterial,
    ProjectProviderKind,
};
/// Identify release artifacts by portable path, role and digest in a canonical catalog.
#[cfg(feature = "interchange")]
pub use release_artifact::{
    ArtifactCatalog, ArtifactCatalogError, PortableArtifactPath, ReleaseArtifactDescriptor,
    ReleaseArtifactRole,
};
/// Evaluate routed length and phase constraints and inspect the evidence for proposed
/// tuning changes.
#[cfg(feature = "layout")]
pub use route_constraints::{
    LengthTuningIssue, LengthTuningReport, LengthTuningStatus, PhaseTuningIssue,
    PhaseTuningObstacle, PhaseTuningRealizedZoneEvidence, PhaseTuningRealizedZoneStatus,
    PhaseTuningReport, PhaseTuningStatus, PhaseTuningSynthesisIssue, PhaseTuningSynthesisPolicy,
    PhaseTuningSynthesisReport, PhaseTuningSynthesisStatus, PhaseTuningZoneCollisionMode,
    TuningComparison, TuningSearchError,
};
/// Translate retained terminals and constraints into a routing problem and review returned
/// geometry and omissions.
#[cfg(feature = "layout")]
pub use routing::{
    RoutingAdapterError, RoutingProblem, RoutingProblemOmission, RoutingProblemReport,
    RoutingQualityIssue, RoutingQualityNetEvidence, RoutingQualityReport, RoutingQualityStatus,
    RoutingSolution, RoutingSolutionOmission, RoutingTerminal,
};
/// Validate circuit-linked symbols, wires and sheet connections before rendering schematic
/// pages.
pub use schematic::{
    SchematicBlockPlacement, SchematicBlockSize, SchematicBookSvgReport, SchematicCanvasSettings,
    SchematicConnectionStyle, SchematicEndpoint, SchematicGraphic, SchematicGraphicFill,
    SchematicLabel, SchematicLayout, SchematicPaperOrientation, SchematicPinPlacement,
    SchematicPinSide, SchematicPoint, SchematicPortPlacement, SchematicPresentation,
    SchematicPresentationIssue, SchematicSheet, SchematicSheetLink, SchematicSheetPort,
    SchematicSheetSvgReport, SchematicSvgError, SchematicSvgOptions, SchematicSvgProjection,
    SchematicSvgReport, SchematicSymbol, SchematicSymbolDefinition, SchematicSymbolUnit,
    SchematicValidationIssue, SchematicValidationReport, SchematicWire, SchematicWireMetadata,
    SchematicWireStyle,
};
/// Generate a schematic placement proposal from connectivity and inspect the placement
/// evidence.
pub use schematic_auto::{
    SchematicAutoLayoutError, SchematicAutoLayoutPolicy, SchematicAutoLayoutReport,
    SchematicAutoPlacementEvidence,
};
/// Lower devices and advance transient sessions with replay, history and failure evidence
/// for each step.
pub use simulation::{
    CircuitEventApplication, DeviceLoweringError, DeviceLoweringIssue, DiodeTransientRunError,
    DiodeTransientRunReport, DiodeTransientStepError, DiodeTransientStepEvidence,
    DiodeTransientStepReport, LinearDeviceLoweringReport, ReactiveState,
    SourceWaveformEvaluationError, TransientAdaptation, TransientHistory, TransientRunError,
    TransientRunPolicy, TransientRunReport, TransientRunStatus, TransientSample, TransientSession,
    TransientSessionAuditReport, TransientSessionError, TransientSessionStatus,
    TransientSessionStep, TransientStepDecision, TransientStepDecisionKind, TransientStepError,
    TransientStepReport,
};
/// Place stitching vias subject to copper-zone constraints and retain rejection counts and
/// work limits.
#[cfg(feature = "layout")]
pub use stitching::{
    ZoneStitchingBoardFailure, ZoneStitchingError, ZoneStitchingEvidence,
    ZoneStitchingRejectionCounts, ZoneStitchingReport, ZoneStitchingStop,
};
/// Associate board test requirements with coverage claims, power domains and scan or
/// programming targets.
#[cfg(feature = "layout")]
pub use test_intent::{
    BoundaryScanChain, DesignForTestIntent, FixtureConstraint, PowerDomainTestIntent,
    ProgrammingTarget, TestAccess, TestCoverageMethod, TestDeviceTarget, TestIntentIssue,
    TestRequirement, TestTarget,
};
/// Translate routing problems and solutions across the finite SimpleRouteJson boundary and
/// inspect projection losses.
#[cfg(feature = "layout")]
pub use tscircuit_routing::{
    TscircuitRoutingError, TscircuitRoutingExportOptions, TscircuitRoutingImportOptions,
    TscircuitRoutingImportReport, TscircuitRoutingNumericImport, TscircuitRoutingOmission,
    TscircuitRoutingProjection, TscircuitSimpleRouteJsonReport,
};
/// Collect release evidence for one resolved board and inspect every outstanding blocker.
#[cfg(feature = "drc")]
pub use workflow::{ReleaseBlocker, ReleaseError, ReleaseOptions, ReleaseReport};
