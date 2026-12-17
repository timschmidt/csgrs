//! Fluent circuit-and-board authoring over the retained semantic model.
//!
//! This module is intentionally a front door rather than a second IR. A
//! [`Design`] writes directly into [`Circuit`] and [`PcbLayout`], while typed
//! handles keep string lookup at declaration boundaries.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::{Display, Formatter};
use std::panic::Location;
use std::sync::atomic::{AtomicU64, Ordering};

use hyperlattice::Point2;
use hyperpath::{CubicBezier, ExplicitCircularArc, LinePathSegment, TraceLayer};
use hyperreal::Real;

use crate::{
    AdapterKind, BoardId, BoardOutline, BoardSide, Bus, BusId, BusSlice, BusSliceId, BusSliceOrder,
    Circuit, CircuitError, CircuitId, CircuitInstance, CircuitInstanceId, CircuitParameter,
    CircuitPort, CircuitPortType, CircuitValidationIssue, CircuitValidationReport, ComponentId,
    CopperZone, CopperZoneConnection, CopperZoneFill, CopperZoneIslandPolicy,
    CopperZoneStitchingPolicy, DeviceModel, DeviceModelId, DeviceModelKind, DevicePin,
    DifferentialPair, DifferentialPairId, DrillShape, KeepoutId, KeepoutScope, LandPattern,
    LandPatternBody, LandPatternGraphic, LandPatternId, LandPatternPad, LayoutDimension,
    LayoutValidationIssue, LayoutValidationReport, LengthTuningPattern, LengthTuningPatternId,
    LengthTuningSide, Net, NetClass, NetClassId, NetId, PadId, PadPinMap, PadShape, PartRef,
    PcbKeepout, PcbLayout, PcbPlacement, PcbRoute, PcbRouteSegment, PcbStackup, PcbVia,
    PhaseTuningGroup, PhaseTuningGroupId, PinElectricalKind, PinRef, PlacementAnchor,
    PlacementConstraint, PlacementConstraintId, PlacementConstraintKind, Plating, PortDirection,
    PortId, PortSignalType, RailIntent, RailKind, RouteId, SchematicEndpoint, SchematicGraphic,
    SchematicGraphicFill, SchematicLayout, SchematicPinPlacement, SchematicPinSide, SchematicPoint,
    SchematicSymbol, SchematicSymbolDefinition, SchematicSymbolDefinitionId, SchematicSymbolId,
    SchematicSymbolUnit, SchematicValidationIssue, SchematicValidationReport, SchematicWire,
    SchematicWireId, SourceStimulus, SourceWaveform, TransientPolicy, ViaId, ViaMaskIntent,
    ViaStyle, ViaStyleId, ViaStyleSpan, ZoneId,
};
#[cfg(feature = "interchange")]
use crate::{PackageResolutionError, PortablePartDefinition};

/// Process-local counter for handle ownership. Relaxed increments assign IDs until u64 wraparound.
/// We never serialize the counter.
static NEXT_DESIGN_OWNER: AtomicU64 = AtomicU64::new(1);

/// Owned Rust source location captured at an authoring API boundary.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub struct SourceLocation {
    /// Source file reported by the Rust compiler.
    pub file: String,
    /// One-based source line.
    pub line: u32,
    /// One-based source column.
    pub column: u32,
}

impl SourceLocation {
    /// Copy the outer tracked call site into a record independent of compiler lifetimes.
    #[track_caller]
    fn caller() -> Self {
        let location = Location::caller();
        Self {
            file: location.file().into(),
            line: location.line(),
            column: location.column(),
        }
    }
}

impl Display for SourceLocation {
    /// Render the compiler path followed by the one-based line and column.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        write!(formatter, "{}:{}:{}", self.file, self.line, self.column)
    }
}

/// Stable semantic object addressed by one fluent authoring operation.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AuthoringTarget {
    /// Whole retained circuit.
    Circuit(
        /// Logical root name at the time the design was opened or edited.
        CircuitId,
    ),
    /// Whole retained PCB.
    Board(
        /// Board name before any changes made through this access.
        BoardId,
    ),
    /// Logical net or rail.
    Net(
        /// Signal or supply name shared by the net and its rail intent.
        NetId,
    ),
    /// Ordered logical bus.
    Bus(
        /// Name identifying this ordered collection of signals.
        BusId,
    ),
    /// Named retained bus slice.
    BusSlice(
        /// Selection name, independent of its parent bus.
        BusSliceId,
    ),
    /// Circuit boundary port.
    Port(
        /// Boundary terminal name used to look up the exposed net.
        PortId,
    ),
    /// Executable or custom device model.
    DeviceModel(
        /// Model key used by every instance of this definition.
        DeviceModelId,
    ),
    /// Drawing definition, whether declared independently or inline on one part.
    SymbolDefinition(
        /// Definition key retained independently of any surviving placement.
        SchematicSymbolDefinitionId,
    ),
    /// Logical component instance.
    Instance(
        /// Logical reference shared by pin and placement records.
        CircuitInstanceId,
    ),
    /// Declared logical pin.
    Pin {
        /// Owning instance.
        instance: CircuitInstanceId,
        /// Pin identity.
        pin: PinRef,
    },
    /// Binding history of one logical pin. Reconnecting the same pin after
    /// a direct edit records another site under the same key.
    Connection {
        /// Owning instance.
        instance: CircuitInstanceId,
        /// Bound pin.
        pin: PinRef,
    },
    /// Reusable physical land pattern.
    LandPattern(
        /// Pattern key shared by all placements using these lands.
        LandPatternId,
    ),
    /// Physical pad within one land pattern.
    Pad {
        /// Owning land pattern.
        land_pattern: LandPatternId,
        /// Pad identity.
        pad: PadId,
    },
    /// Physical placement of one logical instance.
    Placement(
        /// Logical instance whose footprint origin was set.
        CircuitInstanceId,
    ),
    /// One retained placement equation or predicate.
    PlacementConstraint(
        /// Rule name reported by the placement solver.
        PlacementConstraintId,
    ),
    /// One retained routed-copper centerline.
    Route(
        /// Path key shared by every segment in this route.
        RouteId,
    ),
    /// One retained copper-layer transition.
    Via(
        /// Transition key spanning the selected conductor layers.
        ViaId,
    ),
    /// One retained copper-pour source boundary.
    Zone(
        /// Pour key retained across fill and stitching operations.
        ZoneId,
    ),
    /// One retained physical keepout.
    Keepout(
        /// Restriction key, independent of its selected layers.
        KeepoutId,
    ),
    /// One retained manufacturable via construction.
    ViaStyle(
        /// Construction referenced by class rules.
        ViaStyleId,
    ),
    /// One retained net-class policy.
    NetClass(
        /// Rule set used to resolve member net constraints.
        NetClassId,
    ),
    /// One retained differential-pair declaration.
    DifferentialPair(
        /// Coupling shared by the positive and negative nets.
        DifferentialPairId,
    ),
    /// One retained bounded route-length tuning request.
    LengthTuningPattern(
        /// Request that selects where a net can gain length.
        LengthTuningPatternId,
    ),
    /// One retained atomic phase-matching group.
    PhaseTuningGroup(
        /// Group whose patterns must be realized together.
        PhaseTuningGroupId,
    ),
    /// Whole retained schematic review model.
    Schematic(
        /// Circuit name associated with the drawing when accessed.
        CircuitId,
    ),
    /// One placed schematic symbol unit.
    Symbol(
        /// Placed unit key, distinct from the shared symbol definition.
        SchematicSymbolId,
    ),
    /// One generated schematic wire. Removing it leaves its history intact.
    Wire(
        /// Wire key generated while joining visible terminals.
        SchematicWireId,
    ),
    /// Time-dependent intent attached to one independent source component.
    Stimulus(
        /// Independent source component receiving this waveform.
        ComponentId,
    ),
}

/// Kind of authoring operation that produced or changed retained intent.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AuthoringAction {
    /// Declared a semantic object.
    Declare,
    /// Bound a logical pin to a net.
    Connect,
    /// Placed a physical package.
    Place,
    /// Requested direct advanced mutation through an escape hatch.
    Mutate,
}

/// One source-addressable authoring operation.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct AuthoringTrace {
    /// Semantic target affected by the operation.
    pub target: AuthoringTarget,
    /// Operation performed.
    pub action: AuthoringAction,
    /// Rust call site that requested it.
    pub source: SourceLocation,
}

/// Provenance retained beside, rather than inside, circuit and PCB semantic IR.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct DesignSourceMap {
    /// Authoring operations in deterministic declaration order.
    pub traces: Vec<AuthoringTrace>,
}

impl DesignSourceMap {
    /// Returns every trace addressing `target`, preserving declaration order.
    pub fn traces_for(&self, target: &AuthoringTarget) -> Vec<&AuthoringTrace> {
        self.traces
            .iter()
            .filter(|trace| &trace.target == target)
            .collect()
    }

    /// Append one event without coalescing repeated declarations or direct edits.
    fn push(&mut self, target: AuthoringTarget, action: AuthoringAction, source: SourceLocation) {
        self.traces.push(AuthoringTrace {
            target,
            action,
            source,
        });
    }
}

/// Structural finding from one of the three retained validators.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum DesignValidationIssue {
    /// Circuit identity, hierarchy, pin, or connectivity issue.
    Circuit(
        /// Original logical validation finding, including any decision receipt.
        CircuitValidationIssue,
    ),
    /// PCB identity, placement, geometry-carrier, or rule issue.
    Layout(
        /// Original structural board finding before physical realization.
        LayoutValidationIssue,
    ),
    /// Schematic drawing identity or connectivity issue.
    Schematic(
        /// Original drawing or endpoint failure from schematic validation.
        SchematicValidationIssue,
    ),
}

/// Structural validation issue correlated to its Rust authoring call sites.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DesignDiagnostic {
    /// Authoritative validation finding.
    pub issue: DesignValidationIssue,
    /// Known declarations and relevant root edits, never empty for a
    /// design created through [`Design`]. Direct mutable access records
    /// the call site, so an edit is a possible source, not proof of causation.
    pub sources: Vec<SourceLocation>,
}

/// Failure while lowering fluent declarations into retained circuit/layout intent.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum DesignBuildError {
    /// A typed identity is empty or the reusable library name is blank.
    InvalidIdentifier,
    /// A logical net already exists.
    DuplicateNet(
        /// Existing signal or rail name.
        String,
    ),
    /// An ordered bus has no members.
    EmptyBus(
        /// Proposed bus lacking a first member.
        String,
    ),
    /// A bus repeats one logical net.
    DuplicateBusNet {
        /// Bus whose order would repeat a connection.
        bus: String,
        /// Net appearing at two or more positions.
        net: String,
    },
    /// A bus identity already exists.
    DuplicateBus(
        /// Existing name in the ordered bus collection.
        String,
    ),
    /// A typed bus handle no longer addresses a retained bus.
    UnknownBus(
        /// Source name retained by the stale bus handle.
        String,
    ),
    /// A named bus slice identity already exists.
    DuplicateBusSlice(
        /// Name already assigned to a selection of bus members.
        String,
    ),
    /// A bus slice is empty, overflows, or exceeds its source bus.
    InvalidBusSlice(
        /// Rejected slice name, independent of its source bus name.
        String,
    ),
    /// A circuit boundary port identity already exists.
    DuplicatePort(
        /// Name already exposed at the circuit boundary.
        String,
    ),
    /// The instance, component or requested placement key already exists.
    DuplicateInstance(
        /// Reference already in use by an instance or placement.
        String,
    ),
    /// A reusable definition or generated inline part key conflicts with an existing record.
    DuplicatePartDefinition(
        /// Part name whose model, symbol or footprint identity conflicts.
        String,
    ),
    /// A part declares one logical pin more than once.
    DuplicatePin {
        /// Part definition or instance being added.
        instance: String,
        /// Repeated logical terminal name.
        pin: String,
    },
    /// A footprint declares one physical pad more than once.
    DuplicatePad {
        /// Part definition or instance supplying the footprint.
        instance: String,
        /// Physical pad name repeated in that footprint.
        pad: String,
    },
    /// A schematic symbol declares one logical pin more than once.
    DuplicateSymbolPin {
        /// Part definition or instance supplying the symbol.
        instance: String,
        /// Logical pin represented more than once.
        pin: String,
    },
    /// A schematic symbol names a pin absent from the part declaration.
    UnknownSymbolPin {
        /// Part definition or instance supplying the symbol.
        instance: String,
        /// Symbol terminal with no corresponding model pin.
        pin: String,
    },
    /// A reusable symbol definition repeats one unit number or uses zero.
    DuplicatePartSymbolUnit {
        /// Reusable part declaring the symbol.
        definition: String,
        /// Unit number already declared for that part.
        unit: u16,
    },
    /// A reusable symbol placement repeats a unit number or its generated key.
    DuplicateSymbolPlacement {
        /// Instance receiving the placements.
        instance: String,
        /// Unit whose placement or generated key is already present.
        unit: u16,
    },
    /// A reusable part instance places a symbol unit it does not define.
    UnknownPartSymbolUnit {
        /// Reusable part selected for placement.
        definition: String,
        /// Requested unit number missing from its definition.
        unit: u16,
    },
    /// A reusable part instance requests a symbol without a symbol definition.
    MissingPartSymbolDefinition(
        /// Instance requesting a symbol placement.
        String,
    ),
    /// A required part pin is absent from its attached schematic symbol.
    MissingSymbolPin {
        /// Part definition or instance supplying the symbol.
        instance: String,
        /// Required terminal without a symbol pin.
        pin: String,
    },
    /// Exact schematic symbol geometry could not be constructed.
    InvalidSymbolGeometry(
        /// Instance reference or unit label for the rejected shape.
        String,
    ),
    /// More than one waveform was attached to an independent source.
    DuplicateStimulus(
        /// Source instance whose waveform is already set.
        String,
    ),
    /// A retained instance still refers to a model removed during editing.
    MissingDeviceModel {
        /// Instance addressed through the handle.
        instance: CircuitInstanceId,
        /// Model required to check pins or source support.
        model: DeviceModelId,
    },
    /// A waveform was attached to a part other than an independent source.
    InvalidStimulusTarget(
        /// Instance whose model cannot consume an independent waveform.
        String,
    ),
    /// A placed part or pin-to-pad map has no footprint.
    MissingFootprint(
        /// Part definition or instance requiring a physical pattern.
        String,
    ),
    /// A part with a footprint has no authored placement.
    MissingPlacement(
        /// Instance needing a board position for its footprint.
        String,
    ),
    /// A pin mapping names a pad absent from the footprint.
    UnknownPad {
        /// Part definition or instance supplying the mapping.
        instance: String,
        /// Logical terminal being mapped.
        pin: String,
        /// Target absent from the footprint.
        pad: String,
    },
    /// Pin selection or connection could not find the requested terminal.
    UnknownPin {
        /// Instance selected by the handle.
        instance: String,
        /// Name absent from the snapshot or current model.
        pin: String,
    },
    /// A connection was requested more than once.
    DuplicateConnection {
        /// Instance addressed by the connection batch.
        instance: String,
        /// Terminal already bound or repeated within this batch.
        pin: String,
    },
    /// A routed-copper identity already exists.
    DuplicateRoute(
        /// Name already assigned to a copper path.
        String,
    ),
    /// Hyperpath could not certify a straight segment's coordinate bounds.
    RouteSegment {
        /// Route under construction.
        route: String,
        /// Original failure before inserting the segment.
        error: hyperpath::LinePathSegmentError,
    },
    /// A rule, via or copper path needs an additional strict proof.
    UndecidedLayout(
        /// Original source identity, requested proof and decision stage.
        LayoutValidationIssue,
    ),
    /// A route declaration is structurally invalid.
    InvalidRoute(
        /// Route name associated with the rejected geometry or layer.
        String,
    ),
    /// A via identity already exists.
    DuplicateVia(
        /// Name already assigned to an interlayer connection.
        String,
    ),
    /// A via declaration is structurally invalid.
    InvalidVia(
        /// Via name associated with the rejected dimensions or span.
        String,
    ),
    /// A copper-zone identity already exists.
    DuplicateZone(
        /// Name already assigned to a copper region.
        String,
    ),
    /// A copper-zone declaration is structurally invalid.
    InvalidZone(
        /// Zone name associated with the rejected region or layer.
        String,
    ),
    /// A keepout identity already exists.
    DuplicateKeepout(
        /// Name already used for a restricted region.
        String,
    ),
    /// A keepout declaration is structurally invalid.
    InvalidKeepout(
        /// Keepout name associated with the rejected boundary or scope.
        String,
    ),
    /// A placement-constraint identity already exists.
    DuplicatePlacementConstraint(
        /// Name already in use by a board placement rule.
        String,
    ),
    /// A placement-constraint declaration is structurally invalid.
    InvalidPlacementConstraint(
        /// Rejected rule name or the instance missing a placement.
        String,
    ),
    /// A named via-style identity already exists.
    DuplicateViaStyle(
        /// Name already used by a via construction rule.
        String,
    ),
    /// A via-style declaration is structurally invalid.
    InvalidViaStyle(
        /// Style with rejected dimensions or permitted layer spans.
        String,
    ),
    /// A net-class identity already exists.
    DuplicateNetClass(
        /// Name already assigned to a set of routing rules.
        String,
    ),
    /// A net-class declaration is structurally invalid.
    InvalidNetClass(
        /// Class rejected by the routing rule checks.
        String,
    ),
    /// A differential-pair identity already exists.
    DuplicateDifferentialPair(
        /// Name already in use for paired signals.
        String,
    ),
    /// A differential-pair declaration is structurally invalid.
    InvalidDifferentialPair(
        /// Pair whose nets or routing requirements failed validation.
        String,
    ),
    /// A route-length tuning identity already exists.
    DuplicateLengthTuningPattern(
        /// Name already assigned to a length adjustment.
        String,
    ),
    /// A route-length tuning declaration is structurally invalid.
    InvalidLengthTuningPattern(
        /// Pattern with an invalid target or tuning parameters.
        String,
    ),
    /// A phase-tuning group identity already exists.
    DuplicatePhaseTuningGroup(
        /// Name already assigned to a synchronized tuning group.
        String,
    ),
    /// A phase-tuning group declaration is structurally invalid.
    InvalidPhaseTuningGroup(
        /// Group with invalid members, target or constraints.
        String,
    ),
    /// The handle belongs to another design or no longer identifies a compatible definition.
    ForeignHandle,
    /// Existing circuit mutation rejected the request.
    Circuit(
        /// Original identifier, connectivity or mutation failure.
        CircuitError,
    ),
    /// Portable package artifact rejected the request.
    #[cfg(feature = "interchange")]
    Package(
        /// Original failure resolving a portable part definition.
        PackageResolutionError,
    ),
    /// Final retained circuit, schematic or layout validation rejected the design.
    InvalidDesign(
        /// Collected validation results for the retained design.
        DesignCheckReport,
    ),
}

impl Display for DesignBuildError {
    /// Format the affected identities, wrapped error or validation summary.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidIdentifier => formatter.write_str("authoring identifier is empty"),
            Self::DuplicateNet(net) => write!(formatter, "duplicate authored net {net}"),
            Self::EmptyBus(bus) => write!(formatter, "authored bus {bus} has no members"),
            Self::DuplicateBusNet { bus, net } => {
                write!(formatter, "authored bus {bus} repeats net {net}")
            }
            Self::DuplicateBus(bus) => write!(formatter, "duplicate authored bus {bus}"),
            Self::UnknownBus(bus) => write!(formatter, "authored bus {bus} is no longer retained"),
            Self::DuplicateBusSlice(slice) => {
                write!(formatter, "duplicate authored bus slice {slice}")
            }
            Self::InvalidBusSlice(slice) => {
                write!(formatter, "authored bus slice {slice} has an invalid range")
            }
            Self::DuplicatePort(port) => write!(formatter, "duplicate authored port {port}"),
            Self::DuplicateInstance(instance) => {
                write!(formatter, "duplicate authored instance {instance}")
            }
            Self::DuplicatePartDefinition(definition) => {
                write!(formatter, "duplicate authored part definition {definition}")
            }
            Self::DuplicatePin { instance, pin } => {
                write!(
                    formatter,
                    "instance {instance} declares pin {pin} more than once"
                )
            }
            Self::DuplicatePad { instance, pad } => {
                write!(
                    formatter,
                    "instance {instance} footprint declares pad {pad} more than once"
                )
            }
            Self::DuplicateSymbolPin { instance, pin } => {
                write!(
                    formatter,
                    "instance {instance} schematic symbol declares pin {pin} more than once"
                )
            }
            Self::UnknownSymbolPin { instance, pin } => {
                write!(
                    formatter,
                    "instance {instance} schematic symbol declares unknown pin {pin}"
                )
            }
            Self::DuplicatePartSymbolUnit { definition, unit } => {
                write!(
                    formatter,
                    "part definition {definition} repeats schematic symbol unit {unit}"
                )
            }
            Self::DuplicateSymbolPlacement { instance, unit } => {
                write!(
                    formatter,
                    "schematic symbol unit {unit} or its key is already placed for instance {instance}"
                )
            }
            Self::UnknownPartSymbolUnit { definition, unit } => {
                write!(
                    formatter,
                    "part definition {definition} has no schematic symbol unit {unit}"
                )
            }
            Self::MissingPartSymbolDefinition(instance) => {
                write!(
                    formatter,
                    "instance {instance} requests a schematic placement without a symbol definition"
                )
            }
            Self::MissingSymbolPin { instance, pin } => {
                write!(
                    formatter,
                    "instance {instance} schematic symbol omits required pin {pin}"
                )
            }
            Self::InvalidSymbolGeometry(instance) => {
                write!(
                    formatter,
                    "instance {instance} schematic symbol has invalid geometry"
                )
            }
            Self::DuplicateStimulus(instance) => {
                write!(
                    formatter,
                    "instance {instance} already has a source waveform"
                )
            }
            Self::MissingDeviceModel { instance, model } => write!(
                formatter,
                "instance {} references missing device model {}",
                instance.as_str(),
                model.as_str()
            ),
            Self::InvalidStimulusTarget(instance) => {
                write!(
                    formatter,
                    "instance {instance} is not an independent voltage/current source"
                )
            }
            Self::MissingFootprint(instance) => {
                write!(formatter, "instance {instance} needs a footprint")
            }
            Self::MissingPlacement(instance) => {
                write!(
                    formatter,
                    "instance {instance} has a footprint but no placement"
                )
            }
            Self::UnknownPad { instance, pin, pad } => {
                write!(
                    formatter,
                    "instance {instance} pin {pin} maps absent footprint pad {pad}"
                )
            }
            Self::UnknownPin { instance, pin } => {
                write!(formatter, "instance {instance} has no pin {pin}")
            }
            Self::DuplicateConnection { instance, pin } => {
                write!(
                    formatter,
                    "instance {instance} pin {pin} is already connected"
                )
            }
            Self::DuplicateRoute(route) => write!(formatter, "duplicate authored route {route}"),
            Self::RouteSegment { route, error } => {
                write!(formatter, "authored route {route} failed ({error})")
            }
            Self::UndecidedLayout(issue) => {
                write!(formatter, "layout comparison unresolved ({issue:?})")
            }
            Self::InvalidRoute(route) => write!(formatter, "authored route {route} is invalid"),
            Self::DuplicateVia(via) => write!(formatter, "duplicate authored via {via}"),
            Self::InvalidVia(via) => write!(formatter, "authored via {via} is invalid"),
            Self::DuplicateZone(zone) => write!(formatter, "duplicate authored zone {zone}"),
            Self::InvalidZone(zone) => write!(formatter, "authored zone {zone} is invalid"),
            Self::DuplicateKeepout(keepout) => {
                write!(formatter, "duplicate authored keepout {keepout}")
            }
            Self::InvalidKeepout(keepout) => {
                write!(formatter, "authored keepout {keepout} is invalid")
            }
            Self::DuplicatePlacementConstraint(constraint) => {
                write!(
                    formatter,
                    "duplicate authored placement constraint {constraint}"
                )
            }
            Self::InvalidPlacementConstraint(constraint) => {
                write!(
                    formatter,
                    "authored placement constraint {constraint} is invalid"
                )
            }
            Self::DuplicateViaStyle(style) => {
                write!(formatter, "duplicate authored via style {style}")
            }
            Self::InvalidViaStyle(style) => {
                write!(formatter, "authored via style {style} is invalid")
            }
            Self::DuplicateNetClass(class) => {
                write!(formatter, "duplicate authored net class {class}")
            }
            Self::InvalidNetClass(class) => {
                write!(formatter, "authored net class {class} is invalid")
            }
            Self::DuplicateDifferentialPair(pair) => {
                write!(formatter, "duplicate authored differential pair {pair}")
            }
            Self::InvalidDifferentialPair(pair) => {
                write!(formatter, "authored differential pair {pair} is invalid")
            }
            Self::DuplicateLengthTuningPattern(pattern) => {
                write!(
                    formatter,
                    "duplicate authored length-tuning pattern {pattern}"
                )
            }
            Self::InvalidLengthTuningPattern(pattern) => {
                write!(
                    formatter,
                    "authored length-tuning pattern {pattern} is invalid"
                )
            }
            Self::DuplicatePhaseTuningGroup(group) => {
                write!(formatter, "duplicate authored phase-tuning group {group}")
            }
            Self::InvalidPhaseTuningGroup(group) => {
                write!(formatter, "authored phase-tuning group {group} is invalid")
            }
            Self::ForeignHandle => {
                formatter.write_str("authoring handle is foreign, stale or ambiguous")
            }
            Self::Circuit(error) => Display::fmt(error, formatter),
            #[cfg(feature = "interchange")]
            Self::Package(error) => Display::fmt(error, formatter),
            Self::InvalidDesign(report) => write!(
                formatter,
                "authored design has {} circuit, {} schematic, and {} layout issue(s)",
                report.circuit.issues.len(),
                report.schematic.issues.len(),
                report.layout.issues.len()
            ),
        }
    }
}

impl std::error::Error for DesignBuildError {
    /// Expose the original dimension, path, circuit or package error. Other cases carry
    /// identifiers or the combined validation report directly.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Circuit(error) => Some(error),
            Self::RouteSegment { error, .. } => Some(error),
            Self::UndecidedLayout(LayoutValidationIssue::Dimension(error)) => Some(error),
            Self::UndecidedLayout(LayoutValidationIssue::RouteGeometry(error)) => Some(error),
            #[cfg(feature = "interchange")]
            Self::Package(error) => Some(error),
            _ => None,
        }
    }
}

impl From<CircuitError> for DesignBuildError {
    /// Keep the original circuit mutation error available through the error chain.
    fn from(error: CircuitError) -> Self {
        Self::Circuit(error)
    }
}

#[cfg(feature = "interchange")]
impl From<PackageResolutionError> for DesignBuildError {
    /// Keep the original package resolution error available through the error chain.
    fn from(error: PackageResolutionError) -> Self {
        Self::Package(error)
    }
}

/// Typed handle to one net owned by a [`Design`]. Fluent edits require
/// a single current net under this key. Removing and recreating a net
/// with the same name makes the handle usable again.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct NetHandle {
    /// Design identity checked before using this net.
    owner: u64,
    /// Local connection name retained across edits.
    id: NetId,
}

impl NetHandle {
    /// Returns the retained net identity.
    pub fn id(&self) -> &NetId {
        &self.id
    }

    /// Identify the owning design without looking up a mutable net record.
    pub(crate) fn owner(&self) -> u64 {
        self.owner
    }
}

/// Typed handle to an ordered bus owned by a [`Design`].
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct BusHandle {
    /// Design that issued this handle and its member handles.
    owner: u64,
    /// Retained bus to resolve again when taking a slice.
    id: BusId,
    /// Declaration-time ordering returned by `Self::members` after direct edits.
    nets: Vec<NetId>,
}

impl BusHandle {
    /// Returns the retained bus identity.
    pub fn id(&self) -> &BusId {
        &self.id
    }

    /// Return the original member handles in authored order, even after direct bus edits.
    pub fn members(&self) -> Vec<NetHandle> {
        self.nets
            .iter()
            .cloned()
            .map(|id| NetHandle {
                owner: self.owner,
                id,
            })
            .collect()
    }
}

/// Typed handle to a named retained subset of a bus.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct BusSliceHandle {
    /// Design identity copied into every exposed member handle.
    owner: u64,
    /// Local name of the retained range selection.
    id: BusSliceId,
    /// Snapshot after applying the requested slice order to the live bus.
    nets: Vec<NetId>,
}

impl BusSliceHandle {
    /// Returns the retained bus-slice identity.
    pub fn id(&self) -> &BusSliceId {
        &self.id
    }

    /// Return the declaration-time selection in exposed order, independent of later bus edits.
    pub fn members(&self) -> Vec<NetHandle> {
        self.nets
            .iter()
            .cloned()
            .map(|id| NetHandle {
                owner: self.owner,
                id,
            })
            .collect()
    }
}

/// Typed handle to one circuit boundary port.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PortHandle {
    /// Design that exported this boundary for hierarchical connections.
    owner: u64,
    /// Port name within the child circuit.
    id: PortId,
    /// Exposed net at declaration time. Direct edits do not update this snapshot.
    net: NetId,
}

impl PortHandle {
    /// Returns the retained port identity.
    pub fn id(&self) -> &PortId {
        &self.id
    }

    /// Return the original net handle without resolving subsequent port edits.
    pub fn net(&self) -> NetHandle {
        NetHandle {
            owner: self.owner,
            id: self.net.clone(),
        }
    }

    /// Identify the child design when validating a project connection.
    pub(crate) fn owner(&self) -> u64 {
        self.owner
    }
}

/// Typed handle to one routed-copper object owned by a [`Design`].
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RouteHandle {
    /// Issuer used by `Self::belongs_to` even if the retained record is removed.
    owner: u64,
    /// Centerline selected by a tuning request.
    id: RouteId,
}

impl RouteHandle {
    /// Returns the retained route identity.
    pub fn id(&self) -> &RouteId {
        &self.id
    }

    /// Check the issuing design only. Removal and duplication leave ownership unchanged.
    pub fn belongs_to(&self, design: &Design) -> bool {
        self.owner == design.owner
    }
}

/// Typed handle to one via owned by a [`Design`].
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ViaHandle {
    /// Issuer used by `Self::belongs_to` even if the retained record is removed.
    owner: u64,
    /// Interlayer transition addressed by a source trace.
    id: ViaId,
}

impl ViaHandle {
    /// Returns the retained via identity.
    pub fn id(&self) -> &ViaId {
        &self.id
    }

    /// Check the issuing design only. Removal and duplication leave ownership unchanged.
    pub fn belongs_to(&self, design: &Design) -> bool {
        self.owner == design.owner
    }
}

/// Typed handle to one copper zone owned by a [`Design`].
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ZoneHandle {
    /// Issuer used by `Self::belongs_to` even if the retained record is removed.
    owner: u64,
    /// Source pour retained independently of the materialized fill.
    id: ZoneId,
}

impl ZoneHandle {
    /// Returns the retained zone identity.
    pub fn id(&self) -> &ZoneId {
        &self.id
    }

    /// Check the issuing design only. Removal and duplication leave ownership unchanged.
    pub fn belongs_to(&self, design: &Design) -> bool {
        self.owner == design.owner
    }
}

/// Typed handle to one physical keepout owned by a [`Design`].
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct KeepoutHandle {
    /// Issuer used by `Self::belongs_to` even if the retained record is removed.
    owner: u64,
    /// Restriction addressed by scope and boundary diagnostics.
    id: KeepoutId,
}

impl KeepoutHandle {
    /// Returns the retained keepout identity.
    pub fn id(&self) -> &KeepoutId {
        &self.id
    }

    /// Check the issuing design only. Removal and duplication leave ownership unchanged.
    pub fn belongs_to(&self, design: &Design) -> bool {
        self.owner == design.owner
    }
}

/// Typed handle to one placement constraint owned by a [`Design`].
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PlacementConstraintHandle {
    /// Issuer used by `Self::belongs_to` even if the retained record is removed.
    owner: u64,
    /// Equation or predicate identified in placement reports.
    id: PlacementConstraintId,
}

impl PlacementConstraintHandle {
    /// Returns the retained placement-constraint identity.
    pub fn id(&self) -> &PlacementConstraintId {
        &self.id
    }

    /// Check the issuing design only. Removal and duplication leave ownership unchanged.
    pub fn belongs_to(&self, design: &Design) -> bool {
        self.owner == design.owner
    }
}

/// Typed handle to one named via construction owned by a [`Design`].
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ViaStyleHandle {
    /// Issuer used by `Self::belongs_to` even if the retained record is removed.
    owner: u64,
    /// Named via construction resolved for a net class.
    id: ViaStyleId,
}

impl ViaStyleHandle {
    /// Returns the retained via-style identity.
    pub fn id(&self) -> &ViaStyleId {
        &self.id
    }

    /// Check the issuing design only. Removal and duplication leave ownership unchanged.
    pub fn belongs_to(&self, design: &Design) -> bool {
        self.owner == design.owner
    }
}

/// Typed handle to one named net-class policy owned by a [`Design`].
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct NetClassHandle {
    /// Issuer used by `Self::belongs_to` even if the retained record is removed.
    owner: u64,
    /// Class that can supply inherited routing constraints.
    id: NetClassId,
}

impl NetClassHandle {
    /// Returns the retained net-class identity.
    pub fn id(&self) -> &NetClassId {
        &self.id
    }

    /// Check the issuing design only. Removal and duplication leave ownership unchanged.
    pub fn belongs_to(&self, design: &Design) -> bool {
        self.owner == design.owner
    }
}

/// Typed handle to one differential-pair declaration owned by a [`Design`].
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DifferentialPairHandle {
    /// Issuer used by `Self::belongs_to` even if the retained record is removed.
    owner: u64,
    /// Coupling that a tuning group can require.
    id: DifferentialPairId,
}

impl DifferentialPairHandle {
    /// Returns the retained differential-pair identity.
    pub fn id(&self) -> &DifferentialPairId {
        &self.id
    }

    /// Check the issuing design only. Removal and duplication leave ownership unchanged.
    pub fn belongs_to(&self, design: &Design) -> bool {
        self.owner == design.owner
    }
}

/// Typed handle to one bounded route-length tuning request owned by a [`Design`].
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct LengthTuningPatternHandle {
    /// Issuer used by `Self::belongs_to` even if the retained record is removed.
    owner: u64,
    /// Bounded tuning request referenced by phase groups.
    id: LengthTuningPatternId,
}

impl LengthTuningPatternHandle {
    /// Returns the retained tuning-pattern identity.
    pub fn id(&self) -> &LengthTuningPatternId {
        &self.id
    }

    /// Check the issuing design only. Removal and duplication leave ownership unchanged.
    pub fn belongs_to(&self, design: &Design) -> bool {
        self.owner == design.owner
    }
}

/// Typed handle to one atomic phase-tuning group owned by a [`Design`].
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PhaseTuningGroupHandle {
    /// Issuer used by `Self::belongs_to` even if the retained record is removed.
    owner: u64,
    /// Atomic tuning request associated with the final skew check.
    id: PhaseTuningGroupId,
}

impl PhaseTuningGroupHandle {
    /// Returns the retained phase-group identity.
    pub fn id(&self) -> &PhaseTuningGroupId {
        &self.id
    }

    /// Check the issuing design only. Removal and duplication leave ownership unchanged.
    pub fn belongs_to(&self, design: &Design) -> bool {
        self.owner == design.owner
    }
}

/// Typed handle to one declared instance pin.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PinHandle {
    /// Design identity checked before wiring.
    owner: u64,
    /// Instance to resolve against the current circuit.
    instance: CircuitInstanceId,
    /// Local terminal to check against the current model.
    pin: PinRef,
}

impl PinHandle {
    /// Returns the owning instance identity.
    pub fn instance(&self) -> &CircuitInstanceId {
        &self.instance
    }

    /// Returns the retained pin identity.
    pub fn pin(&self) -> &PinRef {
        &self.pin
    }
}

/// Typed handle returned after adding a part.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct InstanceHandle {
    /// Design identity shared with handles for its pins.
    owner: u64,
    /// Local identity used to look up the current instance.
    id: CircuitInstanceId,
    /// Declaration-time pin names, unaffected by subsequent direct edits.
    pins: BTreeSet<PinRef>,
}

impl InstanceHandle {
    /// Returns the retained instance identity.
    pub fn id(&self) -> &CircuitInstanceId {
        &self.id
    }

    /// Select a pin from the declaration snapshot. Empty and unknown names fail
    /// here. Connecting the pin checks its instance and model again after edits.
    pub fn pin(&self, pin: impl Into<String>) -> Result<PinHandle, DesignBuildError> {
        let pin = PinRef::new(pin.into()).map_err(|_| DesignBuildError::InvalidIdentifier)?;
        if !self.pins.contains(&pin) {
            return Err(DesignBuildError::UnknownPin {
                instance: self.id.as_str().into(),
                pin: pin.as_str().into(),
            });
        }
        Ok(PinHandle {
            owner: self.owner,
            instance: self.id.clone(),
            pin,
        })
    }
}

/// Fluent logical pin declaration with optional physical-pad mappings.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PartPin {
    /// Local name checked for emptiness and uniqueness when lowering the part.
    name: String,
    /// Electrical behavior used by rule checks independently of net membership.
    kind: PinElectricalKind,
    /// Allow this terminal to remain unbound and absent from a symbol.
    optional: bool,
    /// Explicit land names in declaration order. An empty list allows a same-name match.
    pads: Vec<String>,
    /// Call site used for the pin trace when lowering an inline part.
    source: SourceLocation,
}

impl PartPin {
    /// Creates a required passive pin.
    #[track_caller]
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            kind: PinElectricalKind::Passive,
            optional: false,
            pads: Vec::new(),
            source: SourceLocation::caller(),
        }
    }

    /// Sets the ERC electrical class.
    pub fn kind(mut self, kind: PinElectricalKind) -> Self {
        self.kind = kind;
        self
    }

    /// Marks the pin as a high-impedance input.
    pub fn input(self) -> Self {
        self.kind(PinElectricalKind::Input)
    }

    /// Marks the pin as an actively driven output.
    pub fn output(self) -> Self {
        self.kind(PinElectricalKind::Output)
    }

    /// Marks the pin as bidirectional.
    pub fn bidirectional(self) -> Self {
        self.kind(PinElectricalKind::Bidirectional)
    }

    /// Marks the pin as a supply input.
    pub fn power_input(self) -> Self {
        self.kind(PinElectricalKind::PowerInput)
    }

    /// Marks the pin as a supply source/output.
    pub fn power_output(self) -> Self {
        self.kind(PinElectricalKind::PowerOutput)
    }

    /// Marks the package terminal as intentionally unconnected.
    pub fn not_connected(self) -> Self {
        self.kind(PinElectricalKind::NotConnected).optional()
    }

    /// Marks the pin as optional at the circuit boundary.
    pub fn optional(mut self) -> Self {
        self.optional = true;
        self
    }

    /// Maps the logical pin to one physical pad. Repeating this method supports
    /// intentionally duplicated lands.
    pub fn pad(mut self, pad: impl Into<String>) -> Self {
        self.pads.push(pad.into());
        self
    }
}

/// Creates a required passive part pin.
#[track_caller]
pub fn pin(name: impl Into<String>) -> PartPin {
    PartPin::new(name)
}

/// Embedded footprint geometry used by a fluent [`Part`] declaration.
#[derive(Clone, Debug, PartialEq)]
pub struct Footprint {
    /// Lands in footprint-local coordinates before placement and reflection.
    pads: Vec<LandPatternPad>,
    /// Artwork retained separately from the electrically mapped pads.
    graphics: Vec<LandPatternGraphic>,
    /// Optional physical envelope used for review and assembly.
    body: Option<LandPatternBody>,
    /// External geometry references passed to the model resolver.
    models: Vec<crate::Pcb3dModelReference>,
    /// Origin used for the pattern and all of its pad declarations.
    source: SourceLocation,
}

impl Default for Footprint {
    /// Create an empty pattern with no lands, artwork, envelope or external geometry.
    #[track_caller]
    fn default() -> Self {
        Self::new()
    }
}

impl Footprint {
    /// Creates an empty embedded footprint.
    #[track_caller]
    pub fn new() -> Self {
        Self {
            pads: Vec::new(),
            graphics: Vec::new(),
            body: None,
            models: Vec::new(),
            source: SourceLocation::caller(),
        }
    }

    /// Adds one fully retained physical pad.
    pub fn pad(mut self, pad: LandPatternPad) -> Self {
        self.pads.push(pad);
        self
    }

    /// Adds one footprint-local artwork primitive.
    pub fn graphic(mut self, graphic: LandPatternGraphic) -> Self {
        self.graphics.push(graphic);
        self
    }

    /// Attaches a native review body envelope.
    pub fn body(mut self, body: LandPatternBody) -> Self {
        self.body = Some(body);
        self
    }

    /// Adds one resolver-addressable external package model.
    pub fn model(mut self, model: crate::Pcb3dModelReference) -> Self {
        self.models.push(model);
        self
    }

    /// Creates a horizontal two-pad surface-mount footprint.
    ///
    /// The centers lie at `-offset` and `offset` on the local X axis. A negative
    /// value swaps the sides. Board validation checks both spans and layers.
    #[track_caller]
    pub fn two_pad_smd(
        offset: Real,
        width: Real,
        height: Real,
        copper_layers: Vec<TraceLayer>,
    ) -> Self {
        let pad = |id: &str, x: Real| LandPatternPad {
            id: PadId::new(id).expect("constant pad id is nonempty"),
            center: Point2::new(x, Real::zero()),
            rotation_degrees: Real::zero(),
            copper_layers: copper_layers.clone(),
            shape: PadShape::Rectangle {
                width: width.clone(),
                height: height.clone(),
            },
            drill: None,
            plating: Plating::Unspecified,
            solder_mask_margin: None,
            paste_margin: None,
        };
        Self::new()
            .pad(pad("1", -offset.clone()))
            .pad(pad("2", offset))
    }

    /// Adds a plated round through-hole pad with a retained finished drill.
    pub fn plated_round_pad(
        self,
        id: PadId,
        center: Point2,
        copper_layers: Vec<TraceLayer>,
        land_diameter: Real,
        drill_diameter: Real,
    ) -> Self {
        self.pad(LandPatternPad {
            id,
            center,
            rotation_degrees: Real::zero(),
            copper_layers,
            shape: PadShape::Circle {
                diameter: land_diameter,
            },
            drill: Some(DrillShape::Round {
                diameter: drill_diameter,
            }),
            plating: Plating::Plated,
            solder_mask_margin: None,
            paste_margin: None,
        })
    }
}

/// Fluent routed-copper declaration lowered directly into [`PcbRoute`].
#[derive(Clone, Debug, PartialEq)]
pub struct Route {
    /// Proposed path name checked against the board at insertion.
    id: String,
    /// Conductor supporting all segments in the path.
    layer: TraceLayer,
    /// Full copper stroke width, checked when the route is submitted.
    width: Real,
    /// Ordered centerline pieces whose junctions must agree under strict predicates.
    segments: Vec<PcbRouteSegment>,
    /// Route constructor site used for every retained path diagnostic.
    source: SourceLocation,
}

impl Route {
    /// Begins an exact route on one copper layer.
    #[track_caller]
    pub fn new(id: impl Into<String>, layer: TraceLayer, width: Real) -> Self {
        Self {
            id: id.into(),
            layer,
            width,
            segments: Vec::new(),
            source: SourceLocation::caller(),
        }
    }

    /// Appends one already-certified hyperpath segment.
    pub fn segment(mut self, segment: impl Into<PcbRouteSegment>) -> Self {
        self.segments.push(segment.into());
        self
    }

    /// Append a straight segment after strict endpoint ordering. Preserve
    /// the Hyperpath error when a coordinate bound cannot be certified.
    pub fn line(self, start: Point2, end: Point2) -> Result<Self, DesignBuildError> {
        let segment =
            LinePathSegment::new(start, end, crate::PREDICATE_POLICY).map_err(|error| {
                DesignBuildError::RouteSegment {
                    route: self.id.clone(),
                    error,
                }
            })?;
        Ok(self.segment(segment))
    }

    /// Appends one exact directed circular arc.
    pub fn circular_arc(self, arc: ExplicitCircularArc) -> Self {
        self.segment(arc)
    }

    /// Appends one exact cubic Bezier segment.
    pub fn cubic_bezier(self, bezier: CubicBezier) -> Self {
        self.segment(bezier)
    }
}

/// Fluent via declaration lowered directly into [`PcbVia`].
#[derive(Clone, Debug, PartialEq)]
pub struct Via {
    /// Transition name checked before inserting any copper.
    id: String,
    /// First conductor in the inclusive land span.
    start_layer: TraceLayer,
    /// Last conductor in the inclusive land span.
    end_layer: TraceLayer,
    /// Board position shared by the lands and bore.
    center: Point2,
    /// Full diameter of the circular copper lands.
    land_diameter: Real,
    /// Finished bore diameter checked against the land.
    drill_diameter: Real,
    /// Hole-wall intent, initially plated.
    plating: Plating,
    /// Surface opening choices before process rules are applied.
    mask: ViaMaskIntent,
    /// Site where the transition geometry was declared.
    source: SourceLocation,
}

impl Via {
    /// Declares a plated layer transition with retained geometry.
    #[track_caller]
    pub fn new(
        id: impl Into<String>,
        start_layer: TraceLayer,
        end_layer: TraceLayer,
        center: Point2,
        land_diameter: Real,
        drill_diameter: Real,
    ) -> Self {
        Self {
            id: id.into(),
            start_layer,
            end_layer,
            center,
            land_diameter,
            drill_diameter,
            plating: Plating::Plated,
            mask: ViaMaskIntent::default(),
            source: SourceLocation::caller(),
        }
    }

    /// Overrides retained plating intent.
    pub fn plating(mut self, plating: Plating) -> Self {
        self.plating = plating;
        self
    }

    /// Selects independent front/back solder-mask treatment.
    pub fn mask(mut self, mask: ViaMaskIntent) -> Self {
        self.mask = mask;
        self
    }
}

/// Fluent copper-pour declaration lowered directly into [`CopperZone`].
#[derive(Clone, Debug, PartialEq)]
pub struct Zone {
    /// Pour name checked for uniqueness on the board.
    id: String,
    /// Conductor on which fill will be generated.
    layer: TraceLayer,
    /// Board-space vertices in traversal order with implicit closure.
    boundary: Vec<Point2>,
    /// Requested separation from foreign-net copper, initially zero.
    clearance: Real,
    /// Solid or hatched source intent before clipping.
    fill: CopperZoneFill,
    /// How the fill should meet pads and vias on the same net.
    connection: CopperZoneConnection,
    /// Treatment of disconnected material, initially retaining every island.
    islands: CopperZoneIslandPolicy,
    /// Optional grid and work limits for generated interlayer connections.
    stitching: Option<CopperZoneStitchingPolicy>,
    /// Higher values claim overlapping material first.
    priority: i32,
    /// Constructor site recorded if the zone is admitted.
    source: SourceLocation,
}

impl Zone {
    /// Declares a solid, directly connected copper zone.
    #[track_caller]
    pub fn solid(id: impl Into<String>, layer: TraceLayer, boundary: Vec<Point2>) -> Self {
        Self {
            id: id.into(),
            layer,
            boundary,
            clearance: Real::zero(),
            fill: CopperZoneFill::Solid,
            connection: CopperZoneConnection::Solid,
            islands: CopperZoneIslandPolicy::retain_all(),
            stitching: None,
            priority: 0,
            source: SourceLocation::caller(),
        }
    }

    /// Sets exact foreign-net copper clearance.
    pub fn clearance(mut self, clearance: Real) -> Self {
        self.clearance = clearance;
        self
    }

    /// Selects solid or hatched fill intent.
    pub fn fill(mut self, fill: CopperZoneFill) -> Self {
        self.fill = fill;
        self
    }

    /// Selects same-net pad/via connection intent.
    pub fn connection(mut self, connection: CopperZoneConnection) -> Self {
        self.connection = connection;
        self
    }

    /// Selects disconnected-island retention or pruning.
    pub fn islands(mut self, islands: CopperZoneIslandPolicy) -> Self {
        self.islands = islands;
        self
    }

    /// Requests a bounded retained stitching-via grid.
    pub fn stitching(mut self, stitching: CopperZoneStitchingPolicy) -> Self {
        self.stitching = Some(stitching);
        self
    }

    /// Sets overlap priority; higher values claim copper first.
    pub fn priority(mut self, priority: i32) -> Self {
        self.priority = priority;
        self
    }
}

/// Fluent physical keepout declaration lowered directly into [`PcbKeepout`].
#[derive(Clone, Debug, PartialEq)]
pub struct Keepout {
    /// Local key for the retained exclusion.
    id: String,
    /// Board vertices in boundary order with implicit closure.
    boundary: Vec<Point2>,
    /// Features affected by this restriction. An empty copper selection excludes nothing.
    scope: KeepoutScope,
    /// Source of the restriction before structural validation.
    source: SourceLocation,
}

impl Keepout {
    /// Declares a closed keepout boundary with a typed feature scope.
    #[track_caller]
    pub fn new(id: impl Into<String>, boundary: Vec<Point2>, scope: KeepoutScope) -> Self {
        Self {
            id: id.into(),
            boundary,
            scope,
            source: SourceLocation::caller(),
        }
    }
}

/// Placement requirements holding design-scoped handles until `Design::constrain` validates and
/// lowers them.
#[derive(Clone, Debug, PartialEq)]
enum PlacementRuleKind {
    /// Drive one origin directly in board coordinates.
    Fixed {
        /// Placed component receiving the equation.
        instance: InstanceHandle,
        /// Required board position of its origin.
        position: Point2,
    },
    /// Drive one origin from another placed component.
    Relative {
        /// Component whose position is determined.
        instance: InstanceHandle,
        /// Reference component supplying the base position.
        anchor: InstanceHandle,
        /// Vector added to the reference origin in board coordinates.
        offset: Point2,
    },
    /// Require equal horizontal coordinates.
    AlignX {
        /// At least two placed origins whose X coordinates must match.
        instances: Vec<InstanceHandle>,
    },
    /// Require equal vertical coordinates.
    AlignY {
        /// At least two placed origins whose Y coordinates must match.
        instances: Vec<InstanceHandle>,
    },
    /// Constrain the origin to a closed axis-aligned box.
    Within {
        /// Placed component whose origin must lie inside the box.
        instance: InstanceHandle,
        /// Inclusive lower coordinate bounds.
        min: Point2,
        /// Inclusive upper bounds checked against the lower bounds.
        max: Point2,
    },
    /// Limit separation between the centroids of two logical pins' physical mappings.
    PinWithinDistance {
        /// First logical terminal with mapped lands.
        subject: PinHandle,
        /// Second terminal used as the distance reference.
        anchor: PinHandle,
        /// Strictly positive upper bound on Euclidean separation.
        maximum: Real,
    },
    /// Limit distance between individually selected pad centers.
    PadWithinDistance {
        /// Placed component supplying the first footprint.
        subject_instance: InstanceHandle,
        /// Local land name resolved within the first footprint.
        subject_pad: String,
        /// Placed component supplying the reference footprint.
        anchor_instance: InstanceHandle,
        /// Local land name resolved within the reference footprint.
        anchor_pad: String,
        /// Strictly positive maximum distance between centers.
        maximum: Real,
    },
    /// Restrict the orientation of one placed component.
    AllowedRotations {
        /// Placement whose angle is constrained.
        instance: InstanceHandle,
        /// Nonempty list of exact candidate angles in degrees.
        rotations_degrees: Vec<Real>,
    },
    /// Restrict the mounting face of one component.
    AllowedSides {
        /// Placement whose mounting face is constrained.
        instance: InstanceHandle,
        /// Nonempty selection of admissible board faces.
        sides: Vec<BoardSide>,
    },
}

/// Fluent typed placement equation or predicate.
#[derive(Clone, Debug, PartialEq)]
pub struct PlacementRule {
    /// Key used to report competing or unsatisfied placement rules.
    id: String,
    /// Unresolved handles and geometric parameters checked before insertion.
    kind: PlacementRuleKind,
    /// Rule constructor site associated with the retained constraint.
    source: SourceLocation,
}

impl PlacementRule {
    /// Pins one placed instance to an exact board coordinate.
    #[track_caller]
    pub fn fixed(id: impl Into<String>, instance: &InstanceHandle, position: Point2) -> Self {
        Self {
            id: id.into(),
            kind: PlacementRuleKind::Fixed {
                instance: instance.clone(),
                position,
            },
            source: SourceLocation::caller(),
        }
    }

    /// Places one instance at an exact offset from another.
    #[track_caller]
    pub fn relative(
        id: impl Into<String>,
        instance: &InstanceHandle,
        anchor: &InstanceHandle,
        offset: Point2,
    ) -> Self {
        Self {
            id: id.into(),
            kind: PlacementRuleKind::Relative {
                instance: instance.clone(),
                anchor: anchor.clone(),
                offset,
            },
            source: SourceLocation::caller(),
        }
    }

    /// Requires all selected instance origins to share an X coordinate.
    #[track_caller]
    pub fn align_x<'a, I>(id: impl Into<String>, instances: I) -> Self
    where
        I: IntoIterator<Item = &'a InstanceHandle>,
    {
        Self {
            id: id.into(),
            kind: PlacementRuleKind::AlignX {
                instances: instances.into_iter().cloned().collect(),
            },
            source: SourceLocation::caller(),
        }
    }

    /// Requires all selected instance origins to share a Y coordinate.
    #[track_caller]
    pub fn align_y<'a, I>(id: impl Into<String>, instances: I) -> Self
    where
        I: IntoIterator<Item = &'a InstanceHandle>,
    {
        Self {
            id: id.into(),
            kind: PlacementRuleKind::AlignY {
                instances: instances.into_iter().cloned().collect(),
            },
            source: SourceLocation::caller(),
        }
    }

    /// Requires one instance origin inside an inclusive exact region.
    #[track_caller]
    pub fn within(
        id: impl Into<String>,
        instance: &InstanceHandle,
        min: Point2,
        max: Point2,
    ) -> Self {
        Self {
            id: id.into(),
            kind: PlacementRuleKind::Within {
                instance: instance.clone(),
                min,
                max,
            },
            source: SourceLocation::caller(),
        }
    }

    /// Bound the distance between two pin centroids by a positive maximum.
    /// Each bound pin must map to one or more distinct pads on its unique
    /// footprint. Every mapped pad center contributes equal weight.
    #[track_caller]
    pub fn pin_within_distance(
        id: impl Into<String>,
        subject: &PinHandle,
        anchor: &PinHandle,
        maximum: Real,
    ) -> Self {
        Self {
            id: id.into(),
            kind: PlacementRuleKind::PinWithinDistance {
                subject: subject.clone(),
                anchor: anchor.clone(),
                maximum,
            },
            source: SourceLocation::caller(),
        }
    }

    /// Bound the distance between two named pad centers by a positive
    /// maximum. Each pad must resolve uniquely on its selected footprint.
    #[track_caller]
    pub fn pad_within_distance(
        id: impl Into<String>,
        subject_instance: &InstanceHandle,
        subject_pad: impl Into<String>,
        anchor_instance: &InstanceHandle,
        anchor_pad: impl Into<String>,
        maximum: Real,
    ) -> Self {
        Self {
            id: id.into(),
            kind: PlacementRuleKind::PadWithinDistance {
                subject_instance: subject_instance.clone(),
                subject_pad: subject_pad.into(),
                anchor_instance: anchor_instance.clone(),
                anchor_pad: anchor_pad.into(),
                maximum,
            },
            source: SourceLocation::caller(),
        }
    }

    /// Restricts one placement to exact allowed rotations.
    #[track_caller]
    pub fn allowed_rotations(
        id: impl Into<String>,
        instance: &InstanceHandle,
        rotations_degrees: Vec<Real>,
    ) -> Self {
        Self {
            id: id.into(),
            kind: PlacementRuleKind::AllowedRotations {
                instance: instance.clone(),
                rotations_degrees,
            },
            source: SourceLocation::caller(),
        }
    }

    /// Restricts one placement to one or both board sides.
    #[track_caller]
    pub fn allowed_sides(
        id: impl Into<String>,
        instance: &InstanceHandle,
        sides: Vec<BoardSide>,
    ) -> Self {
        Self {
            id: id.into(),
            kind: PlacementRuleKind::AllowedSides {
                instance: instance.clone(),
                sides,
            },
            source: SourceLocation::caller(),
        }
    }
}

/// Fluent named via construction selected by net classes.
#[derive(Clone, Debug, PartialEq)]
pub struct ViaStyleRule {
    /// Construction name used by class references.
    id: String,
    /// Full diameter of each copper land.
    land_diameter: Real,
    /// Finished hole diameter for this construction.
    drill_diameter: Real,
    /// Wall treatment shared by all uses of this style.
    plating: Plating,
    /// Surface openings retained with the via construction.
    mask: ViaMaskIntent,
    /// Permitted inclusive conductor intervals. Empty permits any valid span.
    allowed_spans: Vec<ViaStyleSpan>,
    /// Declaration site for the named construction.
    source: SourceLocation,
}

impl ViaStyleRule {
    /// Declares a plated via construction with no span restriction.
    #[track_caller]
    pub fn new(id: impl Into<String>, land_diameter: Real, drill_diameter: Real) -> Self {
        Self {
            id: id.into(),
            land_diameter,
            drill_diameter,
            plating: Plating::Plated,
            mask: ViaMaskIntent::default(),
            allowed_spans: Vec::new(),
            source: SourceLocation::caller(),
        }
    }

    /// Overrides retained plating intent.
    pub fn plating(mut self, plating: Plating) -> Self {
        self.plating = plating;
        self
    }

    /// Selects independent front/back solder-mask treatment.
    pub fn mask(mut self, mask: ViaMaskIntent) -> Self {
        self.mask = mask;
        self
    }

    /// Adds one allowed inclusive conductor-layer span.
    pub fn span(mut self, start_layer: TraceLayer, end_layer: TraceLayer) -> Self {
        self.allowed_spans.push(ViaStyleSpan {
            start_layer,
            end_layer,
        });
        self
    }
}

/// Fluent typed net-class declaration.
#[derive(Clone, Debug, PartialEq)]
pub struct NetClassRule {
    /// Proposed class name within the board rules.
    id: String,
    /// Earlier class supplying unset dimensions and inherited requirements.
    parent: Option<NetClassHandle>,
    /// Direct members checked for ownership and conflicting class assignments.
    nets: Vec<NetHandle>,
    /// Lower trace width bound for members.
    min_trace_width: Option<Real>,
    /// Requested routing width before applying the minimum.
    preferred_trace_width: Option<Real>,
    /// Required separation from foreign copper.
    min_clearance: Option<Real>,
    /// Fallback land diameter when no named style takes precedence.
    preferred_via_land_diameter: Option<Real>,
    /// Fallback finished hole size paired with the land diameter.
    preferred_via_drill_diameter: Option<Real>,
    /// Construction overriding direct via dimensions after inheritance.
    preferred_via_style: Option<ViaStyleHandle>,
    /// Upper bound on routed length per member.
    max_length: Option<Real>,
    /// Maximum permitted interlayer transitions per member.
    max_via_count: Option<usize>,
    /// Requested characteristic impedance in ohms.
    target_impedance_ohms: Option<Real>,
    /// Allowed absolute deviation from the impedance target in ohms.
    impedance_tolerance_ohms: Option<Real>,
    /// Request reference-plane verification, including through inheritance.
    requires_reference_plane: bool,
    /// Class declaration site for routing policy diagnostics.
    source: SourceLocation,
}

impl NetClassRule {
    /// Declares policy for an authored set of typed nets.
    #[track_caller]
    pub fn new<'a, I>(id: impl Into<String>, nets: I) -> Self
    where
        I: IntoIterator<Item = &'a NetHandle>,
    {
        Self {
            id: id.into(),
            parent: None,
            nets: nets.into_iter().cloned().collect(),
            min_trace_width: None,
            preferred_trace_width: None,
            min_clearance: None,
            preferred_via_land_diameter: None,
            preferred_via_drill_diameter: None,
            preferred_via_style: None,
            max_length: None,
            max_via_count: None,
            target_impedance_ohms: None,
            impedance_tolerance_ohms: None,
            requires_reference_plane: false,
            source: SourceLocation::caller(),
        }
    }

    /// Inherits unspecified policy from a previously declared class.
    pub fn parent(mut self, parent: &NetClassHandle) -> Self {
        self.parent = Some(parent.clone());
        self
    }

    /// Sets the exact minimum trace width.
    pub fn min_trace_width(mut self, width: Real) -> Self {
        self.min_trace_width = Some(width);
        self
    }

    /// Sets the exact preferred trace width.
    pub fn preferred_trace_width(mut self, width: Real) -> Self {
        self.preferred_trace_width = Some(width);
        self
    }

    /// Sets the exact minimum foreign-net clearance.
    pub fn min_clearance(mut self, clearance: Real) -> Self {
        self.min_clearance = Some(clearance);
        self
    }

    /// Sets preferred via land and finished-drill dimensions.
    pub fn preferred_via_geometry(mut self, land_diameter: Real, drill_diameter: Real) -> Self {
        self.preferred_via_land_diameter = Some(land_diameter);
        self.preferred_via_drill_diameter = Some(drill_diameter);
        self
    }

    /// Selects a typed named via construction.
    pub fn preferred_via_style(mut self, style: &ViaStyleHandle) -> Self {
        self.preferred_via_style = Some(style.clone());
        self
    }

    /// Sets the maximum exact routed length.
    pub fn max_length(mut self, length: Real) -> Self {
        self.max_length = Some(length);
        self
    }

    /// Sets the maximum routed via count.
    pub fn max_via_count(mut self, count: usize) -> Self {
        self.max_via_count = Some(count);
        self
    }

    /// Sets target impedance and allowed absolute deviation.
    pub fn impedance(mut self, target_ohms: Real, tolerance_ohms: Real) -> Self {
        self.target_impedance_ohms = Some(target_ohms);
        self.impedance_tolerance_ohms = Some(tolerance_ohms);
        self
    }

    /// Requires a qualified reference plane during release checks.
    pub fn reference_plane(mut self) -> Self {
        self.requires_reference_plane = true;
        self
    }
}

/// Fluent typed complementary-net routing declaration.
#[derive(Clone, Debug, PartialEq)]
pub struct DifferentialPairRule {
    /// Pair key available to subsequent phase constraints.
    id: String,
    /// Signal assigned to the positive leg.
    positive: NetHandle,
    /// Distinct signal assigned to the complementary leg.
    negative: NetHandle,
    /// Target edge-to-edge separation along paired runs.
    spacing: Real,
    /// Optional absolute length imbalance limit.
    max_skew: Option<Real>,
    /// Target impedance for the pair in ohms.
    target_impedance_ohms: Option<Real>,
    /// Absolute tolerance in ohms for differential impedance.
    impedance_tolerance_ohms: Option<Real>,
    /// Reduced terminal geometry and maximum transition length.
    neckdown: Option<crate::DifferentialPairNeckdown>,
    /// Site where both nets were coupled.
    source: SourceLocation,
}

impl DifferentialPairRule {
    /// Couples two typed nets with exact edge spacing.
    #[track_caller]
    pub fn new(
        id: impl Into<String>,
        positive: &NetHandle,
        negative: &NetHandle,
        spacing: Real,
    ) -> Self {
        Self {
            id: id.into(),
            positive: positive.clone(),
            negative: negative.clone(),
            spacing,
            max_skew: None,
            target_impedance_ohms: None,
            impedance_tolerance_ohms: None,
            neckdown: None,
            source: SourceLocation::caller(),
        }
    }

    /// Set a positive pair skew bound. Use a phase group for an exact zero-skew requirement.
    pub fn max_skew(mut self, max_skew: Real) -> Self {
        self.max_skew = Some(max_skew);
        self
    }

    /// Sets target differential impedance and its allowed absolute deviation.
    pub fn impedance(mut self, target_ohms: Real, tolerance_ohms: Real) -> Self {
        self.target_impedance_ohms = Some(target_ohms);
        self.impedance_tolerance_ohms = Some(tolerance_ohms);
        self
    }

    /// Request positive trace width, reduced spacing and transition length.
    /// The reduced spacing must be strictly less than nominal pair spacing.
    pub fn neckdown(
        mut self,
        trace_width: Real,
        spacing: Real,
        maximum_transition_length: Real,
    ) -> Self {
        self.neckdown = Some(crate::DifferentialPairNeckdown {
            trace_width,
            spacing,
            maximum_transition_length,
        });
        self
    }
}

/// Fluent bounded serpentine request for one typed routed net.
#[derive(Clone, Debug, PartialEq)]
pub struct LengthTuningRule {
    /// Pattern key later referenced by an atomic phase group.
    id: String,
    /// Net whose total centerline length is targeted.
    net: NetHandle,
    /// Restrict insertion to one route or allow selection by capacity.
    route: Option<RouteHandle>,
    /// Board-space polygon intended to contain all new tuning segments.
    region: Vec<Point2>,
    /// Desired total length across the selected net's routes.
    target_length: Real,
    /// Permitted absolute deviation, zero by default.
    tolerance: Real,
    /// Perpendicular excursion of each serpentine cycle.
    amplitude: Real,
    /// Forward run before each excursion.
    pitch: Real,
    /// Hard cycle count bound for generated geometry.
    maximum_cycles: usize,
    /// Directed side of the source span, initially left.
    side: LengthTuningSide,
    /// Site declaring the tuning request.
    source: SourceLocation,
}

impl LengthTuningRule {
    /// Target a positive total net length with zero tolerance by default.
    /// Admission requires at least three region vertices, positive amplitude
    /// and pitch and a nonzero cycle cap. Each cycle advances two pitches.
    #[track_caller]
    pub fn new(
        id: impl Into<String>,
        net: &NetHandle,
        region: Vec<Point2>,
        target_length: Real,
        amplitude: Real,
        pitch: Real,
        maximum_cycles: usize,
    ) -> Self {
        Self {
            id: id.into(),
            net: net.clone(),
            route: None,
            region,
            target_length,
            tolerance: Real::zero(),
            amplitude,
            pitch,
            maximum_cycles,
            side: LengthTuningSide::Left,
            source: SourceLocation::caller(),
        }
    }

    /// Restricts realization to one typed retained route.
    pub fn route(mut self, route: &RouteHandle) -> Self {
        self.route = Some(route.clone());
        self
    }

    /// Accept this nonnegative absolute deviation from the target.
    pub fn tolerance(mut self, tolerance: Real) -> Self {
        self.tolerance = tolerance;
        self
    }

    /// Selects the directed side used for generated excursions.
    pub fn side(mut self, side: LengthTuningSide) -> Self {
        self.side = side;
        self
    }
}

/// Fluent atomic phase/length-matching declaration.
#[derive(Clone, Debug, PartialEq)]
pub struct PhaseTuningGroupRule {
    /// Name shared by all results of this atomic adjustment.
    id: String,
    /// Ordered requests to apply together or reject together.
    patterns: Vec<LengthTuningPatternHandle>,
    /// Optional coupling whose two signals must be covered.
    differential_pair: Option<DifferentialPairHandle>,
    /// Maximum final difference between member centerline lengths.
    maximum_skew: Real,
    /// Required gap to foreign retained copper and keepouts.
    minimum_clearance: Real,
    /// Location of the group declaration before any realization.
    source: SourceLocation,
}

impl PhaseTuningGroupRule {
    /// Groups typed tuning requests behind one all-or-nothing boundary.
    #[track_caller]
    pub fn new(
        id: impl Into<String>,
        patterns: impl IntoIterator<Item = LengthTuningPatternHandle>,
    ) -> Self {
        Self {
            id: id.into(),
            patterns: patterns.into_iter().collect(),
            differential_pair: None,
            maximum_skew: Real::zero(),
            minimum_clearance: Real::zero(),
            source: SourceLocation::caller(),
        }
    }

    /// Requires the result to preserve one typed differential-pair geometry.
    pub fn differential_pair(mut self, pair: &DifferentialPairHandle) -> Self {
        self.differential_pair = Some(pair.clone());
        self
    }

    /// Sets the maximum exact final centerline-length skew.
    pub fn maximum_skew(mut self, maximum_skew: Real) -> Self {
        self.maximum_skew = maximum_skew;
        self
    }

    /// Sets minimum exact edge clearance to foreign retained copper and keepouts.
    pub fn minimum_clearance(mut self, minimum_clearance: Real) -> Self {
        self.minimum_clearance = minimum_clearance;
        self
    }
}

/// One logical pin's placement on a fluent schematic symbol.
#[derive(Clone, Debug, PartialEq)]
pub struct SymbolPin {
    /// Logical terminal name checked against the part definition.
    name: String,
    /// Connection point in symbol-local coordinates.
    position: SchematicPoint,
    /// Drawing edge used for pin presentation.
    side: SchematicPinSide,
    /// Additional pin trace for inline symbols. Reusable units use the definition site.
    source: SourceLocation,
}

impl SymbolPin {
    /// Places a logical pin at an exact symbol-local coordinate.
    #[track_caller]
    pub fn new(name: impl Into<String>, position: SchematicPoint, side: SchematicPinSide) -> Self {
        Self {
            name: name.into(),
            position,
            side,
            source: SourceLocation::caller(),
        }
    }
}

/// Single-unit schematic drawing attached to one fluent [`Part`].
#[derive(Clone, Debug, PartialEq)]
pub struct Symbol {
    /// Drawing position of the symbol origin.
    position: SchematicPoint,
    /// Clockwise rotation in the schematic frame.
    quarter_turns: i8,
    /// Full horizontal extent of the generated rectangular body.
    body_width: Real,
    /// Full vertical extent of the generated rectangular body.
    body_height: Real,
    /// Local terminals checked for duplicates and required pin coverage.
    pins: Vec<SymbolPin>,
    /// Call site for both the inline definition and its placement.
    source: SourceLocation,
}

impl Symbol {
    /// Creates an empty single-unit symbol at an exact schematic position.
    #[track_caller]
    pub fn new(position: SchematicPoint, body_width: Real, body_height: Real) -> Self {
        Self {
            position,
            quarter_turns: 0,
            body_width,
            body_height,
            pins: Vec::new(),
            source: SourceLocation::caller(),
        }
    }

    /// Adds one logical pin placement.
    pub fn pin(mut self, pin: SymbolPin) -> Self {
        self.pins.push(pin);
        self
    }

    /// Applies clockwise quarter turns in drawing coordinates.
    pub fn rotated(mut self, quarter_turns: i8) -> Self {
        self.quarter_turns = quarter_turns;
        self
    }

    /// Creates the conventional horizontal drawing for a two-terminal part.
    ///
    /// Place pin 1 at `-pin_offset` and pin 2 at `pin_offset` on the local X axis.
    /// The supplied sign is retained even when this reverses their positions.
    #[track_caller]
    pub fn two_pin_horizontal(
        position: SchematicPoint,
        pin_offset: Real,
        body_width: Real,
        body_height: Real,
    ) -> Self {
        Self::new(position, body_width, body_height)
            .pin(SymbolPin::new(
                "1",
                SchematicPoint::new(-pin_offset.clone(), Real::zero()),
                SchematicPinSide::Left,
            ))
            .pin(SymbolPin::new(
                "2",
                SchematicPoint::new(pin_offset, Real::zero()),
                SchematicPinSide::Right,
            ))
    }
}

/// One reusable unit in a fluent part's schematic symbol definition.
///
/// Coordinates are symbol-local; placement belongs to [`SymbolUnitPlacement`].
#[derive(Clone, Debug, PartialEq)]
pub struct PartSymbolUnit {
    /// Nonzero number unique within the shared definition.
    unit: u16,
    /// Horizontal extent used to center optional body artwork.
    body_width: Real,
    /// Vertical extent used to center optional body artwork.
    body_height: Real,
    /// Unit-local terminal positions. Required pins must appear across the set of units.
    pins: Vec<SymbolPin>,
    /// Ordered drawing primitives retained when the unit is placed.
    graphics: Vec<SchematicGraphic>,
}

impl PartSymbolUnit {
    /// Creates an empty exact symbol unit.
    pub fn new(unit: u16, body_width: Real, body_height: Real) -> Self {
        Self {
            unit,
            body_width,
            body_height,
            pins: Vec::new(),
            graphics: Vec::new(),
        }
    }

    /// Adds one logical pin placement.
    pub fn pin(mut self, pin: SymbolPin) -> Self {
        self.pins.push(pin);
        self
    }

    /// Adds one exact reusable drawing primitive.
    pub fn graphic(mut self, graphic: SchematicGraphic) -> Self {
        self.graphics.push(graphic);
        self
    }

    /// Adds the conventional filled rectangular body for this unit.
    pub fn rectangular_body(mut self, stroke_width: Real) -> Result<Self, DesignBuildError> {
        let half_width = (self.body_width.clone() / Real::from(2))
            .map_err(|_| DesignBuildError::InvalidSymbolGeometry(format!("unit {}", self.unit)))?;
        let half_height = (self.body_height.clone() / Real::from(2))
            .map_err(|_| DesignBuildError::InvalidSymbolGeometry(format!("unit {}", self.unit)))?;
        self.graphics.push(SchematicGraphic::Rectangle {
            start: SchematicPoint::new(-half_width.clone(), -half_height.clone()),
            end: SchematicPoint::new(half_width, half_height),
            stroke_width,
            fill: SchematicGraphicFill::Background,
        });
        Ok(self)
    }
}

/// Reusable electrical, schematic, and physical library definition.
///
/// A definition lowers once into a [`DeviceModel`], optional
/// [`SchematicSymbolDefinition`], and optional [`LandPattern`]. It contains no
/// instance value, net binding, or placement.
#[derive(Clone, Debug, PartialEq)]
pub struct PartDefinition {
    /// Library name used to derive model, symbol and footprint keys.
    id: String,
    /// Default drawing name and initial custom model description.
    description: String,
    /// External part reference copied into each new instance.
    part: Option<String>,
    /// Shared behavior used to interpret terminals and parameters.
    model_kind: DeviceModelKind,
    /// Shared logical interface in model order.
    pins: Vec<PartPin>,
    /// Exact values attached to the model independently of instance values.
    model_parameters: Vec<CircuitParameter>,
    /// Optional drawing name overriding the description.
    symbol_name: Option<String>,
    /// Numbered drawings sharing this model. Empty omits the symbol definition.
    symbol_units: Vec<PartSymbolUnit>,
    /// Optional shared geometry whose instances require a board placement.
    footprint: Option<Footprint>,
    /// Common site for the retained model and symbol definition.
    source: SourceLocation,
}

impl PartDefinition {
    /// Creates a reusable custom part definition.
    #[track_caller]
    pub fn new(id: impl Into<String>, description: impl Into<String>) -> Self {
        let description = description.into();
        Self {
            id: id.into(),
            model_kind: DeviceModelKind::Custom(description.clone()),
            description,
            part: None,
            pins: Vec::new(),
            model_parameters: Vec::new(),
            symbol_name: None,
            symbol_units: Vec::new(),
            footprint: None,
            source: SourceLocation::caller(),
        }
    }

    /// Selects an executable or custom device-model family.
    pub fn model_kind(mut self, kind: DeviceModelKind) -> Self {
        self.model_kind = kind;
        self
    }

    /// Attaches a stable external parts-library reference shared by instances.
    pub fn part_ref(mut self, part: impl Into<String>) -> Self {
        self.part = Some(part.into());
        self
    }

    /// Adds one reusable logical pin declaration.
    pub fn pin(mut self, pin: PartPin) -> Self {
        self.pins.push(pin);
        self
    }

    /// Adds an exact model parameter shared by every instance.
    pub fn model_parameter(
        mut self,
        name: impl Into<String>,
        value: Real,
        unit: impl Into<String>,
    ) -> Self {
        self.model_parameters.push(CircuitParameter {
            name: name.into(),
            value,
            unit: unit.into(),
            source: "hypercircuit::authoring".into(),
        });
        self
    }

    /// Sets the reusable symbol's display name.
    pub fn symbol_name(mut self, name: impl Into<String>) -> Self {
        self.symbol_name = Some(name.into());
        self
    }

    /// Adds one reusable multipart schematic unit.
    pub fn symbol_unit(mut self, unit: PartSymbolUnit) -> Self {
        self.symbol_units.push(unit);
        self
    }

    /// Attaches reusable physical package geometry.
    pub fn footprint(mut self, footprint: Footprint) -> Self {
        self.footprint = Some(footprint);
        self
    }

    /// Returns the human-readable part description.
    pub fn description(&self) -> &str {
        &self.description
    }
}

/// Typed design-scoped handle to a lowered reusable part definition.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PartDefinitionHandle {
    /// Issuer checked before instance construction and package export.
    owner: u64,
    /// Definition name used when exporting a portable part.
    id: String,
    /// Retained model key looked up again before instantiation.
    model: DeviceModelId,
    /// Drawing definition required to place numbered units.
    symbol: Option<SchematicSymbolDefinitionId>,
    /// Shared footprint referenced by each physical placement.
    land_pattern: Option<LandPatternId>,
    /// Validated external reference copied into each instance.
    part: Option<PartRef>,
    /// Pin snapshot used for instance handles and declaration traces.
    pins: BTreeSet<PinRef>,
}

impl PartDefinitionHandle {
    /// Returns the authoring-library identity.
    pub fn id(&self) -> &str {
        &self.id
    }

    /// Returns the retained reusable device-model identity.
    pub fn model_id(&self) -> &DeviceModelId {
        &self.model
    }

    /// Returns the retained reusable symbol-definition identity, when present.
    pub fn symbol_definition_id(&self) -> Option<&SchematicSymbolDefinitionId> {
        self.symbol.as_ref()
    }

    /// Returns the retained reusable land-pattern identity, when present.
    pub fn land_pattern_id(&self) -> Option<&LandPatternId> {
        self.land_pattern.as_ref()
    }
}

/// Placement of one reusable schematic symbol unit for a part instance.
#[derive(Clone, Debug, PartialEq)]
pub struct SymbolUnitPlacement {
    /// Definition-local number checked against the shared symbol.
    unit: u16,
    /// Drawing coordinate of this unit's origin.
    position: SchematicPoint,
    /// Clockwise orientation of this placement in quarter turns.
    quarter_turns: i8,
    /// Placement call site used to attribute symbol diagnostics.
    source: SourceLocation,
}

impl SymbolUnitPlacement {
    /// Places one numbered symbol unit at an exact schematic coordinate.
    #[track_caller]
    pub fn new(unit: u16, position: SchematicPoint) -> Self {
        Self {
            unit,
            position,
            quarter_turns: 0,
            source: SourceLocation::caller(),
        }
    }

    /// Applies clockwise quarter turns in drawing coordinates.
    pub fn rotated(mut self, quarter_turns: i8) -> Self {
        self.quarter_turns = quarter_turns;
        self
    }
}

/// Instance-specific values and placements for a reusable [`PartDefinition`].
#[derive(Clone, Debug, PartialEq)]
pub struct PartInstance {
    /// Identity shared by the logical instance and its component.
    reference: String,
    /// Exact instance values with names, units and authoring provenance.
    parameters: Vec<CircuitParameter>,
    /// Last waveform requested for an independent current or voltage source.
    waveform: Option<SourceWaveform>,
    /// Site of the last waveform assignment, if any.
    waveform_source: Option<SourceLocation>,
    /// Explicit unit placements checked for membership and repeated unit numbers.
    symbols: Vec<SymbolUnitPlacement>,
    /// Optional board position, exact rotation in degrees and mounting face.
    placement: Option<(Point2, Real, BoardSide)>,
    /// Origin of the logical instance declaration.
    source: SourceLocation,
    /// Most recent call that selected the board placement.
    placement_source: Option<SourceLocation>,
}

impl PartInstance {
    /// Creates an unconnected instance using `reference` as stable identity.
    #[track_caller]
    pub fn new(reference: impl Into<String>) -> Self {
        Self {
            reference: reference.into(),
            parameters: Vec::new(),
            waveform: None,
            waveform_source: None,
            symbols: Vec::new(),
            placement: None,
            source: SourceLocation::caller(),
            placement_source: None,
        }
    }

    /// Adds an exact instance parameter such as resistance or capacitance.
    pub fn parameter(
        mut self,
        name: impl Into<String>,
        value: Real,
        unit: impl Into<String>,
    ) -> Self {
        self.parameters.push(CircuitParameter {
            name: name.into(),
            value,
            unit: unit.into(),
            source: "hypercircuit::authoring".into(),
        });
        self
    }

    /// Attaches retained time dependence to an independent source instance.
    #[track_caller]
    pub fn waveform(mut self, waveform: SourceWaveform) -> Self {
        self.waveform = Some(waveform);
        self.waveform_source = Some(SourceLocation::caller());
        self
    }

    /// Places one unit of the reusable schematic symbol.
    pub fn symbol(mut self, placement: SymbolUnitPlacement) -> Self {
        self.symbols.push(placement);
        self
    }

    /// Places the shared footprint on the front side with zero rotation.
    #[track_caller]
    pub fn at(mut self, position: Point2) -> Self {
        self.placement = Some((position, Real::zero(), BoardSide::Front));
        self.placement_source = Some(SourceLocation::caller());
        self
    }

    /// Places the shared footprint with an exact rotation and board side.
    #[track_caller]
    pub fn placed(mut self, position: Point2, rotation_degrees: Real, side: BoardSide) -> Self {
        self.placement = Some((position, rotation_degrees, side));
        self.placement_source = Some(SourceLocation::caller());
        self
    }
}

/// Fluent one-instance declaration lowered atomically by [`Design::add`].
#[derive(Clone, Debug, PartialEq)]
pub struct Part {
    /// Identity shared by the logical instance and its component.
    reference: String,
    /// Initial custom model description retained for inspection.
    description: String,
    /// External part name checked before insertion.
    part: Option<String>,
    /// Device behavior used for simulation and stimulus compatibility.
    model_kind: DeviceModelKind,
    /// Local interface lowered into the generated device model.
    pins: Vec<PartPin>,
    /// Exact instance values with names, units and authoring provenance.
    parameters: Vec<CircuitParameter>,
    /// Last waveform requested for an independent current or voltage source.
    waveform: Option<SourceWaveform>,
    /// Site of the last waveform assignment, if any.
    waveform_source: Option<SourceLocation>,
    /// Single drawing lowered into a rectangular body and placed unit.
    symbol: Option<Symbol>,
    /// Local land pattern paired with a required board placement.
    footprint: Option<Footprint>,
    /// Optional board position, exact rotation in degrees and mounting face.
    placement: Option<(Point2, Real, BoardSide)>,
    /// Origin of the logical instance declaration.
    source: SourceLocation,
    /// Most recent call that selected the board placement.
    placement_source: Option<SourceLocation>,
}

impl Part {
    /// Creates a custom part using `reference` as its stable instance identity.
    #[track_caller]
    pub fn new(reference: impl Into<String>, description: impl Into<String>) -> Self {
        let description = description.into();
        Self {
            reference: reference.into(),
            model_kind: DeviceModelKind::Custom(description.clone()),
            description,
            part: None,
            pins: Vec::new(),
            parameters: Vec::new(),
            waveform: None,
            waveform_source: None,
            symbol: None,
            footprint: None,
            placement: None,
            source: SourceLocation::caller(),
            placement_source: None,
        }
    }

    /// Selects an executable or custom device-model family.
    pub fn model_kind(mut self, kind: DeviceModelKind) -> Self {
        self.model_kind = kind;
        self
    }

    /// Attaches a stable external parts-library reference.
    pub fn part_ref(mut self, part: impl Into<String>) -> Self {
        self.part = Some(part.into());
        self
    }

    /// Adds one logical pin declaration.
    pub fn pin(mut self, pin: PartPin) -> Self {
        self.pins.push(pin);
        self
    }

    /// Adds an exact instance parameter consumed by simulation or downstream policy.
    pub fn parameter(
        mut self,
        name: impl Into<String>,
        value: Real,
        unit: impl Into<String>,
    ) -> Self {
        self.parameters.push(CircuitParameter {
            name: name.into(),
            value,
            unit: unit.into(),
            source: "hypercircuit::authoring".into(),
        });
        self
    }

    /// Attaches retained time dependence to an independent voltage/current source.
    #[track_caller]
    pub fn waveform(mut self, waveform: SourceWaveform) -> Self {
        self.waveform = Some(waveform);
        self.waveform_source = Some(SourceLocation::caller());
        self
    }

    /// Attaches a single-unit schematic drawing.
    pub fn symbol(mut self, symbol: Symbol) -> Self {
        self.symbol = Some(symbol);
        self
    }

    /// Attaches embedded physical package geometry.
    pub fn footprint(mut self, footprint: Footprint) -> Self {
        self.footprint = Some(footprint);
        self
    }

    /// Places the footprint on the front side with zero rotation.
    #[track_caller]
    pub fn at(mut self, position: Point2) -> Self {
        self.placement = Some((position, Real::zero(), BoardSide::Front));
        self.placement_source = Some(SourceLocation::caller());
        self
    }

    /// Places the footprint with an exact rotation and side.
    #[track_caller]
    pub fn placed(mut self, position: Point2, rotation_degrees: Real, side: BoardSide) -> Self {
        self.placement = Some((position, rotation_degrees, side));
        self.placement_source = Some(SourceLocation::caller());
        self
    }

    /// Returns the human-readable part description.
    pub fn description(&self) -> &str {
        &self.description
    }
}

/// Common executable primitive declarations.
pub mod parts {
    use super::{Part, pin};
    use crate::{DeviceModelKind, MosfetPolarity, PinElectricalKind, PinRef};
    use hyperreal::Real;

    /// Creates a two-terminal resistor with an exact resistance in ohms.
    #[track_caller]
    pub fn resistor(reference: impl Into<String>, resistance: Real) -> Part {
        Part::new(reference, "resistor")
            .model_kind(DeviceModelKind::Resistor)
            .pin(pin("1"))
            .pin(pin("2"))
            .parameter("resistance", resistance, "ohm")
    }

    /// Creates a two-terminal capacitor with an exact capacitance in farads.
    #[track_caller]
    pub fn capacitor(reference: impl Into<String>, capacitance: Real) -> Part {
        Part::new(reference, "capacitor")
            .model_kind(DeviceModelKind::Capacitor)
            .pin(pin("1"))
            .pin(pin("2"))
            .parameter("capacitance", capacitance, "F")
    }

    /// Creates a two-terminal inductor with an exact inductance in henries.
    #[track_caller]
    pub fn inductor(reference: impl Into<String>, inductance: Real) -> Part {
        Part::new(reference, "inductor")
            .model_kind(DeviceModelKind::Inductor)
            .pin(pin("1"))
            .pin(pin("2"))
            .parameter("inductance", inductance, "H")
    }

    /// Creates an independent voltage source whose pin order is positive then negative.
    #[track_caller]
    pub fn voltage_source(reference: impl Into<String>, voltage: Real) -> Part {
        Part::new(reference, "voltage source")
            .model_kind(DeviceModelKind::VoltageSource)
            .pin(pin("pos").kind(PinElectricalKind::PowerOutput))
            .pin(pin("neg").kind(PinElectricalKind::PowerOutput))
            .parameter("voltage", voltage, "V")
    }

    /// Creates an independent current source whose pin order is positive then negative.
    #[track_caller]
    pub fn current_source(reference: impl Into<String>, current: Real) -> Part {
        Part::new(reference, "current source")
            .model_kind(DeviceModelKind::CurrentSource)
            .pin(pin("pos").kind(PinElectricalKind::PowerOutput))
            .pin(pin("neg").kind(PinElectricalKind::PowerOutput))
            .parameter("current", current, "A")
    }

    /// Creates a two-terminal Shockley diode in anode/cathode pin order.
    #[track_caller]
    pub fn diode(
        reference: impl Into<String>,
        saturation_current: Real,
        thermal_voltage: Real,
    ) -> Part {
        Part::new(reference, "Shockley diode")
            .model_kind(DeviceModelKind::Diode)
            .pin(pin("A"))
            .pin(pin("K"))
            .parameter("saturation_current", saturation_current, "A")
            .parameter("thermal_voltage", thermal_voltage, "V")
    }

    /// Creates a three-terminal, body-tied-source square-law MOSFET.
    #[track_caller]
    pub fn mosfet(
        reference: impl Into<String>,
        polarity: MosfetPolarity,
        threshold_voltage: Real,
        transconductance_parameter: Real,
        channel_length_modulation: Real,
    ) -> Part {
        let drain = PinRef::new("D").expect("constant drain pin is nonempty");
        let gate = PinRef::new("G").expect("constant gate pin is nonempty");
        let source = PinRef::new("S").expect("constant source pin is nonempty");
        Part::new(reference, "body-tied-source square-law MOSFET")
            .model_kind(DeviceModelKind::Mosfet {
                polarity,
                drain,
                gate,
                source,
            })
            .pin(pin("D"))
            .pin(pin("G").kind(PinElectricalKind::Input))
            .pin(pin("S"))
            .parameter("threshold_voltage", threshold_voltage, "V")
            .parameter(
                "transconductance_parameter",
                transconductance_parameter,
                "A/V^2",
            )
            .parameter(
                "channel_length_modulation",
                channel_length_modulation,
                "1/V",
            )
    }

    /// Creates an N-channel square-law MOSFET without channel-length modulation.
    #[track_caller]
    pub fn nmos(
        reference: impl Into<String>,
        threshold_voltage: Real,
        transconductance_parameter: Real,
    ) -> Part {
        mosfet(
            reference,
            MosfetPolarity::NChannel,
            threshold_voltage,
            transconductance_parameter,
            Real::zero(),
        )
    }

    /// Creates a P-channel square-law MOSFET without channel-length modulation.
    #[track_caller]
    pub fn pmos(
        reference: impl Into<String>,
        threshold_voltage: Real,
        transconductance_parameter: Real,
    ) -> Part {
        mosfet(
            reference,
            MosfetPolarity::PChannel,
            threshold_voltage,
            transconductance_parameter,
            Real::zero(),
        )
    }
}

/// Combined structural validation evidence for one authored design.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DesignCheckReport {
    /// Circuit identity, hierarchy, pin, and connectivity findings.
    pub circuit: CircuitValidationReport,
    /// Schematic drawing and typed-endpoint findings.
    pub schematic: SchematicValidationReport,
    /// PCB identity, geometry-carrier, placement, and rule findings.
    pub layout: LayoutValidationReport,
    /// The same findings correlated with Rust declaration/mutation call sites.
    pub diagnostics: Vec<DesignDiagnostic>,
}

impl DesignCheckReport {
    /// Require successful circuit, schematic and layout validation together.
    pub fn is_valid(&self) -> bool {
        self.circuit.is_valid() && self.schematic.is_valid() && self.layout.is_valid()
    }
}

/// Circuit, schematic and layout that passed structural checks when `Design::finish` ran.
/// Revalidate after editing the public fields. Placement satisfaction, clearance and
/// manufacturing readiness require their respective checks.
#[derive(Clone, Debug, PartialEq)]
pub struct CheckedDesign {
    /// Issuer of the typed handles retained by this project's connections.
    owner: u64,
    /// Authoritative logical connectivity and simulation intent.
    pub circuit: Circuit,
    /// Reviewable schematic drawing derived from the same connectivity.
    pub schematic: SchematicLayout,
    /// Authoritative PCB layout and manufacturing intent.
    pub layout: PcbLayout,
    /// Rust authoring provenance kept outside the portable semantic carriers.
    pub source_map: DesignSourceMap,
}

impl CheckedDesign {
    /// Match a project connection to its parent design or the chosen child.
    pub(crate) fn owner(&self) -> u64 {
        self.owner
    }

    /// Return all three retained containers, dropping authoring locations and handle ownership.
    pub fn into_parts(self) -> (Circuit, SchematicLayout, PcbLayout) {
        (self.circuit, self.schematic, self.layout)
    }

    /// Splits the checked output while preserving authoring provenance.
    pub fn into_parts_with_sources(self) -> (Circuit, SchematicLayout, PcbLayout, DesignSourceMap) {
        (self.circuit, self.schematic, self.layout, self.source_map)
    }
}

/// Fluent authoring surface that writes directly into retained circuit/layout intent.
///
/// A handle identifies its issuing design and a local key. After direct
/// edits, a duplicate key makes the reference ambiguous and returns
/// [`DesignBuildError::ForeignHandle`]. Handle ownership alone does not
/// establish that a record still exists. Edits check their own references.
/// Use [`Self::check`] to validate all three retained containers.
#[derive(Debug, PartialEq)]
pub struct Design {
    /// Identity used to detect handles from another design.
    owner: u64,
    /// Editable models, instances, connections and simulation intent.
    circuit: Circuit,
    /// Symbols and wires referring to the retained circuit.
    schematic: SchematicLayout,
    /// Physical declarations and board rules awaiting validation.
    layout: PcbLayout,
    /// Lower bound for the next generated suffix. Direct drawing
    /// edits cannot roll this back and associate another wire with its trace.
    next_wire: u128,
    /// Declaration and mutation sites associated with retained identities.
    source_map: DesignSourceMap,
}

impl Design {
    /// Creates a static/DC design with matching circuit and board identities.
    #[track_caller]
    pub fn new(
        id: impl Into<String>,
        outline: BoardOutline,
        stackup: PcbStackup,
    ) -> Result<Self, DesignBuildError> {
        let id = id.into();
        let circuit_id =
            CircuitId::new(id.clone()).map_err(|_| DesignBuildError::InvalidIdentifier)?;
        let board_id = BoardId::new(id).map_err(|_| DesignBuildError::InvalidIdentifier)?;
        Ok(Self::from_layout(
            circuit_id,
            PcbLayout::new(board_id, outline, stackup),
        ))
    }

    /// Wraps an existing empty or partially authored layout.
    #[track_caller]
    pub fn from_layout(circuit_id: CircuitId, layout: PcbLayout) -> Self {
        let source = SourceLocation::caller();
        let board_id = layout.id.clone();
        let mut source_map = DesignSourceMap::default();
        source_map.push(
            AuthoringTarget::Circuit(circuit_id.clone()),
            AuthoringAction::Declare,
            source.clone(),
        );
        source_map.push(
            AuthoringTarget::Board(board_id),
            AuthoringAction::Declare,
            source.clone(),
        );
        source_map.push(
            AuthoringTarget::Schematic(circuit_id.clone()),
            AuthoringAction::Declare,
            source,
        );
        Self {
            owner: NEXT_DESIGN_OWNER.fetch_add(1, Ordering::Relaxed),
            circuit: Circuit::new(circuit_id, TransientPolicy::Static, AdapterKind::Dc),
            schematic: SchematicLayout::default(),
            next_wire: 0,
            layout,
            source_map,
        }
    }

    /// Selects the retained integration policy.
    pub fn transient_policy(mut self, policy: TransientPolicy) -> Self {
        self.circuit.transient_policy = policy;
        self
    }

    /// Selects the intended external solver/adapter family.
    pub fn adapter_policy(mut self, policy: AdapterKind) -> Self {
        self.circuit.adapter_policy = policy;
        self
    }

    /// Returns the authoritative circuit under construction.
    pub fn circuit(&self) -> &Circuit {
        &self.circuit
    }

    /// Returns the retained schematic review model under construction.
    pub fn schematic(&self) -> &SchematicLayout {
        &self.schematic
    }

    /// Returns the authoritative layout under construction.
    pub fn layout(&self) -> &PcbLayout {
        &self.layout
    }

    /// Return the ordered authoring history, including removed objects.
    /// A key can have several sites after direct edits. The history does
    /// not reconstruct changes made through a mutable reference.
    pub fn source_map(&self) -> &DesignSourceMap {
        &self.source_map
    }

    /// Escape hatch for advanced retained circuit vocabulary.
    #[track_caller]
    pub fn circuit_mut(&mut self) -> &mut Circuit {
        self.source_map.push(
            AuthoringTarget::Circuit(self.circuit.id.clone()),
            AuthoringAction::Mutate,
            SourceLocation::caller(),
        );
        &mut self.circuit
    }

    /// Escape hatch for multi-unit symbols, sheets, labels, and routed wires.
    #[track_caller]
    pub fn schematic_mut(&mut self) -> &mut SchematicLayout {
        self.source_map.push(
            AuthoringTarget::Schematic(self.circuit.id.clone()),
            AuthoringAction::Mutate,
            SourceLocation::caller(),
        );
        &mut self.schematic
    }

    /// Escape hatch for routes, zones, rules, and other advanced PCB vocabulary.
    #[track_caller]
    pub fn layout_mut(&mut self) -> &mut PcbLayout {
        self.source_map.push(
            AuthoringTarget::Board(self.layout.id.clone()),
            AuthoringAction::Mutate,
            SourceLocation::caller(),
        );
        &mut self.layout
    }

    /// Declares a non-ground logical signal.
    #[track_caller]
    pub fn signal(&mut self, name: impl Into<String>) -> Result<NetHandle, DesignBuildError> {
        self.add_net(name.into(), false, SourceLocation::caller())
    }

    /// Declares the circuit reference net and its zero-volt rail intent.
    #[track_caller]
    pub fn ground(&mut self, name: impl Into<String>) -> Result<NetHandle, DesignBuildError> {
        let handle = self.add_net(name.into(), true, SourceLocation::caller())?;
        self.circuit.rails.push(RailIntent {
            net: handle.id.clone(),
            nominal_voltage: Some(Real::zero()),
            max_current: None,
            kind: RailKind::Ground,
        });
        Ok(handle)
    }

    /// Declare a non-ground net with exact voltage and current intent. Use
    /// `Self::ground` for the reference net. A ground classification here
    /// conflicts with the non-ground net during circuit validation.
    #[track_caller]
    pub fn rail(
        &mut self,
        name: impl Into<String>,
        nominal_voltage: Option<Real>,
        max_current: Option<Real>,
        kind: RailKind,
    ) -> Result<NetHandle, DesignBuildError> {
        let handle = self.add_net(name.into(), false, SourceLocation::caller())?;
        self.circuit.rails.push(RailIntent {
            net: handle.id.clone(),
            nominal_voltage,
            max_current,
            kind,
        });
        Ok(handle)
    }

    /// Check the proposed name and uniqueness before recording either a net or its declaration
    /// trace.
    fn add_net(
        &mut self,
        name: String,
        ground: bool,
        source: SourceLocation,
    ) -> Result<NetHandle, DesignBuildError> {
        let id = NetId::new(name).map_err(|_| DesignBuildError::InvalidIdentifier)?;
        if self.circuit.nets.iter().any(|net| net.id == id) {
            return Err(DesignBuildError::DuplicateNet(id.as_str().into()));
        }
        self.circuit.nets.push(Net {
            id: id.clone(),
            is_ground: ground,
        });
        self.source_map.push(
            AuthoringTarget::Net(id.clone()),
            AuthoringAction::Declare,
            source,
        );
        Ok(NetHandle {
            owner: self.owner,
            id,
        })
    }

    /// Declares an ordered nonempty bus over existing typed nets.
    #[track_caller]
    pub fn bus<'a, I>(
        &mut self,
        name: impl Into<String>,
        members: I,
    ) -> Result<BusHandle, DesignBuildError>
    where
        I: IntoIterator<Item = &'a NetHandle>,
    {
        let id = BusId::new(name.into()).map_err(|_| DesignBuildError::InvalidIdentifier)?;
        if self.circuit.buses.iter().any(|bus| bus.id == id) {
            return Err(DesignBuildError::DuplicateBus(id.as_str().into()));
        }
        let mut seen = BTreeSet::new();
        let mut nets = Vec::new();
        for member in members {
            let net = self.checked_net_id(member)?;
            if !seen.insert(net) {
                return Err(DesignBuildError::DuplicateBusNet {
                    bus: id.as_str().into(),
                    net: member.id.as_str().into(),
                });
            }
            nets.push(net.clone());
        }
        if nets.is_empty() {
            return Err(DesignBuildError::EmptyBus(id.as_str().into()));
        }
        self.circuit.buses.push(Bus {
            id: id.clone(),
            nets: nets.clone(),
        });
        self.source_map.push(
            AuthoringTarget::Bus(id.clone()),
            AuthoringAction::Declare,
            SourceLocation::caller(),
        );
        Ok(BusHandle {
            owner: self.owner,
            id,
            nets,
        })
    }

    /// Read the current order from one live bus. Reject empty, overflowing
    /// and out-of-range selections. Each selected net must resolve once and
    /// occur once in the slice. [`Self::check`] also checks unselected members.
    #[track_caller]
    pub fn bus_slice(
        &mut self,
        name: impl Into<String>,
        bus: &BusHandle,
        offset: usize,
        width: usize,
        order: BusSliceOrder,
    ) -> Result<BusSliceHandle, DesignBuildError> {
        if bus.owner != self.owner {
            return Err(DesignBuildError::ForeignHandle);
        }
        let id = BusSliceId::new(name.into()).map_err(|_| DesignBuildError::InvalidIdentifier)?;
        if self.circuit.bus_slices.iter().any(|slice| slice.id == id) {
            return Err(DesignBuildError::DuplicateBusSlice(id.as_str().into()));
        }
        let retained_bus = Self::unique_record(
            self.circuit
                .buses
                .iter()
                .filter(|candidate| candidate.id == bus.id),
        )?
        .ok_or_else(|| DesignBuildError::UnknownBus(bus.id.as_str().into()))?;
        let slice = BusSlice {
            id: id.clone(),
            bus: bus.id.clone(),
            offset,
            width,
            order,
        };
        let Some(nets) = slice.members(retained_bus) else {
            return Err(DesignBuildError::InvalidBusSlice(id.as_str().into()));
        };
        let mut seen = BTreeSet::new();
        for net in &nets {
            self.require_net(net)?;
            if !seen.insert(net) {
                return Err(DesignBuildError::DuplicateBusNet {
                    bus: bus.id.as_str().into(),
                    net: net.as_str().into(),
                });
            }
        }
        self.circuit.bus_slices.push(slice);
        self.source_map.push(
            AuthoringTarget::BusSlice(id.clone()),
            AuthoringAction::Declare,
            SourceLocation::caller(),
        );
        Ok(BusSliceHandle {
            owner: self.owner,
            id,
            nets,
        })
    }

    /// Declares one typed boundary port on an existing net.
    #[track_caller]
    pub fn port(
        &mut self,
        name: impl Into<String>,
        net: &NetHandle,
        direction: PortDirection,
        optional: bool,
    ) -> Result<PortHandle, DesignBuildError> {
        self.typed_port(name, net, direction, optional, PortSignalType::Real)
    }

    /// Declares a typed hierarchical circuit boundary over an existing net.
    #[track_caller]
    pub fn typed_port(
        &mut self,
        name: impl Into<String>,
        net: &NetHandle,
        direction: PortDirection,
        optional: bool,
        signal_type: PortSignalType,
    ) -> Result<PortHandle, DesignBuildError> {
        self.checked_net_id(net)?;
        let id = PortId::new(name.into()).map_err(|_| DesignBuildError::InvalidIdentifier)?;
        if self.circuit.ports.iter().any(|port| port.id == id) {
            return Err(DesignBuildError::DuplicatePort(id.as_str().into()));
        }
        self.circuit.ports.push(CircuitPort {
            id: id.clone(),
            net: net.id.clone(),
            direction,
            optional,
        });
        if signal_type != PortSignalType::Real {
            self.circuit.port_types.push(CircuitPortType {
                port: id.clone(),
                signal_type,
            });
        }
        self.source_map.push(
            AuthoringTarget::Port(id.clone()),
            AuthoringAction::Declare,
            SourceLocation::caller(),
        );
        Ok(PortHandle {
            owner: self.owner,
            id,
            net: net.id.clone(),
        })
    }

    /// Atomically lowers one reusable part library definition.
    ///
    /// Require a nonblank library name so the definition can be exported.
    /// Device, symbol, and land-pattern records are inserted exactly once and
    /// addressed by the returned design-scoped handle.
    #[track_caller]
    pub fn define_part(
        &mut self,
        definition: PartDefinition,
    ) -> Result<PartDefinitionHandle, DesignBuildError> {
        let PartDefinition {
            id,
            description,
            part,
            model_kind,
            pins,
            model_parameters,
            symbol_name,
            symbol_units,
            footprint,
            source,
        } = definition;
        if id.trim().is_empty() {
            return Err(DesignBuildError::InvalidIdentifier);
        }
        let model_id = DeviceModelId::new(format!("{id}.model"))
            .map_err(|_| DesignBuildError::InvalidIdentifier)?;
        let symbol_id = SchematicSymbolDefinitionId::new(format!("{id}.symbol"))
            .map_err(|_| DesignBuildError::InvalidIdentifier)?;
        let pattern_id = LandPatternId::new(format!("{id}.footprint"))
            .map_err(|_| DesignBuildError::InvalidIdentifier)?;
        if self
            .circuit
            .device_models
            .iter()
            .any(|model| model.id == model_id)
            || self
                .schematic
                .symbol_definitions
                .iter()
                .any(|symbol| symbol.id == symbol_id)
            || self
                .layout
                .land_patterns
                .iter()
                .any(|pattern| pattern.id == pattern_id)
        {
            return Err(DesignBuildError::DuplicatePartDefinition(id));
        }

        let part = part
            .map(PartRef::new)
            .transpose()
            .map_err(|_| DesignBuildError::InvalidIdentifier)?;
        let mut pin_ids = BTreeSet::new();
        let mut device_pins = Vec::new();
        let mut mappings = Vec::new();
        for declared in pins {
            let pin =
                PinRef::new(declared.name).map_err(|_| DesignBuildError::InvalidIdentifier)?;
            if !pin_ids.insert(pin.clone()) {
                return Err(DesignBuildError::DuplicatePin {
                    instance: id.clone(),
                    pin: pin.as_str().into(),
                });
            }
            for pad in declared.pads {
                mappings.push(PadPinMap {
                    pin: pin.clone(),
                    pad: PadId::new(pad).map_err(|_| DesignBuildError::InvalidIdentifier)?,
                });
            }
            device_pins.push(DevicePin {
                pin,
                kind: declared.kind,
                optional: declared.optional,
            });
        }

        let retained_symbol = if symbol_units.is_empty() {
            None
        } else {
            let mut unit_numbers = BTreeSet::new();
            let mut presented_pins = BTreeSet::new();
            let mut units = Vec::new();
            for unit in symbol_units {
                if unit.unit == 0 || !unit_numbers.insert(unit.unit) {
                    return Err(DesignBuildError::DuplicatePartSymbolUnit {
                        definition: id.clone(),
                        unit: unit.unit,
                    });
                }
                let mut unit_pins = BTreeSet::new();
                let mut placements = Vec::new();
                for declared in unit.pins {
                    let pin = PinRef::new(declared.name)
                        .map_err(|_| DesignBuildError::InvalidIdentifier)?;
                    if !unit_pins.insert(pin.clone()) {
                        return Err(DesignBuildError::DuplicateSymbolPin {
                            instance: id.clone(),
                            pin: pin.as_str().into(),
                        });
                    }
                    if !pin_ids.contains(&pin) {
                        return Err(DesignBuildError::UnknownSymbolPin {
                            instance: id.clone(),
                            pin: pin.as_str().into(),
                        });
                    }
                    presented_pins.insert(pin.clone());
                    placements.push(SchematicPinPlacement {
                        pin,
                        position: declared.position,
                        side: declared.side,
                    });
                }
                units.push(SchematicSymbolUnit {
                    unit: unit.unit,
                    body_width: unit.body_width,
                    body_height: unit.body_height,
                    pins: placements,
                    graphics: unit.graphics,
                });
            }
            for pin in device_pins.iter().filter(|pin| !pin.optional) {
                if !presented_pins.contains(&pin.pin) {
                    return Err(DesignBuildError::MissingSymbolPin {
                        instance: id.clone(),
                        pin: pin.pin.as_str().into(),
                    });
                }
            }
            Some(SchematicSymbolDefinition {
                id: symbol_id.clone(),
                model: model_id.clone(),
                name: symbol_name.unwrap_or_else(|| description.clone()),
                units,
            })
        };

        let retained_pattern = match footprint {
            Some(footprint) => {
                let mut pad_ids = BTreeSet::new();
                for pad in &footprint.pads {
                    if !pad_ids.insert(pad.id.clone()) {
                        return Err(DesignBuildError::DuplicatePad {
                            instance: id.clone(),
                            pad: pad.id.as_str().into(),
                        });
                    }
                }
                for pin in &device_pins {
                    if !mappings.iter().any(|mapping| mapping.pin == pin.pin)
                        && let Some(pad) =
                            pad_ids.iter().find(|pad| pad.as_str() == pin.pin.as_str())
                    {
                        mappings.push(PadPinMap {
                            pin: pin.pin.clone(),
                            pad: pad.clone(),
                        });
                    }
                }
                for mapping in &mappings {
                    if !pad_ids.contains(&mapping.pad) {
                        return Err(DesignBuildError::UnknownPad {
                            instance: id.clone(),
                            pin: mapping.pin.as_str().into(),
                            pad: mapping.pad.as_str().into(),
                        });
                    }
                }
                Some((
                    LandPattern {
                        id: pattern_id.clone(),
                        pads: footprint.pads,
                        pin_map: mappings,
                        graphics: footprint.graphics,
                        body: footprint.body,
                        models: footprint.models,
                    },
                    footprint.source,
                ))
            }
            None if mappings.is_empty() => None,
            None => return Err(DesignBuildError::MissingFootprint(id)),
        };

        self.circuit.device_models.push(DeviceModel {
            id: model_id.clone(),
            kind: model_kind,
            pins: device_pins,
            parameters: model_parameters,
        });
        self.source_map.push(
            AuthoringTarget::DeviceModel(model_id.clone()),
            AuthoringAction::Declare,
            source.clone(),
        );
        let retained_symbol_id = retained_symbol.as_ref().map(|symbol| symbol.id.clone());
        if let Some(symbol) = retained_symbol {
            self.source_map.push(
                AuthoringTarget::SymbolDefinition(symbol.id.clone()),
                AuthoringAction::Declare,
                source.clone(),
            );
            self.schematic.symbol_definitions.push(symbol);
        }
        let retained_pattern_id = retained_pattern
            .as_ref()
            .map(|(pattern, _)| pattern.id.clone());
        if let Some((pattern, footprint_source)) = retained_pattern {
            for pad in &pattern.pads {
                self.source_map.push(
                    AuthoringTarget::Pad {
                        land_pattern: pattern.id.clone(),
                        pad: pad.id.clone(),
                    },
                    AuthoringAction::Declare,
                    footprint_source.clone(),
                );
            }
            self.source_map.push(
                AuthoringTarget::LandPattern(pattern.id.clone()),
                AuthoringAction::Declare,
                footprint_source,
            );
            self.layout.land_patterns.push(pattern);
        }
        Ok(PartDefinitionHandle {
            owner: self.owner,
            id,
            model: model_id,
            symbol: retained_symbol_id,
            land_pattern: retained_pattern_id,
            part,
            pins: pin_ids,
        })
    }

    /// Keep an absent record distinct from two matches. The caller can
    /// preserve its missing-key diagnostic without accepting the first of
    /// several records introduced through mutable access.
    fn unique_record<T>(
        mut matches: impl Iterator<Item = T>,
    ) -> Result<Option<T>, DesignBuildError> {
        let first = matches.next();
        if first.is_some() && matches.next().is_some() {
            return Err(DesignBuildError::ForeignHandle);
        }
        Ok(first)
    }

    /// Require one live definition when absence and ambiguity both make
    /// a design-scoped handle unusable.
    fn unique_definition<T>(matches: impl Iterator<Item = T>) -> Result<T, DesignBuildError> {
        Self::unique_record(matches)?.ok_or(DesignBuildError::ForeignHandle)
    }

    /// Check ownership before resolving the live model used by export or instantiation.
    fn reusable_model(
        &self,
        definition: &PartDefinitionHandle,
    ) -> Result<&DeviceModel, DesignBuildError> {
        if definition.owner != self.owner {
            return Err(DesignBuildError::ForeignHandle);
        }
        Self::unique_definition(
            self.circuit
                .device_models
                .iter()
                .filter(|model| model.id == definition.model),
        )
    }

    /// Resolve a requested drawing and reject a symbol rebound to another model.
    fn reusable_symbol(
        &self,
        definition: &PartDefinitionHandle,
    ) -> Result<Option<&SchematicSymbolDefinition>, DesignBuildError> {
        let Some(id) = &definition.symbol else {
            return Ok(None);
        };
        let symbol = Self::unique_definition(
            self.schematic
                .symbol_definitions
                .iter()
                .filter(|symbol| symbol.id == *id),
        )?;
        if symbol.model != definition.model {
            return Err(DesignBuildError::ForeignHandle);
        }
        Ok(Some(symbol))
    }

    /// Resolve an optional board footprint without choosing among duplicated keys.
    fn reusable_pattern(
        &self,
        definition: &PartDefinitionHandle,
    ) -> Result<Option<&LandPattern>, DesignBuildError> {
        let Some(id) = &definition.land_pattern else {
            return Ok(None);
        };
        Self::unique_definition(
            self.layout
                .land_patterns
                .iter()
                .filter(|pattern| pattern.id == *id),
        )
        .map(Some)
    }

    /// Export the current records under the handle's keys. Foreign,
    /// missing or ambiguous definitions fail before package validation.
    #[cfg(feature = "interchange")]
    pub fn export_part(
        &self,
        definition: &PartDefinitionHandle,
    ) -> Result<PortablePartDefinition, DesignBuildError> {
        let model = self.reusable_model(definition)?.clone();
        let symbol = self.reusable_symbol(definition)?.cloned();
        let land_pattern = self.reusable_pattern(definition)?.cloned();
        let portable = PortablePartDefinition {
            name: definition.id.clone(),
            part: definition.part.clone(),
            model,
            symbol,
            land_pattern,
        };
        portable.validate()?;
        Ok(portable)
    }

    /// Imports one already-verified portable package definition.
    ///
    /// The artifact's retained model, symbol, and land pattern are inserted
    /// directly; no parallel library representation is created.
    #[cfg(feature = "interchange")]
    #[track_caller]
    pub fn import_part(
        &mut self,
        definition: &PortablePartDefinition,
    ) -> Result<PartDefinitionHandle, DesignBuildError> {
        definition.validate()?;
        let source = SourceLocation::caller();
        let model_id = definition.model.id.clone();
        let symbol_id = definition.symbol.as_ref().map(|symbol| symbol.id.clone());
        let pattern_id = definition
            .land_pattern
            .as_ref()
            .map(|pattern| pattern.id.clone());
        if self
            .circuit
            .device_models
            .iter()
            .any(|model| model.id == model_id)
            || symbol_id.as_ref().is_some_and(|symbol| {
                self.schematic
                    .symbol_definitions
                    .iter()
                    .any(|candidate| candidate.id == *symbol)
            })
            || pattern_id.as_ref().is_some_and(|pattern| {
                self.layout
                    .land_patterns
                    .iter()
                    .any(|candidate| candidate.id == *pattern)
            })
        {
            return Err(DesignBuildError::DuplicatePartDefinition(
                definition.name.clone(),
            ));
        }
        let pins = definition
            .model
            .pins
            .iter()
            .map(|pin| pin.pin.clone())
            .collect::<BTreeSet<_>>();

        self.circuit.device_models.push(definition.model.clone());
        self.source_map.push(
            AuthoringTarget::DeviceModel(model_id.clone()),
            AuthoringAction::Declare,
            source.clone(),
        );
        if let Some(symbol) = &definition.symbol {
            self.schematic.symbol_definitions.push(symbol.clone());
            self.source_map.push(
                AuthoringTarget::SymbolDefinition(symbol.id.clone()),
                AuthoringAction::Declare,
                source.clone(),
            );
        }
        if let Some(pattern) = &definition.land_pattern {
            self.layout.land_patterns.push(pattern.clone());
            for pad in &pattern.pads {
                self.source_map.push(
                    AuthoringTarget::Pad {
                        land_pattern: pattern.id.clone(),
                        pad: pad.id.clone(),
                    },
                    AuthoringAction::Declare,
                    source.clone(),
                );
            }
            self.source_map.push(
                AuthoringTarget::LandPattern(pattern.id.clone()),
                AuthoringAction::Declare,
                source,
            );
        }
        Ok(PartDefinitionHandle {
            owner: self.owner,
            id: definition.name.clone(),
            model: model_id,
            symbol: symbol_id,
            land_pattern: pattern_id,
            part: definition.part.clone(),
            pins,
        })
    }

    /// The instance and component share a spelling but occupy distinct
    /// namespaces. A direct edit can also leave a placement keyed by a
    /// missing instance. Check every key about to be inserted.
    fn instance_keys(
        &self,
        reference: &str,
        placed: bool,
    ) -> Result<(CircuitInstanceId, ComponentId), DesignBuildError> {
        let id =
            CircuitInstanceId::new(reference).map_err(|_| DesignBuildError::InvalidIdentifier)?;
        let component =
            ComponentId::new(reference).map_err(|_| DesignBuildError::InvalidIdentifier)?;
        if self
            .circuit
            .instances
            .iter()
            .any(|instance| instance.id == id || instance.component == component)
            || (placed
                && self
                    .layout
                    .placements
                    .iter()
                    .any(|placement| placement.instance == id))
        {
            return Err(DesignBuildError::DuplicateInstance(reference.into()));
        }
        Ok((id, component))
    }

    /// Instantiate a reusable part atomically. Resolve the live model,
    /// footprint and any requested symbol before publishing source traces.
    /// A removed or ambiguous key, changed model pin set or rebound symbol
    /// returns [ForeignHandle](DesignBuildError::ForeignHandle). Pin order
    /// may change. Edits within those records still need [Self::check].
    /// Generated symbol keys must be free even after direct schematic edits.
    #[track_caller]
    pub fn instantiate(
        &mut self,
        definition: &PartDefinitionHandle,
        instance: PartInstance,
    ) -> Result<InstanceHandle, DesignBuildError> {
        let model = self.reusable_model(definition)?;
        let pins = model
            .pins
            .iter()
            .map(|pin| pin.pin.clone())
            .collect::<BTreeSet<_>>();
        if pins.len() != model.pins.len() || pins != definition.pins {
            return Err(DesignBuildError::ForeignHandle);
        }
        let (instance_id, component) =
            self.instance_keys(&instance.reference, instance.placement.is_some())?;
        if instance.waveform.is_some()
            && !matches!(
                &model.kind,
                DeviceModelKind::VoltageSource | DeviceModelKind::CurrentSource
            )
        {
            return Err(DesignBuildError::InvalidStimulusTarget(
                instance_id.as_str().into(),
            ));
        }

        let mut retained_symbols = Vec::new();
        if !instance.symbols.is_empty() {
            let Some(symbol_definition) = self.reusable_symbol(definition)? else {
                return Err(DesignBuildError::MissingPartSymbolDefinition(
                    instance_id.as_str().into(),
                ));
            };
            let mut placed_units = BTreeSet::new();
            for placement in &instance.symbols {
                if !placed_units.insert(placement.unit) {
                    return Err(DesignBuildError::DuplicateSymbolPlacement {
                        instance: instance_id.as_str().into(),
                        unit: placement.unit,
                    });
                }
                if !symbol_definition
                    .units
                    .iter()
                    .any(|unit| unit.unit == placement.unit)
                {
                    return Err(DesignBuildError::UnknownPartSymbolUnit {
                        definition: definition.id.clone(),
                        unit: placement.unit,
                    });
                }
                let id =
                    SchematicSymbolId::new(format!("{}:{}", instance_id.as_str(), placement.unit))
                        .map_err(|_| DesignBuildError::InvalidIdentifier)?;
                if self.schematic.symbols.iter().any(|placed| {
                    placed.id == id
                        || (placed.instance == instance_id && placed.unit == placement.unit)
                }) {
                    return Err(DesignBuildError::DuplicateSymbolPlacement {
                        instance: instance_id.as_str().into(),
                        unit: placement.unit,
                    });
                }
                retained_symbols.push((
                    SchematicSymbol {
                        id,
                        instance: instance_id.clone(),
                        definition: symbol_definition.id.clone(),
                        unit: placement.unit,
                        position: placement.position.clone(),
                        quarter_turns: placement.quarter_turns,
                    },
                    placement.source.clone(),
                ));
            }
        }

        let retained_placement = match (self.reusable_pattern(definition)?, instance.placement) {
            (Some(pattern), Some((position, rotation_degrees, side))) => Some(PcbPlacement {
                instance: instance_id.clone(),
                land_pattern: pattern.id.clone(),
                position,
                rotation_degrees,
                side,
            }),
            (Some(_), None) => {
                return Err(DesignBuildError::MissingPlacement(
                    instance_id.as_str().into(),
                ));
            }
            (None, Some(_)) => {
                return Err(DesignBuildError::MissingFootprint(
                    instance_id.as_str().into(),
                ));
            }
            (None, None) => None,
        };

        let stimulus = instance.waveform.map(|waveform| SourceStimulus {
            component: component.clone(),
            waveform,
        });
        self.circuit.instances.push(CircuitInstance {
            id: instance_id.clone(),
            component: component.clone(),
            part: definition.part.clone(),
            model: definition.model.clone(),
            pins: Vec::new(),
            parameters: instance.parameters,
        });
        self.source_map.push(
            AuthoringTarget::Instance(instance_id.clone()),
            AuthoringAction::Declare,
            instance.source.clone(),
        );
        for pin in &pins {
            self.source_map.push(
                AuthoringTarget::Pin {
                    instance: instance_id.clone(),
                    pin: pin.clone(),
                },
                AuthoringAction::Declare,
                instance.source.clone(),
            );
        }
        for (symbol, source) in retained_symbols {
            self.source_map.push(
                AuthoringTarget::Symbol(symbol.id.clone()),
                AuthoringAction::Place,
                source,
            );
            self.schematic.symbols.push(symbol);
        }
        if let Some(placement) = retained_placement {
            self.source_map.push(
                AuthoringTarget::Placement(instance_id.clone()),
                AuthoringAction::Place,
                instance
                    .placement_source
                    .unwrap_or_else(|| instance.source.clone()),
            );
            self.layout.placements.push(placement);
        }
        if let Some(stimulus) = stimulus {
            self.source_map.push(
                AuthoringTarget::Stimulus(component),
                AuthoringAction::Declare,
                instance
                    .waveform_source
                    .unwrap_or_else(|| instance.source.clone()),
            );
            self.circuit.source_stimuli.push(stimulus);
        }
        Ok(InstanceHandle {
            owner: self.owner,
            id: instance_id,
            pins,
        })
    }

    /// Insert the inline part and its generated definitions atomically. Reject
    /// conflicting model, symbol and footprint keys before publishing traces.
    /// An inline symbol records both a definition and a placement at its
    /// constructor site. Either survives in the history if the other is removed.
    /// Check pad dimensions and board membership with [`Self::check`] or [`Self::finish`].
    #[track_caller]
    pub fn add(&mut self, part: Part) -> Result<InstanceHandle, DesignBuildError> {
        let add_source = SourceLocation::caller();
        let part_source = part.source.clone();
        let placement_source = part.placement_source.clone();
        let waveform_source = part.waveform_source.clone();
        let (instance_id, component) =
            self.instance_keys(&part.reference, part.placement.is_some())?;
        let model_id = DeviceModelId::new(format!("{}.model", instance_id.as_str()))
            .map_err(|_| DesignBuildError::InvalidIdentifier)?;
        if self
            .circuit
            .device_models
            .iter()
            .any(|model| model.id == model_id)
        {
            return Err(DesignBuildError::DuplicatePartDefinition(part.reference));
        }
        if part.waveform.is_some()
            && !matches!(
                &part.model_kind,
                DeviceModelKind::VoltageSource | DeviceModelKind::CurrentSource
            )
        {
            return Err(DesignBuildError::InvalidStimulusTarget(
                instance_id.as_str().into(),
            ));
        }
        let mut pin_ids = BTreeSet::new();
        let mut device_pins = Vec::new();
        let mut mappings = Vec::new();
        let mut pending_traces = vec![
            AuthoringTrace {
                target: AuthoringTarget::DeviceModel(model_id.clone()),
                action: AuthoringAction::Declare,
                source: part_source.clone(),
            },
            AuthoringTrace {
                target: AuthoringTarget::Instance(instance_id.clone()),
                action: AuthoringAction::Declare,
                source: part_source.clone(),
            },
        ];
        if add_source != part_source {
            pending_traces.push(AuthoringTrace {
                target: AuthoringTarget::Instance(instance_id.clone()),
                action: AuthoringAction::Declare,
                source: add_source.clone(),
            });
        }
        for declared in &part.pins {
            let pin = PinRef::new(declared.name.clone())
                .map_err(|_| DesignBuildError::InvalidIdentifier)?;
            if !pin_ids.insert(pin.clone()) {
                return Err(DesignBuildError::DuplicatePin {
                    instance: instance_id.as_str().into(),
                    pin: pin.as_str().into(),
                });
            }
            device_pins.push(DevicePin {
                pin: pin.clone(),
                kind: declared.kind,
                optional: declared.optional,
            });
            pending_traces.push(AuthoringTrace {
                target: AuthoringTarget::Pin {
                    instance: instance_id.clone(),
                    pin: pin.clone(),
                },
                action: AuthoringAction::Declare,
                source: declared.source.clone(),
            });
            for pad in &declared.pads {
                mappings.push(PadPinMap {
                    pin: pin.clone(),
                    pad: PadId::new(pad.clone())
                        .map_err(|_| DesignBuildError::InvalidIdentifier)?,
                });
            }
        }
        let schematic_symbol = match part.symbol {
            Some(symbol) => {
                let symbol_id = SchematicSymbolId::new(format!("{}:A", instance_id.as_str()))
                    .map_err(|_| DesignBuildError::InvalidIdentifier)?;
                let definition_id =
                    SchematicSymbolDefinitionId::new(format!("{}:symbol", model_id.as_str()))
                        .map_err(|_| DesignBuildError::InvalidIdentifier)?;
                if self
                    .schematic
                    .symbol_definitions
                    .iter()
                    .any(|s| s.id == definition_id)
                    || self.schematic.symbols.iter().any(|s| s.id == symbol_id)
                {
                    return Err(DesignBuildError::DuplicatePartDefinition(part.reference));
                }
                let mut symbol_pins = BTreeSet::new();
                let mut placements = Vec::new();
                for declared in symbol.pins {
                    let pin = PinRef::new(declared.name)
                        .map_err(|_| DesignBuildError::InvalidIdentifier)?;
                    if !symbol_pins.insert(pin.clone()) {
                        return Err(DesignBuildError::DuplicateSymbolPin {
                            instance: instance_id.as_str().into(),
                            pin: pin.as_str().into(),
                        });
                    }
                    if !pin_ids.contains(&pin) {
                        return Err(DesignBuildError::UnknownSymbolPin {
                            instance: instance_id.as_str().into(),
                            pin: pin.as_str().into(),
                        });
                    }
                    pending_traces.push(AuthoringTrace {
                        target: AuthoringTarget::Pin {
                            instance: instance_id.clone(),
                            pin: pin.clone(),
                        },
                        action: AuthoringAction::Declare,
                        source: declared.source,
                    });
                    placements.push(SchematicPinPlacement {
                        pin,
                        position: declared.position,
                        side: declared.side,
                    });
                }
                for pin in device_pins.iter().filter(|pin| !pin.optional) {
                    if !symbol_pins.contains(&pin.pin) {
                        return Err(DesignBuildError::MissingSymbolPin {
                            instance: instance_id.as_str().into(),
                            pin: pin.pin.as_str().into(),
                        });
                    }
                }
                pending_traces.push(AuthoringTrace {
                    target: AuthoringTarget::SymbolDefinition(definition_id.clone()),
                    action: AuthoringAction::Declare,
                    source: symbol.source.clone(),
                });
                pending_traces.push(AuthoringTrace {
                    target: AuthoringTarget::Symbol(symbol_id.clone()),
                    action: AuthoringAction::Place,
                    source: symbol.source,
                });
                let half_width = (symbol.body_width.clone() / Real::from(2)).map_err(|_| {
                    DesignBuildError::InvalidSymbolGeometry(instance_id.as_str().into())
                })?;
                let half_height = (symbol.body_height.clone() / Real::from(2)).map_err(|_| {
                    DesignBuildError::InvalidSymbolGeometry(instance_id.as_str().into())
                })?;
                Some((
                    SchematicSymbolDefinition {
                        id: definition_id.clone(),
                        model: model_id.clone(),
                        name: format!("{} symbol", instance_id.as_str()),
                        units: vec![SchematicSymbolUnit {
                            unit: 1,
                            body_width: symbol.body_width,
                            body_height: symbol.body_height,
                            pins: placements,
                            graphics: vec![SchematicGraphic::Rectangle {
                                start: SchematicPoint::new(
                                    -half_width.clone(),
                                    -half_height.clone(),
                                ),
                                end: SchematicPoint::new(half_width, half_height),
                                stroke_width: Real::one(),
                                fill: SchematicGraphicFill::Background,
                            }],
                        }],
                    },
                    SchematicSymbol {
                        id: symbol_id,
                        instance: instance_id.clone(),
                        definition: definition_id,
                        unit: 1,
                        position: symbol.position,
                        quarter_turns: symbol.quarter_turns,
                    },
                ))
            }
            None => None,
        };
        let physical = match (part.footprint, part.placement) {
            (Some(footprint), Some((position, rotation_degrees, side))) => {
                let pattern_id = LandPatternId::new(format!("{}.footprint", instance_id.as_str()))
                    .map_err(|_| DesignBuildError::InvalidIdentifier)?;
                if self
                    .layout
                    .land_patterns
                    .iter()
                    .any(|pattern| pattern.id == pattern_id)
                {
                    return Err(DesignBuildError::DuplicatePartDefinition(part.reference));
                }
                let footprint_source = footprint.source.clone();
                let mut pad_ids = BTreeSet::new();
                for pad in &footprint.pads {
                    if !pad_ids.insert(pad.id.clone()) {
                        return Err(DesignBuildError::DuplicatePad {
                            instance: instance_id.as_str().into(),
                            pad: pad.id.as_str().into(),
                        });
                    }
                    pending_traces.push(AuthoringTrace {
                        target: AuthoringTarget::Pad {
                            land_pattern: pattern_id.clone(),
                            pad: pad.id.clone(),
                        },
                        action: AuthoringAction::Declare,
                        source: footprint_source.clone(),
                    });
                }
                for pin in &device_pins {
                    if !mappings.iter().any(|mapping| mapping.pin == pin.pin)
                        && let Some(pad) =
                            pad_ids.iter().find(|pad| pad.as_str() == pin.pin.as_str())
                    {
                        mappings.push(PadPinMap {
                            pin: pin.pin.clone(),
                            pad: pad.clone(),
                        });
                    }
                }
                for mapping in &mappings {
                    if !pad_ids.contains(&mapping.pad) {
                        return Err(DesignBuildError::UnknownPad {
                            instance: instance_id.as_str().into(),
                            pin: mapping.pin.as_str().into(),
                            pad: mapping.pad.as_str().into(),
                        });
                    }
                }
                pending_traces.push(AuthoringTrace {
                    target: AuthoringTarget::LandPattern(pattern_id.clone()),
                    action: AuthoringAction::Declare,
                    source: footprint_source,
                });
                pending_traces.push(AuthoringTrace {
                    target: AuthoringTarget::Placement(instance_id.clone()),
                    action: AuthoringAction::Place,
                    source: placement_source.unwrap_or_else(|| add_source.clone()),
                });
                Some((
                    LandPattern {
                        id: pattern_id.clone(),
                        pads: footprint.pads,
                        pin_map: mappings,
                        graphics: footprint.graphics,
                        body: footprint.body,
                        models: footprint.models,
                    },
                    PcbPlacement {
                        instance: instance_id.clone(),
                        land_pattern: pattern_id,
                        position,
                        rotation_degrees,
                        side,
                    },
                ))
            }
            (Some(_), None) => {
                return Err(DesignBuildError::MissingPlacement(
                    instance_id.as_str().into(),
                ));
            }
            (None, Some(_)) => {
                return Err(DesignBuildError::MissingFootprint(
                    instance_id.as_str().into(),
                ));
            }
            (None, None) if !mappings.is_empty() => {
                return Err(DesignBuildError::MissingFootprint(
                    instance_id.as_str().into(),
                ));
            }
            (None, None) => None,
        };
        let part_ref = part
            .part
            .map(PartRef::new)
            .transpose()
            .map_err(|_| DesignBuildError::InvalidIdentifier)?;
        let stimulus = part.waveform.map(|waveform| SourceStimulus {
            component: component.clone(),
            waveform,
        });
        if stimulus.is_some() {
            pending_traces.push(AuthoringTrace {
                target: AuthoringTarget::Stimulus(component.clone()),
                action: AuthoringAction::Declare,
                source: waveform_source.unwrap_or_else(|| part_source.clone()),
            });
        }
        self.circuit.device_models.push(DeviceModel {
            id: model_id.clone(),
            kind: part.model_kind,
            pins: device_pins,
            parameters: Vec::new(),
        });
        self.circuit.instances.push(CircuitInstance {
            id: instance_id.clone(),
            component,
            part: part_ref,
            model: model_id,
            pins: Vec::new(),
            parameters: part.parameters,
        });
        if let Some(stimulus) = stimulus {
            self.circuit.source_stimuli.push(stimulus);
        }
        if let Some((definition, symbol)) = schematic_symbol {
            self.schematic.symbol_definitions.push(definition);
            self.schematic.symbols.push(symbol);
        }
        if let Some((pattern, placement)) = physical {
            self.layout.land_patterns.push(pattern);
            self.layout.placements.push(placement);
        }
        self.source_map.traces.extend(pending_traces);
        Ok(InstanceHandle {
            owner: self.owner,
            id: instance_id,
            pins: pin_ids,
        })
    }

    /// Check a plated construction and its allowed spans before publication.
    /// Missing strict proofs of a mask opening, diameter or drill fit return
    /// [`DesignBuildError::UndecidedLayout`]. A solver refusal returns
    /// [`CircuitError::WorkDenied`] through [`DesignBuildError::Circuit`].
    #[track_caller]
    pub fn via_style(&mut self, style: ViaStyleRule) -> Result<ViaStyleHandle, DesignBuildError> {
        let id = ViaStyleId::new(style.id).map_err(|_| DesignBuildError::InvalidIdentifier)?;
        if self
            .layout
            .rules
            .via_styles
            .iter()
            .any(|candidate| candidate.id == id)
        {
            return Err(DesignBuildError::DuplicateViaStyle(id.as_str().into()));
        }
        let retained = ViaStyle {
            id: id.clone(),
            land_diameter: style.land_diameter,
            drill_diameter: style.drill_diameter,
            plating: style.plating,
            mask: style.mask,
            allowed_spans: style.allowed_spans,
        };
        let mut probe = self.empty_layout_probe();
        probe.rules.via_styles.push(retained.clone());
        let report = probe.validate(&self.circuit);
        crate::predicate::check_solver_work()?;
        Self::check_via_style(&report, &id)?;
        self.layout.rules.via_styles.push(retained);
        self.source_map.push(
            AuthoringTarget::ViaStyle(id.clone()),
            AuthoringAction::Declare,
            style.source,
        );
        Ok(ViaStyleHandle {
            owner: self.owner,
            id,
        })
    }

    /// Apply the same evidence to style creation and to class assignment
    /// after a possible direct edit of that style.
    fn check_via_style(
        report: &LayoutValidationReport,
        id: &ViaStyleId,
    ) -> Result<(), DesignBuildError> {
        for issue in &report.issues {
            match issue {
                LayoutValidationIssue::Dimension(error)
                    if matches!(
                        error.dimension(),
                        LayoutDimension::ViaStyle { style, .. } if style == id
                    ) =>
                {
                    return Err(DesignBuildError::UndecidedLayout(issue.clone()));
                }
                LayoutValidationIssue::DuplicateViaStyle(candidate)
                | LayoutValidationIssue::InvalidViaStyle(candidate)
                    if candidate == id =>
                {
                    return Err(DesignBuildError::InvalidViaStyle(id.as_str().into()));
                }
                _ => {}
            }
        }
        Ok(())
    }

    /// Check references along the requested inheritance path before the
    /// board-wide resolver runs. A cycle, a missing parent or an ambiguous
    /// key makes that path unusable. Only the nearest named style is consumed.
    fn class_ancestors(
        &self,
        parent: Option<&NetClassHandle>,
        style: Option<&ViaStyleHandle>,
    ) -> Result<(BTreeSet<&NetClassId>, Option<&ViaStyleId>), DesignBuildError> {
        if parent.is_some_and(|p| !p.belongs_to(self)) || style.is_some_and(|v| !v.belongs_to(self))
        {
            return Err(DesignBuildError::ForeignHandle);
        }
        let rules = &self.layout.rules;
        let mut ancestors = BTreeSet::new();
        let mut parent = parent.map(NetClassHandle::id);
        let mut style = style.map(ViaStyleHandle::id);
        while let Some(id) = parent {
            let base = Self::unique_definition(rules.net_classes.iter().filter(|c| &c.id == id))?;
            if !ancestors.insert(&base.id) {
                return Err(DesignBuildError::ForeignHandle);
            }
            style = style.or(base.preferred_via_style.as_ref());
            parent = base.parent.as_ref();
        }
        let effective_style = style
            .map(|id| {
                Self::unique_definition(rules.via_styles.iter().filter(|v| &v.id == id))
                    .map(|style| &style.id)
            })
            .transpose()?;
        Ok((ancestors, effective_style))
    }

    /// Declare a routing policy after checking ownership and inherited rules.
    /// The parent chain and effective named style must still resolve uniquely.
    /// Recheck the selected style and any affected inherited dimensions
    /// after direct edits. Overridden values do not govern the new class.
    /// An unresolved sign or fit returns [`DesignBuildError::UndecidedLayout`]
    /// without inserting the class or a declaration trace.
    #[track_caller]
    pub fn net_class(&mut self, class: NetClassRule) -> Result<NetClassHandle, DesignBuildError> {
        let id = NetClassId::new(class.id).map_err(|_| DesignBuildError::InvalidIdentifier)?;
        if self
            .layout
            .rules
            .net_classes
            .iter()
            .any(|candidate| candidate.id == id)
        {
            return Err(DesignBuildError::DuplicateNetClass(id.as_str().into()));
        }
        let (ancestors, effective_style) =
            self.class_ancestors(class.parent.as_ref(), class.preferred_via_style.as_ref())?;
        let parent = class.parent.map(|p| p.id);
        let preferred_via_style = class.preferred_via_style.map(|v| v.id);
        let nets = class
            .nets
            .iter()
            .map(|net| self.checked_net_id(net).cloned())
            .collect::<Result<Vec<_>, _>>()?;
        let retained = NetClass {
            id: id.clone(),
            parent,
            nets,
            min_trace_width: class.min_trace_width,
            preferred_trace_width: class.preferred_trace_width,
            min_clearance: class.min_clearance,
            preferred_via_land_diameter: class.preferred_via_land_diameter,
            preferred_via_drill_diameter: class.preferred_via_drill_diameter,
            preferred_via_style,
            max_length: class.max_length,
            max_via_count: class.max_via_count,
            target_impedance_ohms: class.target_impedance_ohms,
            impedance_tolerance_ohms: class.impedance_tolerance_ohms,
            requires_reference_plane: class.requires_reference_plane,
        };
        let mut probe = self.empty_layout_probe();
        probe.rules = self.layout.rules.clone();
        probe.rules.net_classes.push(retained.clone());
        let mut report = probe.validate(&self.circuit);
        // A malformed unrelated branch aborts board-wide resolution before
        // any inherited drill/land comparisons. Keep the global membership
        // findings and check this path with the same layout validator.
        if report.issues.iter().any(|issue| {
            matches!(
                issue,
                LayoutValidationIssue::DuplicateNetClass(_)
                    | LayoutValidationIssue::UnknownNetClassParent { .. }
                    | LayoutValidationIssue::NetClassInheritanceCycle(_)
            )
        }) {
            probe
                .rules
                .net_classes
                .retain(|c| c.id == id || ancestors.contains(&c.id));
            report.issues.extend(probe.validate(&self.circuit).issues);
        }
        crate::predicate::check_solver_work()?;
        if let Some(style) = effective_style {
            Self::check_via_style(&report, style)?;
        }
        let mut recheck_inheritance = false;
        for issue in &report.issues {
            match issue {
                LayoutValidationIssue::UndecidedViaDimensions { class, .. } if class == &id => {
                    return Err(DesignBuildError::UndecidedLayout(issue.clone()));
                }
                LayoutValidationIssue::Dimension(error) => {
                    if let LayoutDimension::NetClass { class, .. } = error.dimension() {
                        if class == &id {
                            return Err(DesignBuildError::UndecidedLayout(issue.clone()));
                        }
                        recheck_inheritance |= ancestors.contains(class);
                    }
                }
                LayoutValidationIssue::InvalidNetClassConstraint(class) => {
                    recheck_inheritance |= ancestors.contains(class)
                }
                _ => {}
            }
        }
        // A parent may have been edited under the same key. Only signs of
        // values surviving child overrides matter for this request. The
        // validator already checked the child's effective drill fit.
        if recheck_inheritance {
            let resolved = probe
                .rules
                .resolve_net_classes()
                .map_err(|_| DesignBuildError::ForeignHandle)?;
            let child = resolved
                .last()
                .filter(|c| c.id == id)
                .ok_or(DesignBuildError::ForeignHandle)?;
            let signs = child.check_dimension_signs();
            crate::predicate::check_solver_work()?;
            match signs {
                Ok(true) => {}
                Ok(false) => return Err(DesignBuildError::InvalidNetClass(id.as_str().into())),
                Err(error) => {
                    return Err(DesignBuildError::UndecidedLayout(
                        LayoutValidationIssue::Dimension(error),
                    ));
                }
            }
        }
        if report.issues.iter().any(|issue| {
            matches!(
                issue,
                LayoutValidationIssue::DuplicateNetClass(candidate)
                    | LayoutValidationIssue::NetClassInheritanceCycle(candidate)
                    | LayoutValidationIssue::InvalidNetClassConstraint(candidate)
                    | LayoutValidationIssue::UnknownNetClassParent {
                        class: candidate,
                        ..
                    }
                    | LayoutValidationIssue::UnknownNetClassNet {
                        class: candidate,
                        ..
                    }
                    | LayoutValidationIssue::UnknownNetClassViaStyle {
                        class: candidate,
                        ..
                    } if candidate == &id
            ) || matches!(
                issue,
                LayoutValidationIssue::NetInMultipleClasses(net) if retained.nets.contains(net)
            )
        }) {
            return Err(DesignBuildError::InvalidNetClass(id.as_str().into()));
        }
        self.layout.rules.net_classes.push(retained);
        self.source_map.push(
            AuthoringTarget::NetClass(id.clone()),
            AuthoringAction::Declare,
            class.source,
        );
        Ok(NetClassHandle {
            owner: self.owner,
            id,
        })
    }

    /// Stop before publication on solver denial or an unresolved dimension
    /// of the declaration or a rule it consumes. Independent edits elsewhere
    /// on the board remain the responsibility of full layout validation.
    fn check_rule_dimensions(
        report: &LayoutValidationReport,
        selected: impl Fn(&LayoutDimension) -> bool,
    ) -> Result<(), DesignBuildError> {
        crate::predicate::check_solver_work()?;
        for issue in &report.issues {
            if let LayoutValidationIssue::Dimension(error) = issue
                && selected(error.dimension())
            {
                return Err(DesignBuildError::UndecidedLayout(issue.clone()));
            }
        }
        Ok(())
    }

    /// Declare complementary nets with positive spacing and strictly smaller
    /// neckdown spacing. An unproved sign or order retains the pair and check
    /// in [DesignBuildError::UndecidedLayout] without publishing a pair.
    #[track_caller]
    pub fn differential_pair(
        &mut self,
        pair: DifferentialPairRule,
    ) -> Result<DifferentialPairHandle, DesignBuildError> {
        let id =
            DifferentialPairId::new(pair.id).map_err(|_| DesignBuildError::InvalidIdentifier)?;
        if self
            .layout
            .rules
            .differential_pairs
            .iter()
            .any(|candidate| candidate.id == id)
        {
            return Err(DesignBuildError::DuplicateDifferentialPair(
                id.as_str().into(),
            ));
        }
        let retained = DifferentialPair {
            id: id.clone(),
            positive: self.checked_net_id(&pair.positive)?.clone(),
            negative: self.checked_net_id(&pair.negative)?.clone(),
            spacing: pair.spacing,
            max_skew: pair.max_skew,
            target_impedance_ohms: pair.target_impedance_ohms,
            impedance_tolerance_ohms: pair.impedance_tolerance_ohms,
            neckdown: pair.neckdown,
        };
        let mut probe = self.empty_layout_probe();
        probe.rules.differential_pairs.push(retained.clone());
        let report = probe.validate(&self.circuit);
        Self::check_rule_dimensions(
            &report,
            |dimension| matches!(dimension, LayoutDimension::DifferentialPair { pair, .. } if pair == &id),
        )?;
        if report.issues.iter().any(|issue| {
            matches!(
                issue,
                LayoutValidationIssue::DuplicateDifferentialPair(candidate)
                    | LayoutValidationIssue::InvalidDifferentialPair(candidate)
                    if candidate == &id
            )
        }) {
            return Err(DesignBuildError::InvalidDifferentialPair(
                id.as_str().into(),
            ));
        }
        self.layout.rules.differential_pairs.push(retained);
        self.source_map.push(
            AuthoringTarget::DifferentialPair(id.clone()),
            AuthoringAction::Declare,
            pair.source,
        );
        Ok(DifferentialPairHandle {
            owner: self.owner,
            id,
        })
    }

    /// Declare a bounded route-length tuning request. An explicit route
    /// must name a single retained path on the requested net. Check region
    /// arity, dimensions and cycle bound, preserving unresolved signs in
    /// [DesignBuildError::UndecidedLayout]. Realization checks capacity.
    #[track_caller]
    pub fn length_tuning(
        &mut self,
        rule: LengthTuningRule,
    ) -> Result<LengthTuningPatternHandle, DesignBuildError> {
        if rule.net.owner != self.owner
            || rule
                .route
                .as_ref()
                .is_some_and(|route| route.owner != self.owner)
        {
            return Err(DesignBuildError::ForeignHandle);
        }
        let id =
            LengthTuningPatternId::new(rule.id).map_err(|_| DesignBuildError::InvalidIdentifier)?;
        if self
            .layout
            .rules
            .length_tuning_patterns
            .iter()
            .any(|candidate| candidate.id == id)
        {
            return Err(DesignBuildError::DuplicateLengthTuningPattern(
                id.as_str().into(),
            ));
        }
        let net = self.checked_net_id(&rule.net)?.clone();
        if let Some(route) = &rule.route {
            Self::unique_record(self.layout.routes.iter().filter(|r| r.id == route.id))?
                .ok_or_else(|| DesignBuildError::InvalidLengthTuningPattern(id.as_str().into()))?;
        }
        let retained = LengthTuningPattern {
            id: id.clone(),
            net,
            route: rule.route.map(|route| route.id),
            region: rule.region,
            target_length: rule.target_length,
            tolerance: rule.tolerance,
            amplitude: rule.amplitude,
            pitch: rule.pitch,
            maximum_cycles: rule.maximum_cycles,
            side: rule.side,
        };
        let mut probe = self.layout.clone();
        probe.rules.length_tuning_patterns.push(retained.clone());
        let report = probe.validate(&self.circuit);
        Self::check_rule_dimensions(
            &report,
            |dimension| matches!(dimension, LayoutDimension::LengthTuning { pattern, .. } if pattern == &id),
        )?;
        if report.issues.iter().any(|issue| {
            matches!(
                issue,
                LayoutValidationIssue::DuplicateLengthTuningPattern(candidate)
                    | LayoutValidationIssue::InvalidLengthTuningTarget(candidate)
                    | LayoutValidationIssue::InvalidLengthTuningPattern(candidate)
                    if candidate == &id
            )
        }) {
            return Err(DesignBuildError::InvalidLengthTuningPattern(
                id.as_str().into(),
            ));
        }
        self.layout.rules.length_tuning_patterns.push(retained);
        self.source_map.push(
            AuthoringTarget::LengthTuningPattern(id.clone()),
            AuthoringAction::Declare,
            rule.source,
        );
        Ok(LengthTuningPatternHandle {
            owner: self.owner,
            id,
        })
    }

    /// Declare an atomic phase-tuning group. Resolve every pattern key,
    /// its net, its optional route and the optional pair. Recheck the selected
    /// patterns and pair after edits. Unresolved dimensions retain their
    /// source in [DesignBuildError::UndecidedLayout]. Zero skew and clearance
    /// are allowed. Realize the group separately before applying any routes.
    #[track_caller]
    pub fn phase_tuning_group(
        &mut self,
        rule: PhaseTuningGroupRule,
    ) -> Result<PhaseTuningGroupHandle, DesignBuildError> {
        if rule
            .patterns
            .iter()
            .any(|pattern| pattern.owner != self.owner)
            || rule
                .differential_pair
                .as_ref()
                .is_some_and(|pair| pair.owner != self.owner)
        {
            return Err(DesignBuildError::ForeignHandle);
        }
        let id =
            PhaseTuningGroupId::new(rule.id).map_err(|_| DesignBuildError::InvalidIdentifier)?;
        if self
            .layout
            .rules
            .phase_tuning_groups
            .iter()
            .any(|candidate| candidate.id == id)
        {
            return Err(DesignBuildError::DuplicatePhaseTuningGroup(
                id.as_str().into(),
            ));
        }
        let rules = &self.layout.rules;
        let invalid = || DesignBuildError::InvalidPhaseTuningGroup(id.as_str().into());
        for handle in &rule.patterns {
            let pattern = Self::unique_record(
                rules
                    .length_tuning_patterns
                    .iter()
                    .filter(|p| p.id == handle.id),
            )?
            .ok_or_else(invalid)?;
            self.require_net(&pattern.net)?;
            if let Some(route) = &pattern.route {
                Self::unique_record(self.layout.routes.iter().filter(|r| &r.id == route))?
                    .ok_or_else(invalid)?;
            }
        }
        if let Some(pair) = &rule.differential_pair {
            Self::unique_record(rules.differential_pairs.iter().filter(|p| p.id == pair.id))?
                .ok_or_else(invalid)?;
        }
        let retained = PhaseTuningGroup {
            id: id.clone(),
            patterns: rule
                .patterns
                .into_iter()
                .map(|pattern| pattern.id)
                .collect(),
            differential_pair: rule.differential_pair.map(|pair| pair.id),
            maximum_skew: rule.maximum_skew,
            minimum_clearance: rule.minimum_clearance,
        };
        let mut probe = self.layout.clone();
        probe.rules.phase_tuning_groups.push(retained.clone());
        let report = probe.validate(&self.circuit);
        Self::check_rule_dimensions(&report, |dimension| match dimension {
            LayoutDimension::PhaseTuning { group, .. } => group == &id,
            LayoutDimension::LengthTuning { pattern, .. } => retained.patterns.contains(pattern),
            LayoutDimension::DifferentialPair { pair, .. } => {
                retained.differential_pair.as_ref() == Some(pair)
            }
            _ => false,
        })?;
        if report.issues.iter().any(|issue| {
            matches!(
                issue,
                LayoutValidationIssue::DuplicatePhaseTuningGroup(candidate)
                    | LayoutValidationIssue::InvalidPhaseTuningTarget(candidate)
                    | LayoutValidationIssue::InvalidPhaseTuningGroup(candidate)
                    if candidate == &id
            ) || matches!(
                issue, LayoutValidationIssue::InvalidLengthTuningTarget(pattern)
                    | LayoutValidationIssue::InvalidLengthTuningPattern(pattern)
                    if retained.patterns.contains(pattern)
            ) || matches!(
                issue, LayoutValidationIssue::InvalidDifferentialPair(pair)
                    if retained.differential_pair.as_ref() == Some(pair)
            )
        }) {
            return Err(DesignBuildError::InvalidPhaseTuningGroup(
                id.as_str().into(),
            ));
        }
        self.layout.rules.phase_tuning_groups.push(retained);
        self.source_map.push(
            AuthoringTarget::PhaseTuningGroup(id.clone()),
            AuthoringAction::Declare,
            rule.source,
        );
        Ok(PhaseTuningGroupHandle {
            owner: self.owner,
            id,
        })
    }

    /// Check a placement rule before insertion. An unresolved bound or distance
    /// returns `DesignBuildError::UndecidedLayout`. Structural admission alone
    /// does not establish that a placement satisfies the rule.
    #[track_caller]
    pub fn constrain(
        &mut self,
        rule: PlacementRule,
    ) -> Result<PlacementConstraintHandle, DesignBuildError> {
        let id =
            PlacementConstraintId::new(rule.id).map_err(|_| DesignBuildError::InvalidIdentifier)?;
        if self
            .layout
            .placement_constraints
            .iter()
            .any(|candidate| candidate.id == id)
        {
            return Err(DesignBuildError::DuplicatePlacementConstraint(
                id.as_str().into(),
            ));
        }
        let (kind, driven_instance) = match rule.kind {
            PlacementRuleKind::Fixed { instance, position } => {
                let instance = self.checked_placement_instance(&instance)?;
                (
                    PlacementConstraintKind::Fixed {
                        instance: instance.clone(),
                        position,
                    },
                    Some(instance),
                )
            }
            PlacementRuleKind::Relative {
                instance,
                anchor,
                offset,
            } => {
                let instance = self.checked_placement_instance(&instance)?;
                let anchor = self.checked_placement_instance(&anchor)?;
                (
                    PlacementConstraintKind::Relative {
                        instance: instance.clone(),
                        anchor,
                        offset,
                    },
                    Some(instance),
                )
            }
            PlacementRuleKind::AlignX { instances } => (
                PlacementConstraintKind::AlignX {
                    instances: instances
                        .iter()
                        .map(|instance| self.checked_placement_instance(instance))
                        .collect::<Result<_, _>>()?,
                },
                None,
            ),
            PlacementRuleKind::AlignY { instances } => (
                PlacementConstraintKind::AlignY {
                    instances: instances
                        .iter()
                        .map(|instance| self.checked_placement_instance(instance))
                        .collect::<Result<_, _>>()?,
                },
                None,
            ),
            PlacementRuleKind::Within { instance, min, max } => (
                PlacementConstraintKind::Within {
                    instance: self.checked_placement_instance(&instance)?,
                    min,
                    max,
                },
                None,
            ),
            PlacementRuleKind::PinWithinDistance {
                subject,
                anchor,
                maximum,
            } => {
                if subject.owner != self.owner || anchor.owner != self.owner {
                    return Err(DesignBuildError::ForeignHandle);
                }
                for pin in [&subject, &anchor] {
                    self.require_pin(self.placed_instance(&pin.instance)?, &pin.pin)?;
                }
                (
                    PlacementConstraintKind::WithinDistance {
                        subject: PlacementAnchor::Pin {
                            instance: subject.instance,
                            pin: subject.pin,
                        },
                        anchor: PlacementAnchor::Pin {
                            instance: anchor.instance,
                            pin: anchor.pin,
                        },
                        maximum,
                    },
                    None,
                )
            }
            PlacementRuleKind::PadWithinDistance {
                subject_instance,
                subject_pad,
                anchor_instance,
                anchor_pad,
                maximum,
            } => (
                PlacementConstraintKind::WithinDistance {
                    subject: PlacementAnchor::Pad {
                        instance: self.checked_placement_instance(&subject_instance)?,
                        pad: PadId::new(subject_pad)
                            .map_err(|_| DesignBuildError::InvalidIdentifier)?,
                    },
                    anchor: PlacementAnchor::Pad {
                        instance: self.checked_placement_instance(&anchor_instance)?,
                        pad: PadId::new(anchor_pad)
                            .map_err(|_| DesignBuildError::InvalidIdentifier)?,
                    },
                    maximum,
                },
                None,
            ),
            PlacementRuleKind::AllowedRotations {
                instance,
                rotations_degrees,
            } => (
                PlacementConstraintKind::AllowedRotations {
                    instance: self.checked_placement_instance(&instance)?,
                    rotations_degrees,
                },
                None,
            ),
            PlacementRuleKind::AllowedSides { instance, sides } => (
                PlacementConstraintKind::AllowedSides {
                    instance: self.checked_placement_instance(&instance)?,
                    sides,
                },
                None,
            ),
        };
        let retained = PlacementConstraint {
            id: id.clone(),
            kind,
        };
        let mut probe = self.layout.clone();
        probe.placement_constraints.push(retained.clone());
        let report = probe.validate(&self.circuit);
        if let Some(issue) = report.issues.iter().find(|issue| matches!(issue,
            LayoutValidationIssue::UndecidedPlacementConstraint { constraint, .. } if constraint == &id
        )) {
            return Err(DesignBuildError::UndecidedLayout(issue.clone()));
        }
        if report.issues.iter().any(|issue| {
            matches!(
                issue,
                LayoutValidationIssue::DuplicatePlacementConstraint(candidate)
                    | LayoutValidationIssue::InvalidPlacementConstraint(candidate)
                    | LayoutValidationIssue::UnknownPlacementConstraintInstance {
                        constraint: candidate,
                        ..
                    } if candidate == &id
            ) || matches!(
                (issue, &driven_instance),
                (
                    LayoutValidationIssue::MultiplePlacementDrivers(candidate),
                    Some(driven)
                ) if candidate == driven
            )
        }) {
            return Err(DesignBuildError::InvalidPlacementConstraint(
                id.as_str().into(),
            ));
        }
        self.layout.placement_constraints.push(retained);
        self.source_map.push(
            AuthoringTarget::PlacementConstraint(id.clone()),
            AuthoringAction::Declare,
            rule.source,
        );
        Ok(PlacementConstraintHandle {
            owner: self.owner,
            id,
        })
    }

    /// Declare copper only after checking width, continuity and bend diameters.
    /// A missing strict proof returns [DesignBuildError::UndecidedLayout].
    /// Solver denial retains [CircuitError::WorkDenied]. Neither failure
    /// reserves the path name or publishes a source trace.
    #[track_caller]
    pub fn route(
        &mut self,
        net: &NetHandle,
        route: Route,
    ) -> Result<RouteHandle, DesignBuildError> {
        self.checked_net_id(net)?;
        let id = RouteId::new(route.id).map_err(|_| DesignBuildError::InvalidIdentifier)?;
        if self
            .layout
            .routes
            .iter()
            .any(|candidate| candidate.id == id)
        {
            return Err(DesignBuildError::DuplicateRoute(id.as_str().into()));
        }
        let retained = PcbRoute {
            id: id.clone(),
            net: net.id.clone(),
            layer: route.layer,
            width: route.width,
            segments: route.segments,
        };
        let mut probe = self.empty_layout_probe();
        probe.routes.push(retained.clone());
        let report = probe.validate(&self.circuit);
        crate::predicate::check_solver_work()?;
        if let Some(issue) = report
            .issues
            .iter()
            .find(|issue| matches!(issue, LayoutValidationIssue::RouteGeometry(_)))
        {
            return Err(DesignBuildError::UndecidedLayout(issue.clone()));
        }
        if report.issues.iter().any(|issue| {
            matches!(
                issue,
                LayoutValidationIssue::UnknownRouteNet { .. }
                    | LayoutValidationIssue::UnknownRouteLayer { .. }
                    | LayoutValidationIssue::EmptyRoute(_)
                    | LayoutValidationIssue::NonPositiveRouteWidth(_)
                    | LayoutValidationIssue::DisconnectedRoute(_)
                    | LayoutValidationIssue::InvalidRouteArcWidth(_)
                    | LayoutValidationIssue::DuplicateRoute(_)
            )
        }) {
            return Err(DesignBuildError::InvalidRoute(id.as_str().into()));
        }
        self.layout.routes.push(retained);
        self.source_map.push(
            AuthoringTarget::Route(id.clone()),
            AuthoringAction::Declare,
            route.source,
        );
        Ok(RouteHandle {
            owner: self.owner,
            id,
        })
    }

    /// Check the conductor span, diameters and mask openings before adding
    /// a via. A missing strict proof returns [`DesignBuildError::UndecidedLayout`].
    /// Work denial preserves [`CircuitError::WorkDenied`] without a trace or via.
    #[track_caller]
    pub fn via(&mut self, net: &NetHandle, via: Via) -> Result<ViaHandle, DesignBuildError> {
        self.checked_net_id(net)?;
        let id = ViaId::new(via.id).map_err(|_| DesignBuildError::InvalidIdentifier)?;
        if self.layout.vias.iter().any(|candidate| candidate.id == id) {
            return Err(DesignBuildError::DuplicateVia(id.as_str().into()));
        }
        let retained = PcbVia {
            id: id.clone(),
            net: net.id.clone(),
            start_layer: via.start_layer,
            end_layer: via.end_layer,
            center: via.center,
            land_diameter: via.land_diameter,
            drill_diameter: via.drill_diameter,
            plating: via.plating,
            mask: via.mask,
        };
        let mut probe = self.empty_layout_probe();
        probe.vias.push(retained.clone());
        let report = probe.validate(&self.circuit);
        crate::predicate::check_solver_work()?;
        if let Some(issue) = report.issues.iter().find(|issue| {
            matches!(issue,
                LayoutValidationIssue::Dimension(error)
                    if matches!(
                        error.dimension(),
                        LayoutDimension::Via { via, .. } if via == &id
                    )
            )
        }) {
            return Err(DesignBuildError::UndecidedLayout(issue.clone()));
        }
        if report.issues.iter().any(|issue| {
            matches!(
                issue,
                LayoutValidationIssue::UnknownViaNet { .. }
                    | LayoutValidationIssue::InvalidVia(_)
                    | LayoutValidationIssue::DuplicateVia(_)
            )
        }) {
            return Err(DesignBuildError::InvalidVia(id.as_str().into()));
        }
        self.layout.vias.push(retained);
        self.source_map.push(
            AuthoringTarget::Via(id.clone()),
            AuthoringAction::Declare,
            via.source,
        );
        Ok(ViaHandle {
            owner: self.owner,
            id,
        })
    }

    /// Declares one retained copper pour for a typed logical net.
    #[track_caller]
    pub fn zone(&mut self, net: &NetHandle, zone: Zone) -> Result<ZoneHandle, DesignBuildError> {
        self.checked_net_id(net)?;
        let id = ZoneId::new(zone.id).map_err(|_| DesignBuildError::InvalidIdentifier)?;
        if self.layout.zones.iter().any(|candidate| candidate.id == id) {
            return Err(DesignBuildError::DuplicateZone(id.as_str().into()));
        }
        let retained = CopperZone {
            id: id.clone(),
            net: net.id.clone(),
            layer: zone.layer,
            boundary: zone.boundary,
            clearance: zone.clearance,
            fill: zone.fill,
            connection: zone.connection,
            islands: zone.islands,
            stitching: zone.stitching,
            priority: zone.priority,
        };
        let mut probe = self.empty_layout_probe();
        probe.zones.push(retained.clone());
        if probe.validate(&self.circuit).issues.iter().any(|issue| {
            matches!(
                issue,
                LayoutValidationIssue::UnknownZoneNet { .. }
                    | LayoutValidationIssue::UnknownZoneLayer { .. }
                    | LayoutValidationIssue::InvalidZoneBoundary(_)
                    | LayoutValidationIssue::InvalidZonePolicy(_)
                    | LayoutValidationIssue::DuplicateZone(_)
            )
        }) {
            return Err(DesignBuildError::InvalidZone(id.as_str().into()));
        }
        self.layout.zones.push(retained);
        self.source_map.push(
            AuthoringTarget::Zone(id.clone()),
            AuthoringAction::Declare,
            zone.source,
        );
        Ok(ZoneHandle {
            owner: self.owner,
            id,
        })
    }

    /// Reject duplicate names, fewer than three vertices and missing conductors.
    /// An empty copper selection restricts nothing. Polygon topology remains unchecked.
    #[track_caller]
    pub fn keepout(&mut self, keepout: Keepout) -> Result<KeepoutHandle, DesignBuildError> {
        let id = KeepoutId::new(keepout.id).map_err(|_| DesignBuildError::InvalidIdentifier)?;
        if self
            .layout
            .keepouts
            .iter()
            .any(|candidate| candidate.id == id)
        {
            return Err(DesignBuildError::DuplicateKeepout(id.as_str().into()));
        }
        let retained = PcbKeepout {
            id: id.clone(),
            boundary: keepout.boundary,
            scope: keepout.scope,
        };
        let mut probe = self.empty_layout_probe();
        probe.keepouts.push(retained.clone());
        if probe.validate(&self.circuit).issues.iter().any(|issue| {
            matches!(
                issue,
                LayoutValidationIssue::InvalidKeepoutBoundary(_)
                    | LayoutValidationIssue::UnknownKeepoutLayer { .. }
                    | LayoutValidationIssue::DuplicateKeepout(_)
            )
        }) {
            return Err(DesignBuildError::InvalidKeepout(id.as_str().into()));
        }
        self.layout.keepouts.push(retained);
        self.source_map.push(
            AuthoringTarget::Keepout(id.clone()),
            AuthoringAction::Declare,
            keepout.source,
        );
        Ok(KeepoutHandle {
            owner: self.owner,
            id,
        })
    }

    /// Isolate a candidate on the current outline and stackup, initially without rules or existing
    /// features.
    fn empty_layout_probe(&self) -> PcbLayout {
        PcbLayout::new(
            self.layout.id.clone(),
            self.layout.outline.clone(),
            self.layout.stackup.clone(),
        )
    }

    /// Check the issuing design and retain the instance ID used by the rule.
    fn checked_placement_instance(
        &self,
        instance: &InstanceHandle,
    ) -> Result<CircuitInstanceId, DesignBuildError> {
        if instance.owner != self.owner {
            return Err(DesignBuildError::ForeignHandle);
        }
        self.placed_instance(&instance.id)?;
        Ok(instance.id.clone())
    }

    /// A placement and a logical instance share a key. Neither on its own
    /// suffices to resolve an anchor after editing the other container.
    fn placed_instance(
        &self,
        id: &CircuitInstanceId,
    ) -> Result<&CircuitInstance, DesignBuildError> {
        Self::unique_record(self.layout.placements.iter().filter(|p| &p.instance == id))?
            .ok_or_else(|| DesignBuildError::InvalidPlacementConstraint(id.as_str().into()))?;
        self.live_instance(id)
    }

    /// Resolve one logical identity after a direct edit, including keys
    /// selected from a bus without an individual handle.
    fn require_net(&self, id: &NetId) -> Result<(), DesignBuildError> {
        Self::unique_record(self.circuit.nets.iter().filter(|net| &net.id == id))?
            .ok_or(CircuitError::MissingConnectionNet)?;
        Ok(())
    }

    /// Borrow the key only after checking both its issuer and the live circuit.
    fn checked_net_id<'a>(&self, net: &'a NetHandle) -> Result<&'a NetId, DesignBuildError> {
        if net.owner != self.owner {
            return Err(DesignBuildError::ForeignHandle);
        }
        self.require_net(&net.id)?;
        Ok(&net.id)
    }

    /// Require one logical instance before using its model, terminals or placement.
    fn live_instance(&self, id: &CircuitInstanceId) -> Result<&CircuitInstance, DesignBuildError> {
        Self::unique_record(
            self.circuit
                .instances
                .iter()
                .filter(|instance| &instance.id == id),
        )?
        .ok_or(CircuitError::MissingInstance.into())
    }

    /// Resolve the live model after any direct edits to the circuit graph.
    fn instance_model(&self, instance: &CircuitInstance) -> Result<&DeviceModel, DesignBuildError> {
        Self::unique_record(
            self.circuit
                .device_models
                .iter()
                .filter(|model| model.id == instance.model),
        )?
        .ok_or_else(|| DesignBuildError::MissingDeviceModel {
            instance: instance.id.clone(),
            model: instance.model.clone(),
        })
    }

    /// A pin selected from a declaration snapshot must still denote one
    /// terminal on the current model, irrespective of pin order.
    fn require_pin(
        &self,
        instance: &CircuitInstance,
        pin: &PinRef,
    ) -> Result<(), DesignBuildError> {
        let model = self.instance_model(instance)?;
        Self::unique_record(model.pins.iter().filter(|declared| &declared.pin == pin))?
            .ok_or_else(|| DesignBuildError::UnknownPin {
                instance: instance.id.as_str().into(),
                pin: pin.as_str().into(),
            })?;
        Ok(())
    }

    /// Attach an independent-source waveform. Reject duplicate stimuli,
    /// missing models and unsupported targets before recording the edit.
    /// The instance, its model and the component receiving the waveform
    /// must each have a unique key.
    /// [`Self::check`] validates timing and reports its declaration site.
    #[track_caller]
    pub fn stimulus(
        &mut self,
        source: &InstanceHandle,
        waveform: SourceWaveform,
    ) -> Result<(), DesignBuildError> {
        if source.owner != self.owner {
            return Err(DesignBuildError::ForeignHandle);
        }
        let instance = self.live_instance(&source.id)?;
        Self::unique_definition(
            self.circuit
                .instances
                .iter()
                .filter(|candidate| candidate.component == instance.component),
        )?;
        if self
            .circuit
            .source_stimuli
            .iter()
            .any(|stimulus| stimulus.component == instance.component)
        {
            return Err(DesignBuildError::DuplicateStimulus(
                source.id.as_str().into(),
            ));
        }
        let model = self.instance_model(instance)?;
        if !matches!(
            &model.kind,
            DeviceModelKind::VoltageSource | DeviceModelKind::CurrentSource
        ) {
            return Err(DesignBuildError::InvalidStimulusTarget(
                source.id.as_str().into(),
            ));
        }
        let component = instance.component.clone();
        self.circuit.source_stimuli.push(SourceStimulus {
            component: component.clone(),
            waveform,
        });
        self.source_map.push(
            AuthoringTarget::Stimulus(component),
            AuthoringAction::Declare,
            SourceLocation::caller(),
        );
        Ok(())
    }

    /// Connect typed pins to a retained net as one atomic request. Check
    /// each live instance, model and pin before committing any bindings or wires.
    /// Join the first visible existing terminal and the visible new pins in
    /// request order. Hidden pins receive logical bindings only. Generated
    /// wire suffixes increase across successful requests, even after deletions.
    /// Direct edits can still introduce duplicate or historical keys.
    #[track_caller]
    pub fn connect(
        &mut self,
        net: &NetHandle,
        pins: impl IntoIterator<Item = PinHandle>,
    ) -> Result<(), DesignBuildError> {
        let source = SourceLocation::caller();
        self.checked_net_id(net)?;
        let pins = pins.into_iter().collect::<Vec<_>>();
        let mut requested = BTreeSet::new();
        for pin in &pins {
            if pin.owner != self.owner {
                return Err(DesignBuildError::ForeignHandle);
            }
            if !requested.insert((pin.instance.clone(), pin.pin.clone())) {
                return Err(DesignBuildError::DuplicateConnection {
                    instance: pin.instance.as_str().into(),
                    pin: pin.pin.as_str().into(),
                });
            }
            let instance = self.live_instance(&pin.instance)?;
            if instance.pins.iter().any(|binding| binding.pin == pin.pin) {
                return Err(DesignBuildError::DuplicateConnection {
                    instance: pin.instance.as_str().into(),
                    pin: pin.pin.as_str().into(),
                });
            }
            self.require_pin(instance, &pin.pin)?;
        }
        let existing_endpoint = self
            .circuit
            .instances
            .iter()
            .flat_map(|instance| {
                instance
                    .pins
                    .iter()
                    .filter(|binding| binding.net == net.id)
                    .map(move |binding| (&instance.id, &binding.pin))
            })
            .find_map(|(instance, pin)| self.schematic_endpoint_for_pin(instance, pin));
        let visible_endpoints = pins
            .iter()
            .filter_map(|pin| self.schematic_endpoint_for_pin(&pin.instance, &pin.pin))
            .collect::<Vec<_>>();
        let mut wire_endpoints = Vec::new();
        if let Some(endpoint) = existing_endpoint {
            wire_endpoints.push(endpoint);
        }
        wire_endpoints.extend(visible_endpoints);
        let mut staged_wires = Vec::new();
        // Each advance either skips one live wire or stages one new wire.
        // Both the live vector and the retained trace of every successful
        // request fit in usize, so their product fits in u128.
        let mut next_wire = self.next_wire.max(self.schematic.wires.len() as u128);
        for endpoints in wire_endpoints.windows(2) {
            let id = loop {
                let candidate =
                    SchematicWireId::new(format!("{}.wire.{next_wire}", net.id.as_str()))
                        .map_err(|_| DesignBuildError::InvalidIdentifier)?;
                next_wire += 1;
                // Increasing suffixes also distinguish every staged wire.
                if !self.schematic.wires.iter().any(|wire| wire.id == candidate) {
                    break candidate;
                }
            };
            staged_wires.push(SchematicWire {
                id,
                net: net.id.clone(),
                from: endpoints[0].clone(),
                waypoints: Vec::new(),
                to: endpoints[1].clone(),
            });
        }
        for pin in pins {
            self.circuit
                .connect_pin(&pin.instance, pin.pin.clone(), &net.id)?;
            self.source_map.push(
                AuthoringTarget::Connection {
                    instance: pin.instance,
                    pin: pin.pin,
                },
                AuthoringAction::Connect,
                source.clone(),
            );
        }
        if !staged_wires.is_empty() {
            self.next_wire = next_wire;
        }
        for wire in staged_wires {
            self.source_map.push(
                AuthoringTarget::Wire(wire.id.clone()),
                AuthoringAction::Connect,
                source.clone(),
            );
            self.schematic.wires.push(wire);
        }
        Ok(())
    }

    /// Select the first placed unit exposing this pin. A hidden terminal contributes no wire
    /// endpoint.
    fn schematic_endpoint_for_pin(
        &self,
        instance: &CircuitInstanceId,
        pin: &PinRef,
    ) -> Option<SchematicEndpoint> {
        self.schematic
            .symbols
            .iter()
            .find(|symbol| {
                &symbol.instance == instance
                    && self
                        .schematic
                        .symbol_unit(symbol)
                        .is_some_and(|unit| unit.pins.iter().any(|placement| &placement.pin == pin))
            })
            .map(|symbol| SchematicEndpoint::Pin {
                symbol: symbol.id.clone(),
                pin: pin.clone(),
            })
    }

    /// Collect unique target sites in request order, then root edits across renames. Use the root
    /// declaration when no other site is available. Include circuit edits
    /// when a board or drawing issue also depends on a logical reference.
    fn collect_diagnostic_sources(
        &self,
        targets: impl IntoIterator<Item = AuthoringTarget>,
        fallback: AuthoringTarget,
        include_circuit_edits: bool,
    ) -> Vec<SourceLocation> {
        let mut sources = Vec::new();
        let mut seen = BTreeSet::new();
        for target in targets {
            for trace in self.source_map.traces_for(&target) {
                if seen.insert(trace.source.clone()) {
                    sources.push(trace.source.clone());
                }
            }
        }
        // Direct editing can rename a root after the access was recorded.
        // Each design owns exactly one root of each of the three kinds.
        let root = std::mem::discriminant(&fallback);
        let root_traces = self.source_map.traces.iter().filter(|trace| {
            std::mem::discriminant(&trace.target) == root
                || (include_circuit_edits
                    && matches!(trace.target, AuthoringTarget::Circuit(_))
                    && trace.action == AuthoringAction::Mutate)
        });
        for trace in root_traces
            .clone()
            .filter(|trace| trace.action == AuthoringAction::Mutate)
        {
            if seen.insert(trace.source.clone()) {
                sources.push(trace.source.clone());
            }
        }
        if sources.is_empty() {
            for trace in root_traces {
                if seen.insert(trace.source.clone()) {
                    sources.push(trace.source.clone());
                }
            }
        }
        sources
    }

    /// Include every matching instance when malformed input repeats a component ID.
    fn instance_targets_for_component(&self, component: &ComponentId) -> Vec<AuthoringTarget> {
        self.circuit
            .instances
            .iter()
            .filter(|instance| &instance.component == component)
            .map(|instance| AuthoringTarget::Instance(instance.id.clone()))
            .collect()
    }

    /// Attribute structural failures to their declarations and relevant
    /// direct edits. Fall back to the circuit when no narrower target is known.
    fn circuit_issue_sources(&self, issue: &CircuitValidationIssue) -> Vec<SourceLocation> {
        let mut targets = match issue {
            CircuitValidationIssue::DuplicateNet(net)
            | CircuitValidationIssue::DuplicateRailIntent(net)
            | CircuitValidationIssue::UnknownRailNet(net)
            | CircuitValidationIssue::GroundRailMismatch(net)
            | CircuitValidationIssue::IndeterminateRailCurrent(net)
            | CircuitValidationIssue::InvalidRailCurrent(net) => {
                vec![AuthoringTarget::Net(net.clone())]
            }
            CircuitValidationIssue::DuplicateBus(bus) | CircuitValidationIssue::EmptyBus(bus) => {
                vec![AuthoringTarget::Bus(bus.clone())]
            }
            CircuitValidationIssue::UnknownBusNet { bus, net }
            | CircuitValidationIssue::DuplicateBusNet { bus, net } => vec![
                AuthoringTarget::Bus(bus.clone()),
                AuthoringTarget::Net(net.clone()),
            ],
            CircuitValidationIssue::DuplicateBusSlice(slice)
            | CircuitValidationIssue::InvalidBusSliceRange(slice) => {
                vec![AuthoringTarget::BusSlice(slice.clone())]
            }
            CircuitValidationIssue::UnknownBusSliceBus { slice, bus } => vec![
                AuthoringTarget::BusSlice(slice.clone()),
                AuthoringTarget::Bus(bus.clone()),
            ],
            CircuitValidationIssue::DuplicatePort(port) => {
                vec![AuthoringTarget::Port(port.clone())]
            }
            CircuitValidationIssue::UnknownPortNet { port, net } => vec![
                AuthoringTarget::Port(port.clone()),
                AuthoringTarget::Net(net.clone()),
            ],
            CircuitValidationIssue::MultipleGroundNets => self
                .circuit
                .nets
                .iter()
                .filter(|net| net.is_ground)
                .map(|net| AuthoringTarget::Net(net.id.clone()))
                .collect(),
            CircuitValidationIssue::DuplicateDeviceModel(model)
            | CircuitValidationIssue::InvalidMosfetTerminals(model) => {
                vec![AuthoringTarget::DeviceModel(model.clone())]
            }
            CircuitValidationIssue::DuplicateDeviceModelPin { model, pin } => {
                let mut targets = vec![AuthoringTarget::DeviceModel(model.clone())];
                targets.extend(
                    self.circuit
                        .instances
                        .iter()
                        .filter(|instance| &instance.model == model)
                        .map(|instance| AuthoringTarget::Pin {
                            instance: instance.id.clone(),
                            pin: pin.clone(),
                        }),
                );
                targets
            }
            CircuitValidationIssue::DuplicateInstance(instance)
            | CircuitValidationIssue::UnknownInstanceModel { instance, .. } => {
                vec![AuthoringTarget::Instance(instance.clone())]
            }
            CircuitValidationIssue::UnknownInstancePin { instance, pin }
            | CircuitValidationIssue::MissingRequiredInstancePin { instance, pin }
            | CircuitValidationIssue::DuplicateInstancePin { instance, pin }
            | CircuitValidationIssue::UnknownInstanceNet { instance, pin, .. } => vec![
                AuthoringTarget::Instance(instance.clone()),
                AuthoringTarget::Pin {
                    instance: instance.clone(),
                    pin: pin.clone(),
                },
                AuthoringTarget::Connection {
                    instance: instance.clone(),
                    pin: pin.clone(),
                },
            ],
            CircuitValidationIssue::DuplicateComponent(component) => {
                self.instance_targets_for_component(component)
            }
            CircuitValidationIssue::DuplicateSourceStimulus(component)
            | CircuitValidationIssue::UnknownSourceStimulusComponent(component)
            | CircuitValidationIssue::InvalidSourceStimulusTarget(component)
            | CircuitValidationIssue::UnresolvedSourceTiming { component, .. }
            | CircuitValidationIssue::EmptySourceWaveform(component)
            | CircuitValidationIssue::NonIncreasingSourceWaveformTime(component)
            | CircuitValidationIssue::InvalidPulseSourceWaveform(component)
            | CircuitValidationIssue::InvalidSineSourceWaveform(component)
            | CircuitValidationIssue::InvalidExponentialSourceWaveform(component) => {
                let mut targets = self.instance_targets_for_component(component);
                targets.push(AuthoringTarget::Stimulus(component.clone()));
                targets
            }
            CircuitValidationIssue::UnknownStampNet { component, net } => {
                let mut targets = self.instance_targets_for_component(component);
                targets.push(AuthoringTarget::Net(net.clone()));
                targets
            }
            _ => Vec::new(),
        };
        if let CircuitValidationIssue::UnknownInstanceNet { net, .. } = issue {
            targets.push(AuthoringTarget::Net(net.clone()));
        }
        self.collect_diagnostic_sources(
            targets,
            AuthoringTarget::Circuit(self.circuit.id.clone()),
            false,
        )
    }

    /// Associate board findings with local declarations and referenced objects before adding
    /// direct board edits.
    fn layout_issue_sources(&self, issue: &LayoutValidationIssue) -> Vec<SourceLocation> {
        let pad_targets = |land_pattern: &LandPatternId, pad: &PadId| {
            vec![
                AuthoringTarget::LandPattern(land_pattern.clone()),
                AuthoringTarget::Pad {
                    land_pattern: land_pattern.clone(),
                    pad: pad.clone(),
                },
            ]
        };
        let targets = match issue {
            LayoutValidationIssue::DuplicateLandPattern(pattern)
            | LayoutValidationIssue::InvalidLandPatternBody(pattern)
            | LayoutValidationIssue::UnknownPlacementLandPattern(pattern) => {
                vec![AuthoringTarget::LandPattern(pattern.clone())]
            }
            LayoutValidationIssue::UnknownGraphicLayer { land_pattern, .. }
            | LayoutValidationIssue::InvalidLandPatternGraphic { land_pattern, .. }
            | LayoutValidationIssue::DuplicateLandPatternGraphic { land_pattern, .. }
            | LayoutValidationIssue::InvalidPcb3dModelReference { land_pattern, .. } => {
                vec![AuthoringTarget::LandPattern(land_pattern.clone())]
            }
            LayoutValidationIssue::PadGeometry(issue) => {
                pad_targets(&issue.land_pattern, &issue.pad)
            }
            LayoutValidationIssue::UnknownPadLayer {
                land_pattern, pad, ..
            }
            | LayoutValidationIssue::DuplicatePad { land_pattern, pad }
            | LayoutValidationIssue::DuplicatePinPadMapping {
                land_pattern, pad, ..
            }
            | LayoutValidationIssue::UnknownMappedPad { land_pattern, pad } => {
                pad_targets(land_pattern, pad)
            }
            LayoutValidationIssue::UnknownPlacedInstance(instance)
            | LayoutValidationIssue::DuplicatePlacement(instance) => vec![
                AuthoringTarget::Instance(instance.clone()),
                AuthoringTarget::Placement(instance.clone()),
            ],
            LayoutValidationIssue::MultiplePlacementDrivers(instance) => {
                let mut targets = vec![
                    AuthoringTarget::Instance(instance.clone()),
                    AuthoringTarget::Placement(instance.clone()),
                ];
                targets.extend(
                    self.layout
                        .placement_constraints
                        .iter()
                        .filter(|constraint| {
                            matches!(
                                &constraint.kind,
                                PlacementConstraintKind::Fixed {
                                    instance: driven,
                                    ..
                                } | PlacementConstraintKind::Relative {
                                    instance: driven,
                                    ..
                                } if driven == instance
                            )
                        })
                        .map(|constraint| {
                            AuthoringTarget::PlacementConstraint(constraint.id.clone())
                        }),
                );
                targets
            }
            LayoutValidationIssue::DuplicatePlacementConstraint(constraint)
            | LayoutValidationIssue::InvalidPlacementConstraint(constraint)
            | LayoutValidationIssue::UndecidedPlacementConstraint { constraint, .. }
            | LayoutValidationIssue::UnknownPlacementConstraintInstance { constraint, .. } => {
                vec![AuthoringTarget::PlacementConstraint(constraint.clone())]
            }
            LayoutValidationIssue::MissingPlacedPinPad { instance, pin }
            | LayoutValidationIssue::UnknownPlacedPatternPin { instance, pin } => vec![
                AuthoringTarget::Instance(instance.clone()),
                AuthoringTarget::Placement(instance.clone()),
                AuthoringTarget::Pin {
                    instance: instance.clone(),
                    pin: pin.clone(),
                },
                AuthoringTarget::Connection {
                    instance: instance.clone(),
                    pin: pin.clone(),
                },
            ],
            LayoutValidationIssue::UnknownRouteNet { route, net } => vec![
                AuthoringTarget::Route(route.clone()),
                AuthoringTarget::Net(net.clone()),
            ],
            LayoutValidationIssue::UnknownRouteLayer { route, .. } => {
                vec![AuthoringTarget::Route(route.clone())]
            }
            LayoutValidationIssue::Dimension(error) => match error.dimension() {
                LayoutDimension::Via { via, .. } => vec![AuthoringTarget::Via(via.clone())],
                LayoutDimension::ViaStyle { style, .. } => {
                    vec![AuthoringTarget::ViaStyle(style.clone())]
                }
                LayoutDimension::NetClass { class, .. } => {
                    vec![AuthoringTarget::NetClass(class.clone())]
                }
                LayoutDimension::DifferentialPair { pair, .. } => {
                    vec![AuthoringTarget::DifferentialPair(pair.clone())]
                }
                LayoutDimension::LengthTuning { pattern, .. } => {
                    vec![AuthoringTarget::LengthTuningPattern(pattern.clone())]
                }
                LayoutDimension::PhaseTuning { group, .. } => {
                    vec![AuthoringTarget::PhaseTuningGroup(group.clone())]
                }
                // Synthesis has no retained declaration. Only the board is known.
                LayoutDimension::TuningSynthesis { .. }
                | LayoutDimension::LayerThickness { .. } => {
                    vec![AuthoringTarget::Board(self.layout.id.clone())]
                }
            },
            LayoutValidationIssue::RouteGeometry(error) => {
                vec![AuthoringTarget::Route(error.route().clone())]
            }
            LayoutValidationIssue::EmptyRoute(route)
            | LayoutValidationIssue::NonPositiveRouteWidth(route)
            | LayoutValidationIssue::DisconnectedRoute(route)
            | LayoutValidationIssue::InvalidRouteArcWidth(route)
            | LayoutValidationIssue::DuplicateRoute(route) => {
                vec![AuthoringTarget::Route(route.clone())]
            }
            LayoutValidationIssue::UnknownViaNet { via, net } => vec![
                AuthoringTarget::Via(via.clone()),
                AuthoringTarget::Net(net.clone()),
            ],
            LayoutValidationIssue::InvalidVia(via) | LayoutValidationIssue::DuplicateVia(via) => {
                vec![AuthoringTarget::Via(via.clone())]
            }
            LayoutValidationIssue::UnknownZoneNet { zone, net } => vec![
                AuthoringTarget::Zone(zone.clone()),
                AuthoringTarget::Net(net.clone()),
            ],
            LayoutValidationIssue::UnknownZoneLayer { zone, .. } => {
                vec![AuthoringTarget::Zone(zone.clone())]
            }
            LayoutValidationIssue::InvalidZoneBoundary(zone)
            | LayoutValidationIssue::InvalidZonePolicy(zone)
            | LayoutValidationIssue::DuplicateZone(zone) => {
                vec![AuthoringTarget::Zone(zone.clone())]
            }
            LayoutValidationIssue::UnknownKeepoutLayer { keepout, .. }
            | LayoutValidationIssue::InvalidKeepoutBoundary(keepout)
            | LayoutValidationIssue::DuplicateKeepout(keepout) => {
                vec![AuthoringTarget::Keepout(keepout.clone())]
            }
            LayoutValidationIssue::DuplicateViaStyle(style)
            | LayoutValidationIssue::InvalidViaStyle(style) => {
                vec![AuthoringTarget::ViaStyle(style.clone())]
            }
            LayoutValidationIssue::DuplicateNetClass(class)
            | LayoutValidationIssue::NetClassInheritanceCycle(class)
            | LayoutValidationIssue::UndecidedViaDimensions { class, .. }
            | LayoutValidationIssue::InvalidNetClassConstraint(class) => {
                vec![AuthoringTarget::NetClass(class.clone())]
            }
            LayoutValidationIssue::UnknownNetClassParent { class, parent } => vec![
                AuthoringTarget::NetClass(class.clone()),
                AuthoringTarget::NetClass(parent.clone()),
            ],
            LayoutValidationIssue::UnknownNetClassNet { class, net } => vec![
                AuthoringTarget::NetClass(class.clone()),
                AuthoringTarget::Net(net.clone()),
            ],
            LayoutValidationIssue::UnknownNetClassViaStyle { class, style } => vec![
                AuthoringTarget::NetClass(class.clone()),
                AuthoringTarget::ViaStyle(style.clone()),
            ],
            LayoutValidationIssue::NetInMultipleClasses(net) => {
                let mut targets = vec![AuthoringTarget::Net(net.clone())];
                targets.extend(
                    self.layout
                        .rules
                        .net_classes
                        .iter()
                        .filter(|class| class.nets.contains(net))
                        .map(|class| AuthoringTarget::NetClass(class.id.clone())),
                );
                targets
            }
            LayoutValidationIssue::DuplicateDifferentialPair(pair)
            | LayoutValidationIssue::InvalidDifferentialPair(pair) => {
                vec![AuthoringTarget::DifferentialPair(pair.clone())]
            }
            LayoutValidationIssue::DuplicateLengthTuningPattern(pattern)
            | LayoutValidationIssue::InvalidLengthTuningTarget(pattern)
            | LayoutValidationIssue::InvalidLengthTuningPattern(pattern) => {
                vec![AuthoringTarget::LengthTuningPattern(pattern.clone())]
            }
            LayoutValidationIssue::DuplicatePhaseTuningGroup(group)
            | LayoutValidationIssue::InvalidPhaseTuningTarget(group)
            | LayoutValidationIssue::InvalidPhaseTuningGroup(group) => {
                vec![AuthoringTarget::PhaseTuningGroup(group.clone())]
            }
            LayoutValidationIssue::UnknownEscapePolicyNet { net, .. }
            | LayoutValidationIssue::UnknownRouteConstraintRegionNet { net, .. }
            | LayoutValidationIssue::UnknownRouteRuleRegionNet { net, .. } => {
                vec![AuthoringTarget::Net(net.clone())]
            }
            _ => Vec::new(),
        };
        let uses_circuit = matches!(
            issue,
            LayoutValidationIssue::UnknownPlacedInstance(_)
                | LayoutValidationIssue::MissingPlacedPinPad { .. }
                | LayoutValidationIssue::UnknownPlacedPatternPin { .. }
                | LayoutValidationIssue::UnknownRouteNet { .. }
                | LayoutValidationIssue::UnknownViaNet { .. }
                | LayoutValidationIssue::UnknownZoneNet { .. }
                | LayoutValidationIssue::UnknownNetClassNet { .. }
                | LayoutValidationIssue::UnknownEscapePolicyNet { .. }
                | LayoutValidationIssue::UnknownRouteConstraintRegionNet { .. }
                | LayoutValidationIssue::UnknownRouteRuleRegionNet { .. }
        );
        self.collect_diagnostic_sources(
            targets,
            AuthoringTarget::Board(self.layout.id.clone()),
            uses_circuit,
        )
    }

    /// Map drawing failures to authored symbols, definitions, wires and nets.
    /// Include every placement of a failed definition and fall back to the
    /// schematic source when there is no more specific recorded location.
    /// For a wire endpoint use the lookup made by validation. Two findings
    /// with identical public values can have different binding histories.
    fn schematic_issue_sources(
        &self,
        issue: &SchematicValidationIssue,
        origin: Option<&crate::schematic::EndpointOrigin<'_>>,
    ) -> Vec<SourceLocation> {
        let mut targets = match issue {
            SchematicValidationIssue::DuplicateSymbol(symbol)
            | SchematicValidationIssue::UnknownSheetSymbol { symbol, .. }
            | SchematicValidationIssue::SymbolDefinitionModelMismatch(symbol) => {
                vec![AuthoringTarget::Symbol(symbol.clone())]
            }
            SchematicValidationIssue::UnknownSymbolDefinition { symbol, definition }
            | SchematicValidationIssue::UnknownPlacedSymbolUnit {
                symbol, definition, ..
            } => vec![
                AuthoringTarget::Symbol(symbol.clone()),
                AuthoringTarget::SymbolDefinition(definition.clone()),
            ],
            SchematicValidationIssue::UnknownSymbolInstance(instance) => {
                let mut targets = vec![AuthoringTarget::Instance(instance.clone())];
                targets.extend(
                    self.schematic
                        .symbols
                        .iter()
                        .filter(|symbol| &symbol.instance == instance)
                        .map(|symbol| AuthoringTarget::Symbol(symbol.id.clone())),
                );
                targets
            }
            SchematicValidationIssue::UnknownSheetPortPlacement { port, .. }
            | SchematicValidationIssue::DuplicatePortPlacement(port)
            | SchematicValidationIssue::UnknownPortPlacement(port) => {
                vec![AuthoringTarget::Port(port.clone())]
            }
            SchematicValidationIssue::UnknownSheetPortNet { net, .. }
            | SchematicValidationIssue::UnknownLabelNet { net, .. } => {
                vec![AuthoringTarget::Net(net.clone())]
            }
            SchematicValidationIssue::DuplicateSymbolDefinition(definition)
            | SchematicValidationIssue::InvalidSymbolDefinitionName(definition)
            | SchematicValidationIssue::UndecidedSymbolGeometry { definition, .. }
            | SchematicValidationIssue::InvalidSymbolUnitBody { definition, .. }
            | SchematicValidationIssue::InvalidSymbolUnit { definition, .. }
            | SchematicValidationIssue::DuplicateSymbolUnit { definition, .. }
            | SchematicValidationIssue::DuplicateSymbolDefinitionPin { definition, .. }
            | SchematicValidationIssue::UnknownSymbolDefinitionPin { definition, .. }
            | SchematicValidationIssue::InvalidSymbolGraphic { definition, .. }
            | SchematicValidationIssue::UnknownSymbolDefinitionModel { definition, .. } => {
                let mut targets = vec![AuthoringTarget::SymbolDefinition(definition.clone())];
                if let SchematicValidationIssue::UnknownSymbolDefinitionModel { model, .. } = issue
                {
                    targets.push(AuthoringTarget::DeviceModel(model.clone()));
                }
                targets.extend(
                    self.schematic
                        .symbols
                        .iter()
                        .filter(|symbol| &symbol.definition == definition)
                        .map(|symbol| AuthoringTarget::Symbol(symbol.id.clone())),
                );
                targets
            }
            SchematicValidationIssue::UnboundWirePin { wire, .. }
            | SchematicValidationIssue::DuplicateWire(wire)
            | SchematicValidationIssue::UnknownSheetWire { wire, .. }
            | SchematicValidationIssue::UnknownWirePinEndpoint { wire }
            | SchematicValidationIssue::UnknownWirePortEndpoint { wire }
            | SchematicValidationIssue::UnknownWireSheetPortEndpoint { wire }
            | SchematicValidationIssue::WireEndpointSheetMismatch { wire } => {
                vec![AuthoringTarget::Wire(wire.clone())]
            }
            SchematicValidationIssue::UnknownWireNet { wire, net }
            | SchematicValidationIssue::WireEndpointNetMismatch { wire, net } => vec![
                AuthoringTarget::Wire(wire.clone()),
                AuthoringTarget::Net(net.clone()),
            ],
            _ => Vec::new(),
        };
        if let Some(origin) = origin {
            match origin.endpoint {
                SchematicEndpoint::Pin { symbol, pin } => {
                    targets.push(AuthoringTarget::Symbol(symbol.clone()));
                    if let Some(placed) = origin.symbol {
                        targets.push(AuthoringTarget::SymbolDefinition(placed.definition.clone()));
                        if matches!(
                            issue,
                            SchematicValidationIssue::UnboundWirePin { .. }
                                | SchematicValidationIssue::WireEndpointNetMismatch { .. }
                        ) {
                            targets.push(AuthoringTarget::Connection {
                                instance: placed.instance.clone(),
                                pin: pin.clone(),
                            });
                        }
                    }
                }
                SchematicEndpoint::Port(port) => targets.push(AuthoringTarget::Port(port.clone())),
                SchematicEndpoint::SheetPort(_) | SchematicEndpoint::Junction(_) => {}
            }
            if matches!(
                issue,
                SchematicValidationIssue::WireEndpointNetMismatch { .. }
            ) && let Some(net) = origin.net
            {
                targets.push(AuthoringTarget::Net(net.clone()));
            }
        }
        let uses_circuit = matches!(
            issue,
            SchematicValidationIssue::UnknownSymbolDefinitionModel { .. }
                | SchematicValidationIssue::UnknownSymbolDefinitionPin { .. }
                | SchematicValidationIssue::UnknownSymbolInstance(_)
                | SchematicValidationIssue::SymbolDefinitionModelMismatch(_)
                | SchematicValidationIssue::UnknownPortPlacement(_)
                | SchematicValidationIssue::UnknownSheetPortNet { .. }
                | SchematicValidationIssue::UnknownLabelNet { .. }
                | SchematicValidationIssue::UnknownWireNet { .. }
                | SchematicValidationIssue::UnboundWirePin { .. }
                | SchematicValidationIssue::WireEndpointNetMismatch { .. }
        );
        self.collect_diagnostic_sources(
            targets,
            AuthoringTarget::Schematic(self.circuit.id.clone()),
            uses_circuit,
        )
    }

    /// Run structural validators in circuit, schematic and board order and
    /// correlate each issue to distinct call sites. Missing model, pin,
    /// instance and net references can also point to circuit edits made
    /// before a root rename. Each wire endpoint finding follows its own
    /// placement, binding history and resolved net where applicable.
    /// Source lookup retains one borrowed record per endpoint finding and
    /// scans the history for each affected target. This does not solve placement
    /// constraints, construct filled geometry or certify manufacturing readiness.
    pub fn check(&self) -> DesignCheckReport {
        let circuit = self.circuit.validate();
        let mut endpoints = BTreeMap::new();
        let schematic = self
            .schematic
            .validate_tracking_endpoints(&self.circuit, Some(&mut endpoints));
        let layout = self.layout.validate(&self.circuit);
        let diagnostics = circuit
            .issues
            .iter()
            .cloned()
            .map(|issue| DesignDiagnostic {
                sources: self.circuit_issue_sources(&issue),
                issue: DesignValidationIssue::Circuit(issue),
            })
            .chain(
                schematic
                    .issues
                    .iter()
                    .cloned()
                    .enumerate()
                    .map(|(index, issue)| DesignDiagnostic {
                        sources: self.schematic_issue_sources(&issue, endpoints.get(&index)),
                        issue: DesignValidationIssue::Schematic(issue),
                    }),
            )
            .chain(layout.issues.iter().cloned().map(|issue| DesignDiagnostic {
                sources: self.layout_issue_sources(&issue),
                issue: DesignValidationIssue::Layout(issue),
            }))
            .collect();
        DesignCheckReport {
            circuit,
            schematic,
            layout,
            diagnostics,
        }
    }

    /// Finishes only after circuit, schematic, and PCB retained intent validate.
    pub fn finish(self) -> Result<CheckedDesign, DesignBuildError> {
        let report = self.check();
        if !report.is_valid() {
            return Err(DesignBuildError::InvalidDesign(report));
        }
        Ok(CheckedDesign {
            owner: self.owner,
            circuit: self.circuit,
            schematic: self.schematic,
            layout: self.layout,
            source_map: self.source_map,
        })
    }
}
