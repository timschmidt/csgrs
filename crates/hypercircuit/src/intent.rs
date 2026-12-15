//! Language-neutral authored intent retained beside circuit and PCB semantics.
//!
//! Front ends such as CopperTrace elaborate syntax and expressions before
//! constructing HyperCircuit carriers. This module preserves the facts that
//! must survive that lowering for diagnostics, hierarchy, ERC, DRC, analysis,
//! and registry audit without teaching HyperCircuit a source-language parser.

use std::collections::{BTreeMap, BTreeSet};

use hyperreal::Real;

use crate::predicate::RealPredicateExt as _;

use crate::{
    CircuitId, CircuitInstanceId, CircuitLibrary, NetClassId, NetId, PartRef, PinRef, PortId,
    SubcircuitInstanceId,
};

/// One exact position in a source artifact.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub struct SourcePosition {
    /// Zero-based byte offset in the source artifact.
    pub byte: u64,
    /// One-based source line.
    pub line: u32,
    /// One-based source column.
    pub column: u32,
}

impl SourcePosition {
    /// Constructs a source position.
    pub const fn new(byte: u64, line: u32, column: u32) -> Self {
        Self { byte, line, column }
    }

    /// True when line and column coordinates are usable by editors.
    pub const fn is_valid(self) -> bool {
        self.line != 0 && self.column != 0
    }
}

/// Half-open source range associated with authored semantic intent.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub struct SourceSpan {
    /// File path, URI, registry locator, or other source identity.
    pub uri: String,
    /// Inclusive start position.
    pub start: SourcePosition,
    /// Exclusive end position.
    pub end: SourcePosition,
}

impl SourceSpan {
    /// Constructs one source range.
    pub fn new(uri: impl Into<String>, start: SourcePosition, end: SourcePosition) -> Self {
        Self {
            uri: uri.into(),
            start,
            end,
        }
    }

    /// Require a nonblank URI and matching byte and editor order, including
    /// empty spans. Without source text this cannot check actual offsets.
    pub fn is_valid(&self) -> bool {
        !self.uri.trim().is_empty()
            && self.start.is_valid()
            && self.end.is_valid()
            && self.start.byte <= self.end.byte
            && self.start.byte.cmp(&self.end.byte)
                == (self.start.line, self.start.column).cmp(&(self.end.line, self.end.column))
    }
}

/// Stable semantic subject that can be traced back to authored source.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum SemanticTarget {
    /// Whole circuit definition.
    Circuit(
        /// Referenced circuit definition.
        CircuitId,
    ),
    /// Net in one circuit definition.
    Net {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Local electrical connection named by the declaration.
        net: NetId,
    },
    /// Boundary port in one circuit definition.
    Port {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Boundary port addressed in this definition.
        port: PortId,
    },
    /// Component instance in one circuit definition.
    Instance {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Local component instance in the named definition.
        instance: CircuitInstanceId,
    },
    /// Pin on one component instance.
    Pin {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Local component instance in the named definition.
        instance: CircuitInstanceId,
        /// Terminal declared by the selected device model.
        pin: PinRef,
    },
    /// Child-circuit instance in its direct parent definition.
    Subcircuit {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Child instance name in its direct parent.
        instance: SubcircuitInstanceId,
    },
    /// Named PCB net class.
    NetClass(
        /// External class key retained for board-level resolution.
        NetClassId,
    ),
    /// Front-end declaration not represented by a narrower core identity.
    Declaration(
        /// Opaque declaration name provided by the front end.
        String,
    ),
}

/// One source range and optional front-end label for a semantic subject.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SemanticOrigin {
    /// Retained semantic subject.
    pub target: SemanticTarget,
    /// Exact source range.
    pub span: SourceSpan,
    /// Optional declaration/decorator/expression label.
    pub label: Option<String>,
}

/// Physical dimension of one exact elaborated quantity.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum QuantityDimension {
    /// Unitless scalar.
    Dimensionless,
    /// Length.
    Length,
    /// Electric potential.
    Voltage,
    /// Electric current.
    Current,
    /// Resistance.
    Resistance,
    /// Capacitance.
    Capacitance,
    /// Inductance.
    Inductance,
    /// Frequency.
    Frequency,
    /// Time.
    Time,
    /// Power.
    Power,
    /// Front-end or domain extension with a stable nonempty name.
    Custom(
        /// Nonblank name interpreted by the front end.
        String,
    ),
}

/// Exact elaborated value with retained dimension and canonical unit label.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct DimensionedValue {
    /// Exact value expressed in `unit`.
    pub value: Real,
    /// Physical dimension checked by the elaborating front end.
    pub dimension: QuantityDimension,
    /// Canonical unit label, such as `V`, `ohm`, `F`, `Hz`, or `mm`.
    pub unit: String,
}

impl DimensionedValue {
    /// Constructs an exact typed quantity.
    pub fn new(value: Real, dimension: QuantityDimension, unit: impl Into<String>) -> Self {
        Self {
            value,
            dimension,
            unit: unit.into(),
        }
    }

    /// True when extension names and the canonical unit are usable.
    pub fn is_valid(&self) -> bool {
        !self.unit.trim().is_empty()
            && !matches!(&self.dimension, QuantityDimension::Custom(name) if name.trim().is_empty())
    }
}

/// CopperTrace-compatible semantic kind of an electrical net.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum NetKind {
    /// Unrefined electrical node.
    Generic,
    /// Supply rail expected to have exactly one source.
    PowerSupply,
    /// Shared or named return/reference node.
    Ground,
    /// Routed digital logic signal.
    DigitalSignal,
    /// Analog or measurement signal.
    AnalogSignal,
    /// One member of an explicitly declared differential pair.
    DifferentialPairMember,
    /// Versioned front-end/domain extension.
    Extension {
        /// Namespace defining the extension.
        namespace: String,
        /// Stable kind name.
        name: String,
        /// Catalog/schema version.
        version: String,
    },
}

impl NetKind {
    /// Accept built-in entries and require every extension identity field to be nonblank.
    fn is_valid(&self) -> bool {
        !matches!(
            self,
            Self::Extension {
                namespace,
                name,
                version
            } if namespace.trim().is_empty() || name.trim().is_empty() || version.trim().is_empty()
        )
    }
}

/// Hierarchical visibility of one net declaration.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum NetScope {
    /// Net remains local unless connected through a boundary port.
    Local,
    /// Net joins every instantiated declaration carrying the same global key.
    Global(
        /// Nonblank, case-sensitive join key.
        String,
    ),
}

/// Authored semantics attached to one retained circuit net.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct NetIntent {
    /// Circuit definition owning the declaration.
    pub circuit: CircuitId,
    /// Existing local net.
    pub net: NetId,
    /// Refined electrical kind.
    pub kind: NetKind,
    /// Hierarchical visibility.
    pub scope: NetScope,
    /// Optional physical routing/DRC class.
    pub net_class: Option<NetClassId>,
    /// Optional exact nominal electrical value.
    pub nominal_value: Option<DimensionedValue>,
}

/// Declared function used by downstream rule checks. Assignment alone
/// gives no guarantee about gain, bandwidth, component values or suitability.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum FunctionalRole {
    /// Passes lower frequencies while attenuating higher ones.
    LowpassFilter,
    /// Suppresses low frequencies relative to the passband.
    HighpassFilter,
    /// Selects a bounded frequency band.
    BandpassFilter,
    /// Limits interference conducted across a circuit boundary.
    EmiFilter,
    /// Switching power stage intended to step down voltage.
    BuckRegulator,
    /// Linear regulator intended to operate with little voltage headroom.
    LdoRegulator,
    /// Derives a fraction of an input potential relative to a reference.
    VoltageDivider,
    /// Uses a crystal resonance to set an oscillation frequency.
    CrystalOscillator,
    /// Signal conditioning stage built around an operational amplifier.
    OpAmpStage,
    /// Supplies local transient current to reduce supply noise.
    DecouplingCapacitor,
    /// Stores energy to support a supply over load changes.
    BulkCapacitor,
    /// Converts branch current to a measurable voltage drop.
    CurrentSenseResistor,
    /// Biases an otherwise undriven node toward the high rail.
    PullupResistor,
    /// Biases an otherwise undriven node toward the low rail.
    PulldownResistor,
    /// Provides a resistive load intended to limit reflections.
    TerminationResistor,
    /// Versioned role supplied by an extension catalog.
    Extension {
        /// Catalog authority separating independently defined extensions.
        namespace: String,
        /// Local entry in the extension catalog.
        name: String,
        /// Catalog revision that defines the entry semantics.
        version: String,
    },
}

impl FunctionalRole {
    /// Accept built-in entries and require every extension identity field to be nonblank.
    fn is_valid(&self) -> bool {
        !matches!(
            self,
            Self::Extension {
                namespace,
                name,
                version
            } if namespace.trim().is_empty() || name.trim().is_empty() || version.trim().is_empty()
        )
    }
}

/// Semantic object implementing one functional role.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum FunctionalRoleTarget {
    /// Reusable circuit definition.
    Circuit(
        /// Referenced circuit definition.
        CircuitId,
    ),
    /// Component instance within one definition.
    Instance {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Local component instance in the named definition.
        instance: CircuitInstanceId,
    },
    /// Child-circuit instance in its parent definition.
    Subcircuit {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Child instance name in its direct parent.
        instance: SubcircuitInstanceId,
    },
}

/// Net or pin bound to a named function-contract terminal.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum FunctionalBindingTarget {
    /// Existing net in a circuit definition.
    Net {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Local electrical connection named by the declaration.
        net: NetId,
    },
    /// Existing component pin in a circuit definition.
    Pin {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Local component instance in the named definition.
        instance: CircuitInstanceId,
        /// Terminal declared by the selected device model.
        pin: PinRef,
    },
}

/// Translate the exact lowercase endpoint aliases understood by native role checks and retain
/// unrecognized names verbatim.
pub(crate) fn canonical_role_binding(name: &str) -> &str {
    match name {
        "gnd" | "ground" | "ref" => "reference",
        "of" => "target",
        "in" | "vin" | "sig_in" | "line" => "input",
        "out" | "vout" | "sig_out" | "load" => "output",
        other => other,
    }
}

impl FunctionalRoleTarget {
    /// Definition containing the role subject, including the parent of a child instance.
    pub(crate) fn circuit(&self) -> &CircuitId {
        match self {
            Self::Circuit(circuit)
            | Self::Instance { circuit, .. }
            | Self::Subcircuit { circuit, .. } => circuit,
        }
    }
}

impl FunctionalBindingTarget {
    /// Definition in which to look up this terminal, which may differ from the role owner.
    pub(crate) fn circuit(&self) -> &CircuitId {
        match self {
            Self::Net { circuit, .. } | Self::Pin { circuit, .. } => circuit,
        }
    }

    /// Resolve the actual local connection of an admitted terminal. Foreign
    /// references and optional pins without wiring have no local connection.
    pub(crate) fn net_in<'a>(&'a self, definition: &'a crate::Circuit) -> Option<&'a NetId> {
        if self.circuit() != &definition.id {
            return None;
        }
        match self {
            Self::Net { net, .. } => Some(net),
            Self::Pin { instance, pin, .. } => definition
                .instances
                .iter()
                .find(|candidate| candidate.id == *instance)?
                .pins
                .iter()
                .find(|binding| binding.pin == *pin)
                .map(|binding| &binding.net),
        }
    }
}

/// One named interface/analysis binding in a functional-role contract.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub struct FunctionalBinding {
    /// Contract-local terminal name, such as `supply`, `ground`, or `output`.
    pub name: String,
    /// Concrete semantic endpoint.
    pub target: FunctionalBindingTarget,
}

/// Authored role assignment with explicit contract bindings and exact parameters.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct FunctionalRoleAssignment {
    /// Object implementing the role.
    pub target: FunctionalRoleTarget,
    /// Curated or versioned extension role.
    pub role: FunctionalRole,
    /// Explicit role-interface bindings.
    pub bindings: Vec<FunctionalBinding>,
    /// Exact analysis or suitability parameters.
    pub parameters: BTreeMap<String, DimensionedValue>,
}

/// Broad physical/electrical class asserted for a resolved component.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum PartClass {
    /// Part selected for its resistance.
    Resistor,
    /// Part selected for charge storage.
    Capacitor,
    /// Part selected for its inductance.
    Inductor,
    /// Integrated circuit, independent of package and functional role.
    Ic,
    /// Discrete rectifying or clamping device.
    Diode,
    /// Discrete active switching or amplifying device.
    Transistor,
    /// Physical interface to another board or cable.
    Connector,
    /// Resonant element used for frequency selection.
    Crystal,
    /// Versioned class supplied by an extension catalog.
    Extension {
        /// Catalog authority separating independently defined extensions.
        namespace: String,
        /// Local entry in the extension catalog.
        name: String,
        /// Catalog revision that defines the entry semantics.
        version: String,
    },
}

impl PartClass {
    /// Accept built-in entries and require every extension identity field to be nonblank.
    fn is_valid(&self) -> bool {
        !matches!(
            self,
            Self::Extension {
                namespace,
                name,
                version
            } if namespace.trim().is_empty() || name.trim().is_empty() || version.trim().is_empty()
        )
    }
}

/// How an elaborating front end selected a concrete part.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub enum PartSelectionIntent {
    /// Canonical exact registry path such as `CM::LCSC::...`.
    ExactRegistryPath {
        /// Registry authority used during resolution.
        registry: String,
        /// Catalog within that registry.
        catalog: String,
        /// Stable part key within the catalog.
        part_id: String,
    },
    /// Bare typed value resolved under project policy.
    BareValue(
        /// Exact requested quantity with its canonical unit.
        DimensionedValue,
    ),
    /// Deterministic parametric query expression.
    Query {
        /// Original nonblank query, retained without reevaluation.
        expression: String,
        /// Optional quantity used to constrain the search.
        requested: Option<DimensionedValue>,
    },
    /// Named source alias resolved earlier in the same compilation.
    Alias(
        /// Previously resolved source name.
        String,
    ),
}

impl PartSelectionIntent {
    /// Check the shape of the request without consulting a registry or rerunning a query.
    fn is_valid(&self) -> bool {
        match self {
            Self::ExactRegistryPath {
                registry,
                catalog,
                part_id,
            } => {
                !registry.trim().is_empty()
                    && !catalog.trim().is_empty()
                    && !part_id.trim().is_empty()
            }
            Self::BareValue(value) => value.is_valid(),
            Self::Query {
                expression,
                requested,
            } => {
                !expression.trim().is_empty()
                    && requested.as_ref().is_none_or(DimensionedValue::is_valid)
            }
            Self::Alias(alias) => !alias.trim().is_empty(),
        }
    }
}

/// Auditable evidence that one component resolved to a concrete part.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct ResolvedPartEvidence {
    /// Circuit definition containing the component instance.
    pub circuit: CircuitId,
    /// Resolved component instance.
    pub instance: CircuitInstanceId,
    /// Checked broad part class.
    pub class: PartClass,
    /// Authored selection form.
    pub selection: PartSelectionIntent,
    /// Concrete retained external part reference.
    pub resolved: PartRef,
    /// Optional immutable registry/package artifact digest.
    pub artifact_digest: Option<String>,
    /// Deterministic project policy inputs used during resolution.
    pub policy: BTreeMap<String, String>,
    /// Typed resolved attributes used by role suitability checks.
    pub attributes: BTreeMap<String, DimensionedValue>,
}

/// Versioned semantic metadata retained from an elaborating authoring language.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DesignIntent {
    /// Source ranges for declarations, decorators, and expressions.
    pub origins: Vec<SemanticOrigin>,
    /// Refined net kinds, scopes, classes, and values.
    pub nets: Vec<NetIntent>,
    /// Component/subcircuit functional roles and their contracts.
    pub roles: Vec<FunctionalRoleAssignment>,
    /// Concrete part-resolution audit records.
    pub resolved_parts: Vec<ResolvedPartEvidence>,
}

/// Inconsistent or unresolved retained semantic intent.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum DesignIntentIssue {
    /// A source URI is blank or its byte and editor coordinates are inconsistent.
    InvalidSourceSpan(
        /// Zero-based index into the authored origins.
        usize,
    ),
    /// An explicitly supplied label contains no non-whitespace characters.
    InvalidOriginLabel(
        /// Zero-based index into the authored origins.
        usize,
    ),
    /// The named subject cannot be resolved or a declaration label is blank.
    UnknownOriginTarget(
        /// Zero-based index into the authored origins.
        usize,
    ),
    /// Multiple declarations describe the same definition-local net.
    DuplicateNetIntent {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Local electrical connection named by the declaration.
        net: NetId,
    },
    /// A net declaration names a missing circuit.
    UnknownIntentCircuit(
        /// Referenced circuit definition.
        CircuitId,
    ),
    /// The definition exists but does not contain the declared net.
    UnknownIntentNet {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Local electrical connection named by the declaration.
        net: NetId,
    },
    /// A kind extension lacks a namespace, name or version.
    InvalidNetKind {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Local electrical connection named by the declaration.
        net: NetId,
    },
    /// A global join key is empty or whitespace only.
    InvalidGlobalName {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Local electrical connection named by the declaration.
        net: NetId,
    },
    /// A marked reference net was given a non-ground kind.
    GroundKindMismatch {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Local electrical connection named by the declaration.
        net: NetId,
    },
    /// A global declaration disagrees with the first in metadata or proved value.
    ConflictingGlobalNet(
        /// Global key with incompatible declarations.
        String,
    ),
    /// Strict comparison could not prove or refute equal nominal values.
    IndeterminateGlobalValue(
        /// Global key requiring a numerical decision.
        String,
    ),
    /// A nominal quantity lacks a usable unit or custom dimension label.
    InvalidNominalValue {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Local electrical connection named by the declaration.
        net: NetId,
    },
    /// Several roles claim the same semantic object.
    DuplicateRoleTarget(
        /// Subject of the role assignment.
        FunctionalRoleTarget,
    ),
    /// A role extension has a blank identity field.
    InvalidFunctionalRole(
        /// Subject of the role assignment.
        FunctionalRoleTarget,
    ),
    /// An assigned role has an unnamed terminal.
    InvalidFunctionalBindingName {
        /// Role assignment that owns the terminal or parameter.
        target: FunctionalRoleTarget,
        /// Authored name of the offending role terminal.
        name: String,
    },
    /// Two terminals share a name within one role assignment.
    DuplicateFunctionalBinding {
        /// Role assignment that owns the terminal or parameter.
        target: FunctionalRoleTarget,
        /// Authored name of the offending role terminal.
        name: String,
    },
    /// The circuit or direct instance assigned this role is missing.
    UnknownFunctionalTarget(
        /// Subject of the role assignment.
        FunctionalRoleTarget,
    ),
    /// A named terminal refers to an absent net or model pin.
    UnknownFunctionalBinding {
        /// Role assignment that owns the terminal or parameter.
        target: FunctionalRoleTarget,
        /// Terminal name whose semantic endpoint failed to resolve.
        binding: String,
    },
    /// A parameter name or its dimensioned value has invalid metadata.
    InvalidRoleParameter {
        /// Role assignment that owns the terminal or parameter.
        target: FunctionalRoleTarget,
        /// Parameter name retained for diagnosis.
        parameter: String,
    },
    /// Multiple resolution records claim one instance.
    DuplicateResolvedPart {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Local component instance in the named definition.
        instance: CircuitInstanceId,
    },
    /// Resolution evidence names an absent circuit or instance.
    UnknownResolvedPartInstance {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Local component instance in the named definition.
        instance: CircuitInstanceId,
    },
    /// The instance lacks a part or its retained reference differs from the resolution.
    ResolvedPartMismatch {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Local component instance in the named definition.
        instance: CircuitInstanceId,
    },
    /// A part-class extension has an incomplete identity.
    InvalidPartClass {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Local component instance in the named definition.
        instance: CircuitInstanceId,
    },
    /// Registry, query, alias or requested-value metadata is incomplete.
    InvalidPartSelection {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Local component instance in the named definition.
        instance: CircuitInstanceId,
    },
    /// An explicitly supplied artifact digest is blank.
    InvalidPartDigest {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Local component instance in the named definition.
        instance: CircuitInstanceId,
    },
    /// A policy key or its value is blank.
    InvalidPartPolicy {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Local component instance in the named definition.
        instance: CircuitInstanceId,
        /// Offending policy entry key.
        key: String,
    },
    /// An attribute name is blank or its quantity has invalid metadata.
    InvalidPartAttribute {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Local component instance in the named definition.
        instance: CircuitInstanceId,
        /// Offending attribute name.
        attribute: String,
    },
}

/// Deterministic validation result for retained semantic intent.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DesignIntentValidationReport {
    /// Findings in origin, net, global, role and part validation order.
    pub issues: Vec<DesignIntentIssue>,
}

impl DesignIntentValidationReport {
    /// True when all retained references and metadata passed, including global comparisons.
    pub fn is_valid(&self) -> bool {
        self.issues.is_empty()
    }
}

impl DesignIntent {
    /// Check references and metadata in every definition, including unused ones.
    /// Validate the library separately for unique circuit identities and wiring.
    /// Matching global metadata requires strict scalar agreement in canonical units.
    /// This does not verify artifact contents or certify the behavior of assigned roles.
    pub fn validate(&self, library: &CircuitLibrary) -> DesignIntentValidationReport {
        let circuits = library
            .circuits
            .iter()
            .map(|circuit| (circuit.id.clone(), circuit))
            .collect::<BTreeMap<_, _>>();
        let mut issues = Vec::new();

        for (index, origin) in self.origins.iter().enumerate() {
            if !origin.span.is_valid() {
                issues.push(DesignIntentIssue::InvalidSourceSpan(index));
            }
            if origin
                .label
                .as_ref()
                .is_some_and(|label| label.trim().is_empty())
            {
                issues.push(DesignIntentIssue::InvalidOriginLabel(index));
            }
            if !semantic_target_exists(&origin.target, &circuits) {
                issues.push(DesignIntentIssue::UnknownOriginTarget(index));
            }
        }

        let mut net_targets = BTreeSet::new();
        for intent in &self.nets {
            if !net_targets.insert((intent.circuit.clone(), intent.net.clone())) {
                issues.push(DesignIntentIssue::DuplicateNetIntent {
                    circuit: intent.circuit.clone(),
                    net: intent.net.clone(),
                });
            }
            let Some(circuit) = circuits.get(&intent.circuit).copied() else {
                issues.push(DesignIntentIssue::UnknownIntentCircuit(
                    intent.circuit.clone(),
                ));
                continue;
            };
            let Some(net) = circuit.nets.iter().find(|net| net.id == intent.net) else {
                issues.push(DesignIntentIssue::UnknownIntentNet {
                    circuit: intent.circuit.clone(),
                    net: intent.net.clone(),
                });
                continue;
            };
            if !intent.kind.is_valid() {
                issues.push(DesignIntentIssue::InvalidNetKind {
                    circuit: intent.circuit.clone(),
                    net: intent.net.clone(),
                });
            }
            if matches!(&intent.scope, NetScope::Global(name) if name.trim().is_empty()) {
                issues.push(DesignIntentIssue::InvalidGlobalName {
                    circuit: intent.circuit.clone(),
                    net: intent.net.clone(),
                });
            }
            if net.is_ground && intent.kind != NetKind::Ground {
                issues.push(DesignIntentIssue::GroundKindMismatch {
                    circuit: intent.circuit.clone(),
                    net: intent.net.clone(),
                });
            }
            if intent
                .nominal_value
                .as_ref()
                .is_some_and(|value| !value.is_valid())
            {
                issues.push(DesignIntentIssue::InvalidNominalValue {
                    circuit: intent.circuit.clone(),
                    net: intent.net.clone(),
                });
            }
        }
        let mut globals = BTreeMap::<&str, &NetIntent>::new();
        for intent in &self.nets {
            let NetScope::Global(key) = &intent.scope else {
                continue;
            };
            if let Some(first) = globals.get(key.as_str()) {
                match global_agreement(first, intent) {
                    Some(true) => {}
                    Some(false) => {
                        issues.push(DesignIntentIssue::ConflictingGlobalNet(key.clone()))
                    }
                    None => issues.push(DesignIntentIssue::IndeterminateGlobalValue(key.clone())),
                }
            } else {
                globals.insert(key, intent);
            }
        }

        let mut role_targets = BTreeSet::new();
        for assignment in &self.roles {
            if !role_targets.insert(assignment.target.clone()) {
                issues.push(DesignIntentIssue::DuplicateRoleTarget(
                    assignment.target.clone(),
                ));
            }
            if !assignment.role.is_valid() {
                issues.push(DesignIntentIssue::InvalidFunctionalRole(
                    assignment.target.clone(),
                ));
            }
            if !functional_target_exists(&assignment.target, &circuits) {
                issues.push(DesignIntentIssue::UnknownFunctionalTarget(
                    assignment.target.clone(),
                ));
            }
            let mut names = BTreeSet::new();
            for binding in &assignment.bindings {
                if binding.name.trim().is_empty() {
                    issues.push(DesignIntentIssue::InvalidFunctionalBindingName {
                        target: assignment.target.clone(),
                        name: binding.name.clone(),
                    });
                }
                if !names.insert(binding.name.clone()) {
                    issues.push(DesignIntentIssue::DuplicateFunctionalBinding {
                        target: assignment.target.clone(),
                        name: binding.name.clone(),
                    });
                }
                if !functional_binding_exists(&binding.target, &circuits) {
                    issues.push(DesignIntentIssue::UnknownFunctionalBinding {
                        target: assignment.target.clone(),
                        binding: binding.name.clone(),
                    });
                }
            }
            for (parameter, value) in &assignment.parameters {
                if parameter.trim().is_empty() || !value.is_valid() {
                    issues.push(DesignIntentIssue::InvalidRoleParameter {
                        target: assignment.target.clone(),
                        parameter: parameter.clone(),
                    });
                }
            }
        }

        let mut resolved_targets = BTreeSet::new();
        for evidence in &self.resolved_parts {
            if !resolved_targets.insert((evidence.circuit.clone(), evidence.instance.clone())) {
                issues.push(DesignIntentIssue::DuplicateResolvedPart {
                    circuit: evidence.circuit.clone(),
                    instance: evidence.instance.clone(),
                });
            }
            let instance = circuits.get(&evidence.circuit).and_then(|circuit| {
                circuit
                    .instances
                    .iter()
                    .find(|instance| instance.id == evidence.instance)
            });
            let Some(instance) = instance else {
                issues.push(DesignIntentIssue::UnknownResolvedPartInstance {
                    circuit: evidence.circuit.clone(),
                    instance: evidence.instance.clone(),
                });
                continue;
            };
            if instance.part.as_ref() != Some(&evidence.resolved) {
                issues.push(DesignIntentIssue::ResolvedPartMismatch {
                    circuit: evidence.circuit.clone(),
                    instance: evidence.instance.clone(),
                });
            }
            if !evidence.class.is_valid() {
                issues.push(DesignIntentIssue::InvalidPartClass {
                    circuit: evidence.circuit.clone(),
                    instance: evidence.instance.clone(),
                });
            }
            if !evidence.selection.is_valid() {
                issues.push(DesignIntentIssue::InvalidPartSelection {
                    circuit: evidence.circuit.clone(),
                    instance: evidence.instance.clone(),
                });
            }
            if evidence
                .artifact_digest
                .as_ref()
                .is_some_and(|digest| digest.trim().is_empty())
            {
                issues.push(DesignIntentIssue::InvalidPartDigest {
                    circuit: evidence.circuit.clone(),
                    instance: evidence.instance.clone(),
                });
            }
            for (key, value) in &evidence.policy {
                if key.trim().is_empty() || value.trim().is_empty() {
                    issues.push(DesignIntentIssue::InvalidPartPolicy {
                        circuit: evidence.circuit.clone(),
                        instance: evidence.instance.clone(),
                        key: key.clone(),
                    });
                }
            }
            for (attribute, value) in &evidence.attributes {
                if attribute.trim().is_empty() || !value.is_valid() {
                    issues.push(DesignIntentIssue::InvalidPartAttribute {
                        circuit: evidence.circuit.clone(),
                        instance: evidence.instance.clone(),
                        attribute: attribute.clone(),
                    });
                }
            }
        }

        DesignIntentValidationReport { issues }
    }
}

/// Compare canonical metadata before asking the strict kernel about scalar
/// equality. Different canonical units never trigger an implicit conversion.
fn global_agreement(first: &NetIntent, next: &NetIntent) -> Option<bool> {
    if first.kind != next.kind || first.net_class != next.net_class {
        return Some(false);
    }
    match (&first.nominal_value, &next.nominal_value) {
        (None, None) => Some(true),
        (Some(a), Some(b)) if a.dimension == b.dimension && a.unit == b.unit => {
            a.value.predicate_eq(&b.value)
        }
        _ => Some(false),
    }
}

/// Resolve graph subjects locally. Net classes are external and opaque
/// declaration labels only need a nonblank spelling.
fn semantic_target_exists(
    target: &SemanticTarget,
    circuits: &BTreeMap<CircuitId, &crate::Circuit>,
) -> bool {
    match target {
        SemanticTarget::Circuit(circuit) => circuits.contains_key(circuit),
        SemanticTarget::Net { circuit, net } => circuits
            .get(circuit)
            .is_some_and(|circuit| circuit.nets.iter().any(|candidate| candidate.id == *net)),
        SemanticTarget::Port { circuit, port } => circuits
            .get(circuit)
            .is_some_and(|circuit| circuit.ports.iter().any(|candidate| candidate.id == *port)),
        SemanticTarget::Instance { circuit, instance } => {
            circuits.get(circuit).is_some_and(|circuit| {
                circuit
                    .instances
                    .iter()
                    .any(|candidate| candidate.id == *instance)
            })
        }
        SemanticTarget::Pin {
            circuit,
            instance,
            pin,
        } => pin_exists(circuits, circuit, instance, pin),
        SemanticTarget::Subcircuit { circuit, instance } => {
            circuits.get(circuit).is_some_and(|circuit| {
                circuit
                    .subcircuits
                    .iter()
                    .any(|candidate| candidate.id == *instance)
            })
        }
        SemanticTarget::NetClass(_) => true,
        SemanticTarget::Declaration(name) => !name.trim().is_empty(),
    }
}

/// Require an existing definition or a direct instance of the claimed kind.
fn functional_target_exists(
    target: &FunctionalRoleTarget,
    circuits: &BTreeMap<CircuitId, &crate::Circuit>,
) -> bool {
    match target {
        FunctionalRoleTarget::Circuit(circuit) => circuits.contains_key(circuit),
        FunctionalRoleTarget::Instance { circuit, instance } => circuits
            .get(circuit)
            .is_some_and(|circuit| circuit.instances.iter().any(|item| item.id == *instance)),
        FunctionalRoleTarget::Subcircuit { circuit, instance } => circuits
            .get(circuit)
            .is_some_and(|circuit| circuit.subcircuits.iter().any(|item| item.id == *instance)),
    }
}

/// Resolve one named role input in its own definition, which can differ from the role target.
fn functional_binding_exists(
    target: &FunctionalBindingTarget,
    circuits: &BTreeMap<CircuitId, &crate::Circuit>,
) -> bool {
    match target {
        FunctionalBindingTarget::Net { circuit, net } => circuits
            .get(circuit)
            .is_some_and(|circuit| circuit.nets.iter().any(|item| item.id == *net)),
        FunctionalBindingTarget::Pin {
            circuit,
            instance,
            pin,
        } => pin_exists(circuits, circuit, instance, pin),
    }
}

/// Resolve through the selected model, including optional pins without a net.
fn pin_exists(
    circuits: &BTreeMap<CircuitId, &crate::Circuit>,
    circuit: &CircuitId,
    instance: &CircuitInstanceId,
    pin: &PinRef,
) -> bool {
    circuits.get(circuit).is_some_and(|circuit| {
        let Some(instance) = circuit.instances.iter().find(|item| item.id == *instance) else {
            return false;
        };
        let Some(model) = circuit
            .device_models
            .iter()
            .find(|model| model.id == instance.model)
        else {
            return false;
        };
        model.pins.iter().any(|item| item.pin == *pin)
    })
}
