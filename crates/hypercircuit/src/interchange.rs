//! Checked native JSON for circuits, authored intent, schematics and board geometry.
//!
//! Use [`SemanticDocument::from_json_migrating`] to retain the schema upgrade
//! report. The loader rejects duplicate object keys before applying migrations.
//! Exact points retain Hyperreal values. Lines and directed arcs must pass
//! Hyperpath construction again under the strict circuit policy. Decoding a
//! cubic retains its controls without proving regularity. Structural validation
//! alone cannot certify the filled board, electrical behavior or fabrication.
//!
//! Serde traits describe the current wire shape. Direct Serde calls bypass the
//! document gates. Use [`SemanticDocument::to_json_pretty`] for checked output.
//! Loading buffers a JSON tree and validation can clone the circuit library.
//! Neither entry point imposes a total work or memory budget.

pub(crate) mod json;

use std::collections::BTreeMap;
use std::fmt::{Display, Formatter};

use hyperlattice::Point2;
use hyperpath::{ArcDirection, CubicBezier, ExplicitCircularArc, LinePathSegment, TraceLayer};
use hyperreal::Real;
use serde::{Deserialize, Serialize};

use crate::{
    BoardContour, BoardContourSegment, Circuit, CircuitEventAgenda, CircuitEventRequest,
    CircuitLibrary, DesignForTestIntent, DesignIntent, DesignRevision, PanelDefinition, PcbLayout,
    PcbRouteSegment, SchematicLayout, SchematicPresentation, SignalBundleLibrary,
    TransientRunPolicy,
};

/// Stable schema family emitted by this crate.
pub const SEMANTIC_SCHEMA: &str = "org.hypercircuit.semantic";

/// Latest schema version understood by this crate.
pub const SEMANTIC_SCHEMA_VERSION: u32 = 30;

/// Oldest schema revision upgraded by the built-in additive migrations.
pub const SEMANTIC_SCHEMA_MIN_MIGRATABLE_VERSION: u32 = 8;

/// One additive semantic-schema capability introduced after version 8.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SemanticMigrationStep {
    /// Version 9 added module parameters and per-subcircuit overrides.
    ModuleParameters,
    /// Version 10 added constraint regions, escape policies, and length tuning.
    AdvancedRoutingIntent,
    /// Version 11 added nonlinear diode device models.
    DiodeModels,
    /// Version 12 added named via constructions and net-class selection.
    ViaStyles,
    /// Version 13 added cycle-safe net-class inheritance.
    NetClassInheritance,
    /// Version 14 added regional width and clearance overrides.
    RegionalRouteRules,
    /// Version 15 promoted polygon point rings into exact mixed-curve board contours.
    MixedCurveBoardContours,
    /// Version 16 added exact periodic pulse-source timing.
    PeriodicSourceWaveforms,
    /// Version 17 added exact sine and exponential source parameters.
    AnalyticSourceWaveforms,
    /// Version 18 added executable MOSFET polarity and D/G/S terminal roles.
    MosfetModels,
    /// Version 19 separated preferred routing width from enforced minimum width.
    PreferredTraceWidths,
    /// Version 20 separated reusable multipart symbol definitions from placements.
    ReusableSchematicSymbols,
    /// Version 21 made external package-model format and transform explicit.
    ExternalPcb3dModels,
    /// Version 22 separated package models from optional fallback body envelopes.
    IndependentPcb3dModels,
    /// Version 23 retained exact footprint-local pad rotation.
    PadLocalRotations,
    /// Version 24 made differential-pair target impedance explicit on the pair.
    DifferentialPairImpedance,
    /// Version 25 added atomic phase-tuning groups over retained patterns.
    PhaseTuningGroups,
    /// Version 26 added bounded reduced-width/spacing differential-pair fanout.
    DifferentialPairNeckdown,
    /// Version 27 added signal-bundle contracts and exact authored event traces.
    MixedSignalWorkflow,
    /// Version 28 added typed ports/bundle members, full hierarchy retention,
    /// simulation-run configuration, and schematic presentation metadata.
    NativeInterfaceParity,
    /// Version 29 retained language-neutral source spans, net semantics,
    /// functional roles, typed values, and concrete part-resolution evidence.
    AuthoredDesignIntent,
    /// Version 30 added typed panel and design-for-test manufacturing intent.
    ManufacturingIntent,
}

/// Evidence describing an automatic semantic JSON upgrade.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SemanticMigrationReport {
    /// Schema revision present in the input JSON.
    pub from_version: u32,
    /// Current schema revision assigned to the decoded document.
    pub to_version: u32,
    /// Additive capability boundaries crossed in ascending order.
    pub steps: Vec<SemanticMigrationStep>,
}

/// A versioned semantic design document.
///
/// Logical connectivity remains authoritative in [`Circuit`]. The optional
/// schematic records how that topology is presented and is validated against
/// the circuit whenever a document crosses the interchange boundary.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SemanticDocument {
    /// Schema family discriminator.
    pub schema: String,
    /// Exact schema revision.
    pub version: u32,
    /// Optimistic-concurrency revision for retained editor deltas.
    #[serde(default)]
    pub design_revision: DesignRevision,
    /// Authoritative circuit graph and simulation intent.
    pub circuit: Circuit,
    /// Additional definitions validated even when unreachable from the root.
    #[serde(default)]
    pub circuit_definitions: Vec<Circuit>,
    /// Optional nominal signal-bundle and directional modport contracts.
    #[serde(default)]
    pub signal_bundles: SignalBundleLibrary,
    /// Language-neutral authored semantics preserved across front-end lowering.
    #[serde(default)]
    pub design_intent: DesignIntent,
    /// Release-facing test requirements, access, and coverage claims.
    #[serde(default)]
    pub test_intent: DesignForTestIntent,
    /// Optional typed manufacturing panel definition.
    #[serde(default)]
    pub panel: Option<PanelDefinition>,
    /// Preordered exact authored circuit-event trace.
    #[serde(default)]
    pub event_trace: Vec<CircuitEventRequest>,
    /// Optional exact design-level transient run configuration.
    #[serde(default)]
    pub transient_run: Option<TransientRunPolicy>,
    /// Optional circuit-bound schematic presentation.
    pub schematic: Option<SchematicLayout>,
    /// Canvas and per-wire presentation intent layered over the schematic.
    #[serde(default)]
    pub schematic_presentation: SchematicPresentation,
    /// Optional circuit-bound PCB intent.
    pub pcb: Option<PcbLayout>,
}

/// Failure to construct, encode, or decode a semantic design document.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SemanticInterchangeError {
    /// Syntax, duplicate keys, migration conflicts, scalar or primitive decoding failures.
    Json(
        /// Decoder message, with position when the parser supplies one.
        String,
    ),
    /// The document belongs to another schema family or revision.
    UnsupportedSchema {
        /// Authored schema family.
        schema: String,
        /// Revision refused for this operation.
        version: u32,
    },
    /// The retained circuit graph failed structural validation.
    InvalidCircuit {
        /// All findings from the refusing stage, in validation order.
        issues: Vec<crate::CircuitValidationIssue>,
    },
    /// The retained reusable circuit hierarchy failed cross-definition validation.
    InvalidCircuitLibrary {
        /// All findings from the refusing stage, in validation order.
        issues: Vec<crate::CircuitLibraryValidationIssue>,
    },
    /// Schematic endpoints or nets disagree with the retained circuit.
    InvalidSchematic {
        /// All findings from the refusing stage, in validation order.
        issues: Vec<crate::SchematicValidationIssue>,
    },
    /// PCB identities, references, or structural intent are inconsistent.
    InvalidPcb {
        /// All findings from the refusing stage, in validation order.
        issues: Vec<crate::LayoutValidationIssue>,
    },
    /// A route or board arc consumed a terminal decision that native JSON
    /// cannot carry. Reconstruct with certified incidence before saving.
    UncertifiedArc {
        /// JSON pointer to the affected segment in the document.
        path: String,
        /// Original start incidence, end incidence and chord order, respectively.
        receipts: Box<[hyperlimit::PredicateOutcome<std::cmp::Ordering>; 3]>,
    },
    /// Signal-bundle definitions or endpoint mappings are inconsistent.
    InvalidSignalBundles {
        /// All findings from the refusing stage, in validation order.
        issues: Vec<crate::SignalBundleValidationIssue>,
    },
    /// Authored source/net/role/part intent is invalid or stale.
    InvalidDesignIntent {
        /// All findings from the refusing stage, in validation order.
        issues: Vec<crate::DesignIntentIssue>,
    },
    /// Design-for-test intent is structurally inconsistent.
    InvalidTestIntent {
        /// All findings from the refusing stage, in validation order.
        issues: Vec<crate::TestIntentIssue>,
    },
    /// Panel intent is structurally or geometrically inconsistent.
    InvalidPanel {
        /// Findings in validation order, including a missing board reference when applicable.
        issues: Vec<crate::PanelIssue>,
    },
    /// Authored event trace ordering, payload, or addresses are inconsistent.
    InvalidEventTrace {
        /// Zero-based request index and local or hierarchical address failure.
        issues: Vec<(usize, crate::CircuitEventValidationIssue)>,
        /// First scheduling error, also available through [`std::error::Error::source`].
        agenda: Option<crate::CircuitEventAgendaError>,
    },
    /// Exact transient-run bounds or adaptation controls are invalid.
    InvalidTransientRun,
    /// The strict policy could not decide a required time or step inequality.
    IndeterminateTransientRun,
    /// Canvas or per-wire presentation metadata is invalid.
    InvalidSchematicPresentation {
        /// All findings from the refusing stage, in validation order.
        issues: Vec<crate::SchematicPresentationIssue>,
    },
}

impl Display for SemanticInterchangeError {
    /// Name the refusing stage and surface its first finding to text-only callers.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        /// Avoid dumping an entire validation report into the CLI message.
        fn findings<T: std::fmt::Debug>(
            f: &mut Formatter<'_>,
            stage: &str,
            issues: &[T],
        ) -> std::fmt::Result {
            write!(f, "semantic {stage}: {} validation issue(s)", issues.len())?;
            if let Some(first) = issues.first() {
                write!(f, ": {first:?}")?;
            }
            Ok(())
        }
        match self {
            Self::Json(message) => write!(formatter, "semantic JSON error: {message}"),
            Self::UnsupportedSchema { schema, version } => {
                write!(formatter, "unsupported semantic schema {schema}@{version}")
            }
            Self::InvalidCircuit { issues } => findings(formatter, "circuit", issues),
            Self::InvalidCircuitLibrary { issues } => {
                findings(formatter, "circuit hierarchy", issues)
            }
            Self::InvalidSchematic { issues } => findings(formatter, "schematic", issues),
            Self::UncertifiedArc { path, .. } => write!(
                formatter,
                "uncertified circular arc at {path} cannot be saved as exact"
            ),
            Self::InvalidPcb { issues } => findings(formatter, "PCB", issues),
            Self::InvalidSignalBundles { issues } => findings(formatter, "signal bundles", issues),
            Self::InvalidDesignIntent { issues } => findings(formatter, "authored intent", issues),
            Self::InvalidTestIntent { issues } => findings(formatter, "test intent", issues),
            Self::InvalidPanel { issues } => {
                write!(
                    formatter,
                    "semantic panel has {} validation issue(s)",
                    issues.len()
                )?;
                if let Some(first) = issues.first() {
                    write!(formatter, ": {first}")?;
                }
                Ok(())
            }
            Self::InvalidEventTrace { issues, agenda } => {
                findings(formatter, "event trace addresses", issues)?;
                if let Some(error) = agenda {
                    write!(formatter, ", scheduling failed: {error}")?;
                }
                Ok(())
            }
            Self::InvalidTransientRun => {
                formatter.write_str("semantic transient run configuration is invalid")
            }
            Self::IndeterminateTransientRun => {
                formatter.write_str("semantic transient run policy ordering is indeterminate")
            }
            Self::InvalidSchematicPresentation { issues } => {
                findings(formatter, "schematic presentation", issues)
            }
        }
    }
}

impl std::error::Error for SemanticInterchangeError {
    /// Expose the agenda error or first panel error. Other findings are typed data.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::InvalidPanel { issues } => {
                issues.first().map(|issue| issue as &dyn std::error::Error)
            }
            Self::InvalidEventTrace {
                agenda: Some(error),
                ..
            } => Some(error),
            _ => None,
        }
    }
}

impl SemanticDocument {
    /// Constructs and validates the current schema revision.
    pub fn new(
        circuit: Circuit,
        schematic: Option<SchematicLayout>,
    ) -> Result<Self, SemanticInterchangeError> {
        let document = Self {
            schema: SEMANTIC_SCHEMA.to_owned(),
            version: SEMANTIC_SCHEMA_VERSION,
            design_revision: DesignRevision::default(),
            circuit,
            circuit_definitions: Vec::new(),
            signal_bundles: SignalBundleLibrary::default(),
            design_intent: DesignIntent::default(),
            test_intent: DesignForTestIntent::default(),
            panel: None,
            event_trace: Vec::new(),
            transient_run: None,
            schematic,
            schematic_presentation: SchematicPresentation::default(),
            pcb: None,
        };
        document.validate()?;
        Ok(document)
    }

    /// Attaches and validates retained PCB intent against the circuit graph.
    pub fn with_pcb(mut self, pcb: PcbLayout) -> Result<Self, SemanticInterchangeError> {
        self.pcb = Some(pcb);
        self.validate()?;
        Ok(self)
    }

    /// Attaches and validates directional signal-bundle contracts.
    pub fn with_signal_bundles(
        mut self,
        signal_bundles: SignalBundleLibrary,
    ) -> Result<Self, SemanticInterchangeError> {
        self.signal_bundles = signal_bundles;
        self.validate()?;
        Ok(self)
    }

    /// Attaches language-neutral source, net, role, and part-resolution intent.
    pub fn with_design_intent(
        mut self,
        design_intent: DesignIntent,
    ) -> Result<Self, SemanticInterchangeError> {
        self.design_intent = design_intent;
        self.validate()?;
        Ok(self)
    }

    /// Attaches and validates retained design-for-test intent.
    pub fn with_test_intent(
        mut self,
        test_intent: DesignForTestIntent,
    ) -> Result<Self, SemanticInterchangeError> {
        self.test_intent = test_intent;
        self.validate()?;
        Ok(self)
    }

    /// Attaches and validates a typed manufacturing panel.
    pub fn with_panel(mut self, panel: PanelDefinition) -> Result<Self, SemanticInterchangeError> {
        self.panel = Some(panel);
        self.validate()?;
        Ok(self)
    }

    /// Replaces the retained root and reusable child-circuit definitions.
    pub fn with_circuit_library(
        mut self,
        library: CircuitLibrary,
    ) -> Result<Self, SemanticInterchangeError> {
        let report = library.validate();
        if !report.is_valid() {
            return Err(SemanticInterchangeError::InvalidCircuitLibrary {
                issues: report.issues,
            });
        }
        let root = library
            .circuits
            .iter()
            .find(|circuit| circuit.id == library.root)
            .expect("validated circuit library contains its root")
            .clone();
        self.circuit = root;
        self.circuit_definitions = library
            .circuits
            .into_iter()
            .filter(|circuit| circuit.id != library.root)
            .collect();
        self.validate()?;
        Ok(self)
    }

    /// Returns the complete retained hierarchy as a reusable circuit library.
    pub fn circuit_library(&self) -> CircuitLibrary {
        let mut circuits = Vec::with_capacity(1 + self.circuit_definitions.len());
        circuits.push(self.circuit.clone());
        circuits.extend(self.circuit_definitions.clone());
        CircuitLibrary {
            root: self.circuit.id.clone(),
            circuits,
        }
    }

    /// Attaches an exact bounded transient-run configuration.
    pub fn with_transient_run(
        mut self,
        transient_run: TransientRunPolicy,
    ) -> Result<Self, SemanticInterchangeError> {
        self.transient_run = Some(transient_run);
        self.validate()?;
        Ok(self)
    }

    /// Attaches canvas and per-wire presentation intent.
    pub fn with_schematic_presentation(
        mut self,
        presentation: SchematicPresentation,
    ) -> Result<Self, SemanticInterchangeError> {
        self.schematic_presentation = presentation;
        self.validate()?;
        Ok(self)
    }

    /// Attaches a preordered exact authored event trace.
    pub fn with_event_trace(
        mut self,
        event_trace: Vec<CircuitEventRequest>,
    ) -> Result<Self, SemanticInterchangeError> {
        self.event_trace = event_trace;
        self.validate()?;
        Ok(self)
    }

    /// Decodes JSON, migrates supported older revisions, and validates the result.
    pub fn from_json(json: &str) -> Result<Self, SemanticInterchangeError> {
        Self::from_json_migrating(json).map(|(document, _)| document)
    }

    /// Decodes JSON and reports every additive schema boundary crossed.
    pub fn from_json_migrating(
        json: &str,
    ) -> Result<(Self, SemanticMigrationReport), SemanticInterchangeError> {
        let value =
            json::parse(json).map_err(|error| SemanticInterchangeError::Json(error.to_string()))?;
        Self::decode_value(value)
    }

    /// Upgrade a parsed document, including a document taken from an editor
    /// history. The containing parser has already checked all object keys.
    pub(crate) fn decode_value(
        mut value: serde_json::Value,
    ) -> Result<(Self, SemanticMigrationReport), SemanticInterchangeError> {
        let schema = value
            .get("schema")
            .and_then(serde_json::Value::as_str)
            .ok_or_else(|| {
                SemanticInterchangeError::Json(
                    "semantic document schema must be a string".to_owned(),
                )
            })?
            .to_owned();
        let version = value
            .get("version")
            .and_then(serde_json::Value::as_u64)
            .and_then(|version| u32::try_from(version).ok())
            .ok_or_else(|| {
                SemanticInterchangeError::Json(
                    "semantic document version must be an unsigned 32-bit integer".to_owned(),
                )
            })?;
        if schema != SEMANTIC_SCHEMA
            || !(SEMANTIC_SCHEMA_MIN_MIGRATABLE_VERSION..=SEMANTIC_SCHEMA_VERSION)
                .contains(&version)
        {
            return Err(SemanticInterchangeError::UnsupportedSchema { schema, version });
        }

        let mut steps = Vec::new();
        if version < 9 {
            steps.push(SemanticMigrationStep::ModuleParameters);
        }
        if version < 10 {
            steps.push(SemanticMigrationStep::AdvancedRoutingIntent);
        }
        if version < 11 {
            steps.push(SemanticMigrationStep::DiodeModels);
        }
        if version < 12 {
            steps.push(SemanticMigrationStep::ViaStyles);
        }
        if version < 13 {
            steps.push(SemanticMigrationStep::NetClassInheritance);
        }
        if version < 14 {
            steps.push(SemanticMigrationStep::RegionalRouteRules);
        }
        if version < 15 {
            migrate_board_contours(&mut value)?;
            steps.push(SemanticMigrationStep::MixedCurveBoardContours);
        }
        if version < 16 {
            steps.push(SemanticMigrationStep::PeriodicSourceWaveforms);
        }
        if version < 17 {
            steps.push(SemanticMigrationStep::AnalyticSourceWaveforms);
        }
        if version < 18 {
            steps.push(SemanticMigrationStep::MosfetModels);
        }
        if version < 19 {
            steps.push(SemanticMigrationStep::PreferredTraceWidths);
        }
        if version < 20 {
            migrate_reusable_schematic_symbols(&mut value)?;
            steps.push(SemanticMigrationStep::ReusableSchematicSymbols);
        }
        if version < 21 {
            migrate_external_pcb_3d_models(&mut value)?;
            steps.push(SemanticMigrationStep::ExternalPcb3dModels);
        }
        if version < 22 {
            migrate_independent_pcb_3d_models(&mut value)?;
            steps.push(SemanticMigrationStep::IndependentPcb3dModels);
        }
        if version < 23 {
            migrate_pad_local_rotations(&mut value)?;
            steps.push(SemanticMigrationStep::PadLocalRotations);
        }
        if version < 24 {
            steps.push(SemanticMigrationStep::DifferentialPairImpedance);
        }
        if version < 25 {
            steps.push(SemanticMigrationStep::PhaseTuningGroups);
        }
        if version < 26 {
            steps.push(SemanticMigrationStep::DifferentialPairNeckdown);
        }
        if version < 27 {
            steps.push(SemanticMigrationStep::MixedSignalWorkflow);
        }
        if version < 28 {
            migrate_typed_bundle_members(&mut value)?;
            steps.push(SemanticMigrationStep::NativeInterfaceParity);
        }
        if version < 29 {
            steps.push(SemanticMigrationStep::AuthoredDesignIntent);
        }
        if version < 30 {
            steps.push(SemanticMigrationStep::ManufacturingIntent);
        }
        value["version"] = serde_json::Value::from(SEMANTIC_SCHEMA_VERSION);
        let document = serde_json::from_value::<Self>(value)
            .map_err(|error| SemanticInterchangeError::Json(error.to_string()))?;
        document.validate()?;
        Ok((
            document,
            SemanticMigrationReport {
                from_version: version,
                to_version: SEMANTIC_SCHEMA_VERSION,
                steps,
            },
        ))
    }

    /// Encode deterministic pretty JSON after replaying semantic validation.
    /// An arc with terminal endpoint evidence returns [`SemanticInterchangeError::UncertifiedArc`].
    /// Other scalar encoding failures carry the serializer message.
    pub fn to_json_pretty(&self) -> Result<String, SemanticInterchangeError> {
        self.validate()?;
        serde_json::to_string_pretty(self)
            .map_err(|error| SemanticInterchangeError::Json(error.to_string()))
    }

    /// Check schema, root, hierarchy, bundles, authored and test intent, panel,
    /// events, transient policy, schematic, presentation and PCB in that order.
    /// The first failing stage retains its findings. Successful validation does
    /// not run electrical rules, solve a circuit or qualify a physical release.
    pub fn validate(&self) -> Result<(), SemanticInterchangeError> {
        if self.schema != SEMANTIC_SCHEMA || self.version != SEMANTIC_SCHEMA_VERSION {
            return Err(SemanticInterchangeError::UnsupportedSchema {
                schema: self.schema.clone(),
                version: self.version,
            });
        }
        let circuit = self.circuit.validate();
        if !circuit.is_valid() {
            return Err(SemanticInterchangeError::InvalidCircuit {
                issues: circuit.issues,
            });
        }
        let library = self.circuit_library();
        let hierarchy = library.validate();
        if !hierarchy.is_valid() {
            return Err(SemanticInterchangeError::InvalidCircuitLibrary {
                issues: hierarchy.issues,
            });
        }
        let bundle_report = self.signal_bundles.validate(&library);
        if !bundle_report.is_valid() {
            return Err(SemanticInterchangeError::InvalidSignalBundles {
                issues: bundle_report.issues,
            });
        }
        let intent_report = self.design_intent.validate(&library);
        if !intent_report.is_valid() {
            return Err(SemanticInterchangeError::InvalidDesignIntent {
                issues: intent_report.issues,
            });
        }
        let test_issues = self.test_intent.validate_against(&library);
        if !test_issues.is_empty() {
            return Err(SemanticInterchangeError::InvalidTestIntent {
                issues: test_issues,
            });
        }
        if let Some(panel) = &self.panel {
            let mut issues = panel.validate();
            if let Some(pcb) = &self.pcb
                && panel.children_for_board(&pcb.id).next().is_none()
            {
                issues.push(crate::PanelIssue::BoardNotPresent(pcb.id.as_str().into()));
            }
            if !issues.is_empty() {
                return Err(SemanticInterchangeError::InvalidPanel { issues });
            }
        }
        let mut issues = Vec::new();
        for (index, event) in self.event_trace.iter().enumerate() {
            let local = event.validate_against(&self.circuit, Some(&self.signal_bundles));
            issues.extend(
                local
                    .into_iter()
                    .chain(event.validate_hierarchy(&library))
                    .map(|issue| (index, issue)),
            );
        }
        let agenda = self.event_trace.first().and_then(|first| {
            CircuitEventAgenda::new(first.time.clone())
                .schedule_preordered(self.event_trace.clone())
                .err()
        });
        if !issues.is_empty() || agenda.is_some() {
            return Err(SemanticInterchangeError::InvalidEventTrace { issues, agenda });
        }
        if let Some(policy) = &self.transient_run {
            match crate::simulation::run_policy_is_valid(policy) {
                Some(true) => {}
                Some(false) => return Err(SemanticInterchangeError::InvalidTransientRun),
                None => return Err(SemanticInterchangeError::IndeterminateTransientRun),
            }
        }
        if let Some(schematic) = &self.schematic {
            let report = schematic.validate(&self.circuit);
            if !report.is_valid() {
                return Err(SemanticInterchangeError::InvalidSchematic {
                    issues: report.issues,
                });
            }
        }
        let presentation_issues = self
            .schematic_presentation
            .validate(&self.circuit, self.schematic.as_ref());
        if !presentation_issues.is_empty() {
            return Err(SemanticInterchangeError::InvalidSchematicPresentation {
                issues: presentation_issues,
            });
        }
        if let Some(pcb) = &self.pcb {
            validate_arc_evidence(pcb)?;
            let report = pcb.validate(&self.circuit);
            if !report.is_valid() {
                return Err(SemanticInterchangeError::InvalidPcb {
                    issues: report.issues,
                });
            }
        }
        Ok(())
    }
}

/// Before v28 a string member denoted a real signal. Preserve typed members
/// supplied explicitly and leave final reference checks to bundle validation.
fn migrate_typed_bundle_members(
    value: &mut serde_json::Value,
) -> Result<(), SemanticInterchangeError> {
    let Some(bundles) = value
        .get_mut("signal_bundles")
        .and_then(|library| library.get_mut("bundles"))
        .and_then(serde_json::Value::as_array_mut)
    else {
        return Ok(());
    };
    for bundle in bundles {
        let members = bundle
            .get_mut("members")
            .and_then(serde_json::Value::as_array_mut)
            .ok_or_else(|| {
                SemanticInterchangeError::Json(
                    "legacy signal bundle members must be an array".into(),
                )
            })?;
        for member in members {
            if let Some(id) = member.as_str() {
                *member = serde_json::json!({
                    "id": id,
                    "signal_type": "Real",
                });
            }
        }
    }
    Ok(())
}

/// Match legacy placements to their root instance models. Missing and
/// malformed references are diagnosed when resolving a placement or decoding the graph.
pub(crate) fn models_by_instance(value: &serde_json::Value) -> BTreeMap<String, String> {
    value
        .get("circuit")
        .and_then(|circuit| circuit.get("instances"))
        .and_then(serde_json::Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|instance| {
            Some((
                instance.get("id")?.as_str()?.to_owned(),
                instance.get("model")?.as_str()?.to_owned(),
            ))
        })
        .collect()
}

/// Move one embedded drawing into a single-unit definition and leave the
/// placement pointing to that unit. Both records default to unit one.
/// Mixed old and new selection fields cannot identify a unique drawing.
pub(crate) fn promote_symbol(
    symbol: &mut serde_json::Value,
    models_by_instance: &BTreeMap<String, String>,
) -> Result<serde_json::Value, SemanticInterchangeError> {
    let object = symbol.as_object_mut().ok_or_else(|| {
        SemanticInterchangeError::Json("legacy schematic symbol must be an object".into())
    })?;
    let symbol_id = object
        .get("id")
        .and_then(serde_json::Value::as_str)
        .ok_or_else(|| {
            SemanticInterchangeError::Json("legacy schematic symbol id must be a string".into())
        })?
        .to_owned();
    let instance = object
        .get("instance")
        .and_then(serde_json::Value::as_str)
        .ok_or_else(|| {
            SemanticInterchangeError::Json(
                "legacy schematic symbol instance must be a string".into(),
            )
        })?;
    let model = models_by_instance.get(instance).ok_or_else(|| {
        SemanticInterchangeError::Json(format!(
            "legacy schematic symbol {symbol_id} references absent instance {instance}"
        ))
    })?;
    if object.contains_key("definition") {
        return Err(SemanticInterchangeError::Json(format!(
            "legacy symbol {symbol_id} also supplies a definition"
        )));
    }
    let definition = format!("legacy:{symbol_id}");
    object.insert(
        "definition".into(),
        serde_json::Value::String(definition.clone()),
    );
    let unit = object
        .entry("unit")
        .or_insert_with(|| serde_json::Value::from(1))
        .clone();
    let body_width = object.remove("body_width").ok_or_else(|| {
        SemanticInterchangeError::Json(format!(
            "legacy schematic symbol {symbol_id} has no body_width"
        ))
    })?;
    let body_height = object.remove("body_height").ok_or_else(|| {
        SemanticInterchangeError::Json(format!(
            "legacy schematic symbol {symbol_id} has no body_height"
        ))
    })?;
    let pins = object.remove("pins").ok_or_else(|| {
        SemanticInterchangeError::Json(format!("legacy schematic symbol {symbol_id} has no pins"))
    })?;
    Ok(serde_json::json!({
        "id": definition,
        "model": model,
        "name": symbol_id,
        "units": [{
            "unit": unit,
            "body_width": body_width,
            "body_height": body_height,
            "pins": pins,
            "graphics": [],
        }],
    }))
}

/// Before v20 each placed symbol carried its geometry. Keep the placement
/// order and model identity, refusing to discard a second drawing.
fn migrate_reusable_schematic_symbols(
    value: &mut serde_json::Value,
) -> Result<(), SemanticInterchangeError> {
    let models = models_by_instance(value);
    let Some(schematic) = value
        .get_mut("schematic")
        .and_then(serde_json::Value::as_object_mut)
    else {
        return Ok(());
    };
    if schematic.contains_key("symbol_definitions") {
        if schematic
            .get("symbols")
            .and_then(serde_json::Value::as_array)
            .is_some_and(|symbols| {
                symbols.iter().any(|s| {
                    s.get("pins").is_some()
                        || s.get("body_width").is_some()
                        || s.get("body_height").is_some()
                })
            })
        {
            return Err(SemanticInterchangeError::Json(
                "legacy symbol geometry conflicts with the symbol library".into(),
            ));
        }
        return Ok(());
    }
    let symbols = schematic
        .get_mut("symbols")
        .and_then(serde_json::Value::as_array_mut)
        .ok_or_else(|| {
            SemanticInterchangeError::Json("legacy schematic symbols must be an array".into())
        })?;
    let definitions = symbols
        .iter_mut()
        .map(|symbol| promote_symbol(symbol, &models))
        .collect::<Result<Vec<_>, _>>()?;
    schematic.insert(
        "symbol_definitions".into(),
        serde_json::Value::Array(definitions),
    );
    Ok(())
}

/// Before v21 a model handle implied unit scale, zero rotation and a vertical
/// offset equal to the body standoff. Infer the container from the URI suffix.
fn migrate_external_pcb_3d_models(
    value: &mut serde_json::Value,
) -> Result<(), SemanticInterchangeError> {
    let Some(patterns) = value
        .get_mut("pcb")
        .and_then(serde_json::Value::as_object_mut)
        .and_then(|pcb| pcb.get_mut("land_patterns"))
        .and_then(serde_json::Value::as_array_mut)
    else {
        return Ok(());
    };
    let zero = serde_json::to_value(Real::zero())
        .map_err(|error| SemanticInterchangeError::Json(error.to_string()))?;
    let one = serde_json::to_value(Real::one())
        .map_err(|error| SemanticInterchangeError::Json(error.to_string()))?;
    for pattern in patterns {
        let Some(body) = pattern
            .as_object_mut()
            .and_then(|pattern| pattern.get_mut("body"))
            .and_then(serde_json::Value::as_object_mut)
        else {
            continue;
        };
        if body.contains_key("model") {
            if body
                .get("model_handle")
                .is_some_and(|handle| !handle.is_null())
            {
                return Err(SemanticInterchangeError::Json(
                    "legacy body supplies both model and model_handle".into(),
                ));
            }
            continue;
        }
        let legacy = body
            .remove("model_handle")
            .unwrap_or(serde_json::Value::Null);
        let model = match legacy {
            serde_json::Value::Null => serde_json::Value::Null,
            serde_json::Value::String(uri) => {
                let format = crate::layout::pcb_3d_model_format_from_uri(&uri);
                let offset_z = body
                    .get("standoff")
                    .cloned()
                    .unwrap_or_else(|| zero.clone());
                serde_json::json!({
                    "uri": uri,
                    "format": format,
                    "transform": {
                        "offset_x": zero.clone(),
                        "offset_y": zero.clone(),
                        "offset_z": offset_z,
                        "rotate_x_degrees": zero.clone(),
                        "rotate_y_degrees": zero.clone(),
                        "rotate_z_degrees": zero.clone(),
                        "scale_x": one.clone(),
                        "scale_y": one.clone(),
                        "scale_z": one.clone(),
                    }
                })
            }
            _ => {
                return Err(SemanticInterchangeError::Json(
                    "legacy land-pattern body model_handle must be a string or null".into(),
                ));
            }
        };
        body.insert("model".into(), model);
    }
    Ok(())
}

/// Move a v21 body model to the pattern's independent model list.
/// Do not discard a nonempty legacy declaration when a list is also present.
fn migrate_independent_pcb_3d_models(
    value: &mut serde_json::Value,
) -> Result<(), SemanticInterchangeError> {
    let Some(patterns) = value
        .get_mut("pcb")
        .and_then(serde_json::Value::as_object_mut)
        .and_then(|pcb| pcb.get_mut("land_patterns"))
        .and_then(serde_json::Value::as_array_mut)
    else {
        return Ok(());
    };
    for pattern in patterns {
        let object = pattern.as_object_mut().ok_or_else(|| {
            SemanticInterchangeError::Json("land pattern must be an object".into())
        })?;
        let model = object
            .get_mut("body")
            .and_then(serde_json::Value::as_object_mut)
            .and_then(|body| body.remove("model"))
            .unwrap_or(serde_json::Value::Null);
        if object.contains_key("models") {
            if !model.is_null() {
                return Err(SemanticInterchangeError::Json(
                    "legacy body model conflicts with pattern models".into(),
                ));
            }
            continue;
        }
        object.insert(
            "models".into(),
            serde_json::Value::Array(match model {
                serde_json::Value::Null => Vec::new(),
                model => vec![model],
            }),
        );
    }
    Ok(())
}

/// Before v23 an absent local rotation meant exactly zero degrees.
fn migrate_pad_local_rotations(
    value: &mut serde_json::Value,
) -> Result<(), SemanticInterchangeError> {
    let Some(patterns) = value
        .get_mut("pcb")
        .and_then(serde_json::Value::as_object_mut)
        .and_then(|pcb| pcb.get_mut("land_patterns"))
        .and_then(serde_json::Value::as_array_mut)
    else {
        return Ok(());
    };
    let zero = serde_json::to_value(Real::zero())
        .map_err(|error| SemanticInterchangeError::Json(error.to_string()))?;
    for pattern in patterns {
        let pads = pattern
            .as_object_mut()
            .and_then(|pattern| pattern.get_mut("pads"))
            .and_then(serde_json::Value::as_array_mut)
            .ok_or_else(|| {
                SemanticInterchangeError::Json("land-pattern pads must be an array".into())
            })?;
        for pad in pads {
            let pad = pad.as_object_mut().ok_or_else(|| {
                SemanticInterchangeError::Json("land-pattern pad must be an object".into())
            })?;
            pad.entry("rotation_degrees")
                .or_insert_with(|| zero.clone());
        }
    }
    Ok(())
}

/// Convert the exterior and each hole of a pre-v15 polygon independently.
fn migrate_board_contours(value: &mut serde_json::Value) -> Result<(), SemanticInterchangeError> {
    let Some(outline) = value
        .get_mut("pcb")
        .and_then(serde_json::Value::as_object_mut)
        .and_then(|pcb| pcb.get_mut("outline"))
        .and_then(serde_json::Value::as_object_mut)
    else {
        return Ok(());
    };
    if let Some(exterior) = outline.get_mut("exterior") {
        *exterior = migrate_point_ring(exterior)?;
    }
    if let Some(cutouts) = outline
        .get_mut("cutouts")
        .and_then(serde_json::Value::as_array_mut)
    {
        for cutout in cutouts {
            *cutout = migrate_point_ring(cutout)?;
        }
    }
    Ok(())
}

/// Join each vertex to its cyclic successor, keeping the authored winding.
/// Empty and degenerate rings remain subject to ordinary board validation.
fn migrate_point_ring(
    ring: &serde_json::Value,
) -> Result<serde_json::Value, SemanticInterchangeError> {
    let points = ring.as_array().ok_or_else(|| {
        SemanticInterchangeError::Json("legacy board contour must be a point array".into())
    })?;
    if points.is_empty() {
        return Ok(serde_json::Value::Array(Vec::new()));
    }
    let segments = points
        .iter()
        .enumerate()
        .map(|(index, start)| {
            serde_json::json!({
                "kind": "line",
                "start": start,
                "end": &points[(index + 1) % points.len()],
            })
        })
        .collect();
    Ok(serde_json::Value::Array(segments))
}

/// Reject a qualified arc before losing its original three predicate receipts.
/// Direct Serde operations on standalone routes and contours also check the
/// same Hyperpath facts but can only report a serializer error.
fn validate_arc_evidence(pcb: &PcbLayout) -> Result<(), SemanticInterchangeError> {
    for (index, contour) in std::iter::once(&pcb.outline.exterior)
        .chain(&pcb.outline.cutouts)
        .enumerate()
    {
        for (segment, edge) in contour.segments().iter().enumerate() {
            if let BoardContourSegment::CircularArc(arc) = edge
                && !arc.facts().has_certified_endpoints()
            {
                let path = if index == 0 {
                    format!("/pcb/outline/exterior/{segment}")
                } else {
                    format!("/pcb/outline/cutouts/{}/{segment}", index - 1)
                };
                return Err(uncertified_arc(path, arc));
            }
        }
    }
    for (index, route) in pcb.routes.iter().enumerate() {
        for (segment, edge) in route.segments.iter().enumerate() {
            if let PcbRouteSegment::CircularArc(arc) = edge
                && !arc.facts().has_certified_endpoints()
            {
                return Err(uncertified_arc(
                    format!("/pcb/routes/{index}/segments/{segment}"),
                    arc,
                ));
            }
        }
    }
    Ok(())
}

/// Keep the decisions from construction even if a later predicate could
/// establish a stronger fact from a different cache or policy.
fn uncertified_arc(path: String, arc: &ExplicitCircularArc) -> SemanticInterchangeError {
    let facts = arc.facts();
    SemanticInterchangeError::UncertifiedArc {
        path,
        receipts: Box::new([
            facts.start_incidence,
            facts.end_incidence,
            facts.chord_order,
        ]),
    }
}

/// Two exact coordinate records in the containing board or local frame.
#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct ExactPoint {
    /// First coordinate, retaining its scalar representation.
    x: Real,
    /// Second coordinate in the same units.
    y: Real,
}

impl From<&Point2> for ExactPoint {
    /// Copy the scalar handles without projecting the point into display coordinates.
    fn from(point: &Point2) -> Self {
        Self {
            x: point.x.clone(),
            y: point.y.clone(),
        }
    }
}

impl From<ExactPoint> for Point2 {
    /// Move the decoded scalars back into the native lattice point.
    fn from(point: ExactPoint) -> Self {
        Self::new(point.x, point.y)
    }
}

/// Serde adapter for a required exact planar position.
pub(crate) mod point {
    use super::{Deserialize, ExactPoint, Point2, Serialize};

    /// Write the two scalar records in their original frame.
    pub fn serialize<S>(point: &Point2, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        ExactPoint::from(point).serialize(serializer)
    }

    /// Require both coordinates and propagate any scalar validation failure.
    pub fn deserialize<'de, D>(deserializer: D) -> Result<Point2, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        ExactPoint::deserialize(deserializer).map(Into::into)
    }
}

/// Keep absence distinct from a position at the origin.
pub(crate) mod optional_point {
    use super::{Deserialize, ExactPoint, Point2, Serialize};

    /// Encode an absent position as null and preserve both coordinates otherwise.
    pub fn serialize<S>(point: &Option<Point2>, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        point.as_ref().map(ExactPoint::from).serialize(serializer)
    }

    /// Restore null as absence. Invalid supplied coordinates fail decoding.
    pub fn deserialize<'de, D>(deserializer: D) -> Result<Option<Point2>, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        Option::<ExactPoint>::deserialize(deserializer).map(|point| point.map(Point2::from))
    }
}

/// Ordered vertices for polygonal and other point-based intent.
pub(crate) mod points {
    use super::{Deserialize, ExactPoint, Point2, Serialize};

    /// Write every point in order, including repeated vertices.
    pub fn serialize<S>(points: &[Point2], serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        points
            .iter()
            .map(ExactPoint::from)
            .collect::<Vec<_>>()
            .serialize(serializer)
    }

    /// Recover the complete sequence. Its owner checks closure and cardinality.
    pub fn deserialize<'de, D>(deserializer: D) -> Result<Vec<Point2>, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        Vec::<ExactPoint>::deserialize(deserializer)
            .map(|points| points.into_iter().map(Into::into).collect())
    }
}

/// Wire representation of a single routing layer index.
pub(crate) mod trace_layer {
    use super::TraceLayer;

    /// Write the unsigned index without converting to a layer name.
    pub fn serialize<S>(layer: &TraceLayer, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        serializer.serialize_u16(layer.0)
    }

    /// Require a 16-bit index. The stackup establishes whether the layer exists.
    pub fn deserialize<'de, D>(deserializer: D) -> Result<TraceLayer, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        <u16 as serde::Deserialize>::deserialize(deserializer).map(TraceLayer)
    }
}

/// Shared native geometry for one oriented board edge or route span.
/// Ownership and connectivity remain properties of the enclosing sequence.
#[derive(Deserialize, Serialize)]
#[serde(tag = "kind", rename_all = "kebab-case", deny_unknown_fields)]
enum ExactSegment {
    /// Directed straight span, with endpoint orders checked on replay.
    Line {
        /// Departure point.
        start: ExactPoint,
        /// Arrival point.
        end: ExactPoint,
    },
    /// Directed circle portion. Equal endpoints select a full turn in
    /// Hyperpath, subject to the stricter rules of the enclosing layout.
    CircularArc {
        /// Origin for both radial vectors.
        center: ExactPoint,
        /// Positive distance that both endpoints must satisfy.
        radius: Real,
        /// Initial point on the circle.
        start: ExactPoint,
        /// Final point on the same circle.
        end: ExactPoint,
        /// True selects counterclockwise traversal, false selects clockwise.
        counter_clockwise: bool,
    },
    /// Polynomial cubic in Bernstein order, including stationary controls.
    CubicBezier {
        /// Value at parameter zero.
        start: ExactPoint,
        /// Control adjacent to the start, determining the initial derivative.
        control0: ExactPoint,
        /// Control adjacent to the end, determining the final derivative.
        control1: ExactPoint,
        /// Value at parameter one.
        end: ExactPoint,
    },
}

impl ExactSegment {
    /// Store endpoints alone. Hyperpath reconstructs bounds and axial facts.
    fn line(line: &LinePathSegment) -> Self {
        Self::Line {
            start: line.start().into(),
            end: line.end().into(),
        }
    }

    /// Serialize only certified endpoint and sweep selections. The native
    /// representation cannot express a consumed terminal predicate.
    fn arc<E: serde::ser::Error>(arc: &ExplicitCircularArc) -> Result<Self, E> {
        if !arc.facts().has_certified_endpoints() {
            return Err(E::custom(
                "uncertified circular arc cannot be saved as exact",
            ));
        }
        Ok(Self::CircularArc {
            center: arc.center().into(),
            radius: arc.radius().clone(),
            start: arc.start().into(),
            end: arc.end().into(),
            counter_clockwise: arc.direction() == ArcDirection::Ccw,
        })
    }

    /// Retain the control polygon and direction independently of tessellation.
    fn cubic(curve: &CubicBezier) -> Self {
        Self::CubicBezier {
            start: curve.start().into(),
            control0: curve.control0().into(),
            control1: curve.control1().into(),
            end: curve.end().into(),
        }
    }

    /// Rebuild one primitive under strict predicates in either native carrier.
    /// A failed endpoint order, incidence or radius check stops decoding.
    /// Cubic construction alone makes no claim about regularity or joins.
    fn decode<T, E: serde::de::Error>(self) -> Result<T, E>
    where
        T: From<LinePathSegment> + From<ExplicitCircularArc> + From<CubicBezier>,
    {
        match self {
            Self::Line { start, end } => {
                LinePathSegment::new(start.into(), end.into(), crate::PREDICATE_POLICY)
                    .map(T::from)
                    .map_err(|error| E::custom(format!("{error:?}")))
            }
            Self::CircularArc {
                center,
                radius,
                start,
                end,
                counter_clockwise,
            } => ExplicitCircularArc::new(
                center.into(),
                radius,
                start.into(),
                end.into(),
                if counter_clockwise {
                    ArcDirection::Ccw
                } else {
                    ArcDirection::Cw
                },
                crate::PREDICATE_POLICY,
            )
            .map(T::from)
            .map_err(|error| E::custom(format!("{error:?}"))),
            Self::CubicBezier {
                start,
                control0,
                control1,
                end,
            } => Ok(
                CubicBezier::new(start.into(), control0.into(), control1.into(), end.into()).into(),
            ),
        }
    }
}

/// Encode a cyclic traversal exactly as retained, without inserting closing edges.
fn encode_board_contour<E: serde::ser::Error>(
    contour: &BoardContour,
) -> Result<Vec<ExactSegment>, E> {
    contour
        .segments()
        .iter()
        .map(|segment| match segment {
            BoardContourSegment::Line(line) => Ok(ExactSegment::line(line)),
            BoardContourSegment::CircularArc(arc) => ExactSegment::arc(arc),
            BoardContourSegment::CubicBezier(curve) => Ok(ExactSegment::cubic(curve)),
        })
        .collect()
}

/// Recover directed primitives without repairing gaps or deciding the filled set.
fn decode_board_contour<E: serde::de::Error>(
    segments: Vec<ExactSegment>,
) -> Result<BoardContour, E> {
    segments
        .into_iter()
        .map(ExactSegment::decode)
        .collect::<Result<Vec<_>, _>>()
        .map(BoardContour::from_segments)
}

/// The substrate exterior is one ordered sequence of exact primitives.
pub(crate) mod board_contour {
    use super::{
        BoardContour, Deserialize, ExactSegment, Serialize, decode_board_contour,
        encode_board_contour,
    };

    /// Retain traversal and fail on an uncertified arc.
    pub fn serialize<S>(contour: &BoardContour, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        encode_board_contour::<S::Error>(contour)?.serialize(serializer)
    }

    /// Restore the authored sequence. PCB validation checks cyclic joins.
    pub fn deserialize<'de, D>(deserializer: D) -> Result<BoardContour, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        decode_board_contour(Vec::<ExactSegment>::deserialize(deserializer)?)
    }
}

/// Each substrate cutout has its own closed traversal.
pub(crate) mod board_contours {
    use super::{
        BoardContour, Deserialize, ExactSegment, Serialize, decode_board_contour,
        encode_board_contour,
    };

    /// Keep hole order and boundaries separate, refusing uncertified arcs.
    pub fn serialize<S>(contours: &[BoardContour], serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        contours
            .iter()
            .map(encode_board_contour::<S::Error>)
            .collect::<Result<Vec<_>, _>>()?
            .serialize(serializer)
    }

    /// Rebuild all cutouts or fail on the first malformed primitive.
    pub fn deserialize<'de, D>(deserializer: D) -> Result<Vec<BoardContour>, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        Vec::<Vec<ExactSegment>>::deserialize(deserializer)?
            .into_iter()
            .map(decode_board_contour)
            .collect()
    }
}

/// Layer lists for multilayer copper features.
pub(crate) mod trace_layers {
    use super::TraceLayer;
    use serde::{Deserialize, Serialize};

    /// Preserve the supplied order and multiplicity of layer indices.
    pub fn serialize<S>(layers: &[TraceLayer], serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        layers
            .iter()
            .map(|layer| layer.0)
            .collect::<Vec<_>>()
            .serialize(serializer)
    }

    /// Read unsigned 16-bit indices without sorting or deduplicating the list.
    pub fn deserialize<'de, D>(deserializer: D) -> Result<Vec<TraceLayer>, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        Vec::<u16>::deserialize(deserializer)
            .map(|layers| layers.into_iter().map(TraceLayer).collect())
    }
}

/// Ordered centerlines used in PCB routes and reversible edit records.
pub(crate) mod route_segments {
    use super::{Deserialize, ExactSegment, PcbRouteSegment};
    use serde::ser::SerializeSeq;

    /// Stream directed primitives, stopping before writing a qualified arc.
    pub fn serialize<S: serde::Serializer>(
        segments: &[PcbRouteSegment],
        serializer: S,
    ) -> Result<S::Ok, S::Error> {
        let mut sequence = serializer.serialize_seq(Some(segments.len()))?;
        for segment in segments {
            let wire = match segment {
                PcbRouteSegment::Line(line) => ExactSegment::line(line),
                PcbRouteSegment::CircularArc(arc) => ExactSegment::arc::<S::Error>(arc)?,
                PcbRouteSegment::CubicBezier(curve) => ExactSegment::cubic(curve),
            };
            sequence.serialize_element(&wire)?;
        }
        sequence.end()
    }

    /// Replay each primitive strictly. The layout checks route continuity and width.
    pub fn deserialize<'de, D: serde::Deserializer<'de>>(
        deserializer: D,
    ) -> Result<Vec<PcbRouteSegment>, D::Error> {
        Vec::<ExactSegment>::deserialize(deserializer)?
            .into_iter()
            .map(ExactSegment::decode)
            .collect()
    }
}
