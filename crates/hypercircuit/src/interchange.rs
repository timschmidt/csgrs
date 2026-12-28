//! Checked native JSON for circuits, authored intent, schematics and board geometry.
//!
//! [`SemanticDocument::from_json`] rejects duplicate object keys and requires
//! the current schema family and version before decoding the design.
//! Exact points retain Hyperreal values. Lines and directed arcs must pass
//! Hyperpath construction again under the strict circuit policy. Decoding a
//! cubic retains its controls without proving regularity. Structural validation
//! alone cannot certify the filled board, electrical behavior or fabrication.
//!
//! Serde traits describe the current wire shape. Direct Serde calls bypass the
//! document gates. Use [`SemanticDocument::to_json_pretty`] for checked output.
//! Loading buffers a JSON tree and validation can clone the circuit library.
//! Neither entry point imposes a total work or memory budget.

use crate::json;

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

/// Only schema version accepted by the checked semantic reader and writer.
pub const SEMANTIC_SCHEMA_VERSION: u32 = 30;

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
    /// Syntax, duplicate keys, scalar or primitive decoding failures.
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

    /// Read one current document, rejecting duplicate keys at any depth.
    /// Check the header before decoding the body, then validate the complete
    /// design. The author must supply the design revision, including zero.
    pub fn from_json(json: &str) -> Result<Self, SemanticInterchangeError> {
        let value =
            json::parse(json).map_err(|error| SemanticInterchangeError::Json(error.to_string()))?;
        Self::check_header(&value)?;
        let document = serde_json::from_value::<Self>(value)
            .map_err(|error| SemanticInterchangeError::Json(error.to_string()))?;
        document.validate()?;
        Ok(document)
    }

    /// Check a standalone or history-embedded document before deserializing
    /// any version-specific geometry. Preserve both unsupported header fields.
    pub(crate) fn check_header(value: &serde_json::Value) -> Result<(), SemanticInterchangeError> {
        let (schema, version) = json::schema_version(value, "semantic document")
            .map_err(SemanticInterchangeError::Json)?;
        if schema != SEMANTIC_SCHEMA || version != SEMANTIC_SCHEMA_VERSION {
            return Err(SemanticInterchangeError::UnsupportedSchema {
                schema: schema.to_owned(),
                version,
            });
        }
        Ok(())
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
