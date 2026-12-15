//! Deterministic BOM and pick-and-place views over retained circuit/layout intent.

mod csv;

use std::collections::{BTreeMap, BTreeSet};

use hyperlattice::Point2;

use crate::{
    AssemblyVariantId, BoardId, BoardSide, Circuit, CircuitInstanceId, CoordinateFrame2,
    DeviceModelId, LandPatternId, PanelDefinition, PanelIssue, PartRef, PcbLayout, Real,
    RigidTransform2,
};

/// Stable canonical assembly-data schema identity.
pub const ASSEMBLY_DATA_SCHEMA: &str = "hypercircuit.assembly-data";
/// Current canonical assembly-data schema revision.
pub const ASSEMBLY_DATA_VERSION: u32 = 2;

/// Explicit status for assembly facts unavailable from current retained intent.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub enum AssemblyEvidence<T> {
    /// Evidence retained for this field.
    Provided(
        /// Actual value supplied by the source.
        T,
    ),
    /// A fitted component has no retained evidence for this field.
    NotProvided {
        /// What the source would need to supply.
        reason: String,
    },
    /// This field is inapplicable to this component's population status.
    NotRequired {
        /// Why the assembly does not need this fact.
        reason: String,
    },
}

/// One machine-neutral canonical component record.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct AssemblyComponentV2 {
    /// Identity used by the assembly document, qualified by panel and child on expansion.
    pub stable_component_id: String,
    /// Original logical designator, shared by all copies of one board.
    pub reference: CircuitInstanceId,
    /// Selected part override or base part handle for a fitted instance.
    pub chosen_part: Option<PartRef>,
    /// Whether the selected variant explicitly omits population.
    pub dnp: bool,
    /// Child instance name when expanded for a panel.
    pub panel_child: Option<String>,
    /// Mounting face after any physical reflection, absent for DNP.
    pub side: Option<BoardSide>,
    /// Footprint placement origin in the declared output coordinates, absent for DNP.
    pub centroid: Option<[Real; 2]>,
    /// Exact composed footprint angle in degrees, before any machine-specific normalization.
    pub rotation_degrees: Option<Real>,
    /// Caller-declared convention of the emitted placement.
    pub coordinate_frame: CoordinateFrame2,
    /// Availability of a component polarity mark.
    pub polarity: AssemblyEvidence<String>,
    /// Availability of the pin-one marker.
    pub pin_one: AssemblyEvidence<String>,
    /// Availability of the selected package height.
    pub height: AssemblyEvidence<Real>,
    /// Retained physical land pattern for a fitted placement.
    pub package: Option<LandPatternId>,
    /// Source handles supporting this record, currently the selected part when present.
    pub provenance: Vec<String>,
}

/// Exact canonical assembly records for one release and population variant.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct AssemblyDataV2 {
    /// Assembly document family identifier.
    pub schema: String,
    /// Schema revision used to encode the records.
    pub version: u32,
    /// Release identity supplied by the caller.
    pub release: String,
    /// Selected population variant name, or `default`.
    pub variant: String,
    /// Panel name when supplied.
    pub panel: Option<String>,
    /// Coordinate convention declared for the component records.
    pub coordinate_frame: CoordinateFrame2,
    /// Fitted placements and explicit DNP records, ordered by child then reference on a panel.
    pub components: Vec<AssemblyComponentV2>,
}

/// Machine-readable CSV dialect sidecar.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct AssemblyCsvDialect {
    /// Identifier of the CSV sidecar format.
    pub schema: String,
    /// Revision of the sidecar schema.
    pub schema_version: u32,
    /// BOM, pick-and-place or DNP document name.
    pub document: String,
    /// Field separator used by the writer.
    pub delimiter: char,
    /// Character doubled inside a quoted field.
    pub quote: char,
    /// Record separator emitted by the writer, named as LF.
    pub line_ending: String,
    /// Text encoding of the rendered bytes.
    pub encoding: String,
    /// Required column names in wire order.
    pub columns: Vec<String>,
    /// JSON Schema for the decoded row object after CSV parsing.
    pub row_schema: serde_json::Value,
}

/// Variant-specific fitted-part substitution for one logical instance.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct AssemblyPartOverride {
    /// Logical instance receiving the alternate fitted part.
    pub instance: CircuitInstanceId,
    /// Stable alternate part-library handle; facts remain owned by `hyperparts`.
    pub part: PartRef,
}

/// Named assembly population variant.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct AssemblyVariant {
    /// Stable variant identity, such as `prototype` or `no-radio`.
    pub id: AssemblyVariantId,
    /// Explicit do-not-populate logical instances.
    pub dnp_instances: Vec<CircuitInstanceId>,
    /// Alternate fitted part handles for selected instances.
    pub part_overrides: Vec<AssemblyPartOverride>,
}

/// Invalid variant reference or contradictory population declaration.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AssemblyVariantIssue {
    /// Circuit or layout structural validation failed before variant selection.
    InvalidDesign,
    /// DNP list repeats one instance.
    DuplicateDnp(
        /// Repeated unpopulated designator.
        CircuitInstanceId,
    ),
    /// DNP list references no circuit instance.
    UnknownDnp(
        /// Unpopulated designator absent from the circuit.
        CircuitInstanceId,
    ),
    /// More than one part override targets an instance.
    DuplicatePartOverride(
        /// Designator with several substitutions.
        CircuitInstanceId,
    ),
    /// Part override references no circuit instance.
    UnknownPartOverride(
        /// Substitution target absent from the circuit.
        CircuitInstanceId,
    ),
    /// A DNP instance also declares a fitted-part override.
    OverrideOnDnp(
        /// Designator declared both unpopulated and substituted.
        CircuitInstanceId,
    ),
}

/// Deterministic variant validation report.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct AssemblyVariantValidationReport {
    /// DNP findings in authored order followed by override findings in authored order.
    pub issues: Vec<AssemblyVariantIssue>,
}

impl AssemblyVariantValidationReport {
    /// True when the variant can produce unambiguous assembly outputs.
    pub fn is_valid(&self) -> bool {
        self.issues.is_empty()
    }
}

/// One grouped bill-of-materials line.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct BomLine {
    /// Stable part-library handle when assigned.
    pub part: Option<PartRef>,
    /// Electrical/model identity shared by the grouped instances.
    pub model: DeviceModelId,
    /// Physical land pattern shared by the grouped instances.
    pub land_pattern: LandPatternId,
    /// Number of fitted references in the group.
    pub quantity: usize,
    /// Deterministically sorted logical references.
    pub references: Vec<CircuitInstanceId>,
}

/// One exact pick-and-place row.
#[derive(Clone, Debug, PartialEq)]
pub struct PickAndPlaceRow {
    /// Logical reference designator.
    pub reference: CircuitInstanceId,
    /// Stable part-library handle when assigned.
    pub part: Option<PartRef>,
    /// Land pattern placed for the instance.
    pub land_pattern: LandPatternId,
    /// Exact board-space placement origin.
    pub position: Point2,
    /// Exact counter-clockwise rotation in degrees.
    pub rotation_degrees: Real,
    /// Physical assembly side.
    pub side: BoardSide,
}

/// One parsed do-not-populate documentation row.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct AssemblyDnpRow {
    /// Logical reference designator.
    pub reference: CircuitInstanceId,
    /// Selected variant, when the document declares one.
    pub variant: Option<AssemblyVariantId>,
}

/// Assembly CSV document participating in a round-trip audit.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AssemblyCsvDocument {
    /// Grouped bill of materials.
    Bom,
    /// Component placement list.
    PickAndPlace,
    /// Explicit do-not-populate list.
    Dnp,
}

/// Design-owned field compared during assembly CSV reconciliation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AssemblyCsvField {
    /// Fitted part-library handle.
    Part,
    /// Electrical device-model identity.
    Model,
    /// Physical land-pattern identity.
    LandPattern,
    /// Exact board-space X coordinate.
    PositionX,
    /// Exact board-space Y coordinate.
    PositionY,
    /// Exact counter-clockwise rotation.
    RotationDegrees,
    /// Physical board side.
    Side,
    /// Assembly variant identity.
    Variant,
    /// Deterministic BOM grouping and ordering.
    Grouping,
}

/// One syntax, schema, or semantic mismatch found during assembly re-import.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AssemblyRoundTripIssue {
    /// A fitted logical instance has no physical placement and cannot appear
    /// in either emitted assembly document.
    UnplacedInstance(
        /// Fitted reference missing a PCB placement.
        CircuitInstanceId,
    ),
    /// CSV quoting or record termination is malformed.
    CsvSyntax {
        /// Affected document.
        document: AssemblyCsvDocument,
        /// One-based physical source line.
        line: usize,
        /// Parser diagnostic.
        detail: String,
    },
    /// The expected column header was missing or differed in content or order.
    Header {
        /// Affected document.
        document: AssemblyCsvDocument,
        /// Expected header fields.
        expected: Vec<String>,
        /// Parsed header fields.
        parsed: Vec<String>,
    },
    /// A data row has the wrong number of fields.
    RowWidth {
        /// Affected document.
        document: AssemblyCsvDocument,
        /// One-based physical source line.
        line: usize,
        /// Expected field count.
        expected: usize,
        /// Parsed field count.
        parsed: usize,
    },
    /// A typed identifier, quantity, coordinate, rotation, or side is invalid.
    InvalidField {
        /// Affected document.
        document: AssemblyCsvDocument,
        /// One-based physical source line.
        line: usize,
        /// Column name.
        field: String,
        /// Original field text.
        value: String,
    },
    /// A BOM quantity differs from its recovered reference count.
    BomQuantity {
        /// One-based physical source line.
        line: usize,
        /// Declared quantity.
        declared: usize,
        /// Number of recovered references.
        references: usize,
    },
    /// One logical reference occurs more than once in a document.
    DuplicateReference {
        /// Affected document.
        document: AssemblyCsvDocument,
        /// Repeated logical reference.
        reference: CircuitInstanceId,
    },
    /// An expected fitted or DNP reference is absent.
    MissingReference {
        /// Affected document.
        document: AssemblyCsvDocument,
        /// Missing logical reference.
        reference: CircuitInstanceId,
    },
    /// A re-imported reference was not present in the retained output.
    UnexpectedReference {
        /// Affected document.
        document: AssemblyCsvDocument,
        /// Unexpected logical reference.
        reference: CircuitInstanceId,
    },
    /// Strict numeric comparison could not establish equality or inequality for a placement field.
    UndecidedPlacement {
        /// Designator shared by the retained and parsed rows.
        reference: CircuitInstanceId,
        /// Coordinate or rotation requiring a comparison.
        field: AssemblyCsvField,
        /// Further work or capability identified by the strict predicate.
        needed: hyperlimit::RefinementNeed,
        /// Stage at which the predicate stopped.
        stage: hyperlimit::Escalation,
    },
    /// A design-owned field differs after re-import.
    FieldMismatch {
        /// Affected document.
        document: AssemblyCsvDocument,
        /// Logical reference, or `None` for whole-document grouping.
        reference: Option<CircuitInstanceId>,
        /// Compared semantic field.
        field: AssemblyCsvField,
        /// Canonical retained value.
        expected: String,
        /// Re-imported value.
        parsed: String,
    },
}

/// Independently parsed assembly documents and exact reconciliation evidence.
#[derive(Clone, Debug, PartialEq)]
pub struct AssemblyRoundTripReport {
    /// BOM rows recovered from CSV.
    pub bom: Vec<BomLine>,
    /// Placement rows recovered from CSV.
    pub pick_and_place: Vec<PickAndPlaceRow>,
    /// DNP rows recovered from CSV.
    pub dnp: Vec<AssemblyDnpRow>,
    /// Release-blocking syntax, schema, identity, and content mismatches.
    pub issues: Vec<AssemblyRoundTripIssue>,
}

impl AssemblyRoundTripReport {
    /// True when parsing and reconciliation recorded no syntax, field, grouping or placement issue.
    pub fn is_release_clean(&self) -> bool {
        self.issues.is_empty()
    }
}

/// Assembly views and explicit logical instances that currently lack placement.
#[derive(Clone, Debug, PartialEq)]
pub struct AssemblyOutputs {
    /// Selected population variant; `None` means every circuit instance is fitted.
    pub variant: Option<AssemblyVariantId>,
    /// Grouped BOM lines.
    pub bom: Vec<BomLine>,
    /// One row per fitted and placed logical instance.
    pub pick_and_place: Vec<PickAndPlaceRow>,
    /// Fitted logical instances absent from the PCB placement set.
    pub unplaced_instances: Vec<CircuitInstanceId>,
    /// Explicit DNP instances excluded from BOM and placement output.
    pub dnp_instances: Vec<CircuitInstanceId>,
}

/// First validation stage to refuse BOM and placement construction.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AssemblyInputIssue {
    /// Circuit validation failed before layout checks ran.
    Circuit(
        /// Complete structural and numerical findings.
        crate::CircuitValidationReport,
    ),
    /// The design passed circuit validation but the layout failed admission.
    Layout(
        /// Complete layout findings including any undecided comparisons.
        crate::LayoutValidationReport,
    ),
}

impl std::fmt::Display for AssemblyInputIssue {
    /// Identify the refusing stage and number of retained findings.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Circuit(report) => write!(
                f,
                "assembly circuit has {} validation issue(s)",
                report.issues.len()
            ),
            Self::Layout(report) => write!(
                f,
                "assembly layout has {} validation issue(s)",
                report.issues.len()
            ),
        }
    }
}

impl std::error::Error for AssemblyInputIssue {}

impl TryFrom<(&Circuit, &PcbLayout)> for AssemblyOutputs {
    /// Retain the original diagnostics from the first failed input check.
    type Error = AssemblyInputIssue;

    /// Check circuit and layout in dependency order. Group fitted instances
    /// and record unplaced parts only after both checks succeed.
    fn try_from((circuit, layout): (&Circuit, &PcbLayout)) -> Result<Self, Self::Error> {
        let graph = circuit.validate();
        if !graph.is_valid() {
            return Err(AssemblyInputIssue::Circuit(graph));
        }
        let report = layout.validate(circuit);
        if !report.is_valid() {
            return Err(AssemblyInputIssue::Layout(report));
        }
        Ok(Self::build(circuit, layout, None))
    }
}

impl AssemblyOutputs {
    /// Derive deterministic assembly views, returning `None` on either
    /// admission failure. Use `AssemblyOutputs::try_from((circuit, layout))`
    /// to retain the validation report.
    pub fn from_design(circuit: &Circuit, layout: &PcbLayout) -> Option<Self> {
        Self::try_from((circuit, layout)).ok()
    }

    /// Derives fitted BOM/PnP and explicit DNP output for one validated variant.
    pub fn from_variant(
        circuit: &Circuit,
        layout: &PcbLayout,
        variant: &AssemblyVariant,
    ) -> Result<Self, AssemblyVariantValidationReport> {
        if !circuit.validate().is_valid() || !layout.validate(circuit).is_valid() {
            return Err(AssemblyVariantValidationReport {
                issues: vec![AssemblyVariantIssue::InvalidDesign],
            });
        }
        let validation = variant.validate(circuit);
        if !validation.is_valid() {
            return Err(validation);
        }
        Ok(Self::build(circuit, layout, Some(variant)))
    }

    /// Group placed fitted instances by selected part, electrical model and land pattern.
    /// Preserve unplaced fitted references separately and omit DNP instances from both views.
    fn build(circuit: &Circuit, layout: &PcbLayout, variant: Option<&AssemblyVariant>) -> Self {
        let placements = layout
            .placements
            .iter()
            .map(|placement| (placement.instance.clone(), placement))
            .collect::<BTreeMap<_, _>>();
        let dnp_instances = variant
            .map(|variant| {
                variant
                    .dnp_instances
                    .iter()
                    .cloned()
                    .collect::<BTreeSet<_>>()
            })
            .unwrap_or_default();
        let overrides = variant
            .map(|variant| {
                variant
                    .part_overrides
                    .iter()
                    .map(|override_| (override_.instance.clone(), override_.part.clone()))
                    .collect::<BTreeMap<_, _>>()
            })
            .unwrap_or_default();
        let instances = circuit
            .instances
            .iter()
            .map(|instance| (instance.id.clone(), instance))
            .collect::<BTreeMap<_, _>>();

        let mut grouped = BTreeMap::<
            (Option<PartRef>, DeviceModelId, LandPatternId),
            Vec<CircuitInstanceId>,
        >::new();
        let mut pick_and_place = Vec::new();
        let mut unplaced_instances = Vec::new();
        for (id, instance) in &instances {
            if dnp_instances.contains(id) {
                continue;
            }
            let Some(placement) = placements.get(id) else {
                unplaced_instances.push(id.clone());
                continue;
            };
            let part = overrides.get(id).cloned().or_else(|| instance.part.clone());
            grouped
                .entry((
                    part.clone(),
                    instance.model.clone(),
                    placement.land_pattern.clone(),
                ))
                .or_default()
                .push(id.clone());
            pick_and_place.push(PickAndPlaceRow {
                reference: id.clone(),
                part,
                land_pattern: placement.land_pattern.clone(),
                position: placement.position.clone(),
                rotation_degrees: placement.rotation_degrees.clone(),
                side: placement.side,
            });
        }
        pick_and_place.sort_by(|left, right| left.reference.cmp(&right.reference));
        let bom = grouped
            .into_iter()
            .map(|((part, model, land_pattern), mut references)| {
                references.sort();
                BomLine {
                    part,
                    model,
                    land_pattern,
                    quantity: references.len(),
                    references,
                }
            })
            .collect();
        Self {
            variant: variant.map(|variant| variant.id.clone()),
            bom,
            pick_and_place,
            unplaced_instances,
            dnp_instances: dnp_instances.into_iter().collect(),
        }
    }

    /// Build sorted fitted and DNP records in the caller's declared frame. A placement
    /// transform moves origins and composes rotations and mounting faces. Input and output
    /// use the placement's common length unit and native-axis angle convention. The frame
    /// declaration itself supplies no unit, view or axis conversion. The centroid field
    /// is the authored footprint origin. Unplaced fitted instances remain in the source report.
    pub fn canonical_v2(
        &self,
        release: impl Into<String>,
        frame: CoordinateFrame2,
        panel: Option<String>,
        board_to_panel: Option<&RigidTransform2>,
    ) -> AssemblyDataV2 {
        let mut components = self
            .pick_and_place
            .iter()
            .map(|row| {
                let centroid = [row.position.x.clone(), row.position.y.clone()];
                let (centroid, rotation, side) = match board_to_panel {
                    Some(transform) => (
                        transform.apply(centroid),
                        crate::coordinates::compose_placement_angle(
                            &Real::from(90_u16 * u16::from(transform.quarter_turns())),
                            transform.mirror_x,
                            &row.rotation_degrees,
                        ),
                        row.side.after_reflection(transform.mirror_x),
                    ),
                    None => (centroid, row.rotation_degrees.clone(), row.side),
                };
                AssemblyComponentV2 {
                    stable_component_id: format!("component:{}", row.reference.as_str()),
                    reference: row.reference.clone(),
                    chosen_part: row.part.clone(),
                    dnp: false,
                    panel_child: None,
                    side: Some(side),
                    centroid: Some(centroid),
                    rotation_degrees: Some(rotation),
                    coordinate_frame: frame.clone(),
                    polarity: AssemblyEvidence::NotProvided {
                        reason: "no typed polarity marker retained for this component".into(),
                    },
                    pin_one: AssemblyEvidence::NotProvided {
                        reason: "no typed pin-one marker retained for this component".into(),
                    },
                    height: AssemblyEvidence::NotProvided {
                        reason: "no selected-package height evidence retained".into(),
                    },
                    package: Some(row.land_pattern.clone()),
                    provenance: row
                        .part
                        .as_ref()
                        .map(|part| vec![format!("part:{}", part.as_str())])
                        .unwrap_or_default(),
                }
            })
            .collect::<Vec<_>>();
        components.extend(
            self.dnp_instances
                .iter()
                .map(|reference| AssemblyComponentV2 {
                    stable_component_id: format!("component:{}", reference.as_str()),
                    reference: reference.clone(),
                    chosen_part: None,
                    dnp: true,
                    panel_child: None,
                    side: None,
                    centroid: None,
                    rotation_degrees: None,
                    coordinate_frame: frame.clone(),
                    polarity: AssemblyEvidence::NotRequired {
                        reason: "component is not populated in this variant".into(),
                    },
                    pin_one: AssemblyEvidence::NotRequired {
                        reason: "component is not populated in this variant".into(),
                    },
                    height: AssemblyEvidence::NotRequired {
                        reason: "component is not populated in this variant".into(),
                    },
                    package: None,
                    provenance: Vec::new(),
                }),
        );
        components.sort_by(|left, right| left.reference.cmp(&right.reference));
        AssemblyDataV2 {
            schema: ASSEMBLY_DATA_SCHEMA.into(),
            version: ASSEMBLY_DATA_VERSION,
            release: release.into(),
            variant: self
                .variant
                .as_ref()
                .map(AssemblyVariantId::as_str)
                .unwrap_or("default")
                .into(),
            panel,
            coordinate_frame: frame,
            components,
        }
    }

    /// Expand canonical assembly records for matching children with unique instance names.
    /// Missing boards and ambiguous child identities produce panel diagnostics.
    /// Materializes one record per matching child and fitted placement or explicit DNP.
    pub fn canonical_v2_for_panel(
        &self,
        release: impl Into<String>,
        panel: &PanelDefinition,
        board: &BoardId,
    ) -> Result<AssemblyDataV2, PanelIssue> {
        let release = release.into();
        let children = panel.output_children(board)?;
        let mut components = Vec::new();
        for child in children {
            let mut child_data = self.canonical_v2(
                release.clone(),
                panel.frame.clone(),
                Some(panel.id.clone()),
                Some(&child.transform),
            );
            let prefix = panel.child_output_prefix(&child.id);
            for component in &mut child_data.components {
                component.stable_component_id =
                    format!("{prefix}/{}", component.stable_component_id);
                component.panel_child = Some(child.id.clone());
            }
            components.extend(child_data.components);
        }
        components.sort_by(|left, right| {
            left.panel_child
                .cmp(&right.panel_child)
                .then_with(|| left.reference.cmp(&right.reference))
        });
        Ok(AssemblyDataV2 {
            schema: ASSEMBLY_DATA_SCHEMA.into(),
            version: ASSEMBLY_DATA_VERSION,
            release,
            variant: self
                .variant
                .as_ref()
                .map(AssemblyVariantId::as_str)
                .unwrap_or("default")
                .into(),
            panel: Some(panel.id.clone()),
            coordinate_frame: panel.frame.clone(),
            components,
        })
    }

    /// Returns deterministic JSON for the canonical assembly schema.
    #[cfg(feature = "interchange")]
    pub fn canonical_v2_json(
        &self,
        release: impl Into<String>,
        frame: CoordinateFrame2,
        panel: Option<String>,
        board_to_panel: Option<&RigidTransform2>,
    ) -> String {
        serde_json::to_string_pretty(&self.canonical_v2(release, frame, panel, board_to_panel))
            .expect("canonical assembly data is infallibly serializable")
    }

    /// Schema for document keys and component structure. Exact scalar payloads and frame
    /// invariants require the native decoder and consumer validation.
    pub fn canonical_v2_json_schema() -> serde_json::Value {
        serde_json::json!({
            "$schema": "https://json-schema.org/draft/2020-12/schema",
            "$id": "urn:hypercircuit:assembly-data:2",
            "title": "HyperCircuit canonical assembly data v2",
            "type": "object",
            "additionalProperties": false,
            "required": [
                "schema",
                "version",
                "release",
                "variant",
                "panel",
                "coordinate_frame",
                "components"
            ],
            "properties": {
                "schema": { "const": ASSEMBLY_DATA_SCHEMA },
                "version": { "const": ASSEMBLY_DATA_VERSION },
                "release": { "type": "string", "minLength": 1 },
                "variant": { "type": "string", "minLength": 1 },
                "panel": { "type": ["string", "null"] },
                "coordinate_frame": { "type": "object" },
                "components": {
                    "type": "array",
                    "items": {
                        "type": "object",
                        "additionalProperties": false,
                        "required": [
                            "stable_component_id",
                            "reference",
                            "chosen_part",
                            "dnp",
                            "panel_child",
                            "side",
                            "centroid",
                            "rotation_degrees",
                            "coordinate_frame",
                            "polarity",
                            "pin_one",
                            "height",
                            "package",
                            "provenance"
                        ],
                        "properties": {
                            "stable_component_id": { "type": "string", "minLength": 1 },
                            "reference": { "type": "string", "minLength": 1 },
                            "chosen_part": { "type": ["string", "null"] },
                            "dnp": { "type": "boolean" },
                            "panel_child": { "type": ["string", "null"] },
                            "side": {},
                            "centroid": { "type": ["array", "null"], "minItems": 2, "maxItems": 2 },
                            "rotation_degrees": {},
                            "coordinate_frame": { "type": "object" },
                            "polarity": { "type": "object" },
                            "pin_one": { "type": "object" },
                            "height": { "type": "object" },
                            "package": { "type": ["string", "null"] },
                            "provenance": {
                                "type": "array",
                                "items": { "type": "string" }
                            }
                        }
                    }
                }
            }
        })
    }
}

impl AssemblyVariant {
    /// Validates population references and contradictory DNP/substitution intent.
    pub fn validate(&self, circuit: &Circuit) -> AssemblyVariantValidationReport {
        let instances = circuit
            .instances
            .iter()
            .map(|instance| instance.id.clone())
            .collect::<BTreeSet<_>>();
        let mut issues = Vec::new();
        let mut dnp = BTreeSet::new();
        for instance in &self.dnp_instances {
            if !dnp.insert(instance.clone()) {
                issues.push(AssemblyVariantIssue::DuplicateDnp(instance.clone()));
            }
            if !instances.contains(instance) {
                issues.push(AssemblyVariantIssue::UnknownDnp(instance.clone()));
            }
        }
        let mut overrides = BTreeSet::new();
        for override_ in &self.part_overrides {
            if !overrides.insert(override_.instance.clone()) {
                issues.push(AssemblyVariantIssue::DuplicatePartOverride(
                    override_.instance.clone(),
                ));
            }
            if !instances.contains(&override_.instance) {
                issues.push(AssemblyVariantIssue::UnknownPartOverride(
                    override_.instance.clone(),
                ));
            }
            if dnp.contains(&override_.instance) {
                issues.push(AssemblyVariantIssue::OverrideOnDnp(
                    override_.instance.clone(),
                ));
            }
        }
        AssemblyVariantValidationReport { issues }
    }
}
