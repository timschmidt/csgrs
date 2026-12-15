//! Native KiCad schematic interchange for circuit-owned drawing intent.
//!
//! The KiCad file remains a presentation boundary. Import reconstructs a
//! [`SchematicLayout`] against a caller-supplied authoritative [`Circuit`];
//! it never infers or replaces circuit topology from drawing geometry.

use crate::predicate::RealPredicateExt as _;
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::{Display, Formatter, Write};
use std::path::Path;
use std::str::FromStr;

use hyperreal::{Real, RealSign};

use crate::schematic::{
    drawing_degrees, endpoint_pin_point, endpoint_point, ordered_sheets, symbol_local_point,
};
use crate::sexp::{self, Sexp};
use crate::{
    Circuit, CircuitInstanceId, NetId, PinElectricalKind, PinRef, PortDirection, PortId,
    SchematicEndpoint, SchematicGraphic, SchematicGraphicFill, SchematicLabel, SchematicLabelId,
    SchematicLayout, SchematicPinPlacement, SchematicPinSide, SchematicPoint,
    SchematicPortPlacement, SchematicSheet, SchematicSheetId, SchematicSheetLink,
    SchematicSheetLinkId, SchematicSheetPort, SchematicSheetPortId, SchematicSymbol,
    SchematicSymbolDefinition, SchematicSymbolDefinitionId, SchematicSymbolId, SchematicSymbolUnit,
    SchematicWire, SchematicWireId,
};

/// KiCad 9 file revision emitted in every schematic header.
const KICAD_SCHEMATIC_VERSION: &str = "20250114";
/// Hidden library field distinguishing native Y-up data from the legacy drawing frame.
const FRAME_PROPERTY: &str = "HyperCircuit Coordinate Frame";
/// Hidden placement key independent of the editable native reference.
const SYMBOL_ID_PROPERTY: &str = "HyperCircuit Symbol";
/// Logical circuit instance retained by each placed unit.
const INSTANCE_ID_PROPERTY: &str = "HyperCircuit Instance";
/// Key for sharing a native library definition across placements and pages.
const DEFINITION_ID_PROPERTY: &str = "HyperCircuit Definition";
/// Device model against which imported library pin numbers are validated.
const DEFINITION_MODEL_PROPERTY: &str = "HyperCircuit Definition Model";
/// Drawing name retained independently of the hashed native library ID.
const DEFINITION_NAME_PROPERTY: &str = "HyperCircuit Definition Name";
/// Prefix of the first title-block comment carrying a page identity.
const SHEET_ID_COMMENT_PREFIX: &str = "hypercircuit-sheet:";
/// Parent-side cross-check of the ID declared by the child file.
const CHILD_SHEET_ID_PROPERTY: &str = "HyperCircuit Sheet";
/// Prefix followed by a one-based sheet-pin metadata index.
const SHEET_LINK_PROPERTY_PREFIX: &str = "HyperCircuit Link ";

/// Finite-decimal and project-name policy for KiCad schematic export.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct KiCadSchematicExportOptions {
    /// Fractional digits from zero through twelve, with nearest-even rounding.
    pub decimal_places: usize,
    /// Nonblank project identity used in symbol and sheet instance paths.
    pub project_name: String,
}

impl Default for KiCadSchematicExportOptions {
    /// Use six decimal places and `hypercircuit` in native instance paths.
    fn default() -> Self {
        Self {
            decimal_places: 6,
            project_name: "hypercircuit".into(),
        }
    }
}

/// One exact scalar projected to KiCad's finite-decimal syntax.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct KiCadSchematicNumericProjection {
    /// Semantic field being projected.
    pub field: String,
    /// Diagnostic spelling before rounding in the target coordinate frame.
    pub source: String,
    /// Decimal token written to KiCad. Wire anchors on pins compose the
    /// projected library offset and projected origin before emission.
    pub emitted: String,
}

/// Stable relation between one circuit-owned symbol and its KiCad identities.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct KiCadSchematicSymbolProjection {
    /// Circuit-owned drawing identity retained as a hidden symbol property.
    pub symbol: SchematicSymbolId,
    /// Embedded KiCad library identifier.
    pub library_id: String,
    /// Deterministic native KiCad symbol UUID.
    pub uuid: String,
}

/// One circuit-owned polyline lowered to one or more native two-point wires.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct KiCadSchematicWireProjection {
    /// Circuit-owned wire identity.
    pub wire: SchematicWireId,
    /// Ordered native KiCad segment UUIDs.
    pub native_uuids: Vec<String>,
}

/// Explicit loss at the schematic interchange boundary.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum KiCadSchematicExportOmission {
    /// KiCad local labels cannot separate displayed text from electrical net name.
    LabelTextProjected {
        /// Circuit-owned label identity.
        label: SchematicLabelId,
        /// Authored display text retained by hypercircuit.
        authored: String,
        /// Native KiCad electrical label text.
        emitted: String,
    },
    /// KiCad requires one shared sheet-pin/hierarchical-label name.
    SheetPortNameProjected {
        /// Parent-page boundary port.
        parent_port: SchematicSheetPortId,
        /// Child-page boundary port.
        child_port: SchematicSheetPortId,
        /// Parent-authored display name retained only in metadata.
        parent_name: String,
        /// Native shared name taken from the child port.
        emitted: String,
    },
}

/// Native `.kicad_sch` text plus an audit of projected values and identities.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct KiCadSchematicExportReport {
    /// Standalone KiCad 9 schematic file content.
    pub schematic: String,
    /// Every exact-to-decimal boundary crossing.
    pub numeric_projections: Vec<KiCadSchematicNumericProjection>,
    /// Stable circuit-symbol to native-symbol mapping.
    pub symbols: Vec<KiCadSchematicSymbolProjection>,
    /// Stable circuit-wire to native-segment mapping.
    pub wires: Vec<KiCadSchematicWireProjection>,
    /// Labels generated for segments without a typed endpoint, including interior segments.
    pub generated_connectivity_labels: usize,
    /// Retained presentation facts not represented exactly by KiCad.
    pub omissions: Vec<KiCadSchematicExportOmission>,
}

/// Filename and finite projection policy for a native multi-file schematic.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct KiCadSchematicBookExportOptions {
    /// Scalar and project settings shared by every file.
    pub schematic: KiCadSchematicExportOptions,
    /// Basename of the root schematic file.
    pub root_filename: String,
}

impl Default for KiCadSchematicBookExportOptions {
    /// Open `root.kicad_sch` with default numeric and project settings.
    fn default() -> Self {
        Self {
            schematic: KiCadSchematicExportOptions::default(),
            root_filename: "root.kicad_sch".into(),
        }
    }
}

/// Stable file/path identity for one explicit schematic page.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct KiCadSchematicSheetProjection {
    /// Circuit-owned page identity.
    pub sheet: SchematicSheetId,
    /// Native file basename.
    pub filename: String,
    /// File-header UUID.
    pub file_uuid: String,
    /// Native instance path used by symbols and nested sheets.
    pub instance_path: String,
    /// Deterministic one-based page number.
    pub page: usize,
}

/// One generated page in a native KiCad hierarchy package.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct KiCadSchematicBookFile {
    /// Page/file/path identity.
    pub projection: KiCadSchematicSheetProjection,
    /// Native `.kicad_sch` contents.
    pub schematic: String,
    /// Projected coordinates and dimensions in this file.
    pub numeric_projections: Vec<KiCadSchematicNumericProjection>,
    /// Symbol mappings emitted in this file.
    pub symbols: Vec<KiCadSchematicSymbolProjection>,
    /// Wire-to-native-segment mappings emitted in this file.
    pub wires: Vec<KiCadSchematicWireProjection>,
    /// Connectivity-only labels generated in this file.
    pub generated_connectivity_labels: usize,
    /// File-local representational losses.
    pub omissions: Vec<KiCadSchematicExportOmission>,
}

/// Complete native KiCad hierarchy package.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct KiCadSchematicBookExportReport {
    /// Basename KiCad should open as the hierarchy root.
    pub root_filename: String,
    /// Files in depth-first page ID order with distinct basenames.
    pub files: Vec<KiCadSchematicBookFile>,
}

/// Failure before a structurally meaningful KiCad schematic can be emitted.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum KiCadSchematicExportError {
    /// Circuit or schematic validation failed.
    InvalidDesign,
    /// Native hierarchical files require a multi-file export package.
    HierarchyRequiresMultiFileExport,
    /// A book export was requested for an implicit flat schematic.
    BookRequiresExplicitHierarchy,
    /// A package filename was unsafe or lacked the native extension.
    InvalidBookFilename(
        /// Rejected root basename, including a generated child name collision.
        String,
    ),
    /// A retained boundary port does not participate in a parent/child link.
    UnlinkedSheetPort(
        /// Boundary with neither a parent nor a child link.
        SchematicSheetPortId,
    ),
    /// Validated hierarchy could not be lowered to one internally consistent package.
    InvalidBookState(
        /// Missing or inconsistent record encountered during page planning.
        String,
    ),
    /// A validated wire endpoint could not be resolved to a drawing point.
    UnresolvedWireEndpoint {
        /// Circuit-owned wire identity.
        wire: SchematicWireId,
        /// Endpoint position in the wire record.
        endpoint: &'static str,
    },
    /// Native simplification collapsed a wire to fewer than two distinct points.
    DegenerateWire(
        /// Source wire lost to simplification or projected endpoint coincidence.
        SchematicWireId,
    ),
    /// Export options are empty or outside the supported finite projection bound.
    InvalidOptions,
    /// Failed to compute or round a scalar for the native drawing.
    Projection {
        /// Component, coordinate or dimension being emitted.
        field: String,
        /// Arithmetic or refinement failure returned by Hyperreal.
        source: hyperreal::Problem,
    },
    /// A strict comparison needed for a pin lead or sheet box could not finish.
    UndecidedGeometry {
        /// Which computed feature required the decision.
        field: String,
        /// Additional capability requested by the predicate.
        needed: hyperlimit::RefinementNeed,
        /// Last escalation reached by the predicate.
        stage: hyperlimit::Escalation,
    },
    /// A required positive dimension rounded to zero.
    DegenerateDimension(
        /// Field that needs finer precision.
        String,
    ),
    /// A page failed during multi-file lowering.
    Sheet {
        /// Owning page, including the parent when lowering a child sheet box.
        sheet: SchematicSheetId,
        /// Underlying projection, validation or formatting error.
        source: Box<Self>,
    },
    /// Legacy binary64 conversion failure. New exports use [`Self::Projection`].
    NonFiniteScalar(
        /// Field name from a legacy projection failure.
        String,
    ),
    /// Internal text formatting failed.
    Formatting,
}

impl Display for KiCadSchematicExportError {
    /// Include the affected identity or field and any nested page or scalar cause.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidDesign => formatter.write_str("cannot export an invalid schematic"),
            Self::HierarchyRequiresMultiFileExport => {
                formatter.write_str("KiCad hierarchy requires a multi-file schematic export")
            }
            Self::BookRequiresExplicitHierarchy => {
                formatter.write_str("KiCad book export requires explicit schematic sheets")
            }
            Self::InvalidBookFilename(filename) => {
                write!(
                    formatter,
                    "invalid KiCad schematic book filename {filename:?}"
                )
            }
            Self::UnlinkedSheetPort(port) => {
                write!(
                    formatter,
                    "schematic sheet port {} is not linked",
                    port.as_str()
                )
            }
            Self::InvalidBookState(message) => {
                write!(formatter, "invalid KiCad schematic book state: {message}")
            }
            Self::UnresolvedWireEndpoint { wire, endpoint } => write!(
                formatter,
                "cannot resolve {endpoint} endpoint of schematic wire {}",
                wire.as_str()
            ),
            Self::DegenerateWire(wire) => write!(
                formatter,
                "schematic wire {} collapses to fewer than two points",
                wire.as_str()
            ),
            Self::InvalidOptions => formatter.write_str("invalid KiCad schematic export options"),
            Self::NonFiniteScalar(field) => {
                write!(formatter, "KiCad schematic scalar is non-finite: {field}")
            }
            Self::Projection { field, source } => {
                write!(formatter, "cannot project {field}: {source}")
            }
            Self::UndecidedGeometry {
                field,
                needed,
                stage,
            } => write!(formatter, "cannot decide {field} at {stage:?}: {needed:?}"),
            Self::Sheet { sheet, source } => {
                write!(formatter, "sheet {}: {source}", sheet.as_str())
            }
            Self::DegenerateDimension(field) => {
                write!(formatter, "KiCad dimension rounds to zero: {field}")
            }
            Self::Formatting => formatter.write_str("failed to format KiCad schematic"),
        }
    }
}

impl std::error::Error for KiCadSchematicExportError {
    /// Follow a sheet failure down to its typed cause, including scalar errors.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Sheet { source, .. } => Some(source.as_ref()),
            Self::Projection { source, .. } => Some(source),
            _ => None,
        }
    }
}

impl SchematicLayout {
    /// Export an implicit single page as a KiCad 9 drawing.
    ///
    /// Project with [`Real::try_fixed_decimal`] down to a refinement floor
    /// of −4096. Library Y and counterclockwise angles are converted from
    /// the clockwise Y-down drawing. Pin-bound wires follow the rounded
    /// placement and pin offset. The audit retains both original and
    /// emitted coordinates. Other distinct features can coincide after
    /// rounding or editor quantization. Verify connectivity in the consumer.
    ///
    /// # Errors
    ///
    /// Reject invalid designs or options, explicit pages, failed scalar
    /// decisions, vanished required sizes and collapsed wire segments.
    /// See [`Self::export_kicad_schematic_book`] for explicit hierarchies.
    pub fn export_kicad_schematic(
        &self,
        circuit: &Circuit,
        options: KiCadSchematicExportOptions,
    ) -> Result<KiCadSchematicExportReport, KiCadSchematicExportError> {
        if !circuit.validate().is_valid() || !self.validate(circuit).is_valid() {
            return Err(KiCadSchematicExportError::InvalidDesign);
        }
        if !self.sheets.is_empty() || !self.sheet_ports.is_empty() || !self.sheet_links.is_empty() {
            return Err(KiCadSchematicExportError::HierarchyRequiresMultiFileExport);
        }
        if options.project_name.trim().is_empty() || options.decimal_places > 12 {
            return Err(KiCadSchematicExportError::InvalidOptions);
        }
        let mut emitter = SchematicEmitter::new(options);
        emitter.emit(circuit, self)?;
        Ok(KiCadSchematicExportReport {
            schematic: emitter.output,
            numeric_projections: emitter.numeric_projections,
            symbols: emitter.symbols,
            wires: emitter.wires,
            generated_connectivity_labels: emitter.generated_connectivity_labels,
            omissions: emitter.omissions,
        })
    }

    /// Export one native file per explicit page using the same projection
    /// rules as [`Self::export_kicad_schematic`]. References are assigned
    /// from first placement in the complete layout, across all pages.
    ///
    /// Require a safe, distinct root basename and links for every boundary.
    /// A page failure returns [`KiCadSchematicExportError::Sheet`] with
    /// its underlying cause. No partial package is returned or written.
    pub fn export_kicad_schematic_book(
        &self,
        circuit: &Circuit,
        options: KiCadSchematicBookExportOptions,
    ) -> Result<KiCadSchematicBookExportReport, KiCadSchematicExportError> {
        if !circuit.validate().is_valid() || !self.validate(circuit).is_valid() {
            return Err(KiCadSchematicExportError::InvalidDesign);
        }
        if self.sheets.is_empty() {
            return Err(KiCadSchematicExportError::BookRequiresExplicitHierarchy);
        }
        if options.schematic.project_name.trim().is_empty() || options.schematic.decimal_places > 12
        {
            return Err(KiCadSchematicExportError::InvalidOptions);
        }
        if !valid_kicad_filename(&options.root_filename) {
            return Err(KiCadSchematicExportError::InvalidBookFilename(
                options.root_filename,
            ));
        }
        for port in &self.sheet_ports {
            if !self
                .sheet_links
                .iter()
                .any(|link| link.parent_port == port.id || link.child_port == port.id)
            {
                return Err(KiCadSchematicExportError::UnlinkedSheetPort(
                    port.id.clone(),
                ));
            }
        }
        BookEmitter::new(self, circuit, options).emit()
    }
}

/// Append-only text and projection evidence for one flat drawing or book page.
struct SchematicEmitter {
    /// Project identity and fractional precision shared by this page.
    options: KiCadSchematicExportOptions,
    /// In-progress S-expression discarded on failure.
    output: String,
    /// Input spellings and emitted decimal tokens in projection order.
    numeric_projections: Vec<KiCadSchematicNumericProjection>,
    /// Per-placement library IDs and native UUIDs.
    symbols: Vec<KiCadSchematicSymbolProjection>,
    /// Ordered native segment identities grouped by original wire.
    wires: Vec<KiCadSchematicWireProjection>,
    /// Labels emitted for segments without a typed end.
    generated_connectivity_labels: usize,
    /// File-local display names changed for native connectivity.
    omissions: Vec<KiCadSchematicExportOmission>,
}

impl SchematicEmitter {
    /// Begin a page with empty output and no projected items.
    fn new(options: KiCadSchematicExportOptions) -> Self {
        Self {
            options,
            output: String::new(),
            numeric_projections: Vec::new(),
            symbols: Vec::new(),
            wires: Vec::new(),
            generated_connectivity_labels: 0,
            omissions: Vec::new(),
        }
    }

    /// Emit the flat root with every retained library definition and one
    /// instance path. Wire segments precede labels, ports and placements.
    fn emit(
        &mut self,
        circuit: &Circuit,
        layout: &SchematicLayout,
    ) -> Result<(), KiCadSchematicExportError> {
        let root_uuid = stable_uuid(&format!("sheet:{}", circuit.id.as_str()));
        writeln!(self.output, "(kicad_sch").map_err(formatting)?;
        writeln!(self.output, "  (version {KICAD_SCHEMATIC_VERSION})").map_err(formatting)?;
        writeln!(self.output, "  (generator \"hypercircuit\")").map_err(formatting)?;
        writeln!(self.output, "  (generator_version \"0.3\")").map_err(formatting)?;
        writeln!(self.output, "  (uuid \"{root_uuid}\")").map_err(formatting)?;
        writeln!(self.output, "  (paper \"A4\")").map_err(formatting)?;
        writeln!(self.output, "  (lib_symbols").map_err(formatting)?;
        for definition in &layout.symbol_definitions {
            self.emit_library_symbol(circuit, definition)?;
        }
        writeln!(self.output, "  )").map_err(formatting)?;

        for wire in &layout.wires {
            self.emit_wire(layout, wire)?;
        }
        for label in &layout.labels {
            self.emit_label(label)?;
        }
        for port in &layout.ports {
            self.emit_port(circuit, port)?;
        }
        for symbol in &layout.symbols {
            self.emit_symbol_instance(circuit, layout, symbol, &format!("/{root_uuid}"))?;
        }
        writeln!(self.output, "  (sheet_instances").map_err(formatting)?;
        writeln!(self.output, "    (path \"/\" (page \"1\"))").map_err(formatting)?;
        writeln!(self.output, "  )").map_err(formatting)?;
        writeln!(self.output, "  (embedded_fonts no)").map_err(formatting)?;
        writeln!(self.output, ")").map_err(formatting)?;
        Ok(())
    }

    /// Write one shared definition with hidden unit extents and graphic kinds.
    /// Project local geometry to Y-up coordinates. Look up electrical roles
    /// on the device model and derive each lead from its nominal body edge.
    fn emit_library_symbol(
        &mut self,
        circuit: &Circuit,
        definition: &SchematicSymbolDefinition,
    ) -> Result<(), KiCadSchematicExportError> {
        let model = circuit
            .device_models
            .iter()
            .find(|candidate| candidate.id == definition.model)
            .ok_or(KiCadSchematicExportError::InvalidDesign)?;
        let library_id = library_id(&definition.id);
        writeln!(self.output, "    (symbol {}", quoted(&library_id)).map_err(formatting)?;
        writeln!(self.output, "      (pin_names (offset 0))").map_err(formatting)?;
        writeln!(self.output, "      (exclude_from_sim no)").map_err(formatting)?;
        writeln!(self.output, "      (in_bom yes)").map_err(formatting)?;
        writeln!(self.output, "      (on_board yes)").map_err(formatting)?;
        self.library_property(FRAME_PROPERTY, "Y-up", "0", "0", true)?;
        self.library_property("Reference", "U", "0", "-2.54", false)?;
        self.library_property("Value", model.id.as_str(), "0", "0", false)?;
        self.library_property("Footprint", "", "0", "0", true)?;
        self.library_property("Datasheet", "", "0", "0", true)?;
        self.library_property("Description", "Generated by HyperCircuit", "0", "0", true)?;
        self.library_property(
            DEFINITION_ID_PROPERTY,
            definition.id.as_str(),
            "0",
            "0",
            true,
        )?;
        self.library_property(
            DEFINITION_MODEL_PROPERTY,
            definition.model.as_str(),
            "0",
            "0",
            true,
        )?;
        self.library_property(DEFINITION_NAME_PROPERTY, &definition.name, "0", "0", true)?;
        for unit in &definition.units {
            let width = self.dimension(
                &format!(
                    "symbol_definitions[{}].units[{}].body_width",
                    definition.id.as_str(),
                    unit.unit
                ),
                &unit.body_width,
            )?;
            let height = self.dimension(
                &format!(
                    "symbol_definitions[{}].units[{}].body_height",
                    definition.id.as_str(),
                    unit.unit
                ),
                &unit.body_height,
            )?;
            self.library_property(
                &unit_body_property(unit.unit, "Width"),
                &width,
                "0",
                "0",
                true,
            )?;
            self.library_property(
                &unit_body_property(unit.unit, "Height"),
                &height,
                "0",
                "0",
                true,
            )?;
            self.library_property(
                &format!("HyperCircuit Unit {} Graphics", unit.unit),
                &unit
                    .graphics
                    .iter()
                    .map(graphic_kind)
                    .collect::<Vec<_>>()
                    .join(","),
                "0",
                "0",
                true,
            )?;
        }
        for unit in &definition.units {
            let unit_name = format!("{}_{}_1", kicad_symbol_name(&definition.id), unit.unit);
            writeln!(self.output, "      (symbol {}", quoted(&unit_name)).map_err(formatting)?;
            for (index, graphic) in unit.graphics.iter().enumerate() {
                self.emit_library_graphic(definition, unit, index, graphic)?;
            }
            for pin in &unit.pins {
                let pin_definition = model
                    .pins
                    .iter()
                    .find(|candidate| candidate.pin == pin.pin)
                    .ok_or(KiCadSchematicExportError::InvalidDesign)?;
                let x = self.scalar(
                    &format!(
                        "symbol_definitions[{}].units[{}].pins[{}].x",
                        definition.id.as_str(),
                        unit.unit,
                        pin.pin.as_str()
                    ),
                    &pin.position.x,
                )?;
                let y = self.scalar(
                    &format!(
                        "symbol_definitions[{}].units[{}].pins[{}].y",
                        definition.id.as_str(),
                        unit.unit,
                        pin.pin.as_str()
                    ),
                    &-pin.position.y.clone(),
                )?;
                let angle = pin_angle(pin.side);
                let length = pin_lead_length(unit, pin, &definition.id)?;
                let length = self.scalar(
                    &format!(
                        "symbol_definitions[{}].units[{}].pins[{}].length",
                        definition.id.as_str(),
                        unit.unit,
                        pin.pin.as_str()
                    ),
                    &length,
                )?;
                writeln!(
                    self.output,
                    "        (pin {} line",
                    kicad_pin_kind(pin_definition.kind)
                )
                .map_err(formatting)?;
                writeln!(self.output, "          (at {x} {y} {angle})").map_err(formatting)?;
                writeln!(self.output, "          (length {length})").map_err(formatting)?;
                self.pin_text("name", pin.pin.as_str())?;
                self.pin_text("number", pin.pin.as_str())?;
                writeln!(self.output, "        )").map_err(formatting)?;
            }
            writeln!(self.output, "      )").map_err(formatting)?;
        }
        writeln!(self.output, "      (embedded_fonts no)").map_err(formatting)?;
        writeln!(self.output, "    )").map_err(formatting)?;
        Ok(())
    }

    /// Lower one local graphic. Lines become two-point polylines, closed
    /// chains repeat the first vertex and text angles use tenths of degrees.
    fn emit_library_graphic(
        &mut self,
        definition: &SchematicSymbolDefinition,
        unit: &SchematicSymbolUnit,
        index: usize,
        graphic: &SchematicGraphic,
    ) -> Result<(), KiCadSchematicExportError> {
        let field = format!(
            "symbol_definitions[{}].units[{}].graphics[{index}]",
            definition.id.as_str(),
            unit.unit
        );
        match graphic {
            SchematicGraphic::Line {
                from,
                to,
                stroke_width,
            } => {
                writeln!(self.output, "        (polyline").map_err(formatting)?;
                self.emit_graphic_points(&field, [from, to])?;
                self.emit_graphic_stroke_fill(&field, stroke_width, SchematicGraphicFill::None)?;
                writeln!(self.output, "        )").map_err(formatting)
            }
            SchematicGraphic::Rectangle {
                start,
                end,
                stroke_width,
                fill,
            } => {
                let (start_x, start_y) = self.library_point(&format!("{field}.start"), start)?;
                let (end_x, end_y) = self.library_point(&format!("{field}.end"), end)?;
                writeln!(self.output, "        (rectangle").map_err(formatting)?;
                writeln!(self.output, "          (start {start_x} {start_y})")
                    .map_err(formatting)?;
                writeln!(self.output, "          (end {end_x} {end_y})").map_err(formatting)?;
                self.emit_graphic_stroke_fill(&field, stroke_width, *fill)?;
                writeln!(self.output, "        )").map_err(formatting)
            }
            SchematicGraphic::Circle {
                center,
                radius,
                stroke_width,
                fill,
            } => {
                let (x, y) = self.library_point(&format!("{field}.center"), center)?;
                let radius = self.dimension(&format!("{field}.radius"), radius)?;
                writeln!(
                    self.output,
                    "        (circle (center {x} {y}) (radius {radius})"
                )
                .map_err(formatting)?;
                self.emit_graphic_stroke_fill(&field, stroke_width, *fill)?;
                writeln!(self.output, "        )").map_err(formatting)
            }
            SchematicGraphic::Arc {
                start,
                mid,
                end,
                stroke_width,
            } => {
                writeln!(self.output, "        (arc").map_err(formatting)?;
                for (name, point) in [("start", start), ("mid", mid), ("end", end)] {
                    let (x, y) = self.library_point(&format!("{field}.{name}"), point)?;
                    writeln!(self.output, "          ({name} {x} {y})").map_err(formatting)?;
                }
                self.emit_graphic_stroke_fill(&field, stroke_width, SchematicGraphicFill::None)?;
                writeln!(self.output, "        )").map_err(formatting)
            }
            SchematicGraphic::Polyline {
                points,
                closed,
                stroke_width,
                fill,
            } => {
                writeln!(self.output, "        (polyline").map_err(formatting)?;
                let mut emitted = points.iter().collect::<Vec<_>>();
                if *closed {
                    emitted.push(&points[0]);
                }
                self.emit_graphic_points(&field, emitted)?;
                self.emit_graphic_stroke_fill(&field, stroke_width, *fill)?;
                writeln!(self.output, "        )").map_err(formatting)
            }
            SchematicGraphic::Text {
                position,
                text,
                size,
                quarter_turns,
            } => {
                let (x, y) = self.library_point(&format!("{field}.position"), position)?;
                let size = self.dimension(&format!("{field}.size"), size)?;
                let angle = native_degrees(*quarter_turns) * 10;
                writeln!(self.output, "        (text {}", quoted(text)).map_err(formatting)?;
                writeln!(self.output, "          (at {x} {y} {angle})").map_err(formatting)?;
                writeln!(
                    self.output,
                    "          (effects (font (size {size} {size})))"
                )
                .map_err(formatting)?;
                writeln!(self.output, "        )").map_err(formatting)
            }
        }
    }

    /// Project local polyline vertices in traversal order with indexed receipts.
    fn emit_graphic_points<'a>(
        &mut self,
        field: &str,
        points: impl IntoIterator<Item = &'a SchematicPoint>,
    ) -> Result<(), KiCadSchematicExportError> {
        writeln!(self.output, "          (pts").map_err(formatting)?;
        for (index, point) in points.into_iter().enumerate() {
            let (x, y) = self.library_point(&format!("{field}.points[{index}]"), point)?;
            writeln!(self.output, "            (xy {x} {y})").map_err(formatting)?;
        }
        writeln!(self.output, "          )").map_err(formatting)
    }

    /// Require a positive projected width and map fill to KiCad's paint choices.
    fn emit_graphic_stroke_fill(
        &mut self,
        field: &str,
        stroke_width: &Real,
        fill: SchematicGraphicFill,
    ) -> Result<(), KiCadSchematicExportError> {
        let width = self.dimension(&format!("{field}.stroke_width"), stroke_width)?;
        writeln!(
            self.output,
            "          (stroke (width {width}) (type default))"
        )
        .map_err(formatting)?;
        writeln!(
            self.output,
            "          (fill (type {}))",
            match fill {
                SchematicGraphicFill::None => "none",
                SchematicGraphicFill::Background => "background",
                SchematicGraphicFill::Foreground => "outline",
            }
        )
        .map_err(formatting)
    }

    /// Write a library property with a fixed font and optional hidden flag.
    fn library_property(
        &mut self,
        name: &str,
        value: &str,
        x: &str,
        y: &str,
        hidden: bool,
    ) -> Result<(), KiCadSchematicExportError> {
        writeln!(
            self.output,
            "      (property {} {}",
            quoted(name),
            quoted(value)
        )
        .map_err(formatting)?;
        writeln!(self.output, "        (at {x} {y} 0)").map_err(formatting)?;
        write!(self.output, "        (effects (font (size 1.27 1.27))").map_err(formatting)?;
        if hidden {
            write!(self.output, " (hide yes)").map_err(formatting)?;
        }
        writeln!(self.output, ")").map_err(formatting)?;
        writeln!(self.output, "      )").map_err(formatting)
    }

    /// Write one pin name or number using the logical pin's escaped spelling.
    fn pin_text(&mut self, token: &str, value: &str) -> Result<(), KiCadSchematicExportError> {
        writeln!(
            self.output,
            "          ({token} {} (effects (font (size 1.0 1.0))))",
            quoted(value)
        )
        .map_err(formatting)
    }

    /// Resolve typed endpoints, simplify the source chain, then emit two-point
    /// wires. A segment with neither typed end receives a synthetic net label.
    /// Refuse missing anchors or a segment lost in decimal projection.
    fn emit_wire(
        &mut self,
        layout: &SchematicLayout,
        wire: &SchematicWire,
    ) -> Result<(), KiCadSchematicExportError> {
        let mut points = Vec::with_capacity(wire.waypoints.len() + 2);
        points.push(endpoint_point(layout, &wire.from).ok_or_else(|| {
            KiCadSchematicExportError::UnresolvedWireEndpoint {
                wire: wire.id.clone(),
                endpoint: "from",
            }
        })?);
        points.extend(wire.waypoints.iter().cloned());
        points.push(endpoint_point(layout, &wire.to).ok_or_else(|| {
            KiCadSchematicExportError::UnresolvedWireEndpoint {
                wire: wire.id.clone(),
                endpoint: "to",
            }
        })?);
        points = simplify_polyline(points);
        if points.len() < 2 {
            return Err(KiCadSchematicExportError::DegenerateWire(wire.id.clone()));
        }
        let mut native_uuids = Vec::with_capacity(points.len() - 1);
        for (segment, pair) in points.windows(2).enumerate() {
            let wire_uuid = stable_uuid(&format!("wire:{}:{segment}", wire.id.as_str()));
            native_uuids.push(wire_uuid.clone());
            writeln!(self.output, "  (wire").map_err(formatting)?;
            writeln!(self.output, "    (pts").map_err(formatting)?;
            let mut first = None;
            for (endpoint, point) in pair.iter().enumerate() {
                let binding = match segment + endpoint {
                    0 => Some(&wire.from),
                    i if i == points.len() - 1 => Some(&wire.to),
                    _ => None,
                };
                let (x, y) = self.wire_point(
                    layout,
                    &format!(
                        "wires[{}].segments[{segment}].points[{endpoint}]",
                        wire.id.as_str()
                    ),
                    point,
                    binding,
                )?;
                writeln!(self.output, "      (xy {x} {y})").map_err(formatting)?;
                if let Some((a, b)) = &first {
                    if a == &x && b == &y {
                        return Err(KiCadSchematicExportError::DegenerateWire(wire.id.clone()));
                    }
                } else {
                    first = Some((x, y));
                }
            }
            writeln!(self.output, "    )").map_err(formatting)?;
            writeln!(self.output, "    (stroke (width 0) (type solid))").map_err(formatting)?;
            writeln!(self.output, "    (uuid \"{wire_uuid}\")").map_err(formatting)?;
            writeln!(self.output, "  )").map_err(formatting)?;
            let has_from_evidence =
                segment == 0 && !matches!(wire.from, SchematicEndpoint::Junction(_));
            let has_to_evidence =
                segment + 2 == points.len() && !matches!(wire.to, SchematicEndpoint::Junction(_));
            if !has_from_evidence && !has_to_evidence {
                let synthetic_uuid = stable_uuid(&format!("synthetic-net-label:{wire_uuid}"));
                self.emit_native_label(
                    wire.net.as_str(),
                    &pair[0],
                    &synthetic_uuid,
                    &format!(
                        "wires[{}].segments[{segment}].connectivity_label",
                        wire.id.as_str()
                    ),
                )?;
                self.generated_connectivity_labels += 1;
            }
        }
        self.wires.push(KiCadSchematicWireProjection {
            wire: wire.id.clone(),
            native_uuids,
        });
        Ok(())
    }

    /// Use the electrical net ID as the native label and record any displaced caption.
    fn emit_label(&mut self, label: &SchematicLabel) -> Result<(), KiCadSchematicExportError> {
        if label.text != label.net.as_str() {
            self.omissions
                .push(KiCadSchematicExportOmission::LabelTextProjected {
                    label: label.id.clone(),
                    authored: label.text.clone(),
                    emitted: label.net.as_str().to_owned(),
                });
        }
        self.emit_native_label(
            label.net.as_str(),
            &label.position,
            &stable_uuid(&format!("label:{}", label.id.as_str())),
            &format!("labels[{}]", label.id.as_str()),
        )
    }

    /// Write an authored or synthetic local label at a projected page point.
    fn emit_native_label(
        &mut self,
        text: &str,
        position: &SchematicPoint,
        uuid: &str,
        field: &str,
    ) -> Result<(), KiCadSchematicExportError> {
        let (x, y) = self.point(field, position)?;
        writeln!(self.output, "  (label {}", quoted(text)).map_err(formatting)?;
        writeln!(self.output, "    (at {x} {y} 0)").map_err(formatting)?;
        writeln!(
            self.output,
            "    (effects (font (size 1.27 1.27)) (justify left bottom))"
        )
        .map_err(formatting)?;
        writeln!(self.output, "    (uuid \"{uuid}\")").map_err(formatting)?;
        writeln!(self.output, "  )").map_err(formatting)
    }

    /// Present a declared circuit port as a hierarchical label with native direction.
    fn emit_port(
        &mut self,
        circuit: &Circuit,
        placement: &SchematicPortPlacement,
    ) -> Result<(), KiCadSchematicExportError> {
        let port = circuit
            .ports
            .iter()
            .find(|candidate| candidate.id == placement.port)
            .ok_or(KiCadSchematicExportError::InvalidDesign)?;
        let (x, y) = self.point(
            &format!("ports[{}].position", port.id.as_str()),
            &placement.position,
        )?;
        let shape = port_shape(port.direction);
        writeln!(
            self.output,
            "  (hierarchical_label {}",
            quoted(port.id.as_str())
        )
        .map_err(formatting)?;
        writeln!(self.output, "    (shape {shape})").map_err(formatting)?;
        writeln!(self.output, "    (at {x} {y} 0)").map_err(formatting)?;
        writeln!(
            self.output,
            "    (effects (font (size 1.27 1.27)) (justify left))"
        )
        .map_err(formatting)?;
        writeln!(
            self.output,
            "    (uuid \"{}\")",
            stable_uuid(&format!("port:{}", port.id.as_str()))
        )
        .map_err(formatting)?;
        writeln!(self.output, "  )").map_err(formatting)
    }

    /// Place a unit under the supplied native path. All units of one instance
    /// use the index of its first placement in the complete layout for their
    /// reference. Retain the circuit and drawing keys in hidden properties.
    fn emit_symbol_instance(
        &mut self,
        circuit: &Circuit,
        layout: &SchematicLayout,
        symbol: &SchematicSymbol,
        instance_path: &str,
    ) -> Result<(), KiCadSchematicExportError> {
        let instance = circuit
            .instances
            .iter()
            .find(|candidate| candidate.id == symbol.instance)
            .ok_or(KiCadSchematicExportError::InvalidDesign)?;
        let library_id = library_id(&symbol.definition);
        let unit = layout
            .symbol_unit(symbol)
            .ok_or(KiCadSchematicExportError::InvalidDesign)?;
        let uuid = stable_uuid(&format!("symbol:{}", symbol.id.as_str()));
        let (x, y) = self.point(
            &format!("symbols[{}].position", symbol.id.as_str()),
            &symbol.position,
        )?;
        // Units of one logical instance share a reference across the entire book.
        let index = layout
            .symbols
            .iter()
            .position(|candidate| candidate.instance == symbol.instance)
            .ok_or(KiCadSchematicExportError::InvalidDesign)?;
        let angle = native_degrees(symbol.quarter_turns);
        writeln!(self.output, "  (symbol").map_err(formatting)?;
        writeln!(self.output, "    (lib_id {})", quoted(&library_id)).map_err(formatting)?;
        writeln!(self.output, "    (at {x} {y} {angle})").map_err(formatting)?;
        writeln!(self.output, "    (unit {})", symbol.unit).map_err(formatting)?;
        writeln!(self.output, "    (exclude_from_sim no)").map_err(formatting)?;
        writeln!(self.output, "    (in_bom yes)").map_err(formatting)?;
        writeln!(self.output, "    (on_board yes)").map_err(formatting)?;
        writeln!(self.output, "    (dnp no)").map_err(formatting)?;
        writeln!(self.output, "    (uuid \"{uuid}\")").map_err(formatting)?;
        self.instance_property("Reference", &format!("U{}", index + 1), &x, &y, false)?;
        self.instance_property("Value", instance.model.as_str(), &x, &y, false)?;
        self.instance_property("Footprint", "", &x, &y, true)?;
        self.instance_property("Datasheet", "", &x, &y, true)?;
        self.instance_property("Description", "Generated by HyperCircuit", &x, &y, true)?;
        self.instance_property(SYMBOL_ID_PROPERTY, symbol.id.as_str(), &x, &y, true)?;
        self.instance_property(INSTANCE_ID_PROPERTY, symbol.instance.as_str(), &x, &y, true)?;
        for pin in &unit.pins {
            writeln!(self.output, "    (pin {}", quoted(pin.pin.as_str())).map_err(formatting)?;
            writeln!(
                self.output,
                "      (uuid \"{}\")",
                stable_uuid(&format!(
                    "symbol-pin:{}:{}",
                    symbol.id.as_str(),
                    pin.pin.as_str()
                ))
            )
            .map_err(formatting)?;
            writeln!(self.output, "    )").map_err(formatting)?;
        }
        writeln!(self.output, "    (instances").map_err(formatting)?;
        writeln!(
            self.output,
            "      (project {}",
            quoted(&self.options.project_name)
        )
        .map_err(formatting)?;
        writeln!(self.output, "        (path {}", quoted(instance_path)).map_err(formatting)?;
        writeln!(
            self.output,
            "          (reference {})",
            quoted(&format!("U{}", index + 1))
        )
        .map_err(formatting)?;
        writeln!(self.output, "          (unit {})", symbol.unit).map_err(formatting)?;
        writeln!(self.output, "        )").map_err(formatting)?;
        writeln!(self.output, "      )").map_err(formatting)?;
        writeln!(self.output, "    )").map_err(formatting)?;
        writeln!(self.output, "  )").map_err(formatting)?;
        self.symbols.push(KiCadSchematicSymbolProjection {
            symbol: symbol.id.clone(),
            library_id,
            uuid,
        });
        Ok(())
    }

    /// Write a page-space property on a symbol or child sheet using its supplied anchor.
    fn instance_property(
        &mut self,
        name: &str,
        value: &str,
        x: &str,
        y: &str,
        hidden: bool,
    ) -> Result<(), KiCadSchematicExportError> {
        writeln!(
            self.output,
            "    (property {} {}",
            quoted(name),
            quoted(value)
        )
        .map_err(formatting)?;
        writeln!(self.output, "      (at {x} {y} 0)").map_err(formatting)?;
        write!(self.output, "      (effects (font (size 1.27 1.27))").map_err(formatting)?;
        if hidden {
            write!(self.output, " (hide yes)").map_err(formatting)?;
        }
        writeln!(self.output, ")").map_err(formatting)?;
        writeln!(self.output, "    )").map_err(formatting)
    }

    /// Preserve the page X axis and reverse Y only within library definitions.
    fn library_point(
        &mut self,
        field: &str,
        point: &SchematicPoint,
    ) -> Result<(String, String), KiCadSchematicExportError> {
        Ok((
            self.scalar(&format!("{field}.x"), &point.x)?,
            self.scalar(&format!("{field}.y"), &-point.y.clone())?,
        ))
    }

    /// Emit a required positive size, refusing an invisible primitive
    /// or a stroke that KiCad would interpret as its default width.
    fn dimension(
        &mut self,
        field: &str,
        value: &Real,
    ) -> Result<String, KiCadSchematicExportError> {
        let token = self.scalar(field, value)?;
        if token.bytes().all(|c| matches!(c, b'0' | b'.')) {
            return Err(KiCadSchematicExportError::DegenerateDimension(
                field.to_owned(),
            ));
        }
        Ok(token)
    }

    /// Resolve a pin on the actual rounded symbol. Rounding the original
    /// sum instead can detach a native wire by one decimal unit.
    fn wire_point(
        &mut self,
        layout: &SchematicLayout,
        field: &str,
        point: &SchematicPoint,
        endpoint: Option<&SchematicEndpoint>,
    ) -> Result<(String, String), KiCadSchematicExportError> {
        let Some(SchematicEndpoint::Pin { symbol, pin }) = endpoint else {
            return self.point(field, point);
        };
        let symbol = layout
            .symbols
            .iter()
            .find(|s| &s.id == symbol)
            .ok_or(KiCadSchematicExportError::InvalidDesign)?;
        let pin = layout
            .symbol_unit(symbol)
            .and_then(|u| u.pins.iter().find(|p| &p.pin == pin))
            .ok_or(KiCadSchematicExportError::InvalidDesign)?;
        let round = |value: &Real| {
            let token = self.decimal(field, value)?;
            Real::from_str(&token).map_err(|source| KiCadSchematicExportError::Projection {
                field: field.to_owned(),
                source,
            })
        };
        let local = SchematicPoint::new(round(&pin.position.x)?, round(&pin.position.y)?);
        let mut placed = symbol.clone();
        placed.position =
            SchematicPoint::new(round(&symbol.position.x)?, round(&symbol.position.y)?);
        let projected = symbol_local_point(&placed, &local);
        Ok((
            self.record(&format!("{field}.x"), &point.x, &projected.x)?,
            self.record(&format!("{field}.y"), &point.y, &projected.y)?,
        ))
    }

    /// Project a page point without the library Y reflection, recording X before Y.
    fn point(
        &mut self,
        field: &str,
        point: &SchematicPoint,
    ) -> Result<(String, String), KiCadSchematicExportError> {
        Ok((
            self.scalar(&format!("{field}.x"), &point.x)?,
            self.scalar(&format!("{field}.y"), &point.y)?,
        ))
    }

    /// Round one real directly to fixed decimals. Canonicalize signed
    /// zero before comparing endpoints or writing native coordinates.
    fn decimal(&self, field: &str, value: &Real) -> Result<String, KiCadSchematicExportError> {
        let mut token = value
            .try_fixed_decimal(self.options.decimal_places, -4096)
            .map_err(|source| KiCadSchematicExportError::Projection {
                field: field.to_owned(),
                source,
            })?;
        if token.starts_with('-') && token[1..].bytes().all(|c| matches!(c, b'0' | b'.')) {
            token.remove(0);
        }
        Ok(token)
    }

    /// Record the direct decimal projection of a scalar in the target frame.
    fn scalar(&mut self, field: &str, value: &Real) -> Result<String, KiCadSchematicExportError> {
        self.record(field, value, value)
    }

    /// Preserve the original value alongside the actual emitted coordinate.
    /// Pin-bound wires may depend on more than one rounded operand.
    fn record(
        &mut self,
        field: &str,
        value: &Real,
        projected: &Real,
    ) -> Result<String, KiCadSchematicExportError> {
        let emitted = self.decimal(field, projected)?;
        self.numeric_projections
            .push(KiCadSchematicNumericProjection {
                field: field.into(),
                source: value.to_string(),
                emitted: emitted.clone(),
            });
        Ok(emitted)
    }
}

/// Package planner borrowing an already validated explicit drawing and its circuit.
struct BookEmitter<'a> {
    /// Source hierarchy, drawing memberships and inter-page links.
    layout: &'a SchematicLayout,
    /// Authority for symbol bindings and port roles on every page.
    circuit: &'a Circuit,
    /// Root basename and shared numeric and project policy.
    options: KiCadSchematicBookExportOptions,
    /// Root-first table of file IDs and instance paths available to parent pages.
    projections: Vec<KiCadSchematicSheetProjection>,
}

impl<'a> BookEmitter<'a> {
    /// Start book planning without generating paths or file contents.
    fn new(
        layout: &'a SchematicLayout,
        circuit: &'a Circuit,
        options: KiCadSchematicBookExportOptions,
    ) -> Self {
        Self {
            layout,
            circuit,
            options,
            projections: Vec::new(),
        }
    }

    /// Allocate parent paths before child paths in depth-first ID order.
    /// Reject a collision with the requested root basename before emitting pages.
    fn emit(mut self) -> Result<KiCadSchematicBookExportReport, KiCadSchematicExportError> {
        let ordered = ordered_sheets(&self.layout.sheets);
        let root = ordered
            .first()
            .ok_or(KiCadSchematicExportError::BookRequiresExplicitHierarchy)?;
        let root_uuid = stable_uuid(&format!("schematic-file:{}", root.id.as_str()));
        for (index, sheet) in ordered.iter().enumerate() {
            let page = index + 1;
            let filename = if page == 1 {
                self.options.root_filename.clone()
            } else {
                format!(
                    "sheet-{page}-{}.kicad_sch",
                    filename_slug(sheet.id.as_str())
                )
            };
            let instance_path = if sheet.parent.is_none() {
                format!("/{root_uuid}")
            } else {
                let parent_id = sheet.parent.as_ref().ok_or_else(|| {
                    KiCadSchematicExportError::InvalidBookState(format!(
                        "sheet {} lost its parent identity",
                        sheet.id.as_str()
                    ))
                })?;
                let parent = self
                    .projections
                    .iter()
                    .find(|projection| &projection.sheet == parent_id)
                    .ok_or_else(|| {
                        KiCadSchematicExportError::InvalidBookState(format!(
                            "parent {} was not ordered before child {}",
                            parent_id.as_str(),
                            sheet.id.as_str()
                        ))
                    })?;
                format!(
                    "{}/{}",
                    parent.instance_path,
                    stable_uuid(&format!("sheet-object:{}", sheet.id.as_str()))
                )
            };
            if page > 1 && filename.eq_ignore_ascii_case(&self.options.root_filename) {
                return Err(KiCadSchematicExportError::InvalidBookFilename(filename));
            }
            self.projections.push(KiCadSchematicSheetProjection {
                sheet: sheet.id.clone(),
                filename,
                file_uuid: stable_uuid(&format!("schematic-file:{}", sheet.id.as_str())),
                instance_path,
                page,
            });
        }

        let mut files = Vec::with_capacity(ordered.len());
        for sheet in ordered {
            files.push(self.emit_file(sheet).map_err(|source| {
                KiCadSchematicExportError::Sheet {
                    sheet: sheet.id.clone(),
                    source: Box::new(source),
                }
            })?);
        }
        Ok(KiCadSchematicBookExportReport {
            root_filename: self.options.root_filename,
            files,
        })
    }

    /// Emit a page with only its referenced definitions and assigned items.
    /// Resolve child objects using the completed package plan.
    fn emit_file(
        &self,
        sheet: &SchematicSheet,
    ) -> Result<KiCadSchematicBookFile, KiCadSchematicExportError> {
        let projection = self
            .projections
            .iter()
            .find(|projection| projection.sheet == sheet.id)
            .ok_or_else(|| {
                KiCadSchematicExportError::InvalidBookState(format!(
                    "sheet {} has no file projection",
                    sheet.id.as_str()
                ))
            })?
            .clone();
        let mut emitter = SchematicEmitter::new(self.options.schematic.clone());
        writeln!(emitter.output, "(kicad_sch").map_err(formatting)?;
        writeln!(emitter.output, "  (version {KICAD_SCHEMATIC_VERSION})").map_err(formatting)?;
        writeln!(emitter.output, "  (generator \"hypercircuit\")").map_err(formatting)?;
        writeln!(emitter.output, "  (generator_version \"0.3\")").map_err(formatting)?;
        writeln!(emitter.output, "  (uuid \"{}\")", projection.file_uuid).map_err(formatting)?;
        writeln!(emitter.output, "  (paper \"A4\")").map_err(formatting)?;
        writeln!(emitter.output, "  (title_block").map_err(formatting)?;
        writeln!(emitter.output, "    (title {})", quoted(&sheet.title)).map_err(formatting)?;
        writeln!(
            emitter.output,
            "    (comment 1 {})",
            quoted(&format!("{SHEET_ID_COMMENT_PREFIX}{}", sheet.id.as_str()))
        )
        .map_err(formatting)?;
        writeln!(emitter.output, "  )").map_err(formatting)?;

        let symbols = sheet
            .symbols
            .iter()
            .map(|id| {
                self.layout
                    .symbols
                    .iter()
                    .find(|symbol| &symbol.id == id)
                    .ok_or_else(|| {
                        KiCadSchematicExportError::InvalidBookState(format!(
                            "sheet {} references missing symbol {}",
                            sheet.id.as_str(),
                            id.as_str()
                        ))
                    })
            })
            .collect::<Result<Vec<_>, _>>()?;
        writeln!(emitter.output, "  (lib_symbols").map_err(formatting)?;
        let definition_ids = symbols
            .iter()
            .map(|symbol| symbol.definition.clone())
            .collect::<BTreeSet<_>>();
        for definition in self
            .layout
            .symbol_definitions
            .iter()
            .filter(|definition| definition_ids.contains(&definition.id))
        {
            emitter.emit_library_symbol(self.circuit, definition)?;
        }
        writeln!(emitter.output, "  )").map_err(formatting)?;

        for id in &sheet.wires {
            let wire = self
                .layout
                .wires
                .iter()
                .find(|wire| &wire.id == id)
                .ok_or_else(|| {
                    KiCadSchematicExportError::InvalidBookState(format!(
                        "sheet {} references missing wire {}",
                        sheet.id.as_str(),
                        id.as_str()
                    ))
                })?;
            emitter.emit_wire(self.layout, wire)?;
        }
        for id in &sheet.labels {
            let label = self
                .layout
                .labels
                .iter()
                .find(|label| &label.id == id)
                .ok_or_else(|| {
                    KiCadSchematicExportError::InvalidBookState(format!(
                        "sheet {} references missing label {}",
                        sheet.id.as_str(),
                        id.as_str()
                    ))
                })?;
            emitter.emit_label(label)?;
        }
        for id in &sheet.ports {
            let port = self
                .layout
                .ports
                .iter()
                .find(|port| &port.port == id)
                .ok_or_else(|| {
                    KiCadSchematicExportError::InvalidBookState(format!(
                        "sheet {} references missing circuit port {}",
                        sheet.id.as_str(),
                        id.as_str()
                    ))
                })?;
            emitter.emit_port(self.circuit, port)?;
        }
        for port in self.child_side_ports(&sheet.id) {
            emitter.emit_sheet_hierarchical_label(port)?;
        }
        for symbol in &symbols {
            emitter.emit_symbol_instance(
                self.circuit,
                self.layout,
                symbol,
                &projection.instance_path,
            )?;
        }
        for child in self
            .layout
            .sheets
            .iter()
            .filter(|candidate| candidate.parent.as_ref() == Some(&sheet.id))
        {
            self.emit_child_sheet(&mut emitter, sheet, child, &projection)?;
        }
        if sheet.parent.is_none() {
            writeln!(emitter.output, "  (sheet_instances").map_err(formatting)?;
            writeln!(emitter.output, "    (path \"/\" (page \"1\"))").map_err(formatting)?;
            writeln!(emitter.output, "  )").map_err(formatting)?;
        }
        writeln!(emitter.output, "  (embedded_fonts no)").map_err(formatting)?;
        writeln!(emitter.output, ")").map_err(formatting)?;
        Ok(KiCadSchematicBookFile {
            projection,
            schematic: emitter.output,
            numeric_projections: emitter.numeric_projections,
            symbols: emitter.symbols,
            wires: emitter.wires,
            generated_connectivity_labels: emitter.generated_connectivity_labels,
            omissions: emitter.omissions,
        })
    }

    /// Select the child ends of incoming links in layout link order.
    fn child_side_ports(&self, sheet: &SchematicSheetId) -> Vec<&SchematicSheetPort> {
        self.layout
            .sheet_links
            .iter()
            .filter_map(|link| {
                let port = self
                    .layout
                    .sheet_ports
                    .iter()
                    .find(|port| port.id == link.child_port)?;
                (&port.sheet == sheet).then_some(port)
            })
            .collect()
    }

    /// Generate a box around parent pin anchors. Pair each pin with a child
    /// label by name and retain both port IDs, original names, net and link
    /// in a length-prefixed hidden property.
    fn emit_child_sheet(
        &self,
        emitter: &mut SchematicEmitter,
        parent_sheet: &SchematicSheet,
        child_sheet: &SchematicSheet,
        parent_projection: &KiCadSchematicSheetProjection,
    ) -> Result<(), KiCadSchematicExportError> {
        let child_projection = self
            .projections
            .iter()
            .find(|projection| projection.sheet == child_sheet.id)
            .ok_or_else(|| {
                KiCadSchematicExportError::InvalidBookState(format!(
                    "child sheet {} has no file projection",
                    child_sheet.id.as_str()
                ))
            })?;
        let links = self
            .layout
            .sheet_links
            .iter()
            .filter_map(|link| {
                let parent_port = self
                    .layout
                    .sheet_ports
                    .iter()
                    .find(|port| port.id == link.parent_port)?;
                let child_port = self
                    .layout
                    .sheet_ports
                    .iter()
                    .find(|port| port.id == link.child_port)?;
                (parent_port.sheet == parent_sheet.id && child_port.sheet == child_sheet.id)
                    .then_some((link, parent_port, child_port))
            })
            .collect::<Vec<_>>();
        let (origin, width, height) = generated_sheet_box(
            &links
                .iter()
                .map(|(_, parent, _)| parent.position.clone())
                .collect::<Vec<_>>(),
        )?;
        let (x, y) = emitter.point(
            &format!("sheets[{}].box.origin", child_sheet.id.as_str()),
            &origin,
        )?;
        let width = emitter.scalar(
            &format!("sheets[{}].box.width", child_sheet.id.as_str()),
            &width,
        )?;
        let height = emitter.scalar(
            &format!("sheets[{}].box.height", child_sheet.id.as_str()),
            &height,
        )?;
        writeln!(emitter.output, "  (sheet").map_err(formatting)?;
        writeln!(emitter.output, "    (at {x} {y})").map_err(formatting)?;
        writeln!(emitter.output, "    (size {width} {height})").map_err(formatting)?;
        writeln!(emitter.output, "    (exclude_from_sim no)").map_err(formatting)?;
        writeln!(emitter.output, "    (in_bom yes)").map_err(formatting)?;
        writeln!(emitter.output, "    (on_board yes)").map_err(formatting)?;
        writeln!(emitter.output, "    (dnp no)").map_err(formatting)?;
        writeln!(emitter.output, "    (stroke (width 0.1524) (type solid))").map_err(formatting)?;
        writeln!(emitter.output, "    (fill (color 0 0 0 0.0000))").map_err(formatting)?;
        writeln!(
            emitter.output,
            "    (uuid \"{}\")",
            stable_uuid(&format!("sheet-object:{}", child_sheet.id.as_str()))
        )
        .map_err(formatting)?;
        emitter.instance_property("Sheetname", &child_sheet.title, &x, &y, false)?;
        emitter.instance_property("Sheetfile", &child_projection.filename, &x, &y, false)?;
        emitter.instance_property(
            CHILD_SHEET_ID_PROPERTY,
            child_sheet.id.as_str(),
            &x,
            &y,
            true,
        )?;
        for (index, (link, parent, child)) in links.iter().enumerate() {
            if parent.name != child.name {
                emitter
                    .omissions
                    .push(KiCadSchematicExportOmission::SheetPortNameProjected {
                        parent_port: parent.id.clone(),
                        child_port: child.id.clone(),
                        parent_name: parent.name.clone(),
                        emitted: child.name.clone(),
                    });
            }
            emitter.instance_property(
                &format!("{SHEET_LINK_PROPERTY_PREFIX}{}", index + 1),
                &encode_fields(&[
                    link.id.as_str(),
                    parent.id.as_str(),
                    child.id.as_str(),
                    &parent.name,
                    &child.name,
                    parent.net.as_str(),
                ]),
                &x,
                &y,
                true,
            )?;
            let (pin_x, pin_y) = emitter.point(
                &format!(
                    "sheets[{}].pins[{}]",
                    child_sheet.id.as_str(),
                    parent.id.as_str()
                ),
                &parent.position,
            )?;
            writeln!(emitter.output, "    (pin {} passive", quoted(&child.name))
                .map_err(formatting)?;
            writeln!(emitter.output, "      (at {pin_x} {pin_y} 0)").map_err(formatting)?;
            writeln!(
                emitter.output,
                "      (uuid \"{}\")",
                stable_uuid(&format!("sheet-pin:{}", parent.id.as_str()))
            )
            .map_err(formatting)?;
            writeln!(
                emitter.output,
                "      (effects (font (size 1.27 1.27)) (justify right))"
            )
            .map_err(formatting)?;
            writeln!(emitter.output, "    )").map_err(formatting)?;
        }
        writeln!(emitter.output, "    (instances").map_err(formatting)?;
        writeln!(
            emitter.output,
            "      (project {}",
            quoted(&self.options.schematic.project_name)
        )
        .map_err(formatting)?;
        writeln!(
            emitter.output,
            "        (path {} (page {}))",
            quoted(&parent_projection.instance_path),
            quoted(&child_projection.page.to_string())
        )
        .map_err(formatting)?;
        writeln!(emitter.output, "      )").map_err(formatting)?;
        writeln!(emitter.output, "    )").map_err(formatting)?;
        writeln!(emitter.output, "  )").map_err(formatting)
    }
}

impl SchematicEmitter {
    /// Emit a child-side passive label with the ID-derived lookup UUID.
    fn emit_sheet_hierarchical_label(
        &mut self,
        port: &SchematicSheetPort,
    ) -> Result<(), KiCadSchematicExportError> {
        let (x, y) = self.point(
            &format!("sheet_ports[{}].position", port.id.as_str()),
            &port.position,
        )?;
        writeln!(self.output, "  (hierarchical_label {}", quoted(&port.name))
            .map_err(formatting)?;
        writeln!(self.output, "    (shape passive)").map_err(formatting)?;
        writeln!(self.output, "    (at {x} {y} 180)").map_err(formatting)?;
        writeln!(
            self.output,
            "    (effects (font (size 1.27 1.27)) (justify right))"
        )
        .map_err(formatting)?;
        writeln!(
            self.output,
            "    (uuid \"{}\")",
            stable_uuid(&format!("sheet-label:{}", port.id.as_str()))
        )
        .map_err(formatting)?;
        writeln!(self.output, "  )").map_err(formatting)
    }
}

/// One finite KiCad coordinate imported as an exact decimal.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct KiCadSchematicNumericImport {
    /// Imported field.
    pub field: String,
    /// Native decimal token.
    pub token: String,
}

/// Explicit assumptions or identity changes made during schematic import.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum KiCadSchematicImportOmission {
    /// Restored the original Hypercircuit drawing convention for an
    /// unmarked library. KiCad may have displayed different pin locations.
    LegacyDrawingFrame {
        /// Definition whose coordinates and turns were read in the old frame.
        definition: SchematicSymbolDefinitionId,
    },
    /// KiCad wire UUIDs became new circuit-owned drawing identities.
    GeneratedWireIdentities {
        /// Wire count after joining unbranched native segments.
        count: usize,
    },
    /// KiCad label UUIDs became new circuit-owned drawing identities.
    GeneratedLabelIdentities {
        /// Retained label count after removing synthetic connectivity evidence.
        count: usize,
    },
    /// Supplied files not reachable from the root Sheetfile graph were ignored.
    UnreferencedFiles {
        /// Parsed but unreachable basenames in key order.
        filenames: Vec<String>,
    },
}

/// Reconstructed circuit-bound drawing and its import audit.
#[derive(Clone, Debug, PartialEq)]
pub struct KiCadSchematicImportReport {
    /// Editable schematic presentation validated against the supplied circuit.
    pub layout: SchematicLayout,
    /// Consumed scalar spellings before converting library coordinates.
    pub numeric_imports: Vec<KiCadSchematicNumericImport>,
    /// Regenerated identities and legacy frame assumptions.
    pub omissions: Vec<KiCadSchematicImportOmission>,
}

/// One file identity accepted while reconstructing a native hierarchy.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct KiCadSchematicSheetImport {
    /// Reconstructed circuit-owned sheet identity.
    pub sheet: SchematicSheetId,
    /// Native file basename.
    pub filename: String,
    /// Native file-header UUID.
    pub file_uuid: String,
}

/// Multi-file hierarchy reconstructed against authoritative circuit truth.
#[derive(Clone, Debug, PartialEq)]
pub struct KiCadSchematicBookImportReport {
    /// Complete editable hierarchical presentation.
    pub layout: SchematicLayout,
    /// Root-first file identities.
    pub files: Vec<KiCadSchematicSheetImport>,
    /// Consumed boundary, geometry and dimension tokens across reachable files.
    pub numeric_imports: Vec<KiCadSchematicNumericImport>,
    /// Audited identity changes and unreferenced inputs.
    pub omissions: Vec<KiCadSchematicImportOmission>,
}

/// Failure to reconstruct the supported native KiCad schematic subset.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum KiCadSchematicImportError {
    /// S-expression structure was malformed or outside the supported subset.
    Parse(
        /// Structural failure with the available native context.
        String,
    ),
    /// A native numeric token was invalid.
    InvalidNumber {
        /// Coordinate, dimension or rotation being read.
        field: String,
        /// Original scalar spelling rejected by the parser.
        token: String,
    },
    /// A generated symbol lacks required circuit identity metadata.
    MissingSymbolMetadata(
        /// Native placement UUID whose identifying property is absent.
        String,
    ),
    /// A retained or generated identity was invalid.
    InvalidIdentifier(
        /// Rejected spelling or unresolved circuit identity.
        String,
    ),
    /// A wire had absent or conflicting authoritative circuit-net evidence.
    UnresolvedWireNet(
        /// Native wire UUID with absent or conflicting net evidence.
        String,
    ),
    /// Exact imported drawing incidence remained indeterminate.
    IndeterminateGeometry(
        /// Incidence or ordering comparison that could not be resolved.
        String,
    ),
    /// Native geometry produced a drawing that disagrees with the circuit.
    InvalidImportedLayout {
        /// Number of drawing issues, or one for a rejected input circuit.
        issue_count: usize,
    },
    /// File input failed.
    Io(
        /// File read failure rendered by the operating system or UTF-8 decoder.
        String,
    ),
    /// A Sheetfile reference was absent from the supplied package.
    MissingBookFile(
        /// Requested root or referenced child basename.
        String,
    ),
    /// Two files claimed the same retained sheet identity.
    DuplicateBookSheet(
        /// Retained page key claimed by more than one reachable file.
        SchematicSheetId,
    ),
    /// Native Sheetfile references contain a cycle.
    BookFileCycle(
        /// Basename encountered again on the active traversal path.
        String,
    ),
    /// Hidden hierarchy metadata was missing or malformed.
    InvalidBookMetadata(
        /// Failed package identity, boundary correspondence or consistency check.
        String,
    ),
}

impl Display for KiCadSchematicImportError {
    /// Retain the native key, token or diagnostic context available to the caller.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Parse(message) => write!(formatter, "KiCad schematic parse error: {message}"),
            Self::InvalidNumber { field, token } => {
                write!(
                    formatter,
                    "invalid KiCad schematic number {token:?} for {field}"
                )
            }
            Self::MissingSymbolMetadata(symbol) => {
                write!(
                    formatter,
                    "KiCad symbol {symbol} lacks HyperCircuit identity metadata"
                )
            }
            Self::InvalidIdentifier(value) => {
                write!(formatter, "invalid imported schematic identity {value:?}")
            }
            Self::UnresolvedWireNet(wire) => {
                write!(
                    formatter,
                    "cannot resolve authoritative net for KiCad wire {wire}"
                )
            }
            Self::IndeterminateGeometry(detail) => {
                write!(
                    formatter,
                    "indeterminate KiCad schematic geometry: {detail}"
                )
            }
            Self::InvalidImportedLayout { issue_count } => write!(
                formatter,
                "imported KiCad schematic has {issue_count} validation issue(s)"
            ),
            Self::Io(message) => write!(formatter, "failed to read KiCad schematic: {message}"),
            Self::MissingBookFile(filename) => {
                write!(
                    formatter,
                    "KiCad schematic book is missing file {filename:?}"
                )
            }
            Self::DuplicateBookSheet(sheet) => write!(
                formatter,
                "multiple KiCad files claim schematic sheet {}",
                sheet.as_str()
            ),
            Self::BookFileCycle(filename) => {
                write!(formatter, "KiCad Sheetfile cycle reaches {filename:?}")
            }
            Self::InvalidBookMetadata(message) => {
                write!(
                    formatter,
                    "invalid KiCad schematic book metadata: {message}"
                )
            }
        }
    }
}

impl std::error::Error for KiCadSchematicImportError {}

impl KiCadSchematicImportReport {
    /// Read the generated single-page subset against a validated circuit.
    ///
    /// Embedded definitions and instances require Hypercircuit identities.
    /// Unmarked definitions use the historical frame and produce a
    /// [`KiCadSchematicImportOmission::LegacyDrawingFrame`] receipt. Only
    /// referenced definitions are rebuilt. Native decimal coordinates
    /// are exact inputs to this new drawing. They cannot recover discarded
    /// digits of the source.
    ///
    /// Wires require consistent circuit evidence at endpoints or labels
    /// on listed vertices. This does not infer arbitrary intersections or
    /// reconstruct a KiCad netlist. Reject sheets, mirrored placements,
    /// unsupported rotations, unresolved evidence and invalid results.
    /// Parsing and reconstruction have no total memory or work bound.
    pub fn from_str(source: &str, circuit: &Circuit) -> Result<Self, KiCadSchematicImportError> {
        let root = sexp::parse(source).map_err(KiCadSchematicImportError::Parse)?;
        if root.list_name() != Some("kicad_sch") {
            return Err(KiCadSchematicImportError::Parse(
                "root expression is not kicad_sch".into(),
            ));
        }
        if root.named_child("sheet").is_some() {
            return Err(KiCadSchematicImportError::Parse(
                "sheet objects require multi-file import".into(),
            ));
        }
        SchematicImporter::new(&root, circuit).import()
    }

    /// Read the entire file as UTF-8, then apply [`Self::from_str`].
    /// File and encoding failures return [`KiCadSchematicImportError::Io`].
    pub fn from_path(path: &Path, circuit: &Circuit) -> Result<Self, KiCadSchematicImportError> {
        let source = std::fs::read_to_string(path)
            .map_err(|error| KiCadSchematicImportError::Io(error.to_string()))?;
        Self::from_str(&source, circuit)
    }
}

impl KiCadSchematicBookImportReport {
    /// Reconstruct a generated book from an in-memory basename map.
    /// Parse every file, including unreachable ones, before following
    /// sheet references from the root. Require one file per sheet and
    /// agreement between visible boundary names and retained links.
    ///
    /// Reject missing or reused children, cycles, conflicting definitions
    /// and invalid page-local wire evidence. Report unreferenced files.
    /// No filesystem access or total package size limit is imposed.
    pub fn from_files(
        root_filename: &str,
        files: &BTreeMap<String, String>,
        circuit: &Circuit,
    ) -> Result<Self, KiCadSchematicImportError> {
        if !valid_kicad_filename(root_filename) {
            return Err(KiCadSchematicImportError::InvalidBookMetadata(format!(
                "invalid root filename {root_filename:?}"
            )));
        }
        let mut roots = BTreeMap::new();
        for (filename, source) in files {
            if !valid_kicad_filename(filename) {
                return Err(KiCadSchematicImportError::InvalidBookMetadata(format!(
                    "invalid package filename {filename:?}"
                )));
            }
            let root = sexp::parse(source).map_err(|error| {
                KiCadSchematicImportError::Parse(format!("{filename}: {error}"))
            })?;
            if root.list_name() != Some("kicad_sch") {
                return Err(KiCadSchematicImportError::Parse(format!(
                    "{filename}: root expression is not kicad_sch"
                )));
            }
            roots.insert(filename.clone(), root);
        }
        if !roots.contains_key(root_filename) {
            return Err(KiCadSchematicImportError::MissingBookFile(
                root_filename.into(),
            ));
        }
        BookImporter::new(&roots, circuit).import(root_filename)
    }
}

/// Local label before deciding whether its UUID denotes synthetic net evidence.
#[derive(Clone)]
struct NativeLabel {
    /// Native key used to distinguish generated connectivity labels.
    uuid: String,
    /// Spelling tested for membership in the circuit net table.
    text: String,
    /// Page coordinate used for exact incidence with listed wire vertices.
    position: SchematicPoint,
}

/// File-local reader for generated library metadata and page-space incidence.
struct SchematicImporter<'a> {
    /// Frame selected by the current library before reading its unit geometry.
    native_frame: bool,
    /// Unmarked definitions interpreted in the old drawing convention.
    legacy: BTreeSet<SchematicSymbolDefinitionId>,
    /// Parsed schematic for the current page.
    root: &'a Sexp,
    /// Borrowed net, port and instance authority.
    circuit: &'a Circuit,
    /// Consumed numeric spellings before coordinate conversion.
    numeric_imports: Vec<KiCadSchematicNumericImport>,
}

impl<'a> SchematicImporter<'a> {
    /// Borrow the file and circuit, resetting projection records and legacy evidence.
    fn new(root: &'a Sexp, circuit: &'a Circuit) -> Self {
        Self {
            root,
            circuit,
            native_frame: false,
            legacy: BTreeSet::new(),
            numeric_imports: Vec::new(),
        }
    }

    /// Resolve placements and ports before testing wires. Synthetic labels supply
    /// connectivity evidence but are excluded from the editable annotations.
    /// Validate the reconstructed drawing before returning any part of it.
    fn import(mut self) -> Result<KiCadSchematicImportReport, KiCadSchematicImportError> {
        if !self.circuit.validate().is_valid() {
            return Err(KiCadSchematicImportError::InvalidImportedLayout { issue_count: 1 });
        }
        let libraries = self.library_symbols()?;
        let (symbol_definitions, symbols) = self.import_symbols(&libraries)?;
        let ports = self.import_ports_excluding(&BTreeSet::new())?;
        let native_labels = self.import_native_labels()?;
        let wire_nodes = self.root.named_children("wire").collect::<Vec<_>>();
        let synthetic = wire_nodes
            .iter()
            .filter_map(|wire| wire.named_child("uuid")?.atom_at(1))
            .map(|uuid| stable_uuid(&format!("synthetic-net-label:{uuid}")))
            .collect::<BTreeSet<_>>();
        let labels = native_labels
            .iter()
            .filter(|label| !synthetic.contains(&label.uuid))
            .map(|label| self.semantic_label(label))
            .collect::<Result<Vec<_>, _>>()?;
        let mut layout = SchematicLayout {
            symbol_definitions,
            symbols,
            ports,
            labels,
            ..SchematicLayout::default()
        };
        layout.wires =
            coalesce_native_wires(self.import_wires(&layout, &native_labels, &wire_nodes)?)?;
        let validation = layout.validate(self.circuit);
        if !validation.is_valid() {
            return Err(KiCadSchematicImportError::InvalidImportedLayout {
                issue_count: validation.issues.len(),
            });
        }
        let mut omissions: Vec<_> = self
            .legacy
            .into_iter()
            .map(|definition| KiCadSchematicImportOmission::LegacyDrawingFrame { definition })
            .collect();
        if !layout.wires.is_empty() {
            omissions.push(KiCadSchematicImportOmission::GeneratedWireIdentities {
                count: layout.wires.len(),
            });
        }
        if !layout.labels.is_empty() {
            omissions.push(KiCadSchematicImportOmission::GeneratedLabelIdentities {
                count: layout.labels.len(),
            });
        }
        Ok(KiCadSchematicImportReport {
            layout,
            numeric_imports: self.numeric_imports,
            omissions,
        })
    }

    /// Index embedded libraries by native ID and reject duplicate keys.
    fn library_symbols(&self) -> Result<BTreeMap<String, &'a Sexp>, KiCadSchematicImportError> {
        let libraries = self
            .root
            .named_child("lib_symbols")
            .ok_or_else(|| KiCadSchematicImportError::Parse("missing lib_symbols".into()))?;
        let mut result = BTreeMap::new();
        for symbol in libraries.named_children("symbol") {
            let id = symbol.atom_at(1).ok_or_else(|| {
                KiCadSchematicImportError::Parse("library symbol has no id".into())
            })?;
            if result.insert(id.to_owned(), symbol).is_some() {
                return Err(KiCadSchematicImportError::Parse(format!(
                    "duplicate embedded library id {id}"
                )));
            }
        }
        Ok(result)
    }

    /// Resolve hidden identities and library frames. Read each definition once,
    /// reject conflicting aliases and reflections, and retain placement order.
    fn import_symbols(
        &mut self,
        libraries: &BTreeMap<String, &'a Sexp>,
    ) -> Result<(Vec<SchematicSymbolDefinition>, Vec<SchematicSymbol>), KiCadSchematicImportError>
    {
        let mut definitions = BTreeMap::new();
        let mut owners = BTreeMap::new();
        let mut symbols = Vec::new();
        for node in self.root.named_children("symbol") {
            let library_id = required_child_atom(node, "lib_id", 1)?;
            let library = libraries.get(library_id).ok_or_else(|| {
                KiCadSchematicImportError::Parse(format!(
                    "symbol references absent library id {library_id}"
                ))
            })?;
            let native_uuid = required_child_atom(node, "uuid", 1)?;
            if node.named_child("mirror").is_some() {
                return Err(KiCadSchematicImportError::Parse(format!(
                    "symbol {native_uuid} has unsupported reflection"
                )));
            }
            self.native_frame = match property(library, FRAME_PROPERTY) {
                None => false,
                Some("Y-up") => true,
                Some(frame) => {
                    return Err(KiCadSchematicImportError::Parse(format!(
                        "unsupported library frame {frame}"
                    )));
                }
            };
            let symbol_id = property(node, SYMBOL_ID_PROPERTY)
                .ok_or_else(|| KiCadSchematicImportError::MissingSymbolMetadata(native_uuid.into()))
                .and_then(|value| {
                    SchematicSymbolId::new(value)
                        .map_err(|_| KiCadSchematicImportError::InvalidIdentifier(value.into()))
                })?;
            let instance = property(node, INSTANCE_ID_PROPERTY)
                .ok_or_else(|| KiCadSchematicImportError::MissingSymbolMetadata(native_uuid.into()))
                .and_then(|value| {
                    CircuitInstanceId::new(value)
                        .map_err(|_| KiCadSchematicImportError::InvalidIdentifier(value.into()))
                })?;
            let position = self.parse_at(node, &format!("symbols[{native_uuid}].position"))?;
            let at = node
                .named_child("at")
                .ok_or_else(|| KiCadSchematicImportError::Parse("symbol missing at".into()))?;
            let angle = at.atom_at(3).unwrap_or("0").parse::<i32>().map_err(|_| {
                KiCadSchematicImportError::InvalidNumber {
                    field: format!("symbols[{native_uuid}].rotation"),
                    token: at.atom_at(3).unwrap_or("").into(),
                }
            })?;
            if angle.rem_euclid(90) != 0 {
                return Err(KiCadSchematicImportError::Parse(format!(
                    "symbol {native_uuid} rotation is not a quarter turn"
                )));
            }
            let unit = node
                .named_child("unit")
                .and_then(|child| child.atom_at(1))
                .unwrap_or("1")
                .parse::<u16>()
                .map_err(|_| {
                    KiCadSchematicImportError::Parse(format!(
                        "symbol {native_uuid} has invalid unit"
                    ))
                })?;
            let definition_id = property(library, DEFINITION_ID_PROPERTY)
                .ok_or_else(|| KiCadSchematicImportError::MissingSymbolMetadata(native_uuid.into()))
                .and_then(|value| {
                    SchematicSymbolDefinitionId::new(value)
                        .map_err(|_| KiCadSchematicImportError::InvalidIdentifier(value.into()))
                })?;
            if let Some(previous) = owners.insert(definition_id.clone(), library_id)
                && previous != library_id
            {
                return Err(KiCadSchematicImportError::Parse(format!(
                    "multiple library ids claim {}",
                    definition_id.as_str()
                )));
            }
            if !self.native_frame {
                self.legacy.insert(definition_id.clone());
            }
            if !definitions.contains_key(&definition_id) {
                let definition = self.import_library_definition(library, native_uuid)?;
                definitions.insert(definition.id.clone(), definition);
            }
            symbols.push(SchematicSymbol {
                id: symbol_id,
                instance,
                definition: definition_id,
                unit,
                position,
                quarter_turns: self.drawing_turns(angle.div_euclid(90)),
            });
        }
        Ok((definitions.into_values().collect(), symbols))
    }

    /// Rebuild a named model-bound definition from normal-style unit nodes,
    /// hidden body dimensions and local graphics. Sort units by their numbers.
    fn import_library_definition(
        &mut self,
        library: &Sexp,
        native_uuid: &str,
    ) -> Result<SchematicSymbolDefinition, KiCadSchematicImportError> {
        let id_text = property(library, DEFINITION_ID_PROPERTY)
            .ok_or_else(|| KiCadSchematicImportError::MissingSymbolMetadata(native_uuid.into()))?;
        let id = SchematicSymbolDefinitionId::new(id_text)
            .map_err(|_| KiCadSchematicImportError::InvalidIdentifier(id_text.into()))?;
        let model_text = property(library, DEFINITION_MODEL_PROPERTY)
            .ok_or_else(|| KiCadSchematicImportError::MissingSymbolMetadata(native_uuid.into()))?;
        let model = crate::DeviceModelId::new(model_text)
            .map_err(|_| KiCadSchematicImportError::InvalidIdentifier(model_text.into()))?;
        let name = property(library, DEFINITION_NAME_PROPERTY)
            .ok_or_else(|| KiCadSchematicImportError::MissingSymbolMetadata(native_uuid.into()))?
            .to_owned();
        let mut units = Vec::new();
        for node in library.named_children("symbol") {
            let Some(unit) = library_symbol_unit(node) else {
                continue;
            };
            let field = format!("symbol_definitions[{}].units[{unit}]", id.as_str());
            let body_width = self.property_number(
                library,
                &unit_body_property(unit, "Width"),
                &format!("{field}.body_width"),
            )?;
            let body_height = self.property_number(
                library,
                &unit_body_property(unit, "Height"),
                &format!("{field}.body_height"),
            )?;
            let pins = self.library_pins(node, native_uuid)?;
            let graphics = self.library_graphics(library, node, unit, &field)?;
            units.push(SchematicSymbolUnit {
                unit,
                body_width,
                body_height,
                pins,
                graphics,
            });
        }
        units.sort_by_key(|unit| unit.unit);
        Ok(SchematicSymbolDefinition {
            id,
            model,
            name,
            units,
        })
    }

    /// Reverse only native counterclockwise angles. The quotient is
    /// already checked for quarter-turn alignment.
    fn drawing_turns(&self, turns: i32) -> i8 {
        let turns = turns.rem_euclid(4);
        if self.native_frame {
            (-turns).rem_euclid(4) as i8
        } else {
            turns as i8
        }
    }

    /// Reflect the Y coordinate only for marked native library points.
    fn drawing_point(&self, mut point: SchematicPoint) -> SchematicPoint {
        if self.native_frame {
            point.y = -point.y;
        }
        point
    }

    /// Record native tokens before converting a named library position.
    fn library_point(
        &mut self,
        node: &Sexp,
        name: &str,
        field: &str,
    ) -> Result<SchematicPoint, KiCadSchematicImportError> {
        let point = self.parse_named_point(node, name, field)?;
        Ok(self.drawing_point(point))
    }

    /// Recover electrical anchor positions and sides from numbered axis-aligned
    /// pins. The circuit supplies electrical meaning independently of native lead art.
    fn library_pins(
        &mut self,
        unit: &Sexp,
        native_uuid: &str,
    ) -> Result<Vec<SchematicPinPlacement>, KiCadSchematicImportError> {
        let mut pins = Vec::new();
        for pin in unit.named_children("pin") {
            let number = pin
                .named_child("number")
                .and_then(|number| number.atom_at(1))
                .ok_or_else(|| {
                    KiCadSchematicImportError::Parse(format!(
                        "symbol {native_uuid} library pin has no number"
                    ))
                })?;
            let position =
                self.library_point(pin, "at", &format!("symbols[{native_uuid}].pins[{number}]"))?;
            let angle = pin
                .named_child("at")
                .and_then(|at| at.atom_at(3))
                .unwrap_or("0")
                .parse::<i32>()
                .map_err(|_| {
                    KiCadSchematicImportError::Parse(format!(
                        "symbol {native_uuid} pin {number} has invalid angle"
                    ))
                })?;
            let side = match angle.rem_euclid(360) {
                0 => SchematicPinSide::Left,
                90 if self.native_frame => SchematicPinSide::Bottom,
                90 => SchematicPinSide::Top,
                180 => SchematicPinSide::Right,
                270 if self.native_frame => SchematicPinSide::Top,
                270 => SchematicPinSide::Bottom,
                _ => {
                    return Err(KiCadSchematicImportError::Parse(format!(
                        "symbol {native_uuid} pin {number} is not axis-aligned"
                    )));
                }
            };
            pins.push(SchematicPinPlacement {
                pin: PinRef::new(number)
                    .map_err(|_| KiCadSchematicImportError::InvalidIdentifier(number.into()))?,
                position,
                side,
            });
        }
        Ok(pins)
    }

    /// Parse the first matching hidden property as a required dimension.
    fn property_number(
        &mut self,
        node: &Sexp,
        name: &str,
        field: &str,
    ) -> Result<Real, KiCadSchematicImportError> {
        self.number(property(node, name), field)
    }

    /// Check the ordered metadata against supported native graphic nodes,
    /// distinguishing logical lines from general polyline chains.
    fn library_graphics(
        &mut self,
        library: &Sexp,
        unit_node: &Sexp,
        unit: u16,
        field: &str,
    ) -> Result<Vec<SchematicGraphic>, KiCadSchematicImportError> {
        let kinds = property(library, &format!("HyperCircuit Unit {unit} Graphics"))
            .unwrap_or("")
            .split(',')
            .filter(|kind| !kind.is_empty())
            .collect::<Vec<_>>();
        let nodes = unit_node
            .children()
            .iter()
            .filter(|node| {
                matches!(
                    node.list_name(),
                    Some("polyline" | "rectangle" | "circle" | "arc" | "text")
                )
            })
            .collect::<Vec<_>>();
        if kinds.len() != nodes.len() {
            return Err(KiCadSchematicImportError::Parse(format!(
                "{field} graphic metadata count does not match native graphics"
            )));
        }
        nodes
            .into_iter()
            .zip(kinds)
            .enumerate()
            .map(|(index, (node, kind))| {
                let native_kind = if kind == "line" { "polyline" } else { kind };
                if node.list_name() != Some(native_kind) {
                    return Err(KiCadSchematicImportError::Parse(format!(
                        "{field}.graphics[{index}] disagrees with library metadata"
                    )));
                }
                self.library_graphic(node, kind, &format!("{field}.graphics[{index}]"))
            })
            .collect()
    }

    /// Recover a primitive in the drawing frame. A repeated terminal vertex
    /// closes a polyline. Text needs quarter turns in tenths of degrees and
    /// uses the first font dimension as the retained size.
    fn library_graphic(
        &mut self,
        node: &Sexp,
        kind: &str,
        field: &str,
    ) -> Result<SchematicGraphic, KiCadSchematicImportError> {
        let stroke_width = self.number(
            node.named_child("stroke")
                .and_then(|stroke| stroke.named_child("width"))
                .and_then(|width| width.atom_at(1)),
            &format!("{field}.stroke_width"),
        );
        let fill = || -> Result<SchematicGraphicFill, KiCadSchematicImportError> {
            match node
                .named_child("fill")
                .and_then(|fill| fill.named_child("type"))
                .and_then(|kind| kind.atom_at(1))
                .unwrap_or("none")
            {
                "none" => Ok(SchematicGraphicFill::None),
                "background" => Ok(SchematicGraphicFill::Background),
                "outline" => Ok(SchematicGraphicFill::Foreground),
                value => Err(KiCadSchematicImportError::Parse(format!(
                    "{field} has unsupported fill {value}"
                ))),
            }
        };
        match kind {
            "line" => {
                let points = self.library_polyline_points(node, field)?;
                if points.len() != 2 {
                    return Err(KiCadSchematicImportError::Parse(format!(
                        "{field} line does not contain two points"
                    )));
                }
                Ok(SchematicGraphic::Line {
                    from: points[0].clone(),
                    to: points[1].clone(),
                    stroke_width: stroke_width?,
                })
            }
            "rectangle" => Ok(SchematicGraphic::Rectangle {
                start: self.library_point(node, "start", &format!("{field}.start"))?,
                end: self.library_point(node, "end", &format!("{field}.end"))?,
                stroke_width: stroke_width?,
                fill: fill()?,
            }),
            "circle" => Ok(SchematicGraphic::Circle {
                center: self.library_point(node, "center", &format!("{field}.center"))?,
                radius: self.number(
                    node.named_child("radius")
                        .and_then(|radius| radius.atom_at(1)),
                    &format!("{field}.radius"),
                )?,
                stroke_width: stroke_width?,
                fill: fill()?,
            }),
            "arc" => Ok(SchematicGraphic::Arc {
                start: self.library_point(node, "start", &format!("{field}.start"))?,
                mid: self.library_point(node, "mid", &format!("{field}.mid"))?,
                end: self.library_point(node, "end", &format!("{field}.end"))?,
                stroke_width: stroke_width?,
            }),
            "polyline" => {
                let mut points = self.library_polyline_points(node, field)?;
                let closed = points.len() > 2 && points.first() == points.last();
                if closed {
                    points.pop();
                }
                Ok(SchematicGraphic::Polyline {
                    points,
                    closed,
                    stroke_width: stroke_width?,
                    fill: fill()?,
                })
            }
            "text" => {
                let position = self.library_point(node, "at", &format!("{field}.position"))?;
                let angle = node
                    .named_child("at")
                    .and_then(|at| at.atom_at(3))
                    .unwrap_or("0")
                    .parse::<i32>()
                    .map_err(|_| {
                        KiCadSchematicImportError::Parse(format!(
                            "{field} text has invalid rotation"
                        ))
                    })?;
                if angle.rem_euclid(900) != 0 {
                    return Err(KiCadSchematicImportError::Parse(format!(
                        "{field} text is not quarter-turn aligned"
                    )));
                }
                let size_node = node
                    .named_child("effects")
                    .and_then(|effects| effects.named_child("font"))
                    .and_then(|font| font.named_child("size"))
                    .ok_or_else(|| {
                        KiCadSchematicImportError::Parse(format!("{field} text has no size"))
                    })?;
                Ok(SchematicGraphic::Text {
                    position,
                    text: node.atom_at(1).unwrap_or("").to_owned(),
                    size: self.number(size_node.atom_at(1), &format!("{field}.size"))?,
                    quarter_turns: self.drawing_turns(angle.div_euclid(900)),
                })
            }
            value => Err(KiCadSchematicImportError::Parse(format!(
                "{field} has unsupported HyperCircuit graphic kind {value}"
            ))),
        }
    }

    /// Read the local vertex sequence, preserving raw token order in the audit.
    fn library_polyline_points(
        &mut self,
        node: &Sexp,
        field: &str,
    ) -> Result<Vec<SchematicPoint>, KiCadSchematicImportError> {
        node.named_child("pts")
            .ok_or_else(|| KiCadSchematicImportError::Parse(format!("{field} has no points")))?
            .named_children("xy")
            .enumerate()
            .map(|(index, point)| {
                self.parse_xy(point, &format!("{field}.points[{index}]"))
                    .map(|point| self.drawing_point(point))
            })
            .collect()
    }

    /// Bind hierarchical labels to declared circuit ports after excluding
    /// the child-side boundary UUIDs discovered for this page.
    fn import_ports_excluding(
        &mut self,
        excluded_uuids: &BTreeSet<String>,
    ) -> Result<Vec<SchematicPortPlacement>, KiCadSchematicImportError> {
        self.root
            .named_children("hierarchical_label")
            .filter(|node| {
                node.named_child("uuid")
                    .and_then(|uuid| uuid.atom_at(1))
                    .is_none_or(|uuid| !excluded_uuids.contains(uuid))
            })
            .map(|node| {
                let id = node.atom_at(1).ok_or_else(|| {
                    KiCadSchematicImportError::Parse("hierarchical label has no name".into())
                })?;
                let port = PortId::new(id)
                    .map_err(|_| KiCadSchematicImportError::InvalidIdentifier(id.into()))?;
                if !self
                    .circuit
                    .ports
                    .iter()
                    .any(|candidate| candidate.id == port)
                {
                    return Err(KiCadSchematicImportError::InvalidIdentifier(id.into()));
                }
                let position = self.parse_at(node, &format!("ports[{id}].position"))?;
                Ok(SchematicPortPlacement { port, position })
            })
            .collect()
    }

    /// Read local labels with their native UUIDs before filtering generated ones.
    fn import_native_labels(&mut self) -> Result<Vec<NativeLabel>, KiCadSchematicImportError> {
        self.root
            .named_children("label")
            .map(|node| {
                let text = node
                    .atom_at(1)
                    .ok_or_else(|| KiCadSchematicImportError::Parse("label has no text".into()))?
                    .to_owned();
                let uuid = required_child_atom(node, "uuid", 1)?.to_owned();
                let position = self.parse_at(node, &format!("labels[{uuid}].position"))?;
                Ok(NativeLabel {
                    uuid,
                    text,
                    position,
                })
            })
            .collect()
    }

    /// Require label text to name a circuit net and derive a new drawing ID from its UUID.
    fn semantic_label(
        &self,
        label: &NativeLabel,
    ) -> Result<SchematicLabel, KiCadSchematicImportError> {
        let net = NetId::new(&label.text)
            .map_err(|_| KiCadSchematicImportError::InvalidIdentifier(label.text.clone()))?;
        if !self
            .circuit
            .nets
            .iter()
            .any(|candidate| candidate.id == net)
        {
            return Err(KiCadSchematicImportError::InvalidIdentifier(
                label.text.clone(),
            ));
        }
        let id = SchematicLabelId::new(format!("kicad-label-{}", label.uuid))
            .map_err(|_| KiCadSchematicImportError::InvalidIdentifier(label.uuid.clone()))?;
        Ok(SchematicLabel {
            id,
            net,
            position: label.position.clone(),
            text: label.text.clone(),
        })
    }

    /// Require a unique wire UUID and at least two points. Collect endpoint
    /// bindings and labels coincident with listed vertices. Exactly one distinct
    /// circuit net must remain. Unbound positions stay free junctions.
    fn import_wires(
        &mut self,
        layout: &SchematicLayout,
        labels: &[NativeLabel],
        nodes: &[&Sexp],
    ) -> Result<Vec<SchematicWire>, KiCadSchematicImportError> {
        let mut result = Vec::new();
        let mut ids = BTreeSet::new();
        for node in nodes {
            let uuid = required_child_atom(node, "uuid", 1)?;
            if !ids.insert(uuid) {
                return Err(KiCadSchematicImportError::Parse(format!(
                    "duplicate wire UUID {uuid}"
                )));
            }
            let points_node = node
                .named_child("pts")
                .ok_or_else(|| KiCadSchematicImportError::Parse("wire has no pts".into()))?;
            let points = points_node
                .named_children("xy")
                .enumerate()
                .map(|(index, point)| {
                    self.parse_xy(point, &format!("wires[{uuid}].points[{index}]"))
                })
                .collect::<Result<Vec<_>, _>>()?;
            if points.len() < 2 {
                return Err(KiCadSchematicImportError::Parse(format!(
                    "wire {uuid} has fewer than two points"
                )));
            }
            let from_evidence = endpoint_for(layout, self.circuit, &points[0], uuid)?;
            let to_evidence = endpoint_for(
                layout,
                self.circuit,
                points.last().expect("wire has two points"),
                uuid,
            )?;
            let mut nets = Vec::new();
            if let Some((_, net)) = &from_evidence {
                nets.push(net.clone());
            }
            if let Some((_, net)) = &to_evidence {
                nets.push(net.clone());
            }
            for label in labels {
                if any_schematic_point_equal(&points, &label.position).ok_or_else(|| {
                    KiCadSchematicImportError::IndeterminateGeometry(format!(
                        "wire {uuid} label incidence"
                    ))
                })? && let Ok(net) = NetId::new(&label.text)
                    && self
                        .circuit
                        .nets
                        .iter()
                        .any(|candidate| candidate.id == net)
                {
                    nets.push(net);
                }
            }
            nets.sort();
            nets.dedup();
            if nets.len() != 1 {
                return Err(KiCadSchematicImportError::UnresolvedWireNet(uuid.into()));
            }
            let net = nets.remove(0);
            let from = from_evidence
                .map(|evidence| evidence.0)
                .unwrap_or_else(|| SchematicEndpoint::Junction(points[0].clone()));
            let to = to_evidence.map(|evidence| evidence.0).unwrap_or_else(|| {
                SchematicEndpoint::Junction(points.last().expect("wire has two points").clone())
            });
            result.push(SchematicWire {
                id: SchematicWireId::new(format!("kicad-wire-{uuid}"))
                    .map_err(|_| KiCadSchematicImportError::InvalidIdentifier(uuid.into()))?,
                net,
                from,
                waypoints: points[1..points.len() - 1].to_vec(),
                to,
            });
        }
        Ok(result)
    }

    /// Read an absolute placement anchor independently of its optional angle.
    fn parse_at(
        &mut self,
        node: &Sexp,
        field: &str,
    ) -> Result<SchematicPoint, KiCadSchematicImportError> {
        self.parse_named_point(node, "at", field)
    }

    /// Require the named point record and audit its two coordinate tokens.
    fn parse_named_point(
        &mut self,
        node: &Sexp,
        name: &str,
        field: &str,
    ) -> Result<SchematicPoint, KiCadSchematicImportError> {
        let point = node
            .named_child(name)
            .ok_or_else(|| KiCadSchematicImportError::Parse(format!("missing {field}")))?;
        self.parse_xy(point, field)
    }

    /// Parse X and Y in file order before any library-frame conversion.
    fn parse_xy(
        &mut self,
        node: &Sexp,
        field: &str,
    ) -> Result<SchematicPoint, KiCadSchematicImportError> {
        let x = self.number(node.atom_at(1), &format!("{field}.x"))?;
        let y = self.number(node.atom_at(2), &format!("{field}.y"))?;
        Ok(SchematicPoint::new(x, y))
    }

    /// Parse a required scalar directly as a Hyperreal and audit its spelling.
    /// A failed parse retains the field and the rejected token.
    fn number(
        &mut self,
        token: Option<&str>,
        field: &str,
    ) -> Result<Real, KiCadSchematicImportError> {
        let token =
            token.ok_or_else(|| KiCadSchematicImportError::Parse(format!("missing {field}")))?;
        let value =
            Real::from_str(token).map_err(|_| KiCadSchematicImportError::InvalidNumber {
                field: field.into(),
                token: token.into(),
            })?;
        self.numeric_imports.push(KiCadSchematicNumericImport {
            field: field.into(),
            token: token.into(),
        });
        Ok(value)
    }
}

/// Page content staged before combining shared definitions and resolving wires.
struct PagePartial {
    /// Package key used to revisit the native wire records.
    filename: String,
    /// Retained page ID for assigning members and selecting local boundaries.
    sheet: SchematicSheetId,
    /// Referenced units reconciled with other copies by definition identity.
    symbol_definitions: Vec<SchematicSymbolDefinition>,
    /// Placements visible to endpoint searches on this page.
    symbols: Vec<SchematicSymbol>,
    /// Circuit port anchors on this page after boundary filtering.
    ports: Vec<SchematicPortPlacement>,
    /// Editable annotations with generated IDs.
    labels: Vec<SchematicLabel>,
    /// All local labels, including synthetic net evidence.
    native_labels: Vec<NativeLabel>,
}

/// Pending depth-first traversal action for an in-memory Sheetfile graph.
enum BookVisit {
    /// Resolve a file and schedule its children in native order.
    Enter {
        /// Basename requested by a parent or the root caller.
        filename: String,
        /// Owning page, absent only on the initial root visit.
        parent: Option<SchematicSheetId>,
    },
    /// Retire a file from the active path after its last child.
    Leave(
        /// Basename now complete and unavailable for a second placement.
        String,
    ),
}

/// Package traversal and accumulated book evidence over borrowed parsed roots.
struct BookImporter<'a> {
    /// Legacy library assumptions combined once per definition across files.
    legacy: BTreeSet<SchematicSymbolDefinitionId>,
    /// Parsed files keyed by caller-supplied basenames.
    roots: &'a BTreeMap<String, Sexp>,
    /// Authoritative instance and net declarations across pages.
    circuit: &'a Circuit,
    /// Active path used to distinguish cycles from repeated placements.
    visiting: BTreeSet<String>,
    /// Completed file names for reuse checks and unreachable-file reporting.
    visited: BTreeSet<String>,
    /// Page identities already assigned to a file.
    claimed_sheets: BTreeSet<SchematicSheetId>,
    /// Discovered hierarchy with membership populated after local resolution.
    sheets: Vec<SchematicSheet>,
    /// Both boundary anchors for each verified child link.
    sheet_ports: Vec<SchematicSheetPort>,
    /// Connections reconstructed from paired metadata and native names.
    sheet_links: Vec<SchematicSheetLink>,
    /// Reachable file identities in preorder.
    files: Vec<KiCadSchematicSheetImport>,
    /// Boundary, drawing and wire coordinate spellings in consumption order.
    numeric_imports: Vec<KiCadSchematicNumericImport>,
}

impl<'a> BookImporter<'a> {
    /// Start with no claimed page identities or visited files.
    fn new(roots: &'a BTreeMap<String, Sexp>, circuit: &'a Circuit) -> Self {
        Self {
            roots,
            circuit,
            legacy: BTreeSet::new(),
            visiting: BTreeSet::new(),
            visited: BTreeSet::new(),
            claimed_sheets: BTreeSet::new(),
            sheets: Vec::new(),
            sheet_ports: Vec::new(),
            sheet_links: Vec::new(),
            files: Vec::new(),
            numeric_imports: Vec::new(),
        }
    }

    /// Discover the hierarchy, read placements and annotations and reconcile
    /// shared definitions. Resolve wires against their own page only, then
    /// validate the complete book and list unreferenced files.
    fn import(
        mut self,
        root_filename: &str,
    ) -> Result<KiCadSchematicBookImportReport, KiCadSchematicImportError> {
        if !self.circuit.validate().is_valid() {
            return Err(KiCadSchematicImportError::InvalidImportedLayout { issue_count: 1 });
        }
        self.discover(root_filename)?;

        let mut partials = Vec::with_capacity(self.files.len());
        for file in &self.files {
            let root = self
                .roots
                .get(&file.filename)
                .ok_or_else(|| KiCadSchematicImportError::MissingBookFile(file.filename.clone()))?;
            let excluded = self
                .sheet_ports
                .iter()
                .filter(|port| {
                    port.sheet == file.sheet
                        && self
                            .sheet_links
                            .iter()
                            .any(|link| link.child_port == port.id)
                })
                .map(|port| stable_uuid(&format!("sheet-label:{}", port.id.as_str())))
                .collect::<BTreeSet<_>>();
            let mut importer = SchematicImporter::new(root, self.circuit);
            let libraries = importer.library_symbols()?;
            let (symbol_definitions, symbols) = importer.import_symbols(&libraries)?;
            let ports = importer.import_ports_excluding(&excluded)?;
            let native_labels = importer.import_native_labels()?;
            let native_wires = root.named_children("wire").collect::<Vec<_>>();
            let synthetic = native_wires
                .iter()
                .filter_map(|wire| wire.named_child("uuid")?.atom_at(1))
                .map(|uuid| stable_uuid(&format!("synthetic-net-label:{uuid}")))
                .collect::<BTreeSet<_>>();
            let labels = native_labels
                .iter()
                .filter(|label| !synthetic.contains(&label.uuid))
                .map(|label| importer.semantic_label(label))
                .collect::<Result<Vec<_>, _>>()?;
            self.numeric_imports.extend(importer.numeric_imports);
            self.legacy.extend(importer.legacy);
            partials.push(PagePartial {
                filename: file.filename.clone(),
                sheet: file.sheet.clone(),
                symbol_definitions,
                symbols,
                ports,
                labels,
                native_labels,
            });
        }

        let mut layout = SchematicLayout {
            sheets: self.sheets,
            sheet_ports: self.sheet_ports,
            sheet_links: self.sheet_links,
            ..SchematicLayout::default()
        };
        for partial in &partials {
            for definition in &partial.symbol_definitions {
                if let Some(existing) = layout
                    .symbol_definitions
                    .iter()
                    .find(|candidate| candidate.id == definition.id)
                {
                    if existing != definition {
                        return Err(KiCadSchematicImportError::InvalidBookMetadata(format!(
                            "symbol definition {} differs between schematic pages",
                            definition.id.as_str()
                        )));
                    }
                } else {
                    layout.symbol_definitions.push(definition.clone());
                }
            }
            layout.symbols.extend(partial.symbols.iter().cloned());
            layout.ports.extend(partial.ports.iter().cloned());
            layout.labels.extend(partial.labels.iter().cloned());
        }

        for partial in partials {
            let root = self.roots.get(&partial.filename).ok_or_else(|| {
                KiCadSchematicImportError::MissingBookFile(partial.filename.clone())
            })?;
            let nodes = root.named_children("wire").collect::<Vec<_>>();
            let page_layout = SchematicLayout {
                symbol_definitions: partial.symbol_definitions.clone(),
                symbols: partial.symbols.clone(),
                ports: partial.ports.clone(),
                sheet_ports: layout
                    .sheet_ports
                    .iter()
                    .filter(|port| port.sheet == partial.sheet)
                    .cloned()
                    .collect(),
                ..SchematicLayout::default()
            };
            let mut importer = SchematicImporter::new(root, self.circuit);
            let wires = coalesce_native_wires(importer.import_wires(
                &page_layout,
                &partial.native_labels,
                &nodes,
            )?)?;
            self.numeric_imports.extend(importer.numeric_imports);
            let sheet = layout
                .sheets
                .iter_mut()
                .find(|sheet| sheet.id == partial.sheet)
                .ok_or_else(|| {
                    KiCadSchematicImportError::InvalidBookMetadata(format!(
                        "page {} disappeared during import",
                        partial.sheet.as_str()
                    ))
                })?;
            sheet.symbols = partial
                .symbols
                .iter()
                .map(|symbol| symbol.id.clone())
                .collect();
            sheet.ports = partial.ports.iter().map(|port| port.port.clone()).collect();
            sheet.labels = partial
                .labels
                .iter()
                .map(|label| label.id.clone())
                .collect();
            sheet.wires = wires.iter().map(|wire| wire.id.clone()).collect();
            layout.wires.extend(wires);
        }

        let validation = layout.validate(self.circuit);
        if !validation.is_valid() {
            return Err(KiCadSchematicImportError::InvalidImportedLayout {
                issue_count: validation.issues.len(),
            });
        }
        let mut omissions: Vec<_> = self
            .legacy
            .into_iter()
            .map(|definition| KiCadSchematicImportOmission::LegacyDrawingFrame { definition })
            .collect();
        if !layout.wires.is_empty() {
            omissions.push(KiCadSchematicImportOmission::GeneratedWireIdentities {
                count: layout.wires.len(),
            });
        }
        if !layout.labels.is_empty() {
            omissions.push(KiCadSchematicImportOmission::GeneratedLabelIdentities {
                count: layout.labels.len(),
            });
        }
        let unreferenced = self
            .roots
            .keys()
            .filter(|filename| !self.visited.contains(*filename))
            .cloned()
            .collect::<Vec<_>>();
        if !unreferenced.is_empty() {
            omissions.push(KiCadSchematicImportOmission::UnreferencedFiles {
                filenames: unreferenced,
            });
        }
        Ok(KiCadSchematicBookImportReport {
            layout,
            files: self.files,
            numeric_imports: self.numeric_imports,
            omissions,
        })
    }

    /// Visit each reachable file in preorder using an explicit stack.
    /// An active file signals a cycle. A completed file cannot be placed
    /// again because each retained sheet has at most one parent.
    fn discover(&mut self, root_filename: &str) -> Result<(), KiCadSchematicImportError> {
        let mut stack = vec![BookVisit::Enter {
            filename: root_filename.to_owned(),
            parent: None,
        }];
        while let Some(visit) = stack.pop() {
            let (filename, parent) = match visit {
                BookVisit::Enter { filename, parent } => (filename, parent),
                BookVisit::Leave(filename) => {
                    self.visiting.remove(&filename);
                    self.visited.insert(filename);
                    continue;
                }
            };
            if self.visited.contains(&filename) {
                return Err(KiCadSchematicImportError::InvalidBookMetadata(format!(
                    "repeated Sheetfile {filename}"
                )));
            }
            if !self.visiting.insert(filename.clone()) {
                return Err(KiCadSchematicImportError::BookFileCycle(filename));
            }
            let root = self
                .roots
                .get(&filename)
                .ok_or_else(|| KiCadSchematicImportError::MissingBookFile(filename.clone()))?;
            let (sheet, title, file_uuid) = file_sheet_metadata(root, &filename)?;
            if !self.claimed_sheets.insert(sheet.clone()) {
                return Err(KiCadSchematicImportError::DuplicateBookSheet(sheet));
            }
            let children = self.child_descriptors(root, &sheet, &filename)?;
            self.files.push(KiCadSchematicSheetImport {
                sheet: sheet.clone(),
                filename: filename.clone(),
                file_uuid,
            });
            stack.push(BookVisit::Leave(filename));
            for child in children.into_iter().rev() {
                stack.push(BookVisit::Enter {
                    filename: child,
                    parent: Some(sheet.clone()),
                });
            }
            self.sheets.push(SchematicSheet {
                id: sheet,
                title,
                parent,
                symbols: Vec::new(),
                ports: Vec::new(),
                wires: Vec::new(),
                labels: Vec::new(),
            });
        }
        Ok(())
    }

    /// Resolve each child file and claimed identity, then check ordered link
    /// records against native pin UUIDs, pin names and child labels.
    /// Collect both boundary placements before any page resolves its wires.
    fn child_descriptors(
        &mut self,
        root: &Sexp,
        parent_sheet: &SchematicSheetId,
        parent_filename: &str,
    ) -> Result<Vec<String>, KiCadSchematicImportError> {
        let mut children = Vec::new();
        for sheet_node in root.named_children("sheet") {
            let child_filename = property(sheet_node, "Sheetfile")
                .ok_or_else(|| {
                    KiCadSchematicImportError::InvalidBookMetadata(format!(
                        "{parent_filename}: sheet object has no Sheetfile"
                    ))
                })?
                .to_owned();
            let child_id_text = property(sheet_node, CHILD_SHEET_ID_PROPERTY).ok_or_else(|| {
                KiCadSchematicImportError::InvalidBookMetadata(format!(
                    "{parent_filename}: sheet object has no {CHILD_SHEET_ID_PROPERTY}"
                ))
            })?;
            let child_id = SchematicSheetId::new(child_id_text)
                .map_err(|_| KiCadSchematicImportError::InvalidIdentifier(child_id_text.into()))?;
            let child_root = self.roots.get(&child_filename).ok_or_else(|| {
                KiCadSchematicImportError::MissingBookFile(child_filename.clone())
            })?;
            let (claimed_child, _, _) = file_sheet_metadata(child_root, &child_filename)?;
            if claimed_child != child_id {
                return Err(KiCadSchematicImportError::InvalidBookMetadata(format!(
                    "{parent_filename}: Sheetfile {child_filename:?} claims sheet {}, expected {}",
                    claimed_child.as_str(),
                    child_id.as_str()
                )));
            }
            let mut link_properties = sheet_node
                .named_children("property")
                .filter_map(|property| {
                    let name = property.atom_at(1)?;
                    let index = name
                        .strip_prefix(SHEET_LINK_PROPERTY_PREFIX)?
                        .parse()
                        .ok()?;
                    Some((index, property.atom_at(2).unwrap_or("").to_owned()))
                })
                .collect::<Vec<(usize, String)>>();
            link_properties.sort_by_key(|(index, _)| *index);
            let pins = sheet_node.named_children("pin").collect::<Vec<_>>();
            if link_properties.len() != pins.len() {
                return Err(KiCadSchematicImportError::InvalidBookMetadata(format!(
                    "{parent_filename}: child sheet {} has {} link records but {} pins",
                    child_id.as_str(),
                    link_properties.len(),
                    pins.len()
                )));
            }
            for (offset, ((index, encoded), pin_node)) in
                link_properties.iter().zip(pins).enumerate()
            {
                if *index != offset + 1 {
                    return Err(KiCadSchematicImportError::InvalidBookMetadata(format!(
                        "{parent_filename}: expected consecutive one-based link numbers"
                    )));
                }
                let fields = decode_fields(encoded)?;
                if fields.len() != 6 {
                    return Err(KiCadSchematicImportError::InvalidBookMetadata(format!(
                        "{parent_filename}: child sheet {} link record has {} fields",
                        child_id.as_str(),
                        fields.len()
                    )));
                }
                let link_id = SchematicSheetLinkId::new(&fields[0])
                    .map_err(|_| KiCadSchematicImportError::InvalidIdentifier(fields[0].clone()))?;
                let parent_port_id = SchematicSheetPortId::new(&fields[1])
                    .map_err(|_| KiCadSchematicImportError::InvalidIdentifier(fields[1].clone()))?;
                let child_port_id = SchematicSheetPortId::new(&fields[2])
                    .map_err(|_| KiCadSchematicImportError::InvalidIdentifier(fields[2].clone()))?;
                let net = NetId::new(&fields[5])
                    .map_err(|_| KiCadSchematicImportError::InvalidIdentifier(fields[5].clone()))?;
                if !self
                    .circuit
                    .nets
                    .iter()
                    .any(|candidate| candidate.id == net)
                {
                    return Err(KiCadSchematicImportError::InvalidIdentifier(
                        fields[5].clone(),
                    ));
                }
                let parent_position = book_at(
                    pin_node,
                    &format!(
                        "{parent_filename}.sheet[{}].pin[{}]",
                        child_id.as_str(),
                        parent_port_id.as_str()
                    ),
                    &mut self.numeric_imports,
                )?;
                let expected_label_uuid =
                    stable_uuid(&format!("sheet-label:{}", child_port_id.as_str()));
                let child_label = child_root
                    .named_children("hierarchical_label")
                    .find(|label| {
                        label.named_child("uuid").and_then(|uuid| uuid.atom_at(1))
                            == Some(expected_label_uuid.as_str())
                    })
                    .ok_or_else(|| {
                        KiCadSchematicImportError::InvalidBookMetadata(format!(
                            "{child_filename}: missing hierarchical label for port {}",
                            child_port_id.as_str()
                        ))
                    })?;
                let expected_pin_uuid =
                    stable_uuid(&format!("sheet-pin:{}", parent_port_id.as_str()));
                if pin_node.atom_at(1) != Some(fields[4].as_str())
                    || child_label.atom_at(1) != Some(fields[4].as_str())
                    || required_child_atom(pin_node, "uuid", 1)? != expected_pin_uuid
                {
                    return Err(KiCadSchematicImportError::InvalidBookMetadata(format!(
                        "{}: pin or child label disagrees with link {}",
                        parent_filename,
                        link_id.as_str()
                    )));
                }
                let child_position = book_at(
                    child_label,
                    &format!("{child_filename}.sheet_port[{}]", child_port_id.as_str()),
                    &mut self.numeric_imports,
                )?;
                self.sheet_ports.push(SchematicSheetPort {
                    id: parent_port_id.clone(),
                    sheet: parent_sheet.clone(),
                    net: net.clone(),
                    name: fields[3].clone(),
                    position: parent_position,
                });
                self.sheet_ports.push(SchematicSheetPort {
                    id: child_port_id.clone(),
                    sheet: child_id.clone(),
                    net,
                    name: fields[4].clone(),
                    position: child_position,
                });
                self.sheet_links.push(SchematicSheetLink {
                    id: link_id,
                    parent_port: parent_port_id,
                    child_port: child_port_id,
                });
            }
            children.push(child_filename);
        }
        Ok(children)
    }
}

/// Examine coincident pins, circuit ports and sheet boundaries. Keep the
/// first typed endpoint in that order if all agree on one net. Report a
/// conflict or undecided incidence instead of treating it as a free junction.
fn endpoint_for(
    layout: &SchematicLayout,
    circuit: &Circuit,
    point: &SchematicPoint,
    wire: &str,
) -> Result<Option<(SchematicEndpoint, NetId)>, KiCadSchematicImportError> {
    let mut result = None;
    let mut consider = |endpoint: SchematicEndpoint, net: NetId| {
        if let Some((_, current)) = &result {
            if *current != net {
                return Err(KiCadSchematicImportError::UnresolvedWireNet(
                    wire.to_owned(),
                ));
            }
        } else {
            result = Some((endpoint, net));
        }
        Ok(())
    };
    for symbol in &layout.symbols {
        let instance = circuit
            .instances
            .iter()
            .find(|candidate| candidate.id == symbol.instance)
            .ok_or_else(|| {
                KiCadSchematicImportError::InvalidIdentifier(symbol.instance.as_str().into())
            })?;
        let Some(unit) = layout.symbol_unit(symbol) else {
            continue;
        };
        for pin in &unit.pins {
            if schematic_points_equal(&endpoint_pin_point(symbol, pin), point).ok_or_else(|| {
                KiCadSchematicImportError::IndeterminateGeometry(format!(
                    "symbol {} pin {} incidence",
                    symbol.id.as_str(),
                    pin.pin.as_str()
                ))
            })? {
                let net = instance
                    .pins
                    .iter()
                    .find(|binding| binding.pin == pin.pin)
                    .ok_or_else(|| {
                        KiCadSchematicImportError::InvalidIdentifier(pin.pin.as_str().into())
                    })?
                    .net
                    .clone();
                consider(
                    SchematicEndpoint::Pin {
                        symbol: symbol.id.clone(),
                        pin: pin.pin.clone(),
                    },
                    net,
                )?;
            }
        }
    }
    for port in &layout.ports {
        if schematic_points_equal(&port.position, point).ok_or_else(|| {
            KiCadSchematicImportError::IndeterminateGeometry(format!(
                "port {} incidence",
                port.port.as_str()
            ))
        })? {
            let net = circuit
                .ports
                .iter()
                .find(|candidate| candidate.id == port.port)
                .ok_or_else(|| {
                    KiCadSchematicImportError::InvalidIdentifier(port.port.as_str().into())
                })?
                .net
                .clone();
            consider(SchematicEndpoint::Port(port.port.clone()), net)?;
        }
    }
    for port in &layout.sheet_ports {
        if schematic_points_equal(&port.position, point).ok_or_else(|| {
            KiCadSchematicImportError::IndeterminateGeometry(format!(
                "sheet port {} incidence",
                port.id.as_str()
            ))
        })? {
            consider(
                SchematicEndpoint::SheetPort(port.id.clone()),
                port.net.clone(),
            )?;
        }
    }
    Ok(result)
}

/// Compare X before Y under the strict circuit policy, propagating refusal.
fn schematic_points_equal(first: &SchematicPoint, second: &SchematicPoint) -> Option<bool> {
    Some(first.x.predicate_eq(&second.x)? && first.y.predicate_eq(&second.y)?)
}

/// A decided match suffices. Without a match, preserve any unresolved comparison.
fn any_schematic_point_equal(points: &[SchematicPoint], target: &SchematicPoint) -> Option<bool> {
    let mut indeterminate = false;
    for point in points {
        match schematic_points_equal(point, target) {
            Some(true) => return Some(true),
            Some(false) => {}
            None => indeterminate = true,
        }
    }
    if indeterminate { None } else { Some(false) }
}

/// Use a default box for a linkless sheet. Otherwise place the right edge at
/// maximum X with twenty extra horizontal units and 2.54 above and below.
/// This bounds the anchors without redistributing them along a single edge.
fn generated_sheet_box(
    points: &[SchematicPoint],
) -> Result<(SchematicPoint, Real, Real), KiCadSchematicExportError> {
    if points.is_empty() {
        return Ok((
            SchematicPoint::new(Real::from(20), Real::from(20)),
            Real::from(40),
            Real::from(20),
        ));
    }
    let mut min_x = points[0].x.clone();
    let mut max_x = points[0].x.clone();
    let mut min_y = points[0].y.clone();
    let mut max_y = points[0].y.clone();
    for point in &points[1..] {
        if less_than(&point.x, &min_x)? {
            min_x = point.x.clone();
        }
        if less_than(&max_x, &point.x)? {
            max_x = point.x.clone();
        }
        if less_than(&point.y, &min_y)? {
            min_y = point.y.clone();
        }
        if less_than(&max_y, &point.y)? {
            max_y = point.y.clone();
        }
    }
    let vertical_margin =
        (Real::from(127) / Real::from(50)).map_err(|_| KiCadSchematicExportError::InvalidDesign)?;
    let origin = SchematicPoint::new(
        min_x.clone() - Real::from(20),
        min_y.clone() - vertical_margin.clone(),
    );
    let width = max_x - min_x + Real::from(20);
    let height = max_y - min_y + vertical_margin.clone() + vertical_margin;
    Ok((origin, width, height))
}

/// Compare sheet extrema strictly and retain the reason for an unknown order.
fn less_than(left: &Real, right: &Real) -> Result<bool, KiCadSchematicExportError> {
    crate::predicate::required_order(left, right)
        .map(|order| order.is_lt())
        .map_err(|reason| KiCadSchematicExportError::UndecidedGeometry {
            field: "child sheet bounds".into(),
            needed: reason.needed,
            stage: reason.stage,
        })
}

/// Require a nonempty stem and lowercase native suffix without path separators
/// or control characters. This is a package key check, not an OS path validator.
fn valid_kicad_filename(filename: &str) -> bool {
    !filename.is_empty()
        && filename.ends_with(".kicad_sch")
        && !filename.chars().any(char::is_control)
        && !filename.contains('/')
        && !filename.contains('\\')
        && filename != ".kicad_sch"
}

/// Lowercase ASCII letters and collapse unsupported runs to a dash.
/// The page number disambiguates identical slugs, including the `sheet` fallback.
fn filename_slug(value: &str) -> String {
    let mut output = String::new();
    for character in value.chars() {
        if character.is_ascii_alphanumeric() || character == '-' || character == '_' {
            output.push(character.to_ascii_lowercase());
        } else if !output.ends_with('-') {
            output.push('-');
        }
    }
    let output = output.trim_matches('-');
    if output.is_empty() {
        "sheet".into()
    } else {
        output.into()
    }
}

/// Concatenate UTF-8 byte lengths, colons and payloads so delimiters in names survive.
fn encode_fields(fields: &[&str]) -> String {
    let mut output = String::new();
    for field in fields {
        write!(output, "{}:{field}", field.len()).expect("writing a String cannot fail");
    }
    output
}

/// Decode every length-delimited UTF-8 field, rejecting malformed lengths or truncation.
fn decode_fields(encoded: &str) -> Result<Vec<String>, KiCadSchematicImportError> {
    let mut remaining = encoded;
    let mut fields = Vec::new();
    while !remaining.is_empty() {
        let colon = remaining.find(':').ok_or_else(|| {
            KiCadSchematicImportError::InvalidBookMetadata(
                "length-prefixed link field has no ':'".into(),
            )
        })?;
        let length = remaining[..colon].parse::<usize>().map_err(|_| {
            KiCadSchematicImportError::InvalidBookMetadata(
                "length-prefixed link field has invalid length".into(),
            )
        })?;
        remaining = &remaining[colon + 1..];
        let value = remaining.get(..length).ok_or_else(|| {
            KiCadSchematicImportError::InvalidBookMetadata(
                "length-prefixed link field is truncated".into(),
            )
        })?;
        if !remaining.is_char_boundary(length) {
            return Err(KiCadSchematicImportError::InvalidBookMetadata(
                "length-prefixed link field splits UTF-8".into(),
            ));
        }
        fields.push(value.to_owned());
        remaining = &remaining[length..];
    }
    Ok(fields)
}

/// Read page title, retained identity from comment one and native file UUID.
fn file_sheet_metadata(
    root: &Sexp,
    filename: &str,
) -> Result<(SchematicSheetId, String, String), KiCadSchematicImportError> {
    let title_block = root.named_child("title_block").ok_or_else(|| {
        KiCadSchematicImportError::InvalidBookMetadata(format!("{filename}: missing title_block"))
    })?;
    let title = title_block
        .named_child("title")
        .and_then(|title| title.atom_at(1))
        .ok_or_else(|| {
            KiCadSchematicImportError::InvalidBookMetadata(format!(
                "{filename}: title_block has no title"
            ))
        })?
        .to_owned();
    let marker = title_block
        .named_children("comment")
        .find(|comment| comment.atom_at(1) == Some("1"))
        .and_then(|comment| comment.atom_at(2))
        .ok_or_else(|| {
            KiCadSchematicImportError::InvalidBookMetadata(format!(
                "{filename}: title_block has no sheet identity comment"
            ))
        })?;
    let id = marker
        .strip_prefix(SHEET_ID_COMMENT_PREFIX)
        .ok_or_else(|| {
            KiCadSchematicImportError::InvalidBookMetadata(format!(
                "{filename}: invalid sheet identity comment"
            ))
        })?;
    let sheet = SchematicSheetId::new(id)
        .map_err(|_| KiCadSchematicImportError::InvalidIdentifier(id.into()))?;
    let file_uuid = required_child_atom(root, "uuid", 1)?.to_owned();
    Ok((sheet, title, file_uuid))
}

/// Record both coordinates of a native sheet pin or child label in package evidence.
fn book_at(
    node: &Sexp,
    field: &str,
    imports: &mut Vec<KiCadSchematicNumericImport>,
) -> Result<SchematicPoint, KiCadSchematicImportError> {
    let at = node
        .named_child("at")
        .ok_or_else(|| KiCadSchematicImportError::Parse(format!("missing {field}.at")))?;
    let parse = |token: Option<&str>,
                 axis: &str,
                 imports: &mut Vec<KiCadSchematicNumericImport>|
     -> Result<Real, KiCadSchematicImportError> {
        let token = token
            .ok_or_else(|| KiCadSchematicImportError::Parse(format!("missing {field}.{axis}")))?;
        let value =
            Real::from_str(token).map_err(|_| KiCadSchematicImportError::InvalidNumber {
                field: format!("{field}.{axis}"),
                token: token.into(),
            })?;
        imports.push(KiCadSchematicNumericImport {
            field: format!("{field}.{axis}"),
            token: token.into(),
        });
        Ok(value)
    };
    Ok(SchematicPoint::new(
        parse(at.atom_at(1), "x", imports)?,
        parse(at.atom_at(2), "y", imports)?,
    ))
}

/// Drop adjacent equal points and forward collinear interior vertices.
/// Keep reversals and unproved simplifications in the authored sequence.
fn simplify_polyline(points: Vec<SchematicPoint>) -> Vec<SchematicPoint> {
    let mut result = Vec::with_capacity(points.len());
    for point in points {
        if result.last() == Some(&point) {
            continue;
        }
        while result.len() >= 2 {
            let first = &result[result.len() - 2];
            let middle = &result[result.len() - 1];
            let first_dx = middle.x.clone() - first.x.clone();
            let first_dy = middle.y.clone() - first.y.clone();
            let second_dx = point.x.clone() - middle.x.clone();
            let second_dy = point.y.clone() - middle.y.clone();
            let cross = first_dx.clone() * second_dy.clone() - first_dy.clone() * second_dx.clone();
            let dot = first_dx * second_dx + first_dy * second_dy;
            if cross.predicate_sign() == Some(RealSign::Zero)
                && matches!(
                    dot.predicate_sign(),
                    Some(RealSign::Zero | RealSign::Positive)
                )
            {
                result.pop();
            } else {
                break;
            }
        }
        result.push(point);
    }
    result
}

/// One free wire end, compared only with other ends on the same page and net.
struct JunctionEnd<'a> {
    /// Logical net established from pin, port or label evidence.
    net: &'a NetId,
    /// Exact coordinate parsed from the native vertex.
    point: &'a SchematicPoint,
    /// Input wire index and endpoint slot (zero for start, one for end).
    slot: (usize, usize),
}

/// Join maximal unbranched runs without using display strings as identity.
/// Sort the free ends once, then link only groups of exactly two distinct
/// wires. A cycle starts at its earliest segment. For open runs preserve
/// that segment's direction and identity, including when it lies inside
/// the chain. Sorting takes O(n log n) comparisons and linear storage
/// apart from scalar work. Refuse an unresolved coordinate order.
fn coalesce_native_wires(
    wires: Vec<SchematicWire>,
) -> Result<Vec<SchematicWire>, KiCadSchematicImportError> {
    let mut ends = Vec::new();
    for (index, wire) in wires.iter().enumerate() {
        for (side, endpoint) in [&wire.from, &wire.to].into_iter().enumerate() {
            if let SchematicEndpoint::Junction(point) = endpoint {
                ends.push(JunctionEnd {
                    net: &wire.net,
                    point,
                    slot: (index, side),
                });
            }
        }
    }
    if ends.len() < 2 {
        return Ok(wires);
    }
    let compare = |a: &JunctionEnd<'_>, b: &JunctionEnd<'_>| {
        let net = a.net.cmp(b.net);
        if !net.is_eq() {
            return Some(net);
        }
        let x = a.point.x.predicate_cmp(&b.point.x)?;
        if x.is_eq() {
            a.point.y.predicate_cmp(&b.point.y)
        } else {
            Some(x)
        }
    };
    let refused = || KiCadSchematicImportError::IndeterminateGeometry("junction order".into());
    crate::predicate::try_sort_by(&mut ends, compare).ok_or_else(refused)?;
    let mut links = vec![[None; 2]; wires.len()];
    let mut start = 0;
    let mut joins = 0;
    while start < ends.len() {
        let mut stop = start + 1;
        while stop < ends.len()
            && compare(&ends[start], &ends[stop])
                .ok_or_else(refused)?
                .is_eq()
        {
            stop += 1;
        }
        if let [a, b] = &ends[start..stop]
            && a.slot.0 != b.slot.0
        {
            links[a.slot.0][a.slot.1] = Some(b.slot);
            links[b.slot.0][b.slot.1] = Some(a.slot);
            joins += 1;
        }
        start = stop;
    }
    if joins == 0 {
        return Ok(wires);
    }
    drop(ends);
    let mut pending = wires.into_iter().map(Some).collect::<Vec<_>>();
    let mut result = Vec::with_capacity(pending.len() - joins);
    for seed in 0..pending.len() {
        let Some(seed_wire) = pending[seed].as_ref() else {
            continue;
        };
        let id = seed_wire.id.clone();
        let (mut index, mut entry) = (seed, 0);
        // Walk backwards to an open end or once around a cycle.
        while let Some((prev, side)) = links[index][entry] {
            if prev == seed {
                index = seed;
                entry = 0;
                break;
            }
            index = prev;
            entry = 1 - side;
        }
        let mut wire = orient_wire(pending[index].take().expect("disjoint chain"), entry == 1);
        wire.id = id;
        while let Some((next, side)) = links[index][1 - entry] {
            let Some(segment) = pending[next].take() else {
                break;
            };
            let segment = orient_wire(segment, side == 1);
            let SchematicEndpoint::Junction(shared) = wire.to else {
                unreachable!("only free ends are linked")
            };
            wire.waypoints.push(shared);
            wire.waypoints.extend(segment.waypoints);
            wire.to = segment.to;
            index = next;
            entry = side;
        }
        result.push(wire);
    }
    Ok(result)
}

/// Swap typed ends and reverse every intermediate point when joining backwards.
fn orient_wire(mut wire: SchematicWire, reverse: bool) -> SchematicWire {
    if reverse {
        std::mem::swap(&mut wire.from, &mut wire.to);
        wire.waypoints.reverse();
    }
    wire
}

/// Read the first immediate property of this name, ignoring nested graphics.
fn property<'a>(node: &'a Sexp, name: &str) -> Option<&'a str> {
    node.named_children("property")
        .find(|property| property.atom_at(1) == Some(name))
        .and_then(|property| property.atom_at(2))
}

/// Require an atom at the specified child index or report a structural failure.
fn required_child_atom<'a>(
    node: &'a Sexp,
    name: &str,
    index: usize,
) -> Result<&'a str, KiCadSchematicImportError> {
    node.named_child(name)
        .and_then(|child| child.atom_at(index))
        .ok_or_else(|| KiCadSchematicImportError::Parse(format!("missing {name}")))
}

/// Extend an exterior pin inward to the nominal body edge. An interior
/// or flush anchor gets zero length only after a decided comparison.
fn pin_lead_length(
    unit: &SchematicSymbolUnit,
    pin: &SchematicPinPlacement,
    definition: &SchematicSymbolDefinitionId,
) -> Result<Real, KiCadSchematicExportError> {
    let (distance, extent) = match pin.side {
        SchematicPinSide::Left => (-pin.position.x.clone(), &unit.body_width),
        SchematicPinSide::Right => (pin.position.x.clone(), &unit.body_width),
        SchematicPinSide::Top => (-pin.position.y.clone(), &unit.body_height),
        SchematicPinSide::Bottom => (pin.position.y.clone(), &unit.body_height),
    };
    let field = || {
        format!(
            "symbol_definitions[{}].units[{}].pins[{}].length",
            definition.as_str(),
            unit.unit,
            pin.pin.as_str()
        )
    };
    let half = (extent.clone() / Real::from(2)).map_err(|source| {
        KiCadSchematicExportError::Projection {
            field: field(),
            source,
        }
    })?;
    let candidate = distance - half;
    match hyperlimit::classify_real_sign(&candidate, crate::PREDICATE_POLICY) {
        hyperlimit::PredicateOutcome::Decided { value, .. } => {
            Ok(if value == hyperlimit::Sign::Positive {
                candidate
            } else {
                Real::zero()
            })
        }
        hyperlimit::PredicateOutcome::Unknown { needed, stage } => {
            Err(KiCadSchematicExportError::UndecidedGeometry {
                field: field(),
                needed,
                stage,
            })
        }
    }
}

/// Qualify the deterministic symbol name in the embedded Hypercircuit namespace.
fn library_id(id: &SchematicSymbolDefinitionId) -> String {
    format!("hypercircuit:{}", kicad_symbol_name(id))
}

/// Use an ASCII identifier derived from the drawing key, independent of its caption.
fn kicad_symbol_name(id: &SchematicSymbolDefinitionId) -> String {
    format!("hc_{}", stable_uuid(id.as_str()).replace('-', "_"))
}

/// Key the hidden nominal width or height by one-based unit number.
fn unit_body_property(unit: u16, dimension: &str) -> String {
    format!("HyperCircuit Unit {unit} Body {dimension}")
}

/// Preserve the original graphic kind across many-to-one native representations.
fn graphic_kind(graphic: &SchematicGraphic) -> &'static str {
    match graphic {
        SchematicGraphic::Line { .. } => "line",
        SchematicGraphic::Rectangle { .. } => "rectangle",
        SchematicGraphic::Circle { .. } => "circle",
        SchematicGraphic::Arc { .. } => "arc",
        SchematicGraphic::Polyline { .. } => "polyline",
        SchematicGraphic::Text { .. } => "text",
    }
}

/// Decode a numeric unit suffix only for drawing style one.
fn library_symbol_unit(node: &Sexp) -> Option<u16> {
    let name = node.atom_at(1)?;
    let mut fields = name.rsplit('_');
    let style = fields.next()?;
    let unit = fields.next()?;
    (style == "1").then(|| unit.parse().ok()).flatten()
}

/// Convert clockwise drawing turns to KiCad counterclockwise degrees
/// after widening. This handles `i8::MIN` without negating the input.
fn native_degrees(turns: i8) -> i32 {
    (-drawing_degrees(turns)).rem_euclid(360)
}

/// Aim the lead inward in the native Y-up library frame, in degrees.
fn pin_angle(side: SchematicPinSide) -> i32 {
    match side {
        SchematicPinSide::Left => 0,
        SchematicPinSide::Right => 180,
        SchematicPinSide::Top => 270,
        SchematicPinSide::Bottom => 90,
    }
}

/// Translate the authoritative logical pin role to its KiCad electrical keyword.
fn kicad_pin_kind(kind: PinElectricalKind) -> &'static str {
    match kind {
        PinElectricalKind::Input => "input",
        PinElectricalKind::Output => "output",
        PinElectricalKind::Bidirectional => "bidirectional",
        PinElectricalKind::Passive => "passive",
        PinElectricalKind::PowerInput => "power_in",
        PinElectricalKind::PowerOutput => "power_out",
        PinElectricalKind::OpenCollector => "open_collector",
        PinElectricalKind::OpenEmitter => "open_emitter",
        PinElectricalKind::NotConnected => "no_connect",
    }
}

/// Collapse power and ground roles onto the supported hierarchical label shapes.
fn port_shape(direction: PortDirection) -> &'static str {
    match direction {
        PortDirection::Input | PortDirection::PowerInput | PortDirection::Ground => "input",
        PortDirection::Output | PortDirection::PowerOutput => "output",
        PortDirection::Bidirectional => "bidirectional",
        PortDirection::Passive => "passive",
    }
}

/// Quote an S-expression string, escaping delimiters, backslashes and common whitespace.
fn quoted(value: &str) -> String {
    let mut output = String::with_capacity(value.len() + 2);
    output.push('"');
    for character in value.chars() {
        match character {
            '\\' => output.push_str("\\\\"),
            '"' => output.push_str("\\\""),
            '\n' => output.push_str("\\n"),
            '\r' => output.push_str("\\r"),
            '\t' => output.push_str("\\t"),
            other => output.push(other),
        }
    }
    output.push('"');
    output
}

/// Derive a stable UUID-shaped identifier from two seeded byte hashes.
/// The version and variant bits are fixed. This is neither cryptographic
/// authentication nor a proof of uniqueness.
fn stable_uuid(value: &str) -> String {
    /// Fold one byte stream with wrapping FNV-style multiplication.
    fn hash(seed: u64, bytes: &[u8]) -> u64 {
        let mut value = seed;
        for byte in bytes {
            value ^= u64::from(*byte);
            value = value.wrapping_mul(0x100000001b3);
        }
        value
    }
    let first = hash(0xcbf29ce484222325, value.as_bytes());
    let second = hash(0x84222325cbf29ce4, value.as_bytes());
    let mut bytes = [0u8; 16];
    bytes[..8].copy_from_slice(&first.to_be_bytes());
    bytes[8..].copy_from_slice(&second.to_be_bytes());
    bytes[6] = (bytes[6] & 0x0f) | 0x50;
    bytes[8] = (bytes[8] & 0x3f) | 0x80;
    format!(
        "{:02x}{:02x}{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}",
        bytes[0],
        bytes[1],
        bytes[2],
        bytes[3],
        bytes[4],
        bytes[5],
        bytes[6],
        bytes[7],
        bytes[8],
        bytes[9],
        bytes[10],
        bytes[11],
        bytes[12],
        bytes[13],
        bytes[14],
        bytes[15]
    )
}

/// Convert a failed text write to the exporter's formatting diagnostic.
fn formatting(_: std::fmt::Error) -> KiCadSchematicExportError {
    KiCadSchematicExportError::Formatting
}
