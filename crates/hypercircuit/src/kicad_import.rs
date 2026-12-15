//! Semantic KiCad PCB subset import with explicit assumptions and losses.
//!
//! `hyperdrc` parses KiCad into verification geometry. This module serves a
//! different boundary: editable circuit/layout intent. It therefore retains
//! source nets, footprint-local pads, placements, route centerlines, vias,
//! zones, and board contours instead of reverse-engineering those nouns from
//! flattened polygons. Board X and Y values stay in the file axes. Footprint
//! turns change sign, rear pad offsets recover local X and absolute pad angles
//! become local to the pattern. Numeric records keep the original file values.
//!
//! Import expects one exterior and strictly interior cutouts. Lines, midpoint
//! arcs and rectangles on `Edge.Cuts` can come from the board or its footprints.
//! Structural validation does not prove simple, nested boundaries, connectivity
//! of copper or manufacturability. Inspect omissions before editing or exporting.
//! The parser holds the source trees in memory and has no import-wide work limit.

use crate::predicate::RealPredicateExt as _;
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::{Display, Formatter};
use std::path::Path;

use hyperlattice::Point2;
use hyperpath::{ArcDirection, ExplicitCircularArc, LinePathSegment, TraceLayer};
use hyperreal::{Real, RealSign};

use crate::sexp;
use crate::{
    AdapterKind, BoardContour, BoardContourSegment, BoardId, BoardOutline, BoardSide, Circuit,
    CircuitId, CircuitInstance, CircuitInstanceId, ComponentId, CopperZone, DeviceModel,
    DeviceModelId, DeviceModelKind, DevicePin, DrillShape, LandPattern, LandPatternId,
    LandPatternPad, Net, NetClass, NetClassId, NetId, PadId, PadPinMap, PadShape, PartRef,
    Pcb3dModelReference, Pcb3dModelTransform, PcbDesignRules, PcbLayout, PcbPlacement, PcbRoute,
    PcbStackup, PcbVia, PinBinding, PinElectricalKind, PinRef, Plating, RouteId, StackupLayer,
    StackupLayerKind, TransientPolicy, ViaId, ZoneId,
};

/// Caller-controlled policy for source facts KiCad does not retain per layer.
#[derive(Clone, Debug, PartialEq)]
pub struct KiCadImportOptions {
    /// Stable identity assigned to the imported circuit graph.
    pub circuit_id: CircuitId,
    /// Stable identity assigned to the imported PCB.
    pub board_id: BoardId,
    /// Positive fallback for each conductor without a usable stackup entry.
    pub assumed_conductor_thickness: Real,
}

impl KiCadImportOptions {
    /// Store caller identities and fallback thickness. Import checks positivity even with a detailed stackup.
    pub fn new(
        circuit_id: CircuitId,
        board_id: BoardId,
        assumed_conductor_thickness: Real,
    ) -> Self {
        Self {
            circuit_id,
            board_id,
            assumed_conductor_thickness,
        }
    }
}

/// Record the original numeric token and the retained scalar display spelling.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct KiCadNumericImport {
    /// Semantic destination field.
    pub field: String,
    /// Original number without a rule unit, including project exponents and trailing zeros.
    pub source: String,
    /// Display of the retained value. Use the source token for numeric replay.
    pub exact: String,
}

/// Source intent absent from or unsupported by the semantic subset importer.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum KiCadImportOmission {
    /// Per-conductor thickness was supplied by import policy, not the file.
    AssumedConductorThickness {
        /// Declared copper layer name.
        layer: String,
    },
    /// Dielectric/material/finish stackup details were not reconstructed.
    DetailedStackup,
    /// The importer assigned positional identifiers independently of any KiCad UUIDs.
    GeneratedFeatureIds {
        /// Route, via or zone family.
        feature: String,
        /// Source route or via nodes, including omissions, or the number of emitted zones.
        count: usize,
    },
    /// A pad uses its declared size box as a substitute. Containment is unverified.
    UnsupportedPadShape {
        /// Source footprint library name.
        footprint: String,
        /// Logical pin text, with `~` for an unnamed pad.
        pad: String,
        /// Unrecognized KiCad shape token.
        shape: String,
    },
    /// A footprint graphic or non-pad semantic was not imported.
    FootprintGraphics {
        /// Library name whose drawing is absent from the land pattern.
        footprint: String,
    },
    /// No KiCad custom-design-rule companion was supplied.
    BoardRules,
    /// No KiCad project companion was supplied, so native class defaults were unavailable.
    ProjectNetClasses,
    /// A custom rule was outside the generated net-name constraint subset.
    UnsupportedDesignRule {
        /// Source rule name, or `<unnamed>` when absent.
        rule: String,
    },
    /// A native project class field is outside the retained PCB class subset.
    UnsupportedProjectNetClassField {
        /// Owning class name.
        net_class: String,
        /// Unrepresented microvia or differential-pair setting.
        field: String,
    },
    /// The assignment lacks a known net, a list of classes or any recognized candidate.
    UnsupportedProjectNetClassAssignment {
        /// Assignment key from the project file.
        net: String,
    },
    /// KiCad assigned one net to multiple classes, which hypercircuit cannot retain directly.
    CompositeProjectNetClassAssignment {
        /// Net receiving only the first candidate.
        net: String,
        /// Recognized names sorted by ascending priority, then by name.
        net_classes: Vec<String>,
    },
    /// A wildcard-capable project pattern cannot be treated as an exact assignment.
    UnsupportedProjectNetClassPattern {
        /// Unexpanded match expression, or `<invalid>`.
        pattern: String,
        /// Requested class, or `<invalid>`.
        net_class: String,
    },
    /// KiCad net names do not authoritatively identify the circuit ground net.
    GroundRoleNotInferred,
    /// Imported footprint pins use generic passive electrical classes.
    GenericPinElectricalKinds {
        /// Placed footprint count, including patterns without pads.
        footprints: usize,
    },
    /// A keepout zone remains outside the imported semantic subset.
    KeepoutZone,
    /// Copper without a declared logical net could not become a routed feature.
    UnconnectedCopper {
        /// Indexed segment, arc, via or zone in its source group.
        feature: String,
    },
    /// An Edge.Cuts item outside the line, midpoint arc and rectangle subset was skipped.
    UnsupportedEdgePrimitive {
        /// Source list head or `unknown`.
        primitive: String,
    },
    /// Repeated footprint library names had different retained pad definitions.
    DivergentLandPattern {
        /// Library name retained as the base of the instance-specific identifier.
        footprint: String,
    },
    /// The supported via subset did not reconstruct mask opening/tenting intent.
    ViaMaskIntentUnavailable {
        /// Via nodes encountered, including any omitted for missing nets.
        count: usize,
    },
    /// A KiCad midpoint arc could not be certified as one exact circular route arc.
    UnsupportedRouteArc {
        /// Zero-based position among top-level route arcs.
        index: usize,
    },
    /// Zone priority/fill/clearance/connection policy was defaulted by the subset importer.
    ZonePolicyDefaulted {
        /// Generated identifier of the polygon and layer pair.
        zone: String,
    },
}

/// Editable semantic design reconstructed from a supported KiCad PCB subset.
#[derive(Clone, Debug, PartialEq)]
pub struct KiCadImportReport {
    /// Reconstructed logical graph with generic passive footprint models.
    pub circuit: Circuit,
    /// Reconstructed retained PCB intent.
    pub layout: PcbLayout,
    /// Numbers consumed by the scalar parser in read order, including those on some omitted features.
    pub numeric_imports: Vec<KiCadNumericImport>,
    /// Assumptions and unsupported source intent.
    pub omissions: Vec<KiCadImportOmission>,
}

/// Failure to construct a structurally valid editable design.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum KiCadImportError {
    /// Malformed source, unsupported companion schema or missing required information.
    Parse(
        /// Parser or field diagnostic.
        String,
    ),
    /// A nonzero code had no corresponding name anywhere in the board.
    UnknownNetCode(
        /// Unresolved code on a copper feature or pad.
        i32,
    ),
    /// A single code, zone or logical pin would have inconsistent connectivity.
    ConflictingNet {
        /// Net code, zone label or footprint pin where agreement was required.
        field: String,
        /// First identity encountered. `None` denotes an unconnected terminal.
        first: Option<NetId>,
        /// Incompatible second identity, possibly unconnected.
        second: Option<NetId>,
    },
    /// Two different numbered nets would collapse into one circuit identity.
    ConflictingNetCodes {
        /// Shared exact name.
        net: NetId,
        /// First positive code seen for this name.
        first: i32,
        /// Different code attached to the same name.
        second: i32,
    },
    /// A required decimal token could not be retained exactly.
    InvalidNumber {
        /// Destination path used by the numeric audit.
        field: String,
        /// Rejected numeric text or value, including a rejected unit when applicable.
        token: String,
    },
    /// Import policy supplied a provably nonpositive thickness.
    InvalidConductorThickness,
    /// Hyperlimit could not determine the sign of the caller's thickness.
    UndecidedConductorThickness {
        /// Additional capability or precision requested by the strict predicate.
        needed: hyperlimit::RefinementNeed,
        /// Last decision stage reached.
        stage: hyperlimit::Escalation,
    },
    /// A line or arc chain ends without returning to its first point.
    OpenBoardContour(
        /// Source of the last segment reached in the traversal.
        String,
    ),
    /// More than two line or arc ends meet at one vertex.
    BranchedBoardContour(
        /// Source of the traversed edge ending at the junction.
        String,
    ),
    /// A collapsed line, collinear arc or two-line retrace cannot bound a board.
    DegenerateBoardContour(
        /// Source of an offending primitive.
        String,
    ),
    /// No supported closed Edge.Cuts contour was found.
    MissingBoardOutline,
    /// Opposite corners have a common coordinate, collapsing a required Edge.Cuts loop.
    DegenerateBoardRectangle(
        /// Location of the rectangle in the board or footprint.
        String,
    ),
    /// An Edge.Cuts rectangle contains an attribute outside the supported corner-pair grammar.
    UnsupportedRectangleAttribute {
        /// Location of the rectangle in its source.
        field: String,
        /// Attribute name or bare atom.
        attribute: String,
    },
    /// Exterior selection could not certify an area, arc extremum or coordinate order.
    IndeterminateBoardOutline,
    /// An ordering, incidence or geometric construction could not be certified.
    IndeterminateGeometry(
        /// Field path or affected construction.
        String,
    ),
    /// A referenced copper layer was absent from the declared layer table.
    UnknownCopperLayer(
        /// Layer name or diagnostic for a missing declaration.
        String,
    ),
    /// The retained graph or board failed structural validation.
    InvalidImportedDesign {
        /// Logical errors in validation order, including instance and net references.
        circuit_issues: Vec<crate::CircuitValidationIssue>,
        /// Physical errors in validation order, including stackup and route diagnostics.
        layout_issues: Vec<crate::LayoutValidationIssue>,
    },
    /// Source file could not be read.
    Io(
        /// Read or UTF-8 decoding failure from the filesystem.
        String,
    ),
}

impl Display for KiCadImportError {
    /// Show the failing source field when available and summarize validation by issue count.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Parse(message) => write!(formatter, "KiCad parse error: {message}"),
            Self::UnknownNetCode(code) => write!(formatter, "unknown KiCad net code {code}"),
            Self::ConflictingNet {
                field,
                first,
                second,
            } => write!(
                formatter,
                "conflicting KiCad nets at {field} ({:?} and {:?})",
                first.as_ref().map(NetId::as_str),
                second.as_ref().map(NetId::as_str)
            ),
            Self::ConflictingNetCodes { net, first, second } => write!(
                formatter,
                "KiCad net {:?} has conflicting codes {first} and {second}",
                net.as_str()
            ),
            Self::InvalidNumber { field, token } => {
                write!(formatter, "invalid KiCad number {token:?} for {field}")
            }
            Self::InvalidConductorThickness => {
                formatter.write_str("assumed KiCad conductor thickness must be positive")
            }
            Self::UndecidedConductorThickness { needed, stage } => write!(
                formatter,
                "KiCad conductor thickness sign unresolved at {stage:?} ({needed:?})"
            ),
            Self::OpenBoardContour(field) => {
                write!(formatter, "open KiCad Edge.Cuts chain at {field}")
            }
            Self::BranchedBoardContour(field) => {
                write!(formatter, "branched KiCad Edge.Cuts chain at {field}")
            }
            Self::DegenerateBoardContour(field) => {
                write!(formatter, "degenerate KiCad Edge.Cuts contour at {field}")
            }
            Self::MissingBoardOutline => {
                formatter.write_str("KiCad board has no supported closed Edge.Cuts contour")
            }
            Self::DegenerateBoardRectangle(field) => {
                write!(formatter, "KiCad rectangle at {field} has a zero side")
            }
            Self::UnsupportedRectangleAttribute { field, attribute } => write!(
                formatter,
                "unsupported KiCad rectangle attribute {attribute:?} at {field}"
            ),
            Self::IndeterminateBoardOutline => {
                formatter.write_str("KiCad board exterior selection remained undecided")
            }
            Self::IndeterminateGeometry(field) => {
                write!(
                    formatter,
                    "KiCad geometry ordering remained undecided for {field}"
                )
            }
            Self::UnknownCopperLayer(layer) => write!(formatter, "unknown KiCad layer {layer}"),
            Self::InvalidImportedDesign {
                circuit_issues,
                layout_issues,
            } => write!(
                formatter,
                "imported design has {} circuit and {} layout issue(s)",
                circuit_issues.len(),
                layout_issues.len()
            ),
            Self::Io(message) => write!(formatter, "failed to read KiCad board: {message}"),
        }
    }
}

impl std::error::Error for KiCadImportError {}

impl KiCadImportReport {
    /// Read a single board expression without companions. Missing rules and project classes appear in the report.
    pub fn from_str(source: &str, options: KiCadImportOptions) -> Result<Self, KiCadImportError> {
        Self::from_str_with_companions(source, None, None, options)
    }

    /// Imports a board plus an optional `.kicad_dru` custom-rule companion.
    pub fn from_str_with_design_rules(
        source: &str,
        design_rules: Option<&str>,
        options: KiCadImportOptions,
    ) -> Result<Self, KiCadImportError> {
        Self::from_str_with_companions(source, None, design_rules, options)
    }

    /// Read the board and optional project JSON and custom rule expressions.
    /// Project net settings versions 3 through 5 precede generated v1 rules.
    /// Reject duplicate decoded project keys. Preserve class dimension tokens
    /// including scientific notation as exact scalar inputs.
    /// A quoted name can consist entirely of digits. Bare positive codes
    /// must resolve to a unique name, supplied by a declaration or an inline
    /// code and name pair. Zero means unconnected. Pads sharing a number
    /// must agree on their net, including absence of a connection.
    /// Require positive fallback thickness, declared copper and a supported
    /// closed perimeter. Parsing and structural failures return no partial design.
    /// The omissions list describes recognized losses within the supported subset.
    /// It is not an inventory of every unknown KiCad field.
    pub fn from_str_with_companions(
        source: &str,
        project: Option<&str>,
        design_rules: Option<&str>,
        options: KiCadImportOptions,
    ) -> Result<Self, KiCadImportError> {
        match hyperlimit::classify_real_sign(
            &options.assumed_conductor_thickness,
            crate::PREDICATE_POLICY,
        ) {
            hyperlimit::PredicateOutcome::Decided {
                value: hyperlimit::Sign::Positive,
                ..
            } => {}
            hyperlimit::PredicateOutcome::Decided { .. } => {
                return Err(KiCadImportError::InvalidConductorThickness);
            }
            hyperlimit::PredicateOutcome::Unknown { needed, stage } => {
                return Err(KiCadImportError::UndecidedConductorThickness { needed, stage });
            }
        }
        let root = sexp::parse(source).map_err(KiCadImportError::Parse)?;
        if root.list_name() != Some("kicad_pcb") {
            return Err(KiCadImportError::Parse(
                "root expression is not kicad_pcb".into(),
            ));
        }
        let design_rules = design_rules
            .map(sexp::parse_many)
            .transpose()
            .map_err(KiCadImportError::Parse)?;
        let project = project
            .map(|text| {
                crate::json::parse_with_tokens(
                    text,
                    &["net_settings", "classes"],
                    &["track_width", "clearance", "via_diameter", "via_drill"],
                )
            })
            .transpose()
            .map_err(|error| KiCadImportError::Parse(format!("project JSON: {error}")))?;
        Importer::new(root, project, design_rules, options).import()
    }

    /// Read a UTF-8 board without discovering companion files. See [`Self::from_str`].
    pub fn from_path(path: &Path, options: KiCadImportOptions) -> Result<Self, KiCadImportError> {
        let source = std::fs::read_to_string(path)
            .map_err(|error| KiCadImportError::Io(error.to_string()))?;
        Self::from_str(&source, options)
    }

    /// Read the supplied UTF-8 board and custom rules. Either read can fail before import.
    pub fn from_paths(
        board_path: &Path,
        design_rules_path: &Path,
        options: KiCadImportOptions,
    ) -> Result<Self, KiCadImportError> {
        let board = std::fs::read_to_string(board_path)
            .map_err(|error| KiCadImportError::Io(error.to_string()))?;
        let rules = std::fs::read_to_string(design_rules_path)
            .map_err(|error| KiCadImportError::Io(error.to_string()))?;
        Self::from_str_with_design_rules(&board, Some(&rules), options)
    }

    /// Read each supplied path as UTF-8 before calling [`Self::from_str_with_companions`].
    pub fn from_project_paths(
        board_path: &Path,
        project_path: &Path,
        design_rules_path: Option<&Path>,
        options: KiCadImportOptions,
    ) -> Result<Self, KiCadImportError> {
        let board = std::fs::read_to_string(board_path)
            .map_err(|error| KiCadImportError::Io(error.to_string()))?;
        let project = std::fs::read_to_string(project_path)
            .map_err(|error| KiCadImportError::Io(error.to_string()))?;
        let rules = design_rules_path
            .map(std::fs::read_to_string)
            .transpose()
            .map_err(|error| KiCadImportError::Io(error.to_string()))?;
        Self::from_str_with_companions(&board, Some(&project), rules.as_deref(), options)
    }
}

/// Per-board source trees, name resolution tables and evidence accumulated before publication.
struct Importer {
    /// Single `kicad_pcb` expression including board and footprint graphics.
    root: sexp::Sexp,
    /// Optional decoded project tree containing native net settings.
    project: Option<serde_json::Value>,
    /// All top-level custom rule expressions, including version declarations.
    design_rules: Option<Vec<sexp::Sexp>>,
    /// Identities and fallback copper thickness checked at entry.
    options: KiCadImportOptions,
    /// Source and exact spellings accumulated in scalar parsing order.
    numeric_imports: Vec<KiCadNumericImport>,
    /// Recognized defaults, unsupported features and lost distinctions.
    omissions: Vec<KiCadImportOmission>,
    /// Positive codes with a unique name, including inline code and name pairs.
    nets: BTreeMap<i32, NetId>,
    /// Declared copper names indexed by encounter order among copper layers.
    layers: BTreeMap<String, TraceLayer>,
}

impl Importer {
    /// Start with empty resolution tables and no published evidence.
    fn new(
        root: sexp::Sexp,
        project: Option<serde_json::Value>,
        design_rules: Option<Vec<sexp::Sexp>>,
        options: KiCadImportOptions,
    ) -> Self {
        Self {
            root,
            project,
            design_rules,
            options,
            numeric_imports: Vec::new(),
            omissions: Vec::new(),
            nets: BTreeMap::new(),
            layers: BTreeMap::new(),
        }
    }

    /// Build the static DC graph and editable layout, apply companions and return both
    /// validation issue lists on failure.
    fn import(mut self) -> Result<KiCadImportReport, KiCadImportError> {
        let mut circuit = Circuit::new(
            self.options.circuit_id.clone(),
            TransientPolicy::Static,
            AdapterKind::Dc,
        );
        // Retain declaration order, followed by other names in lexical order.
        let mut names = BTreeMap::new();
        collect_named_net_references(&self.root, &mut self.nets, &mut names)?;
        for net in self.root.named_children("net") {
            if let (Some(code), Some(name)) = net_parts(net)?
                && names.remove(name).is_some()
            {
                circuit.nets.push(Net {
                    id: self.nets[&code].clone(),
                    is_ground: false,
                });
            }
        }
        for name in names.into_keys() {
            circuit.nets.push(Net {
                id: NetId::new(name).expect("only nonempty names are indexed"),
                is_ground: false,
            });
        }

        let stackup = self.parse_layers()?;
        let outline = self.parse_outline()?;
        let mut layout = PcbLayout {
            id: self.options.board_id.clone(),
            outline,
            stackup,
            land_patterns: Vec::new(),
            placements: Vec::new(),
            placement_constraints: Vec::new(),
            routes: Vec::new(),
            vias: Vec::new(),
            zones: Vec::new(),
            keepouts: Vec::new(),
            rules: PcbDesignRules::default(),
        };
        self.parse_footprints(&mut circuit, &mut layout)?;
        if !layout.placements.is_empty() {
            self.omissions
                .push(KiCadImportOmission::GenericPinElectricalKinds {
                    footprints: layout.placements.len(),
                });
        }
        self.parse_routes(&mut layout)?;
        self.parse_vias(&mut layout)?;
        self.parse_zones(&mut layout)?;
        self.parse_project_net_classes(&circuit, &mut layout.rules)?;
        self.parse_design_rules(&circuit, &mut layout.rules)?;
        self.omissions
            .push(KiCadImportOmission::GroundRoleNotInferred);

        let circuit_report = circuit.validate();
        let layout_report = layout.validate(&circuit);
        if !circuit_report.is_valid() || !layout_report.is_valid() {
            return Err(KiCadImportError::InvalidImportedDesign {
                circuit_issues: circuit_report.issues,
                layout_issues: layout_report.issues,
            });
        }
        Ok(KiCadImportReport {
            circuit,
            layout,
            numeric_imports: self.numeric_imports,
            omissions: self.omissions,
        })
    }

    /// Index copper declarations in encounter order. Slots and names
    /// must be distinct. Do not assume the writer's legacy slot numbering
    /// for newer input. Keep stackup entries with name, type and
    /// thickness, then append any missing conductors using the fallback.
    fn parse_layers(&mut self) -> Result<PcbStackup, KiCadImportError> {
        let table = {
            let mut tables = self.root.named_children("layers");
            let table = tables.next();
            if tables.next().is_some() {
                return Err(KiCadImportError::Parse(
                    "multiple KiCad layer tables".into(),
                ));
            }
            table
        };
        let mut declared = Vec::new();
        let mut slots = BTreeSet::new();
        for node in table
            .into_iter()
            .flat_map(|table| table.children().iter().skip(1))
        {
            let Some(name) = node.atom_at(1).filter(|name| name.ends_with(".Cu")) else {
                continue;
            };
            let slot = node
                .atom_at(0)
                .and_then(|text| text.parse::<u16>().ok())
                .ok_or_else(|| {
                    KiCadImportError::Parse(format!("invalid copper slot for {name:?}"))
                })?;
            if !slots.insert(slot) {
                return Err(KiCadImportError::Parse(format!(
                    "duplicate copper slot {slot}"
                )));
            }
            if matches!(name, "*.Cu" | "*In.Cu" | "F&B.Cu") {
                return Err(KiCadImportError::Parse(format!(
                    "copper mask {name:?} used as a layer name"
                )));
            }
            let index = u16::try_from(declared.len())
                .map_err(|_| KiCadImportError::Parse("too many copper layers".into()))?;
            let trace = TraceLayer(index);
            if self.layers.insert(name.into(), trace).is_some() {
                return Err(KiCadImportError::Parse(format!(
                    "duplicate copper layer {name:?}"
                )));
            }
            declared.push((name.to_owned(), trace));
        }
        if declared.is_empty() {
            return Err(KiCadImportError::UnknownCopperLayer(
                "no declared copper layers".into(),
            ));
        }

        let stackup = self
            .root
            .named_child("setup")
            .and_then(|setup| setup.named_child("stackup"))
            .cloned();
        let Some(stackup) = stackup else {
            self.omissions.push(KiCadImportOmission::DetailedStackup);
            let layers = declared
                .into_iter()
                .map(|(name, trace)| {
                    self.omissions
                        .push(KiCadImportOmission::AssumedConductorThickness {
                            layer: name.clone(),
                        });
                    StackupLayer {
                        name,
                        kind: StackupLayerKind::Conductor(trace),
                        thickness: self.options.assumed_conductor_thickness.clone(),
                        material: None,
                    }
                })
                .collect();
            return Ok(PcbStackup { layers });
        };

        let mut layers = Vec::new();
        let mut seen_conductors = BTreeSet::new();
        for (index, node) in stackup.named_children("layer").cloned().enumerate() {
            let Some(name) = node.atom_at(1).map(str::to_owned) else {
                continue;
            };
            let Some(kind_name) = node
                .named_child("type")
                .and_then(|kind| kind.atom_at(1))
                .map(str::to_owned)
            else {
                continue;
            };
            if node.named_child("thickness").is_none() {
                continue;
            }
            let thickness = self.number_child(
                &node,
                "thickness",
                &format!("stackup.layer[{index}].thickness"),
            )?;
            let material = node
                .named_child("material")
                .and_then(|material| material.atom_at(1))
                .map(str::to_owned);
            let kind = if let Some(trace) = self.layers.get(&name).copied() {
                seen_conductors.insert(name.clone());
                StackupLayerKind::Conductor(trace)
            } else {
                match kind_name.to_ascii_lowercase().as_str() {
                    "core" | "prepreg" | "dielectric" => StackupLayerKind::Dielectric,
                    kind if kind.contains("solder mask") => StackupLayerKind::SolderMask,
                    _ => StackupLayerKind::Custom(kind_name),
                }
            };
            layers.push(StackupLayer {
                name,
                kind,
                thickness,
                material,
            });
        }
        for (name, trace) in declared {
            if !seen_conductors.contains(&name) {
                self.omissions
                    .push(KiCadImportOmission::AssumedConductorThickness {
                        layer: name.clone(),
                    });
                layers.push(StackupLayer {
                    name,
                    kind: StackupLayerKind::Conductor(trace),
                    thickness: self.options.assumed_conductor_thickness.clone(),
                    material: None,
                });
            }
        }
        Ok(PcbStackup { layers })
    }

    /// Read native class dimensions and explicit assignments. Select the first known class by
    /// priority and name. Apply Default to unassigned nets only in the absence of patterns.
    fn parse_project_net_classes(
        &mut self,
        circuit: &Circuit,
        rules: &mut PcbDesignRules,
    ) -> Result<(), KiCadImportError> {
        let Some(project) = self.project.take() else {
            self.omissions.push(KiCadImportOmission::ProjectNetClasses);
            return Ok(());
        };
        let settings = project
            .get("net_settings")
            .and_then(serde_json::Value::as_object)
            .ok_or_else(|| {
                KiCadImportError::Parse("project JSON has no net_settings object".into())
            })?;
        let version = settings
            .get("meta")
            .and_then(|meta| meta.get("version"))
            .and_then(serde_json::Value::as_u64)
            .ok_or_else(|| {
                KiCadImportError::Parse("project net_settings has no schema version".into())
            })?;
        if !(3..=5).contains(&version) {
            return Err(KiCadImportError::Parse(format!(
                "unsupported KiCad project net-settings version {version}"
            )));
        }
        let classes = settings
            .get("classes")
            .and_then(serde_json::Value::as_array)
            .ok_or_else(|| {
                KiCadImportError::Parse("project net_settings classes is not an array".into())
            })?;
        let mut class_indices = BTreeMap::new();
        let mut priorities = BTreeMap::new();
        for entry in classes {
            let Some(entry) = entry.as_object() else {
                continue;
            };
            let Some(name) = entry.get("name").and_then(serde_json::Value::as_str) else {
                continue;
            };
            let priority = entry
                .get("priority")
                .and_then(serde_json::Value::as_i64)
                .unwrap_or(i64::MAX);
            let id = NetClassId::new(name)
                .map_err(|error| KiCadImportError::Parse(error.to_string()))?;
            if class_indices.contains_key(name) {
                return Err(KiCadImportError::Parse(format!(
                    "duplicate project net class {name}"
                )));
            }
            let class = NetClass {
                id,
                parent: None,
                nets: Vec::new(),
                min_trace_width: None,
                preferred_trace_width: self.project_dimension(
                    entry,
                    "track_width",
                    &format!("net_class.{name}.preferred_trace_width"),
                )?,
                min_clearance: self.project_dimension(
                    entry,
                    "clearance",
                    &format!("net_class.{name}.min_clearance"),
                )?,
                preferred_via_land_diameter: self.project_dimension(
                    entry,
                    "via_diameter",
                    &format!("net_class.{name}.preferred_via_land_diameter"),
                )?,
                preferred_via_drill_diameter: self.project_dimension(
                    entry,
                    "via_drill",
                    &format!("net_class.{name}.preferred_via_drill_diameter"),
                )?,
                preferred_via_style: None,
                max_length: None,
                max_via_count: None,
                target_impedance_ohms: None,
                impedance_tolerance_ohms: None,
                requires_reference_plane: false,
            };
            for field in [
                "microvia_diameter",
                "microvia_drill",
                "diff_pair_width",
                "diff_pair_gap",
                "diff_pair_via_gap",
            ] {
                if entry.contains_key(field) {
                    self.omissions
                        .push(KiCadImportOmission::UnsupportedProjectNetClassField {
                            net_class: name.into(),
                            field: field.into(),
                        });
                }
            }
            let index = rules.net_classes.len();
            class_indices.insert(name.to_owned(), index);
            priorities.insert(name.to_owned(), priority);
            rules.net_classes.push(class);
        }

        let net_ids = circuit
            .nets
            .iter()
            .map(|net| (net.id.as_str().to_owned(), net.id.clone()))
            .collect::<BTreeMap<_, _>>();
        let mut assigned = BTreeSet::new();
        if let Some(assignments) = settings
            .get("netclass_assignments")
            .and_then(serde_json::Value::as_object)
        {
            for (net_name, value) in assignments {
                let Some(net) = net_ids.get(net_name).cloned() else {
                    self.omissions.push(
                        KiCadImportOmission::UnsupportedProjectNetClassAssignment {
                            net: net_name.clone(),
                        },
                    );
                    continue;
                };
                let Some(names) = value.as_array() else {
                    self.omissions.push(
                        KiCadImportOmission::UnsupportedProjectNetClassAssignment {
                            net: net_name.clone(),
                        },
                    );
                    continue;
                };
                let mut candidates = names
                    .iter()
                    .filter_map(serde_json::Value::as_str)
                    .filter(|name| class_indices.contains_key(*name))
                    .map(str::to_owned)
                    .collect::<Vec<_>>();
                if candidates.is_empty() {
                    self.omissions.push(
                        KiCadImportOmission::UnsupportedProjectNetClassAssignment {
                            net: net_name.clone(),
                        },
                    );
                    continue;
                }
                candidates.sort_by(|left, right| {
                    priorities[left]
                        .cmp(&priorities[right])
                        .then_with(|| left.cmp(right))
                });
                if candidates.len() > 1 {
                    self.omissions
                        .push(KiCadImportOmission::CompositeProjectNetClassAssignment {
                            net: net_name.clone(),
                            net_classes: candidates.clone(),
                        });
                }
                rules.net_classes[class_indices[&candidates[0]]]
                    .nets
                    .push(net);
                assigned.insert(net_name.clone());
            }
        }

        let patterns = settings
            .get("netclass_patterns")
            .and_then(serde_json::Value::as_array);
        if let Some(patterns) = patterns {
            for pattern in patterns {
                let pattern_name = pattern
                    .get("pattern")
                    .and_then(serde_json::Value::as_str)
                    .unwrap_or("<invalid>");
                let net_class = pattern
                    .get("netclass")
                    .and_then(serde_json::Value::as_str)
                    .unwrap_or("<invalid>");
                self.omissions
                    .push(KiCadImportOmission::UnsupportedProjectNetClassPattern {
                        pattern: pattern_name.into(),
                        net_class: net_class.into(),
                    });
            }
        }
        if patterns.is_none_or(Vec::is_empty)
            && let Some(default_index) = class_indices.get("Default").copied()
        {
            for net in &circuit.nets {
                if !assigned.contains(net.id.as_str()) {
                    rules.net_classes[default_index].nets.push(net.id.clone());
                }
            }
        }
        Ok(())
    }

    /// Read a complete raw JSON token reserved by the project decoder. Only numbers
    /// can begin with a minus sign or digit. Quotes, nulls and containers remain visible.
    fn project_dimension(
        &mut self,
        entry: &serde_json::Map<String, serde_json::Value>,
        key: &str,
        field: &str,
    ) -> Result<Option<Real>, KiCadImportError> {
        let Some(value) = entry.get(key) else {
            return Ok(None);
        };
        let token = value.as_str().ok_or_else(|| {
            KiCadImportError::Parse(format!("missing raw project token for {field}"))
        })?;
        if !matches!(token.as_bytes().first(), Some(b'-' | b'0'..=b'9')) {
            return Err(KiCadImportError::InvalidNumber {
                field: field.into(),
                token: token.into(),
            });
        }
        self.number_token(token, field).map(Some)
    }

    /// Apply generated v1 bounds only to the selected nets. Report a conflicting
    /// assignment without transferring constraints to a different set of nets.
    fn parse_design_rules(
        &mut self,
        circuit: &Circuit,
        rules: &mut PcbDesignRules,
    ) -> Result<(), KiCadImportError> {
        let Some(nodes) = self.design_rules.clone() else {
            self.omissions.push(KiCadImportOmission::BoardRules);
            return Ok(());
        };
        if !nodes
            .iter()
            .any(|node| node.list_name() == Some("version") && node.atom_at(1) == Some("1"))
        {
            return Err(KiCadImportError::Parse(
                "unsupported KiCad design-rule version".into(),
            ));
        }
        let net_ids = circuit
            .nets
            .iter()
            .map(|net| (net.id.as_str().to_owned(), net.id.clone()))
            .collect::<BTreeMap<_, _>>();
        for node in nodes
            .into_iter()
            .filter(|node| node.list_name() == Some("rule"))
        {
            let rule_name = node.atom_at(1).unwrap_or("<unnamed>").to_owned();
            let Some(class_name) = rule_name.strip_prefix("hypercircuit.netclass.") else {
                self.omissions
                    .push(KiCadImportOmission::UnsupportedDesignRule { rule: rule_name });
                continue;
            };
            let Some(condition) = node
                .named_child("condition")
                .and_then(|condition| condition.atom_at(1))
            else {
                self.omissions
                    .push(KiCadImportOmission::UnsupportedDesignRule { rule: rule_name });
                continue;
            };
            let Some(net_names) = parse_generated_net_condition(condition) else {
                self.omissions
                    .push(KiCadImportOmission::UnsupportedDesignRule { rule: rule_name });
                continue;
            };
            let nets = net_names
                .iter()
                .filter_map(|name| net_ids.get(name).cloned())
                .collect::<Vec<_>>();
            if nets.len() != net_names.len() {
                self.omissions
                    .push(KiCadImportOmission::UnsupportedDesignRule { rule: rule_name });
                continue;
            }
            let id = NetClassId::new(class_name)
                .map_err(|error| KiCadImportError::Parse(error.to_string()))?;
            let mut class = NetClass {
                id,
                parent: None,
                nets,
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
            };
            let mut unsupported = false;
            for constraint in node.named_children("constraint") {
                match constraint.atom_at(1) {
                    Some("track_width") => {
                        class.min_trace_width = Some(self.rule_dimension(
                            constraint,
                            "min",
                            &format!("net_class.{class_name}.min_trace_width"),
                        )?);
                    }
                    Some("clearance") => {
                        class.min_clearance = Some(self.rule_dimension(
                            constraint,
                            "min",
                            &format!("net_class.{class_name}.min_clearance"),
                        )?);
                    }
                    Some("length") => {
                        class.max_length = Some(self.rule_dimension(
                            constraint,
                            "max",
                            &format!("net_class.{class_name}.max_length"),
                        )?);
                    }
                    Some("via_count") => {
                        class.max_via_count = constraint
                            .named_child("max")
                            .and_then(|maximum| maximum.atom_at(1))
                            .and_then(|value| value.parse::<usize>().ok());
                        unsupported |= class.max_via_count.is_none();
                    }
                    _ => unsupported = true,
                }
            }
            if unsupported {
                self.omissions
                    .push(KiCadImportOmission::UnsupportedDesignRule {
                        rule: rule_name.clone(),
                    });
            }
            if let Some(existing) = rules
                .net_classes
                .iter_mut()
                .find(|existing| existing.id == class.id)
            {
                if existing.nets.is_empty() {
                    existing.nets = class.nets;
                } else if existing.nets != class.nets
                    && existing.nets.iter().collect::<BTreeSet<_>>()
                        != class.nets.iter().collect::<BTreeSet<_>>()
                {
                    if !unsupported {
                        self.omissions
                            .push(KiCadImportOmission::UnsupportedDesignRule { rule: rule_name });
                    }
                    continue;
                }
                if class.min_trace_width.is_some() {
                    existing.min_trace_width = class.min_trace_width;
                }
                if class.min_clearance.is_some() {
                    existing.min_clearance = class.min_clearance;
                }
                if class.max_length.is_some() {
                    existing.max_length = class.max_length;
                }
                if class.max_via_count.is_some() {
                    existing.max_via_count = class.max_via_count;
                }
            } else {
                rules.net_classes.push(class);
            }
        }
        Ok(())
    }

    /// Require the requested bound in millimetres and audit the numeric prefix without its mm
    /// suffix.
    fn rule_dimension(
        &mut self,
        node: &sexp::Sexp,
        bound: &str,
        field: &str,
    ) -> Result<Real, KiCadImportError> {
        let token = node
            .named_child(bound)
            .and_then(|bound| bound.atom_at(1))
            .ok_or_else(|| KiCadImportError::Parse(format!("missing {field}")))?;
        let Some(decimal) = token.strip_suffix("mm") else {
            return Err(KiCadImportError::InvalidNumber {
                field: field.into(),
                token: token.into(),
            });
        };
        self.number_token(decimal, field)
    }

    /// Collect closed rectangles and stitch line and arc edges in board coordinates.
    /// Expect one outer loop with strictly interior holes. Selection alone does
    /// not validate nesting or intersections between contours.
    fn parse_outline(&mut self) -> Result<BoardOutline, KiCadImportError> {
        let primitives = self.root.children().to_vec();
        let mut edges = Vec::new();
        let mut contours = Vec::new();
        for (index, primitive) in primitives.iter().enumerate() {
            self.parse_outline_primitive(
                primitive,
                &format!("outline[{index}]"),
                None,
                &mut edges,
                &mut contours,
            )?;
        }

        // KiCad permits board-defining Edge.Cuts graphics inside a footprint.
        // Development-module footprints commonly use this to carry the exact
        // module perimeter. Retain those primitives in board coordinates
        // using the same exact placement transform as pad materialization.
        let footprints = self
            .root
            .named_children("footprint")
            .cloned()
            .collect::<Vec<_>>();
        for (footprint_index, footprint) in footprints.iter().enumerate() {
            let outline_primitives = footprint
                .children()
                .iter()
                .enumerate()
                .filter(|(_, primitive)| {
                    primitive
                        .named_child("layer")
                        .and_then(|layer| layer.atom_at(1))
                        == Some("Edge.Cuts")
                })
                .collect::<Vec<_>>();
            if outline_primitives.is_empty() {
                continue;
            }
            let position = self.point_child(
                footprint,
                "at",
                &format!("footprint[{footprint_index}].outline_transform.at"),
            )?;
            let rotation_degrees = footprint
                .named_child("at")
                .and_then(|at| at.atom_at(3))
                .map(|token| {
                    self.number_token(
                        token,
                        &format!("footprint[{footprint_index}].outline_transform.rotation"),
                    )
                })
                .transpose()?
                .unwrap_or_else(Real::zero);
            // The file has already applied the mounting face to each local
            // vertex. Apply only the file turn and translation here.
            let placement = PcbPlacement {
                instance: CircuitInstanceId::new("outline-transform")
                    .expect("static outline transform id is valid"),
                land_pattern: LandPatternId::new("outline-transform")
                    .expect("static outline transform id is valid"),
                position,
                rotation_degrees: -rotation_degrees,
                side: BoardSide::Front,
            };
            for (primitive_index, primitive) in outline_primitives {
                self.parse_outline_primitive(
                    primitive,
                    &format!("footprint[{footprint_index}].outline[{primitive_index}]"),
                    Some(&placement),
                    &mut edges,
                    &mut contours,
                )?;
            }
        }
        contours.extend(stitch_board_contours(edges)?);
        if contours.is_empty() {
            return Err(KiCadImportError::MissingBoardOutline);
        }
        let mut contours = order_contours_by_anchor_area(contours)?;
        let exterior = if contours.len() > 1 && contours.iter().any(BoardContour::is_curved) {
            contours.remove(leftmost_contour(&contours)?)
        } else {
            contours.remove(0)
        };
        Ok(BoardOutline {
            exterior,
            cutouts: contours,
        })
    }

    /// Keep a closed rectangle as a unit. Other supported edges enter the shared stitching pass.
    fn parse_outline_primitive(
        &mut self,
        primitive: &sexp::Sexp,
        field: &str,
        placement: Option<&PcbPlacement>,
        edges: &mut Vec<(String, BoardContourSegment)>,
        contours: &mut Vec<BoardContour>,
    ) -> Result<(), KiCadImportError> {
        let on_edge = primitive
            .named_child("layer")
            .and_then(|layer| layer.atom_at(1))
            == Some("Edge.Cuts");
        if !on_edge {
            return Ok(());
        }
        let transform = |point: Point2| {
            placement.map_or_else(
                || point.clone(),
                |placement| placement.transform_point(&point),
            )
        };
        match primitive.list_name() {
            Some("gr_rect" | "fp_rect") => {
                for child in &primitive.children()[1..] {
                    if !matches!(
                        child.list_name(),
                        Some(
                            "start"
                                | "end"
                                | "layer"
                                | "stroke"
                                | "width"
                                | "fill"
                                | "uuid"
                                | "tstamp"
                                | "locked"
                        )
                    ) && child.as_atom() != Some("locked")
                    {
                        return Err(KiCadImportError::UnsupportedRectangleAttribute {
                            field: field.into(),
                            attribute: child
                                .list_name()
                                .or_else(|| child.as_atom())
                                .unwrap_or("<unnamed>")
                                .into(),
                        });
                    }
                }
                for name in ["start", "end"] {
                    let mut fields = primitive.named_children(name);
                    if !fields
                        .next()
                        .is_some_and(|point| point.children().len() == 3)
                        || fields.next().is_some()
                    {
                        return Err(KiCadImportError::Parse(format!(
                            "{field}: rectangle requires one two-coordinate {name}"
                        )));
                    }
                }
                let start = self.point_child(primitive, "start", &format!("{field}.start"))?;
                let end = self.point_child(primitive, "end", &format!("{field}.end"))?;
                match (start.x.predicate_eq(&end.x), start.y.predicate_eq(&end.y)) {
                    (Some(true), _) | (_, Some(true)) => {
                        return Err(KiCadImportError::DegenerateBoardRectangle(field.into()));
                    }
                    (Some(false), Some(false)) => {}
                    _ => {
                        return Err(KiCadImportError::IndeterminateGeometry(format!(
                            "{field}.rectangle"
                        )));
                    }
                }
                let vertices = crate::kicad::rectangle_vertices(start, end).map(transform);
                contours.push(BoardContour::polygon(vertices.into()).map_err(|_| {
                    KiCadImportError::IndeterminateGeometry(format!("{field}.rectangle"))
                })?);
            }
            Some("gr_line" | "fp_line") => {
                let start =
                    transform(self.point_child(primitive, "start", &format!("{field}.start"))?);
                let end = transform(self.point_child(primitive, "end", &format!("{field}.end"))?);
                if import_points_equal(&start, &end)? {
                    return Err(KiCadImportError::DegenerateBoardContour(field.into()));
                }
                edges.push((
                    field.into(),
                    BoardContourSegment::Line(
                        LinePathSegment::new(start, end, crate::PREDICATE_POLICY).map_err(
                            |_| KiCadImportError::IndeterminateGeometry(format!("{field}.line")),
                        )?,
                    ),
                ));
            }
            Some("gr_arc" | "fp_arc") => {
                let start =
                    transform(self.point_child(primitive, "start", &format!("{field}.start"))?);
                let mid = transform(self.point_child(primitive, "mid", &format!("{field}.mid"))?);
                let end = transform(self.point_child(primitive, "end", &format!("{field}.end"))?);
                let arc = exact_arc_through(start, mid, end, field)?;
                edges.push((field.into(), BoardContourSegment::CircularArc(arc)));
            }
            _ => {
                self.omissions
                    .push(KiCadImportOmission::UnsupportedEdgePrimitive {
                        primitive: primitive.list_name().unwrap_or("unknown").into(),
                    });
            }
        }
        Ok(())
    }

    /// Create one route per connected line or certified arc, lines first. Record skipped
    /// unconnected copper and arcs that fail reconstruction.
    fn parse_routes(&mut self, layout: &mut PcbLayout) -> Result<(), KiCadImportError> {
        let nodes = self
            .root
            .named_children("segment")
            .cloned()
            .collect::<Vec<_>>();
        for (index, node) in nodes.iter().enumerate() {
            let Some(net) = self.net_for(node)? else {
                self.omissions.push(KiCadImportOmission::UnconnectedCopper {
                    feature: format!("segment[{index}]"),
                });
                continue;
            };
            let layer = self.layer_for(node)?;
            let start = self.point_child(node, "start", &format!("route[{index}].start"))?;
            let end = self.point_child(node, "end", &format!("route[{index}].end"))?;
            let width = self.number_child(node, "width", &format!("route[{index}].width"))?;
            layout.routes.push(PcbRoute {
                id: RouteId::new(format!("kicad-segment-{index}"))
                    .expect("generated route id is nonempty"),
                net,
                layer,
                width,
                segments: vec![
                    LinePathSegment::new(start, end, crate::PREDICATE_POLICY)
                        .map_err(|_| {
                            KiCadImportError::IndeterminateGeometry(format!("route[{index}]"))
                        })?
                        .into(),
                ],
            });
        }
        let arc_nodes = self.root.named_children("arc").cloned().collect::<Vec<_>>();
        for (index, node) in arc_nodes.iter().enumerate() {
            let Some(net) = self.net_for(node)? else {
                self.omissions.push(KiCadImportOmission::UnconnectedCopper {
                    feature: format!("arc[{index}]"),
                });
                continue;
            };
            let layer = self.layer_for(node)?;
            let start = self.point_child(node, "start", &format!("arc[{index}].start"))?;
            let mid = self.point_child(node, "mid", &format!("arc[{index}].mid"))?;
            let end = self.point_child(node, "end", &format!("arc[{index}].end"))?;
            let width = self.number_child(node, "width", &format!("arc[{index}].width"))?;
            let Ok(arc) = exact_arc_through(start, mid, end, "route arc") else {
                self.omissions
                    .push(KiCadImportOmission::UnsupportedRouteArc { index });
                continue;
            };
            layout.routes.push(PcbRoute {
                id: RouteId::new(format!("kicad-arc-{index}"))
                    .expect("generated route id is nonempty"),
                net,
                layer,
                width,
                segments: vec![arc.into()],
            });
        }
        let generated_count = nodes.len() + arc_nodes.len();
        if generated_count != 0 {
            self.omissions
                .push(KiCadImportOmission::GeneratedFeatureIds {
                    feature: "route".into(),
                    count: generated_count,
                });
        }
        Ok(())
    }

    /// Retain connected vias as plated with default mask intent. Use the first and last listed
    /// layers or the front and back copper defaults.
    fn parse_vias(&mut self, layout: &mut PcbLayout) -> Result<(), KiCadImportError> {
        let nodes = self.root.named_children("via").cloned().collect::<Vec<_>>();
        for (index, node) in nodes.iter().enumerate() {
            let Some(net) = self.net_for(node)? else {
                self.omissions.push(KiCadImportOmission::UnconnectedCopper {
                    feature: format!("via[{index}]"),
                });
                continue;
            };
            let center = self.point_child(node, "at", &format!("via[{index}].at"))?;
            let land_diameter = self.number_child(node, "size", &format!("via[{index}].size"))?;
            let drill_diameter =
                self.number_child(node, "drill", &format!("via[{index}].drill"))?;
            let layer_names = atoms_after_name(node.named_child("layers"));
            let start_layer =
                self.layer_named(layer_names.first().map(String::as_str).unwrap_or("F.Cu"))?;
            let end_layer =
                self.layer_named(layer_names.last().map(String::as_str).unwrap_or("B.Cu"))?;
            layout.vias.push(PcbVia {
                id: ViaId::new(format!("kicad-via-{index}")).expect("generated via id is nonempty"),
                net,
                start_layer,
                end_layer,
                center,
                land_diameter,
                drill_diameter,
                plating: Plating::Plated,
                mask: crate::ViaMaskIntent::default(),
            });
        }
        if !nodes.is_empty() {
            self.omissions
                .push(KiCadImportOmission::GeneratedFeatureIds {
                    feature: "via".into(),
                    count: nodes.len(),
                });
            self.omissions
                .push(KiCadImportOmission::ViaMaskIntentUnavailable { count: nodes.len() });
        }
        Ok(())
    }

    /// Emit a solid zone for each connected polygon and copper layer with default policies.
    /// Skip keepouts, missing point lists and polygons with fewer than three XY points.
    fn parse_zones(&mut self, layout: &mut PcbLayout) -> Result<(), KiCadImportError> {
        let nodes = self
            .root
            .named_children("zone")
            .cloned()
            .collect::<Vec<_>>();
        let mut imported = 0;
        for (index, node) in nodes.iter().enumerate() {
            if node.named_child("keepout").is_some() {
                self.omissions.push(KiCadImportOmission::KeepoutZone);
                continue;
            }
            let Some(net) = self.net_for(node)? else {
                self.omissions.push(KiCadImportOmission::UnconnectedCopper {
                    feature: format!("zone[{index}]"),
                });
                continue;
            };
            let layers = if node.named_child("layer").is_some() {
                vec![self.layer_for(node)?]
            } else {
                self.expand_layers(&atoms_after_name(node.named_child("layers")))?
            };
            if layers.is_empty() {
                return Err(KiCadImportError::UnknownCopperLayer("missing".into()));
            }
            for polygon in node.named_children("polygon") {
                let Some(points) = polygon.named_child("pts") else {
                    continue;
                };
                let boundary = points
                    .named_children("xy")
                    .enumerate()
                    .map(|(point_index, point)| {
                        self.point_atoms(point, &format!("zone[{index}].point[{point_index}]"))
                    })
                    .collect::<Result<Vec<_>, _>>()?;
                if boundary.len() < 3 {
                    continue;
                }
                for layer in &layers {
                    let zone_id = ZoneId::new(format!("kicad-zone-{index}-{imported}"))
                        .expect("generated zone id is nonempty");
                    self.omissions
                        .push(KiCadImportOmission::ZonePolicyDefaulted {
                            zone: zone_id.as_str().into(),
                        });
                    layout.zones.push(CopperZone {
                        id: zone_id,
                        net: net.clone(),
                        layer: *layer,
                        boundary: boundary.clone(),
                        clearance: Real::zero(),
                        fill: crate::CopperZoneFill::Solid,
                        connection: crate::CopperZoneConnection::Solid,
                        islands: crate::CopperZoneIslandPolicy::retain_all(),
                        stitching: None,
                        priority: 0,
                    });
                    imported += 1;
                }
            }
        }
        if imported > 0 {
            self.omissions
                .push(KiCadImportOmission::GeneratedFeatureIds {
                    feature: "zone".into(),
                    count: imported,
                });
        }
        Ok(())
    }

    /// Place patterns on their declared side and bind passive models by reference. Separate
    /// divergent definitions under instance-specific pattern names.
    fn parse_footprints(
        &mut self,
        circuit: &mut Circuit,
        layout: &mut PcbLayout,
    ) -> Result<(), KiCadImportError> {
        let nodes = self
            .root
            .named_children("footprint")
            .cloned()
            .collect::<Vec<_>>();
        let mut used_instances = BTreeSet::new();
        for (index, node) in nodes.iter().enumerate() {
            let library_name = node.atom_at(1).unwrap_or("kicad-footprint");
            let reference = node
                .named_children("property")
                .find(|property| property.atom_at(1) == Some("Reference"))
                .and_then(|property| property.atom_at(2))
                .unwrap_or("U?");
            if library_name.is_empty() || reference.is_empty() {
                return Err(KiCadImportError::Parse(format!(
                    "footprint[{index}] has an empty library name or reference"
                )));
            }
            let instance_name = crate::kicad::unique_text(reference, &mut used_instances, index);
            let instance_id = CircuitInstanceId::new(instance_name.clone())
                .expect("generated instance id is nonempty");
            let position = self.point_child(node, "at", &format!("footprint[{index}].at"))?;
            let rotation = node
                .named_child("at")
                .and_then(|at| at.atom_at(3))
                .map(|token| self.number_token(token, &format!("footprint[{index}].rotation")))
                .transpose()?
                .unwrap_or_else(Real::zero);
            let side = if node
                .named_child("layer")
                .and_then(|layer| layer.atom_at(1))
                .is_some_and(|layer| layer.starts_with("B."))
            {
                BoardSide::Back
            } else {
                BoardSide::Front
            };

            let (mut pattern, device_pins, pin_bindings) = self.parse_land_pattern(
                node,
                index,
                library_name,
                &layout.stackup,
                crate::kicad::FootprintFrame {
                    side,
                    rotation: &rotation,
                },
            )?;
            if let Some(existing) = layout
                .land_patterns
                .iter()
                .find(|existing| existing.id == pattern.id)
            {
                if existing != &pattern {
                    self.omissions
                        .push(KiCadImportOmission::DivergentLandPattern {
                            footprint: library_name.into(),
                        });
                    pattern.id =
                        LandPatternId::new(format!("{}@{instance_name}", pattern.id.as_str()))
                            .expect("generated divergent land-pattern id is nonempty");
                    layout.land_patterns.push(pattern.clone());
                }
            } else {
                layout.land_patterns.push(pattern.clone());
            }
            let model_id = DeviceModelId::new(pattern.id.as_str())
                .expect("land-pattern id is a valid model id");
            if !circuit
                .device_models
                .iter()
                .any(|model| model.id == model_id)
            {
                circuit.device_models.push(DeviceModel {
                    id: model_id.clone(),
                    kind: DeviceModelKind::Custom("kicad-footprint".into()),
                    pins: device_pins,
                    parameters: Vec::new(),
                });
            }
            circuit.instances.push(CircuitInstance {
                id: instance_id.clone(),
                component: ComponentId::new(instance_name)
                    .expect("generated component id is nonempty"),
                part: PartRef::new(library_name).ok(),
                model: model_id,
                pins: pin_bindings,
                parameters: Vec::new(),
            });
            layout.placements.push(PcbPlacement {
                instance: instance_id,
                land_pattern: pattern.id,
                position,
                rotation_degrees: -rotation,
                side,
            });
            if node.children().iter().any(|child| {
                matches!(
                    child.list_name(),
                    Some("fp_line" | "fp_arc" | "fp_rect" | "fp_poly" | "fp_text")
                )
            }) {
                self.omissions.push(KiCadImportOmission::FootprintGraphics {
                    footprint: library_name.into(),
                });
            }
        }
        Ok(())
    }

    /// Build local pad geometry, model links and pad-to-pin mappings. Invert
    /// rear offsets, absolute angles and board copper selections before comparing reusable patterns. Require the same
    /// connection on every pad of a pin. Unsupported shapes use the size rectangle.
    fn parse_land_pattern(
        &mut self,
        footprint: &sexp::Sexp,
        footprint_index: usize,
        library_name: &str,
        stackup: &PcbStackup,
        frame: crate::kicad::FootprintFrame<'_>,
    ) -> Result<(LandPattern, Vec<DevicePin>, Vec<PinBinding>), KiCadImportError> {
        let mut pads = Vec::new();
        let mut pin_map = Vec::new();
        let mut device_pins = Vec::new();
        let mut pin_bindings = Vec::new();
        let mut used_pad_ids = BTreeSet::new();
        let mut seen_pins = BTreeMap::<&str, Option<NetId>>::new();
        for (pad_index, pad) in footprint.named_children("pad").enumerate() {
            let logical_pin = pad.atom_at(1).filter(|pin| !pin.is_empty()).unwrap_or("~");
            let pin = PinRef::new(logical_pin).expect("generated pad pin is nonempty");
            let pad_name = crate::kicad::unique_text(logical_pin, &mut used_pad_ids, pad_index);
            let pad_id = PadId::new(pad_name).expect("generated pad id is nonempty");
            let mut center = pad
                .named_child("at")
                .map(|at| {
                    self.point_atoms(
                        at,
                        &format!("footprint[{footprint_index}].pad[{pad_index}].at"),
                    )
                })
                .transpose()?
                .unwrap_or_else(Point2::origin);
            center.x = frame.x(center.x);
            let absolute_angle = pad
                .named_child("at")
                .and_then(|at| at.atom_at(3))
                .map(|token| {
                    self.number_token(
                        token,
                        &format!("footprint[{footprint_index}].pad[{pad_index}].rotation_degrees"),
                    )
                })
                .transpose()?
                .unwrap_or_else(Real::zero);
            let rotation_degrees = frame.local_angle(&absolute_angle);
            let size = pad
                .named_child("size")
                .ok_or_else(|| KiCadImportError::Parse("pad is missing size".into()))?;
            let width = self.number_atom(
                size,
                1,
                &format!("footprint[{footprint_index}].pad[{pad_index}].width"),
            )?;
            let height = self.number_atom(
                size,
                2,
                &format!("footprint[{footprint_index}].pad[{pad_index}].height"),
            )?;
            let shape_name = pad.atom_at(3).unwrap_or("rect");
            let shape = match shape_name {
                "circle" => PadShape::Circle {
                    diameter: max_real(&width, &height, "pad diameter")?,
                },
                "rect" => PadShape::Rectangle {
                    width: width.clone(),
                    height: height.clone(),
                },
                "oval" => PadShape::Obround {
                    width: width.clone(),
                    height: height.clone(),
                },
                "roundrect" => {
                    let ratio = pad
                        .named_child("roundrect_rratio")
                        .and_then(|ratio| ratio.atom_at(1))
                        .map(|token| {
                            self.number_token(
                                token,
                                &format!(
                                    "footprint[{footprint_index}].pad[{pad_index}].roundrect_rratio"
                                ),
                            )
                        })
                        .transpose()?
                        .unwrap_or_else(|| (Real::one() / Real::from(4)).expect("four is nonzero"));
                    PadShape::RoundedRectangle {
                        width: width.clone(),
                        height: height.clone(),
                        corner_radius: min_real(&width, &height, "roundrect radius")? * ratio,
                    }
                }
                other => {
                    self.omissions
                        .push(KiCadImportOmission::UnsupportedPadShape {
                            footprint: library_name.into(),
                            pad: logical_pin.into(),
                            shape: other.into(),
                        });
                    PadShape::Rectangle {
                        width: width.clone(),
                        height: height.clone(),
                    }
                }
            };
            let layer_names = atoms_after_name(pad.named_child("layers"));
            let mut copper_layers = self.expand_layers(&layer_names)?;
            if frame.side == BoardSide::Back {
                for layer in &mut copper_layers {
                    *layer = stackup
                        .placed_layer(*layer, frame.side)
                        .ok_or_else(|| KiCadImportError::UnknownCopperLayer(layer.0.to_string()))?;
                }
                copper_layers.sort_unstable();
            }
            let drill = self.pad_drill(pad, footprint_index, pad_index)?;
            let plating = match (drill.is_some(), pad.atom_at(2)) {
                (true, Some("np_thru_hole")) => Plating::NonPlated,
                (true, _) => Plating::Plated,
                (false, _) => Plating::Unspecified,
            };
            pads.push(LandPatternPad {
                id: pad_id.clone(),
                center,
                rotation_degrees,
                copper_layers,
                shape,
                drill,
                plating,
                solder_mask_margin: None,
                paste_margin: None,
            });
            pin_map.push(PadPinMap {
                pin: pin.clone(),
                pad: pad_id,
            });
            let net = self.net_for(pad)?;
            if let Some(first) = seen_pins.get(logical_pin) {
                if first != &net {
                    return Err(KiCadImportError::ConflictingNet {
                        field: format!(
                            "footprint[{footprint_index}].pad[{pad_index}].pin[{logical_pin}]"
                        ),
                        first: first.clone(),
                        second: net,
                    });
                }
            } else {
                seen_pins.insert(logical_pin, net.clone());
                device_pins.push(DevicePin {
                    pin: pin.clone(),
                    kind: PinElectricalKind::Passive,
                    optional: true,
                });
                if let Some(net) = net {
                    pin_bindings.push(PinBinding { pin, net });
                }
            }
        }
        Ok((
            LandPattern {
                id: LandPatternId::new(library_name)
                    .expect("KiCad footprint library name is nonempty"),
                pads,
                pin_map,
                graphics: Vec::new(),
                body: None,
                models: footprint
                    .named_children("model")
                    .enumerate()
                    .map(|(index, model)| {
                        self.model_reference(
                            model,
                            &format!("footprint[{footprint_index}].model[{index}]"),
                        )
                    })
                    .collect::<Result<Vec<_>, _>>()?,
            },
            device_pins,
            pin_bindings,
        ))
    }

    /// Resolve one connection against the complete index. An absent field,
    /// empty name or code zero is unconnected. Check the redundant zone
    /// label separately before retaining copper.
    fn net_for(&self, node: &sexp::Sexp) -> Result<Option<NetId>, KiCadImportError> {
        let mut fields = node.named_children("net");
        let resolved = match fields.next().map(net_parts).transpose()? {
            None | Some((Some(0), _)) | Some((None, None)) => None,
            Some((Some(code), _)) => Some(
                self.nets
                    .get(&code)
                    .ok_or(KiCadImportError::UnknownNetCode(code))?
                    .clone(),
            ),
            Some((None, Some(name))) => Some(NetId::new(name).expect("nonempty net name")),
        };
        if fields.next().is_some() {
            return Err(KiCadImportError::Parse(
                "multiple net fields on one feature".into(),
            ));
        }
        if node.list_name() == Some("zone") {
            for field in node.named_children("net_name") {
                let name = field
                    .atom_at(1)
                    .ok_or_else(|| KiCadImportError::Parse("missing zone net name".into()))?;
                if resolved.as_ref().map_or("", NetId::as_str) != name {
                    return Err(KiCadImportError::ConflictingNet {
                        field: "zone.net_name".into(),
                        first: resolved,
                        second: NetId::new(name).ok(),
                    });
                }
            }
        }
        Ok(resolved)
    }

    /// Resolve the first layer field of a single-layer feature or fail if absent.
    fn layer_for(&self, node: &sexp::Sexp) -> Result<TraceLayer, KiCadImportError> {
        let name = node
            .named_child("layer")
            .and_then(|layer| layer.atom_at(1))
            .ok_or_else(|| KiCadImportError::UnknownCopperLayer("missing".into()))?;
        self.layer_named(name)
    }

    /// Require an exact match to a declared copper name.
    fn layer_named(&self, name: &str) -> Result<TraceLayer, KiCadImportError> {
        self.layers
            .get(name)
            .copied()
            .ok_or_else(|| KiCadImportError::UnknownCopperLayer(name.into()))
    }

    /// Expand masks for all, inner or outer copper to sorted distinct
    /// indices. Ignore non-copper names and reject undeclared copper.
    fn expand_layers(&self, names: &[String]) -> Result<Vec<TraceLayer>, KiCadImportError> {
        let mut layers = Vec::new();
        for name in names {
            if !crate::kicad::expand_copper_layer(name, &self.layers, &mut layers) {
                return Err(KiCadImportError::UnknownCopperLayer(name.clone()));
            }
        }
        layers.sort_unstable();
        layers.dedup();
        Ok(layers)
    }

    /// Require a named coordinate pair and read its first two values.
    fn point_child(
        &mut self,
        node: &sexp::Sexp,
        name: &str,
        field: &str,
    ) -> Result<Point2, KiCadImportError> {
        let child = node
            .named_child(name)
            .ok_or_else(|| KiCadImportError::Parse(format!("missing {field}")))?;
        self.point_atoms(child, field)
    }

    /// Read X then Y after the list head and record separate paths. A following rotation
    /// belongs to the caller.
    fn point_atoms(&mut self, node: &sexp::Sexp, field: &str) -> Result<Point2, KiCadImportError> {
        Ok(Point2::new(
            self.number_atom(node, 1, &format!("{field}.x"))?,
            self.number_atom(node, 2, &format!("{field}.y"))?,
        ))
    }

    /// Require a named scalar field and consume its first value.
    fn number_child(
        &mut self,
        node: &sexp::Sexp,
        name: &str,
        field: &str,
    ) -> Result<Real, KiCadImportError> {
        let child = node
            .named_child(name)
            .ok_or_else(|| KiCadImportError::Parse(format!("missing {field}")))?;
        self.number_atom(child, 1, field)
    }

    /// Convert oval dimensions to a centered slot along the longer axis. Other drills use one
    /// diameter, skipping a rect tag. Drill offsets are ignored.
    fn pad_drill(
        &mut self,
        pad: &sexp::Sexp,
        footprint_index: usize,
        pad_index: usize,
    ) -> Result<Option<DrillShape>, KiCadImportError> {
        let Some(drill) = pad.named_child("drill") else {
            return Ok(None);
        };
        let field = format!("footprint[{footprint_index}].pad[{pad_index}].drill");
        if drill.atom_at(1) == Some("oval") {
            let width = self.number_atom(drill, 2, &format!("{field}.width"))?;
            let height = self.number_atom(drill, 3, &format!("{field}.height"))?;
            let half_length = ((max_real(&width, &height, &field)?
                - min_real(&width, &height, &field)?)
                / Real::from(2))
            .map_err(|_| KiCadImportError::Parse(format!("invalid {field}")))?;
            let cutter_width = min_real(&width, &height, &field)?;
            let width_is_longer = width
                .predicate_ge(&height)
                .ok_or_else(|| KiCadImportError::IndeterminateGeometry(field.clone()))?;
            let (start, end) = if width_is_longer {
                (
                    Point2::new(-half_length.clone(), Real::zero()),
                    Point2::new(half_length, Real::zero()),
                )
            } else {
                (
                    Point2::new(Real::zero(), -half_length.clone()),
                    Point2::new(Real::zero(), half_length),
                )
            };
            return Ok(Some(DrillShape::Slot {
                start,
                end,
                width: cutter_width,
            }));
        }
        let token_index = usize::from(drill.atom_at(1) == Some("rect")) + 1;
        Ok(Some(DrillShape::Round {
            diameter: self.number_atom(drill, token_index, &field)?,
        }))
    }

    /// Require an atomic value at the supplied list index and record its exact interpretation.
    fn number_atom(
        &mut self,
        node: &sexp::Sexp,
        index: usize,
        field: &str,
    ) -> Result<Real, KiCadImportError> {
        let token = node
            .atom_at(index)
            .ok_or_else(|| KiCadImportError::Parse(format!("missing {field}")))?;
        self.number_token(token, field)
    }

    /// Parse an exact real and retain both its source spelling and canonical value. On
    /// failure return the field and token without adding a numeric record.
    fn number_token(&mut self, token: &str, field: &str) -> Result<Real, KiCadImportError> {
        let value = token
            .parse::<Real>()
            .map_err(|_| KiCadImportError::InvalidNumber {
                field: field.into(),
                token: token.into(),
            })?;
        self.numeric_imports.push(KiCadNumericImport {
            field: field.into(),
            source: token.into(),
            exact: value.to_string(),
        });
        Ok(value)
    }

    /// Keep a nonblank URI and transform without loading the model. Infer format from the URI
    /// and default to unit scale and zero offset and rotation.
    fn model_reference(
        &mut self,
        model: &sexp::Sexp,
        field: &str,
    ) -> Result<Pcb3dModelReference, KiCadImportError> {
        let uri = model
            .atom_at(1)
            .filter(|uri| !uri.trim().is_empty())
            .ok_or_else(|| KiCadImportError::Parse(format!("{field} has no URI")))?
            .to_owned();
        let offset = self.model_xyz(model, "offset", Real::zero(), &format!("{field}.offset"))?;
        let scale = self.model_xyz(model, "scale", Real::one(), &format!("{field}.scale"))?;
        let rotation = self.model_xyz(model, "rotate", Real::zero(), &format!("{field}.rotate"))?;
        Ok(Pcb3dModelReference {
            format: crate::layout::pcb_3d_model_format_from_uri(&uri),
            uri,
            transform: Pcb3dModelTransform {
                offset_x: offset[0].clone(),
                offset_y: offset[1].clone(),
                offset_z: offset[2].clone(),
                rotate_x_degrees: rotation[0].clone(),
                rotate_y_degrees: rotation[1].clone(),
                rotate_z_degrees: rotation[2].clone(),
                scale_x: scale[0].clone(),
                scale_y: scale[1].clone(),
                scale_z: scale[2].clone(),
            },
        })
    }

    /// Read all three axes of a present xyz list. Use the group default for all axes when the
    /// list is absent.
    fn model_xyz(
        &mut self,
        model: &sexp::Sexp,
        group: &str,
        default: Real,
        field: &str,
    ) -> Result<[Real; 3], KiCadImportError> {
        let Some(xyz) = model
            .named_child(group)
            .and_then(|group| group.named_child("xyz"))
        else {
            return Ok([default.clone(), default.clone(), default]);
        };
        Ok([
            self.number_atom(xyz, 1, &format!("{field}.x"))?,
            self.number_atom(xyz, 2, &format!("{field}.y"))?,
            self.number_atom(xyz, 3, &format!("{field}.z"))?,
        ])
    }
}

/// Collect immediate text values after a list head, skipping nested lists. A missing list
/// yields no values.
fn atoms_after_name(node: Option<&sexp::Sexp>) -> Vec<String> {
    node.into_iter()
        .flat_map(|node| node.children().iter().skip(1))
        .filter_map(|atom| atom.as_atom().map(str::to_owned))
        .collect()
}

/// Decode a name, a bare integer code, or both. Quoted integers are
/// names. A malformed or overflowing integer cannot become a new name.
/// The empty string denotes no connection, as does code zero.
fn net_parts(node: &sexp::Sexp) -> Result<(Option<i32>, Option<&str>), KiCadImportError> {
    let malformed = || KiCadImportError::Parse("expected a KiCad net code, name or pair".into());
    let first = node.atom_at(1).ok_or_else(malformed)?;
    let code = node.bare_at(1).filter(|text| {
        let digits = text.strip_prefix(['+', '-']).unwrap_or(text);
        !digits.is_empty() && digits.bytes().all(|b| b.is_ascii_digit())
    });
    let Some(token) = code else {
        if node.children().len() != 2 {
            return Err(malformed());
        }
        return Ok((None, (!first.is_empty()).then_some(first)));
    };
    let code = token
        .parse::<i32>()
        .ok()
        .filter(|code| *code >= 0)
        .ok_or_else(malformed)?;
    let name = match node.children().len() {
        2 => None,
        3 => {
            let name = node.atom_at(2).ok_or_else(malformed)?;
            if name.is_empty() != (code == 0) {
                return Err(malformed());
            }
            (!name.is_empty()).then_some(name)
        }
        _ => return Err(malformed()),
    };
    Ok((Some(code), name))
}

/// Index all names before binding features, so forward references work.
/// Reject conflicting identities in either direction, even on unused
/// declarations. Equal repeated evidence adds no circuit net.
fn collect_named_net_references<'a>(
    node: &'a sexp::Sexp,
    codes: &mut BTreeMap<i32, NetId>,
    names: &mut BTreeMap<&'a str, Option<i32>>,
) -> Result<(), KiCadImportError> {
    if node.list_name() == Some("net") {
        let (code, name) = net_parts(node)?;
        if let Some(name) = name {
            let previous = names.entry(name).or_default();
            if let Some(code) = code {
                if let Some(first) = *previous
                    && first != code
                {
                    return Err(KiCadImportError::ConflictingNetCodes {
                        net: NetId::new(name).expect("nonempty net name"),
                        first,
                        second: code,
                    });
                }
                *previous = Some(code);
                let first = codes
                    .entry(code)
                    .or_insert_with(|| NetId::new(name).expect("nonempty net name"));
                if first.as_str() != name {
                    return Err(KiCadImportError::ConflictingNet {
                        field: format!("net[{code}]"),
                        first: Some(first.clone()),
                        second: Some(NetId::new(name).expect("nonempty net name")),
                    });
                }
            }
        }
    }
    for child in node.children() {
        collect_named_net_references(child, codes, names)?;
    }
    Ok(())
}

/// Recognize only the exporter’s literal net-name equality clauses joined by spaced double
/// bars. No general expression evaluation is attempted.
fn parse_generated_net_condition(condition: &str) -> Option<Vec<String>> {
    let names = condition
        .split(" || ")
        .map(|clause| {
            clause
                .strip_prefix("A.NetName == '")?
                .strip_suffix('\'')
                .map(str::to_owned)
        })
        .collect::<Option<Vec<_>>>()?;
    (!names.is_empty()).then_some(names)
}

/// Select the larger operand, keeping the left on equality. Report unresolved order against
/// the supplied field.
fn max_real(left: &Real, right: &Real, field: &str) -> Result<Real, KiCadImportError> {
    match left.predicate_cmp(right) {
        Some(std::cmp::Ordering::Greater | std::cmp::Ordering::Equal) => Ok(left.clone()),
        Some(std::cmp::Ordering::Less) => Ok(right.clone()),
        None => Err(KiCadImportError::IndeterminateGeometry(field.into())),
    }
}

/// Select the smaller operand, keeping the left on equality. Report unresolved order
/// against the supplied field.
fn min_real(left: &Real, right: &Real, field: &str) -> Result<Real, KiCadImportError> {
    match left.predicate_cmp(right) {
        Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal) => Ok(left.clone()),
        Some(std::cmp::Ordering::Greater) => Ok(right.clone()),
        None => Err(KiCadImportError::IndeterminateGeometry(field.into())),
    }
}

/// Consume every supported loose edge exactly once, reversing traversal as needed.
/// Check the closing vertex for extra neighbours too. Each step scans the
/// remaining edges, so an unordered chain can require quadratic incidence work.
fn stitch_board_contours(
    mut edges: Vec<(String, BoardContourSegment)>,
) -> Result<Vec<BoardContour>, KiCadImportError> {
    let mut contours = Vec::new();
    while let Some((mut field, first)) = edges.pop() {
        let start = first.start().clone();
        let mut end = first.end().clone();
        let mut segments = vec![first];
        loop {
            let closed = import_points_equal(&end, &start)?;
            let mut matching = None;
            for (index, (_, candidate)) in edges.iter().enumerate() {
                let forward = import_points_equal(candidate.start(), &end)?;
                if forward || import_points_equal(candidate.end(), &end)? {
                    if closed || matching.is_some() {
                        return Err(KiCadImportError::BranchedBoardContour(field));
                    }
                    matching = Some((index, forward));
                }
            }
            if closed {
                break;
            }
            let Some((index, forward)) = matching else {
                return Err(KiCadImportError::OpenBoardContour(field));
            };
            let (next, candidate) = edges.swap_remove(index);
            field = next;
            let candidate = if forward {
                candidate
            } else {
                reverse_board_segment(candidate)?
            };
            end = candidate.end().clone();
            segments.push(candidate);
        }
        let contour = BoardContour::from_segments(segments);
        if !contour.is_valid() {
            return Err(KiCadImportError::DegenerateBoardContour(field));
        }
        contours.push(contour);
    }
    Ok(contours)
}

/// Require strict equality decisions for both coordinates without snapping endpoints.
fn import_points_equal(first: &Point2, second: &Point2) -> Result<bool, KiCadImportError> {
    first
        .x
        .predicate_eq(&second.x)
        .zip(first.y.predicate_eq(&second.y))
        .map(|(x, y)| x && y)
        .ok_or_else(|| KiCadImportError::IndeterminateGeometry("board contour incidence".into()))
}

/// Reverse traversal without changing a segment's image. Rebuild line bounds
/// and circle evidence under the import policy, propagating a failed decision.
fn reverse_board_segment(
    segment: BoardContourSegment,
) -> Result<BoardContourSegment, KiCadImportError> {
    Ok(match segment {
        BoardContourSegment::Line(line) => BoardContourSegment::Line(
            LinePathSegment::new(
                line.end().clone(),
                line.start().clone(),
                crate::PREDICATE_POLICY,
            )
            .map_err(|_| {
                KiCadImportError::IndeterminateGeometry("reversed board contour line".into())
            })?,
        ),
        BoardContourSegment::CircularArc(arc) => {
            let direction = match arc.direction() {
                ArcDirection::Cw => ArcDirection::Ccw,
                ArcDirection::Ccw => ArcDirection::Cw,
            };
            BoardContourSegment::CircularArc(
                ExplicitCircularArc::new(
                    arc.center().clone(),
                    arc.radius().clone(),
                    arc.end().clone(),
                    arc.start().clone(),
                    direction,
                    crate::PREDICATE_POLICY,
                )
                .map_err(|_| {
                    KiCadImportError::IndeterminateGeometry("reversed board contour arc".into())
                })?,
            )
        }
        BoardContourSegment::CubicBezier(bezier) => {
            BoardContourSegment::CubicBezier(hyperpath::CubicBezier::new(
                bezier.end().clone(),
                bezier.control1().clone(),
                bezier.control0().clone(),
                bezier.start().clone(),
            ))
        }
    })
}

/// A strictly interior hole cannot attain the board's minimum X. A circular
/// sweep attains its minimum at an endpoint or at its circle's western pole.
/// Visit starts only because closed contours also expose every end as a start.
/// The importer emits only lines and arcs. Retain stable order for ties outside
/// the single-exterior input contract.
fn leftmost_contour(contours: &[BoardContour]) -> Result<usize, KiCadImportError> {
    use hyperpath::ExplicitArcPointClassification;
    let mut minimum = contours[0].segments()[0].start().x.clone();
    let mut index = 0;
    for (i, contour) in contours.iter().enumerate() {
        for segment in contour.segments() {
            let x = &segment.start().x;
            if x.predicate_lt(&minimum)
                .ok_or(KiCadImportError::IndeterminateBoardOutline)?
            {
                index = i;
                minimum = x.clone();
            }
            if let BoardContourSegment::CircularArc(arc) = segment {
                let west = Point2::new(
                    arc.center().x.clone() - arc.radius().clone(),
                    arc.center().y.clone(),
                );
                if west
                    .x
                    .predicate_lt(&minimum)
                    .ok_or(KiCadImportError::IndeterminateBoardOutline)?
                {
                    match arc.classify_point(&west, crate::PREDICATE_POLICY) {
                        ExplicitArcPointClassification::OnArc => {
                            index = i;
                            minimum = west.x;
                        }
                        ExplicitArcPointClassification::OnCircleOutsideSweep => {}
                        _ => return Err(KiCadImportError::IndeterminateBoardOutline),
                    }
                }
            }
        }
    }
    Ok(index)
}

/// Sort descending by absolute shoelace sum, preserving source order on ties.
/// This selects a polygonal exterior and keeps deterministic cutout order.
/// A curved contour's anchors alone cannot determine its enclosed area.
fn order_contours_by_anchor_area(
    contours: Vec<BoardContour>,
) -> Result<Vec<BoardContour>, KiCadImportError> {
    let mut ordered: Vec<(Real, BoardContour)> = Vec::with_capacity(contours.len());
    for contour in contours {
        let area = contour_anchor_twice_area_magnitude(&contour)?;
        let mut position = ordered.len();
        for (index, (existing_area, _)) in ordered.iter().enumerate() {
            match area.predicate_cmp(existing_area) {
                Some(std::cmp::Ordering::Greater) => {
                    position = index;
                    break;
                }
                Some(_) => {}
                None => return Err(KiCadImportError::IndeterminateBoardOutline),
            }
        }
        ordered.insert(position, (area, contour));
    }
    Ok(ordered.into_iter().map(|(_, contour)| contour).collect())
}

/// Twice the absolute signed area of the polygon joining consecutive starts.
/// Require a certified sign even when cancellation gives a zero sum.
fn contour_anchor_twice_area_magnitude(contour: &BoardContour) -> Result<Real, KiCadImportError> {
    let points = contour
        .segments()
        .iter()
        .map(|segment| segment.start())
        .collect::<Vec<_>>();
    let mut twice_area = Real::zero();
    for index in 0..points.len() {
        let current = points[index];
        let next = points[(index + 1) % points.len()];
        twice_area =
            twice_area + current.x.clone() * next.y.clone() - next.x.clone() * current.y.clone();
    }
    match twice_area.predicate_sign() {
        Some(RealSign::Negative) => Ok(-twice_area),
        Some(RealSign::Zero | RealSign::Positive) => Ok(twice_area),
        None => Err(KiCadImportError::IndeterminateBoardOutline),
    }
}

/// Solve the perpendicular bisectors using twice the oriented determinant.
/// Its sign chooses the sweep through the middle point, including major arcs.
/// Board edges require success. Routes report failures as omitted arcs.
fn exact_arc_through(
    start: Point2,
    mid: Point2,
    end: Point2,
    field: &str,
) -> Result<ExplicitCircularArc, KiCadImportError> {
    let undecided = || KiCadImportError::IndeterminateGeometry(field.into());
    let two = Real::from(2);
    let denominator = two
        * (start.x.clone() * (mid.y.clone() - end.y.clone())
            + mid.x.clone() * (end.y.clone() - start.y.clone())
            + end.x.clone() * (start.y.clone() - mid.y.clone()));
    let direction = match denominator.predicate_sign().ok_or_else(undecided)? {
        RealSign::Positive => ArcDirection::Ccw,
        RealSign::Negative => ArcDirection::Cw,
        RealSign::Zero => return Err(KiCadImportError::DegenerateBoardContour(field.into())),
    };
    let squared =
        |point: &Point2| point.x.clone() * point.x.clone() + point.y.clone() * point.y.clone();
    let center_x = ((squared(&start) * (mid.y.clone() - end.y.clone())
        + squared(&mid) * (end.y.clone() - start.y.clone())
        + squared(&end) * (start.y.clone() - mid.y.clone()))
        / denominator.clone())
    .map_err(|_| undecided())?;
    let center_y = ((squared(&start) * (end.x.clone() - mid.x.clone())
        + squared(&mid) * (start.x.clone() - end.x.clone())
        + squared(&end) * (mid.x.clone() - start.x.clone()))
        / denominator)
        .map_err(|_| undecided())?;
    let center = Point2::new(center_x, center_y);
    let dx = start.x.clone() - center.x.clone();
    let dy = start.y.clone() - center.y.clone();
    let radius = (dx.clone() * dx + dy.clone() * dy)
        .sqrt()
        .map_err(|_| undecided())?;
    ExplicitCircularArc::new(
        center,
        radius,
        start,
        end,
        direction,
        crate::PREDICATE_POLICY,
    )
    .map_err(|_| undecided())
}

/// Check numeric provenance as KiCad tokens enter the exact model.
#[cfg(test)]
mod tests {
    use super::*;

    /// A negative scientific exponent must yield the exact decimal value. Keep the original
    /// token and reduced rational spelling together in the import record.
    #[test]
    fn kicad_number_tokens_use_hyperreal_scientific_parsing() {
        let root = sexp::parse("(kicad_pcb)").unwrap();
        let options = KiCadImportOptions::new(
            CircuitId::new("scientific-import").unwrap(),
            BoardId::new("scientific-import").unwrap(),
            Real::one(),
        );
        let mut importer = Importer::new(root, None, None, options);

        let value = importer
            .number_token("7.78437e-005", "test.coordinate")
            .unwrap();
        assert_eq!(value, "0.0000778437".parse::<Real>().unwrap());
        assert_eq!(importer.numeric_imports[0].source, "7.78437e-005");
        assert_eq!(importer.numeric_imports[0].exact, "778437/10000000000");
    }
}
