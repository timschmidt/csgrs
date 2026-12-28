//! Circuit-owned schematic placement, connectivity validation, and SVG review output.

use crate::predicate::{UndecidedOrder, positive, required_order};

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::{Display, Formatter, Write};

use hyperreal::Real;

use crate::{
    Circuit, CircuitInstanceId, DeviceModelId, NetId, PinRef, PortId, SchematicLabelId,
    SchematicSheetId, SchematicSheetLinkId, SchematicSheetPortId, SchematicSymbolDefinitionId,
    SchematicSymbolId, SchematicWireId, SubcircuitInstanceId,
};

/// Exact drawing position or local offset. Positive Y points down the page.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct SchematicPoint {
    /// Horizontal coordinate.
    pub x: Real,
    /// Vertical coordinate.
    pub y: Real,
}

impl SchematicPoint {
    /// Constructs an exact schematic point.
    pub fn new(x: Real, y: Real) -> Self {
        Self { x, y }
    }
}

/// Body edge from which a symbol pin visually exits.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SchematicPinSide {
    /// Left edge.
    Left,
    /// Right edge.
    Right,
    /// Top edge.
    Top,
    /// Bottom edge.
    Bottom,
}

/// One pin's symbol-local connection point.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct SchematicPinPlacement {
    /// Logical device pin.
    pub pin: PinRef,
    /// Symbol-local exact connection point.
    pub position: SchematicPoint,
    /// Visual body edge.
    pub side: SchematicPinSide,
}

/// Fill policy for a reusable schematic graphic.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SchematicGraphicFill {
    /// Do not fill the enclosed region.
    None,
    /// Fill with the schematic canvas color.
    Background,
    /// Fill with the schematic stroke color.
    Foreground,
}

/// Exact symbol-local graphic retained by a reusable schematic unit.
/// Validation requires positive strokes, radii and type sizes. Placement
/// applies clockwise quarter turns about the unit origin before translation.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub enum SchematicGraphic {
    /// Straight line segment.
    Line {
        /// First endpoint.
        from: SchematicPoint,
        /// Second endpoint.
        to: SchematicPoint,
        /// Exact stroke width.
        stroke_width: Real,
    },
    /// Axis-aligned rectangle.
    Rectangle {
        /// First corner.
        start: SchematicPoint,
        /// Opposite corner.
        end: SchematicPoint,
        /// Exact stroke width.
        stroke_width: Real,
        /// Interior fill.
        fill: SchematicGraphicFill,
    },
    /// Circle.
    Circle {
        /// Circle center.
        center: SchematicPoint,
        /// Exact radius.
        radius: Real,
        /// Exact stroke width.
        stroke_width: Real,
        /// Interior fill.
        fill: SchematicGraphicFill,
    },
    /// Circular arc through three distinct noncollinear points in traversal order.
    Arc {
        /// Arc start.
        start: SchematicPoint,
        /// Interior point selecting the sweep. It need not bisect the arc.
        mid: SchematicPoint,
        /// Arc end.
        end: SchematicPoint,
        /// Exact stroke width.
        stroke_width: Real,
    },
    /// Open or closed polyline.
    Polyline {
        /// Vertices in drawing order.
        points: Vec<SchematicPoint>,
        /// Whether the last vertex connects to the first.
        closed: bool,
        /// Exact stroke width.
        stroke_width: Real,
        /// Interior paint. An open SVG path also encloses a fill area by implicit closure.
        fill: SchematicGraphicFill,
    },
    /// Retained symbol-local annotation.
    Text {
        /// Text anchor.
        position: SchematicPoint,
        /// Authored text.
        text: String,
        /// Exact text height.
        size: Real,
        /// Clockwise quarter turns.
        quarter_turns: i8,
    },
}

/// One independently placeable unit in a reusable multipart symbol.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct SchematicSymbolUnit {
    /// Stable unit number, starting at one.
    pub unit: u16,
    /// Unrotated nominal body width used by layout policy.
    pub body_width: Real,
    /// Unrotated nominal body height used by layout policy.
    pub body_height: Real,
    /// Pins shown by this unit.
    pub pins: Vec<SchematicPinPlacement>,
    /// Exact reusable drawing primitives.
    pub graphics: Vec<SchematicGraphic>,
}

/// Reusable multipart schematic drawing bound to one logical device model.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct SchematicSymbolDefinition {
    /// Stable library identity.
    pub id: SchematicSymbolDefinitionId,
    /// Logical device model whose pins the drawing presents.
    pub model: DeviceModelId,
    /// Human-readable library name.
    pub name: String,
    /// Independently placeable units.
    pub units: Vec<SchematicSymbolUnit>,
}

/// One placed schematic unit representing a logical circuit instance.
/// Inline drawing fields would conflict with the selected definition.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[cfg_attr(feature = "interchange", serde(deny_unknown_fields))]
#[derive(Clone, Debug, PartialEq)]
pub struct SchematicSymbol {
    /// Stable drawing identity; multiple units may reference one instance.
    pub id: SchematicSymbolId,
    /// Logical circuit instance represented by this symbol unit.
    pub instance: CircuitInstanceId,
    /// Reusable drawing definition.
    pub definition: SchematicSymbolDefinitionId,
    /// Unit number for multipart symbols.
    pub unit: u16,
    /// Exact symbol center.
    pub position: SchematicPoint,
    /// Clockwise quarter turns in drawing coordinates.
    pub quarter_turns: i8,
}

/// Display position of a retained circuit-boundary port.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct SchematicPortPlacement {
    /// Circuit port being drawn.
    pub port: PortId,
    /// Exact connection point.
    pub position: SchematicPoint,
}

/// Typed endpoint of a schematic wire.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub enum SchematicEndpoint {
    /// Pin shown by one symbol unit.
    Pin {
        /// Symbol drawing identity.
        symbol: SchematicSymbolId,
        /// Logical pin on that symbol.
        pin: PinRef,
    },
    /// Circuit-boundary port.
    Port(
        /// Placed circuit port whose binding determines the wire net.
        PortId,
    ),
    /// Boundary port on one explicit schematic sheet.
    SheetPort(
        /// Boundary identity on the same page as the wire.
        SchematicSheetPortId,
    ),
    /// Free junction on the declared wire net.
    Junction(
        /// Authored page coordinate. Coincidence alone creates no binding.
        SchematicPoint,
    ),
}

/// One net-aware schematic wire with optional authored bend points.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct SchematicWire {
    /// Stable wire identity.
    pub id: SchematicWireId,
    /// Logical net carried by the wire.
    pub net: NetId,
    /// First typed endpoint.
    pub from: SchematicEndpoint,
    /// Intermediate exact bend points.
    pub waypoints: Vec<SchematicPoint>,
    /// Second typed endpoint.
    pub to: SchematicEndpoint,
}

/// Retained net label in the schematic drawing.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct SchematicLabel {
    /// Stable label identity.
    pub id: SchematicLabelId,
    /// Logical net labeled.
    pub net: NetId,
    /// Exact text anchor.
    pub position: SchematicPoint,
    /// Authored display text; the net id remains authoritative.
    pub text: String,
}

/// One page in an explicit hierarchical schematic book.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct SchematicSheet {
    /// Stable page identity.
    pub id: SchematicSheetId,
    /// Human-readable page title.
    pub title: String,
    /// Direct containing sheet; `None` identifies the book root.
    pub parent: Option<SchematicSheetId>,
    /// Symbol units presented on this page.
    pub symbols: Vec<SchematicSymbolId>,
    /// Circuit-port placements presented on this page.
    pub ports: Vec<PortId>,
    /// Wires presented on this page.
    pub wires: Vec<SchematicWireId>,
    /// Net labels presented on this page.
    pub labels: Vec<SchematicLabelId>,
}

/// Typed net boundary exposed on one schematic sheet.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct SchematicSheetPort {
    /// Stable boundary-port identity.
    pub id: SchematicSheetPortId,
    /// Sheet on which this boundary is drawn.
    pub sheet: SchematicSheetId,
    /// Authoritative circuit net crossing the boundary.
    pub net: NetId,
    /// Displayed boundary name.
    pub name: String,
    /// Exact sheet-local connection point.
    pub position: SchematicPoint,
}

/// Explicit parent/child connection between two sheet boundary ports.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SchematicSheetLink {
    /// Stable link identity.
    pub id: SchematicSheetLinkId,
    /// Port drawn on the direct parent sheet.
    pub parent_port: SchematicSheetPortId,
    /// Port drawn on the direct child sheet.
    pub child_port: SchematicSheetPortId,
}

/// Complete schematic view associated with one circuit scope.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SchematicLayout {
    /// Reusable multipart symbol library.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub symbol_definitions: Vec<SchematicSymbolDefinition>,
    /// Placed component symbol units.
    pub symbols: Vec<SchematicSymbol>,
    /// Placed circuit ports.
    pub ports: Vec<SchematicPortPlacement>,
    /// Net-aware wires.
    pub wires: Vec<SchematicWire>,
    /// Net labels.
    pub labels: Vec<SchematicLabel>,
    /// Explicit page hierarchy; empty retains the legacy implicit single page.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub sheets: Vec<SchematicSheet>,
    /// Typed page-boundary ports.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub sheet_ports: Vec<SchematicSheetPort>,
    /// Direct parent/child boundary connections.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub sheet_links: Vec<SchematicSheetLink>,
}

/// Preferred presentation style for newly authored schematic connections.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum SchematicConnectionStyle {
    /// Smooth cubic connection rendering.
    Bezier,
    /// Axis-aligned segments.
    #[default]
    Orthogonal,
    /// Direct straight segment.
    Straight,
}

/// Page orientation retained for review and downstream projections.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum SchematicPaperOrientation {
    /// Taller than wide.
    #[default]
    Portrait,
    /// Wider than tall.
    Landscape,
}

/// Design-level schematic canvas intent independent of GUI window state.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SchematicCanvasSettings {
    /// Preferred connection geometry.
    pub connection_style: SchematicConnectionStyle,
    /// Optional exact drawing-grid spacing.
    pub grid_spacing: Option<Real>,
    /// Whether authored placements snap to the drawing grid.
    pub snap_to_grid: bool,
    /// Whether review projections should display the drawing grid.
    pub show_grid: bool,
    /// Optional caller-defined paper-size label.
    pub paper_size: Option<String>,
    /// Paper orientation.
    pub paper_orientation: SchematicPaperOrientation,
}

/// Retained line style for one schematic wire.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum SchematicWireStyle {
    /// Continuous stroke.
    #[default]
    Solid,
    /// Dashed stroke.
    Dashed,
    /// Dotted stroke.
    Dotted,
}

/// Authored presentation and observability intent for one logical wire.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct SchematicWireMetadata {
    /// Existing wire whose presentation is described.
    pub wire: SchematicWireId,
    /// Optional displayed connection name.
    pub name: Option<String>,
    /// Optional caller-defined color value.
    pub color: Option<String>,
    /// Optional exact positive stroke width.
    pub width: Option<Real>,
    /// Stroke style.
    pub style: SchematicWireStyle,
    /// Whether simulation should retain/log this connection.
    pub logging: bool,
    /// Whether authored waypoints must be preserved as a manual route.
    pub manual_route: bool,
    /// Whether review projections should display the authored name.
    pub show_name: bool,
}

/// Exact nominal size of one hierarchical schematic block.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct SchematicBlockSize {
    /// Exact horizontal extent.
    pub width: Real,
    /// Exact vertical extent.
    pub height: Real,
}

/// Presentation of one retained reusable subcircuit instance as a canvas block.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct SchematicBlockPlacement {
    /// Existing subcircuit instance.
    pub instance: SubcircuitInstanceId,
    /// Exact block center in drawing coordinates.
    pub position: SchematicPoint,
    /// Optional exact nominal block size.
    pub size: Option<SchematicBlockSize>,
    /// Optional caller-defined icon handle.
    pub icon: Option<String>,
    /// Optional caller-defined color value.
    pub color: Option<String>,
    /// Whether the block uses a masked/configurable presentation.
    pub mask: bool,
    /// Optional alternate symbol handle.
    pub symbol: Option<String>,
    /// Whether editors should present configuration modally.
    pub modal: bool,
    /// Whether review projections should display boundary-port names.
    pub show_port_names: bool,
}

/// Schematic presentation intent layered over authoritative connectivity.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SchematicPresentation {
    /// Design-level canvas settings.
    pub canvas: SchematicCanvasSettings,
    /// Sparse per-wire presentation records.
    pub wires: Vec<SchematicWireMetadata>,
    /// Sparse hierarchical subcircuit block placements.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub blocks: Vec<SchematicBlockPlacement>,
}

/// Invalid schematic presentation metadata.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SchematicPresentationIssue {
    /// A strict sign test could not establish the dimension's validity.
    UndecidedDimension {
        /// Canvas, wire or block path identifying the requested size.
        field: String,
        /// Refinement requested by the sign test.
        needed: hyperlimit::RefinementNeed,
        /// Last escalation reached before refusal.
        stage: hyperlimit::Escalation,
    },
    /// Grid spacing was proved nonpositive.
    InvalidGridSpacing,
    /// Paper size was present but blank.
    InvalidPaperSize,
    /// Two metadata records target one wire.
    DuplicateWireMetadata(
        /// Wire targeted by a subsequent metadata record.
        SchematicWireId,
    ),
    /// Metadata targets no retained schematic wire.
    UnknownWire(
        /// Wire missing from the supplied layout, including when absent.
        SchematicWireId,
    ),
    /// A displayed wire name was present but blank.
    InvalidWireName(
        /// Wire whose optional name contains only whitespace or is empty.
        SchematicWireId,
    ),
    /// A wire color was present but blank.
    InvalidWireColor(
        /// Wire whose optional color has no nonblank characters.
        SchematicWireId,
    ),
    /// A wire width was proved nonpositive.
    InvalidWireWidth(
        /// Wire with a zero or negative requested stroke.
        SchematicWireId,
    ),
    /// Two block placements target one subcircuit instance.
    DuplicateBlockPlacement(
        /// Subcircuit instance placed again on the canvas.
        SubcircuitInstanceId,
    ),
    /// A block placement targets no retained subcircuit instance.
    UnknownBlock(
        /// Instance missing from the supplied circuit.
        SubcircuitInstanceId,
    ),
    /// A block's optional size was proved nonpositive.
    InvalidBlockSize(
        /// Instance with a nonpositive width or height.
        SubcircuitInstanceId,
    ),
    /// A block's optional icon, color, or symbol handle was blank.
    InvalidBlockMetadata(
        /// Instance whose optional presentation string failed validation.
        SubcircuitInstanceId,
    ),
}

impl SchematicPresentation {
    /// Check optional presentation settings without modifying connectivity.
    /// With no layout, every wire reference is unknown. Blocks always resolve
    /// against the circuit. Report the first failed extent per block and
    /// distinguish refused sign decisions from proved nonpositive sizes.
    pub fn validate(
        &self,
        circuit: &Circuit,
        schematic: Option<&SchematicLayout>,
    ) -> Vec<SchematicPresentationIssue> {
        let mut issues = Vec::new();
        if let Some(spacing) = &self.canvas.grid_spacing {
            validate_dimension(
                spacing,
                || "canvas.grid_spacing".into(),
                || SchematicPresentationIssue::InvalidGridSpacing,
                &mut issues,
            );
        }
        if self
            .canvas
            .paper_size
            .as_ref()
            .is_some_and(|size| size.trim().is_empty())
        {
            issues.push(SchematicPresentationIssue::InvalidPaperSize);
        }
        let known_wires = schematic
            .into_iter()
            .flat_map(|layout| layout.wires.iter().map(|wire| wire.id.clone()))
            .collect::<BTreeSet<_>>();
        let mut described = BTreeSet::new();
        for metadata in &self.wires {
            if !described.insert(metadata.wire.clone()) {
                issues.push(SchematicPresentationIssue::DuplicateWireMetadata(
                    metadata.wire.clone(),
                ));
            }
            if !known_wires.contains(&metadata.wire) {
                issues.push(SchematicPresentationIssue::UnknownWire(
                    metadata.wire.clone(),
                ));
            }
            if metadata
                .name
                .as_ref()
                .is_some_and(|name| name.trim().is_empty())
            {
                issues.push(SchematicPresentationIssue::InvalidWireName(
                    metadata.wire.clone(),
                ));
            }
            if metadata
                .color
                .as_ref()
                .is_some_and(|color| color.trim().is_empty())
            {
                issues.push(SchematicPresentationIssue::InvalidWireColor(
                    metadata.wire.clone(),
                ));
            }
            if let Some(width) = &metadata.width {
                validate_dimension(
                    width,
                    || format!("wire.{}.width", metadata.wire.as_str()),
                    || SchematicPresentationIssue::InvalidWireWidth(metadata.wire.clone()),
                    &mut issues,
                );
            }
        }
        let known_blocks = circuit
            .subcircuits
            .iter()
            .map(|instance| instance.id.clone())
            .collect::<BTreeSet<_>>();
        let mut placed = BTreeSet::new();
        for block in &self.blocks {
            if !placed.insert(block.instance.clone()) {
                issues.push(SchematicPresentationIssue::DuplicateBlockPlacement(
                    block.instance.clone(),
                ));
            }
            if !known_blocks.contains(&block.instance) {
                issues.push(SchematicPresentationIssue::UnknownBlock(
                    block.instance.clone(),
                ));
            }
            if let Some(size) = &block.size {
                for (name, extent) in [("width", &size.width), ("height", &size.height)] {
                    if !validate_dimension(
                        extent,
                        || format!("block.{}.{name}", block.instance.as_str()),
                        || SchematicPresentationIssue::InvalidBlockSize(block.instance.clone()),
                        &mut issues,
                    ) {
                        break;
                    }
                }
            }
            if [&block.icon, &block.color, &block.symbol]
                .into_iter()
                .flatten()
                .any(|value| value.trim().is_empty())
            {
                issues.push(SchematicPresentationIssue::InvalidBlockMetadata(
                    block.instance.clone(),
                ));
            }
        }
        issues
    }
}

/// Record one invalid or unresolved presentation extent. Return true
/// only on proof of positivity so a block stops at its first failed axis.
fn validate_dimension(
    value: &Real,
    field: impl FnOnce() -> String,
    invalid: impl FnOnce() -> SchematicPresentationIssue,
    issues: &mut Vec<SchematicPresentationIssue>,
) -> bool {
    match positive(value) {
        Ok(true) => return true,
        Ok(false) => issues.push(invalid()),
        Err(UndecidedOrder { needed, stage }) => {
            issues.push(SchematicPresentationIssue::UndecidedDimension {
                field: field(),
                needed,
                stage,
            })
        }
    }
    false
}

/// Structural or electrical inconsistency or unresolved drawing predicate.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SchematicValidationIssue {
    /// Two sheets share one stable identity.
    DuplicateSheet(
        /// Reused page ID, even if titles differ.
        SchematicSheetId,
    ),
    /// A sheet has no usable display title.
    InvalidSheetTitle(
        /// Page with an empty or whitespace-only title.
        SchematicSheetId,
    ),
    /// Explicit hierarchy must contain exactly one root page.
    InvalidRootSheetCount(
        /// Number of parentless pages in the nonempty sheet list.
        usize,
    ),
    /// A sheet references an absent direct parent.
    UnknownSheetParent {
        /// Page containing the unresolved reference.
        sheet: SchematicSheetId,
        /// Parent key missing from the book.
        parent: SchematicSheetId,
    },
    /// Sheet parent links contain a cycle.
    SheetHierarchyCycle(
        /// Starting page whose parent walk revisited a page.
        SchematicSheetId,
    ),
    /// A sheet lists an absent symbol drawing.
    UnknownSheetSymbol {
        /// Page containing the unresolved reference.
        sheet: SchematicSheetId,
        /// Symbol key missing from the placement list.
        symbol: SchematicSymbolId,
    },
    /// A sheet lists an absent circuit-port placement.
    UnknownSheetPortPlacement {
        /// Page containing the unresolved reference.
        sheet: SchematicSheetId,
        /// Circuit port with no matching placement.
        port: PortId,
    },
    /// A sheet lists an absent wire drawing.
    UnknownSheetWire {
        /// Page containing the unresolved reference.
        sheet: SchematicSheetId,
        /// Wire key missing from the drawing.
        wire: SchematicWireId,
    },
    /// A sheet lists an absent label drawing.
    UnknownSheetLabel {
        /// Page containing the unresolved reference.
        sheet: SchematicSheetId,
        /// Label key missing from the drawing.
        label: SchematicLabelId,
    },
    /// A drawing item occurs more than once in sheet membership lists.
    DuplicateSheetContent(
        /// Repeated `kind:id` entry, even within a single page.
        String,
    ),
    /// An explicit book leaves one drawing item outside every sheet.
    UnassignedSheetContent(
        /// Unlisted `kind:id` from the layout's drawing collections.
        String,
    ),
    /// Two sheet boundary ports share one identity.
    DuplicateSheetPort(
        /// Repeated boundary ID across the entire book.
        SchematicSheetPortId,
    ),
    /// A sheet boundary port references an absent page.
    UnknownSheetPortSheet(
        /// Boundary whose owning sheet is missing.
        SchematicSheetPortId,
    ),
    /// A sheet boundary port references an absent circuit net.
    UnknownSheetPortNet {
        /// Boundary carrying the unresolved net reference.
        port: SchematicSheetPortId,
        /// Net claimed by the drawing.
        net: NetId,
    },
    /// A sheet boundary port has an empty display name.
    InvalidSheetPortName(
        /// Boundary with an empty or whitespace-only caption.
        SchematicSheetPortId,
    ),
    /// Two sheet links share one identity.
    DuplicateSheetLink(
        /// Reused parent-to-child link identity.
        SchematicSheetLinkId,
    ),
    /// A sheet link references an absent boundary port.
    UnknownSheetLinkPort(
        /// Link that could not resolve both ends.
        SchematicSheetLinkId,
    ),
    /// A sheet link does not connect one direct parent/child page pair.
    InvalidSheetLinkRelation(
        /// Link whose child page does not name the other page as parent.
        SchematicSheetLinkId,
    ),
    /// Linked sheet ports disagree on their authoritative circuit net.
    SheetLinkNetMismatch(
        /// Link whose two boundary nets differ regardless of names.
        SchematicSheetLinkId,
    ),
    /// A boundary port participates in more than one hierarchical link.
    DuplicateSheetPortLink(
        /// Boundary used again as either end of a link.
        SchematicSheetPortId,
    ),
    /// Two symbols share one drawing identity.
    DuplicateSymbol(
        /// Repeated drawing ID, independent of the instance or unit.
        SchematicSymbolId,
    ),
    /// Two reusable symbol definitions share one stable identity.
    DuplicateSymbolDefinition(
        /// Reused library key for the drawing definition.
        SchematicSymbolDefinitionId,
    ),
    /// A reusable symbol definition has no usable display name.
    InvalidSymbolDefinitionName(
        /// Definition with an empty or whitespace-only display name.
        SchematicSymbolDefinitionId,
    ),
    /// A reusable symbol definition references an absent device model.
    UnknownSymbolDefinitionModel {
        /// Reusable drawing whose unit or model is being checked.
        definition: SchematicSymbolDefinitionId,
        /// Device model key missing from the circuit.
        model: DeviceModelId,
    },
    /// A reusable symbol definition repeats a unit number.
    DuplicateSymbolUnit {
        /// Reusable drawing whose unit or model is being checked.
        definition: SchematicSymbolDefinitionId,
        /// Number used more than once in this definition.
        unit: u16,
    },
    /// A reusable symbol unit has an invalid number.
    InvalidSymbolUnit {
        /// Reusable drawing whose unit or model is being checked.
        definition: SchematicSymbolDefinitionId,
        /// Rejected zero in the one-based unit numbering.
        unit: u16,
    },
    /// A required dimension, point separation or orientation could not be proved.
    UndecidedSymbolGeometry {
        /// Reusable drawing whose unit or model is being checked.
        definition: SchematicSymbolDefinitionId,
        /// Authored unit number within the definition.
        unit: u16,
        /// Zero-based primitive index or `None` for the nominal body.
        graphic: Option<usize>,
        /// Additional capability requested by the strict predicate.
        needed: hyperlimit::RefinementNeed,
        /// Last escalation reached before refusal.
        stage: hyperlimit::Escalation,
    },
    /// At least one nominal body extent was proved nonpositive.
    InvalidSymbolUnitBody {
        /// Reusable drawing whose unit or model is being checked.
        definition: SchematicSymbolDefinitionId,
        /// Authored unit number within the definition.
        unit: u16,
    },
    /// A reusable symbol unit repeats a logical pin.
    DuplicateSymbolDefinitionPin {
        /// Reusable drawing whose unit or model is being checked.
        definition: SchematicSymbolDefinitionId,
        /// Authored unit number within the definition.
        unit: u16,
        /// Logical pin selected within this unit.
        pin: PinRef,
    },
    /// A reusable symbol unit presents a pin absent from its device model.
    UnknownSymbolDefinitionPin {
        /// Reusable drawing whose unit or model is being checked.
        definition: SchematicSymbolDefinitionId,
        /// Authored unit number within the definition.
        unit: u16,
        /// Logical pin selected within this unit.
        pin: PinRef,
    },
    /// A reusable symbol graphic has invalid exact geometry.
    InvalidSymbolGraphic {
        /// Reusable drawing whose unit or model is being checked.
        definition: SchematicSymbolDefinitionId,
        /// Authored unit number within the definition.
        unit: u16,
        /// Zero-based index in the unit's graphic list.
        graphic: usize,
    },
    /// A symbol references an absent logical instance.
    UnknownSymbolInstance(
        /// Unresolved instance key copied from the placement.
        CircuitInstanceId,
    ),
    /// A symbol references an absent reusable definition.
    UnknownSymbolDefinition {
        /// Placement selected by the drawing reference.
        symbol: SchematicSymbolId,
        /// Missing key selected by the placement.
        definition: SchematicSymbolDefinitionId,
    },
    /// A symbol references a unit absent from its reusable definition.
    UnknownPlacedSymbolUnit {
        /// Placement selected by the drawing reference.
        symbol: SchematicSymbolId,
        /// Resolved definition searched for the requested unit.
        definition: SchematicSymbolDefinitionId,
        /// Requested number missing from the resolved definition.
        unit: u16,
    },
    /// A symbol definition targets a different device model than its instance.
    SymbolDefinitionModelMismatch(
        /// Placement whose definition and instance refer to different models.
        SchematicSymbolId,
    ),
    /// Two placements show one circuit port.
    DuplicatePortPlacement(
        /// Circuit port drawn more than once in this layout.
        PortId,
    ),
    /// A placed port is absent from the circuit.
    UnknownPortPlacement(
        /// Port key from the placement missing in the circuit.
        PortId,
    ),
    /// Two wires share one identity.
    DuplicateWire(
        /// Repeated wire ID, even if both paths carry the same net.
        SchematicWireId,
    ),
    /// A wire references an absent net.
    UnknownWireNet {
        /// Wire carrying the failed reference or connection.
        wire: SchematicWireId,
        /// Net claimed by the drawing.
        net: NetId,
    },
    /// A pin endpoint is absent from the referenced symbol.
    UnknownWirePinEndpoint {
        /// Wire carrying the failed reference or connection.
        wire: SchematicWireId,
    },
    /// The unit shows this pin but no logical binding supplies its net.
    UnboundWirePin {
        /// Wire carrying the failed reference or connection.
        wire: SchematicWireId,
        /// Placement selected by the drawing reference.
        symbol: SchematicSymbolId,
        /// Presented pin missing from the instance bindings.
        pin: PinRef,
    },
    /// A port endpoint lacks a placement. Missing declarations are checked on placements.
    UnknownWirePortEndpoint {
        /// Wire carrying the failed reference or connection.
        wire: SchematicWireId,
    },
    /// A sheet-port endpoint lacks a retained boundary declaration.
    UnknownWireSheetPortEndpoint {
        /// Wire carrying the failed reference or connection.
        wire: SchematicWireId,
    },
    /// A wire and its typed endpoint are assigned to different pages.
    WireEndpointSheetMismatch {
        /// Wire carrying the failed reference or connection.
        wire: SchematicWireId,
    },
    /// A typed pin/port endpoint belongs to a different net.
    WireEndpointNetMismatch {
        /// Wire carrying the failed reference or connection.
        wire: SchematicWireId,
        /// Net claimed by the wire before checking the endpoint.
        net: NetId,
    },
    /// Two labels share one identity.
    DuplicateLabel(
        /// Repeated annotation ID, independent of its text.
        SchematicLabelId,
    ),
    /// A label references an absent net.
    UnknownLabelNet {
        /// Annotation referring to the missing net.
        label: SchematicLabelId,
        /// Net claimed by the drawing.
        net: NetId,
    },
}

/// Deterministic schematic validation report.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SchematicValidationReport {
    /// Issues in validation order, starting with book membership and links.
    pub issues: Vec<SchematicValidationIssue>,
}

impl SchematicValidationReport {
    /// True when the drawing agrees with retained circuit identities.
    pub fn is_valid(&self) -> bool {
        self.issues.is_empty()
    }
}

/// Endpoint responsible for a finding, borrowed only during this validation.
/// The issue index distinguishes equal findings on opposite ends of one wire.
#[derive(Clone, Copy)]
pub(crate) struct EndpointOrigin<'a> {
    /// The actual reference, even when its placement is missing.
    pub(crate) endpoint: &'a SchematicEndpoint,
    /// Placement used for a pin lookup, if one was found.
    pub(crate) symbol: Option<&'a SchematicSymbol>,
    /// Net resolved at the endpoint before comparison with the wire.
    pub(crate) net: Option<&'a NetId>,
}

impl SchematicLayout {
    /// Resolves a reusable symbol definition by stable identity.
    pub fn symbol_definition(
        &self,
        id: &SchematicSymbolDefinitionId,
    ) -> Option<&SchematicSymbolDefinition> {
        self.symbol_definitions
            .iter()
            .find(|definition| &definition.id == id)
    }

    /// Resolves the reusable unit drawn by one placement.
    pub fn symbol_unit(&self, symbol: &SchematicSymbol) -> Option<&SchematicSymbolUnit> {
        self.symbol_definition(&symbol.definition)?
            .units
            .iter()
            .find(|unit| unit.unit == symbol.unit)
    }

    /// Check drawing identities, symbol geometry, page ownership and typed nets.
    /// Validate the circuit separately with [`Circuit::validate`]. Drawings may
    /// omit logical items, but each drawn pin endpoint needs a matching binding.
    /// A free junction inherits its wire net without inferring connectivity
    /// from coordinates. Label text need not match the net ID.
    ///
    /// Explicit books require one rooted hierarchy, exactly one page per
    /// drawing item and direct parent-child links on matching nets. Unknown
    /// geometric predicates fail validation with their refinement request.
    /// This checks neither routing clearance nor the fidelity of an export.
    pub fn validate(&self, circuit: &Circuit) -> SchematicValidationReport {
        self.validate_tracking_endpoints(circuit, None)
    }

    /// Run the same structural checks for plain and source-aware callers.
    /// When requested, index just the endpoint findings in validation order.
    /// Reuse the placement and binding selected here, including on malformed
    /// drawings with duplicate keys. The caller supplies an empty index.
    pub(crate) fn validate_tracking_endpoints<'a>(
        &'a self,
        circuit: &'a Circuit,
        mut origins: Option<&mut BTreeMap<usize, EndpointOrigin<'a>>>,
    ) -> SchematicValidationReport {
        let mut issues = Vec::new();
        let net_ids = circuit
            .nets
            .iter()
            .map(|net| net.id.clone())
            .collect::<BTreeSet<_>>();
        let sheet_membership = validate_sheet_hierarchy(self, &net_ids, &mut issues);
        let mut definition_ids = BTreeSet::new();
        for definition in &self.symbol_definitions {
            if !definition_ids.insert(definition.id.clone()) {
                issues.push(SchematicValidationIssue::DuplicateSymbolDefinition(
                    definition.id.clone(),
                ));
            }
            if definition.name.trim().is_empty() {
                issues.push(SchematicValidationIssue::InvalidSymbolDefinitionName(
                    definition.id.clone(),
                ));
            }
            let model = circuit
                .device_models
                .iter()
                .find(|model| model.id == definition.model);
            if model.is_none() {
                issues.push(SchematicValidationIssue::UnknownSymbolDefinitionModel {
                    definition: definition.id.clone(),
                    model: definition.model.clone(),
                });
            }
            let mut units = BTreeSet::new();
            for unit in &definition.units {
                if unit.unit == 0 {
                    issues.push(SchematicValidationIssue::InvalidSymbolUnit {
                        definition: definition.id.clone(),
                        unit: unit.unit,
                    });
                }
                if !units.insert(unit.unit) {
                    issues.push(SchematicValidationIssue::DuplicateSymbolUnit {
                        definition: definition.id.clone(),
                        unit: unit.unit,
                    });
                }
                let undecided = |graphic, UndecidedOrder { needed, stage }| {
                    SchematicValidationIssue::UndecidedSymbolGeometry {
                        definition: definition.id.clone(),
                        unit: unit.unit,
                        graphic,
                        needed,
                        stage,
                    }
                };
                match positive(&unit.body_width).and_then(|ok| {
                    if ok {
                        positive(&unit.body_height)
                    } else {
                        Ok(false)
                    }
                }) {
                    Ok(true) => (),
                    Ok(false) => issues.push(SchematicValidationIssue::InvalidSymbolUnitBody {
                        definition: definition.id.clone(),
                        unit: unit.unit,
                    }),
                    Err(reason) => issues.push(undecided(None, reason)),
                }
                let mut pins = BTreeSet::new();
                for pin in &unit.pins {
                    if !pins.insert(pin.pin.clone()) {
                        issues.push(SchematicValidationIssue::DuplicateSymbolDefinitionPin {
                            definition: definition.id.clone(),
                            unit: unit.unit,
                            pin: pin.pin.clone(),
                        });
                    }
                    if model.is_some_and(|model| {
                        !model.pins.iter().any(|candidate| candidate.pin == pin.pin)
                    }) {
                        issues.push(SchematicValidationIssue::UnknownSymbolDefinitionPin {
                            definition: definition.id.clone(),
                            unit: unit.unit,
                            pin: pin.pin.clone(),
                        });
                    }
                }
                for (graphic, primitive) in unit.graphics.iter().enumerate() {
                    match valid_graphic(primitive) {
                        Ok(true) => (),
                        Ok(false) => issues.push(SchematicValidationIssue::InvalidSymbolGraphic {
                            definition: definition.id.clone(),
                            unit: unit.unit,
                            graphic,
                        }),
                        Err(reason) => issues.push(undecided(Some(graphic), reason)),
                    }
                }
            }
        }
        let mut symbol_ids = BTreeSet::new();
        for symbol in &self.symbols {
            if !symbol_ids.insert(symbol.id.clone()) {
                issues.push(SchematicValidationIssue::DuplicateSymbol(symbol.id.clone()));
            }
            let Some(instance) = circuit
                .instances
                .iter()
                .find(|instance| instance.id == symbol.instance)
            else {
                issues.push(SchematicValidationIssue::UnknownSymbolInstance(
                    symbol.instance.clone(),
                ));
                continue;
            };
            let Some(definition) = self.symbol_definition(&symbol.definition) else {
                issues.push(SchematicValidationIssue::UnknownSymbolDefinition {
                    symbol: symbol.id.clone(),
                    definition: symbol.definition.clone(),
                });
                continue;
            };
            if definition.model != instance.model {
                issues.push(SchematicValidationIssue::SymbolDefinitionModelMismatch(
                    symbol.id.clone(),
                ));
            }
            if !definition.units.iter().any(|unit| unit.unit == symbol.unit) {
                issues.push(SchematicValidationIssue::UnknownPlacedSymbolUnit {
                    symbol: symbol.id.clone(),
                    definition: symbol.definition.clone(),
                    unit: symbol.unit,
                });
            }
        }

        let mut port_ids = BTreeSet::new();
        for port in &self.ports {
            if !port_ids.insert(port.port.clone()) {
                issues.push(SchematicValidationIssue::DuplicatePortPlacement(
                    port.port.clone(),
                ));
            }
            if !circuit
                .ports
                .iter()
                .any(|candidate| candidate.id == port.port)
            {
                issues.push(SchematicValidationIssue::UnknownPortPlacement(
                    port.port.clone(),
                ));
            }
        }

        let mut wire_ids = BTreeSet::new();
        for wire in &self.wires {
            if !wire_ids.insert(wire.id.clone()) {
                issues.push(SchematicValidationIssue::DuplicateWire(wire.id.clone()));
            }
            if !net_ids.contains(&wire.net) {
                issues.push(SchematicValidationIssue::UnknownWireNet {
                    wire: wire.id.clone(),
                    net: wire.net.clone(),
                });
            }
            for endpoint in [&wire.from, &wire.to] {
                let first = issues.len();
                let mut origin = EndpointOrigin {
                    endpoint,
                    symbol: None,
                    net: None,
                };
                validate_endpoint(
                    self,
                    circuit,
                    wire,
                    &mut origin,
                    &sheet_membership,
                    &mut issues,
                );
                if let Some(index) = origins.as_deref_mut() {
                    for i in first..issues.len() {
                        index.insert(i, origin);
                    }
                }
            }
        }

        let mut label_ids = BTreeSet::new();
        for label in &self.labels {
            if !label_ids.insert(label.id.clone()) {
                issues.push(SchematicValidationIssue::DuplicateLabel(label.id.clone()));
            }
            if !net_ids.contains(&label.net) {
                issues.push(SchematicValidationIssue::UnknownLabelNet {
                    label: label.id.clone(),
                    net: label.net.clone(),
                });
            }
        }
        SchematicValidationReport { issues }
    }
}

/// Check positive strokes and sizes, nonempty annotations, distinct
/// segment endpoints, two-dimensional boxes and noncollinear arc triples.
/// A closed polyline needs three entries. Only adjacent authored vertices
/// are checked, allowing the list to repeat its first vertex at the end.
fn valid_graphic(graphic: &SchematicGraphic) -> Result<bool, UndecidedOrder> {
    Ok(match graphic {
        SchematicGraphic::Line {
            from,
            to,
            stroke_width,
        } => positive(stroke_width)? && schematic_points_ne(from, to)?,
        SchematicGraphic::Rectangle {
            start,
            end,
            stroke_width,
            ..
        } => {
            positive(stroke_width)?
                && !required_order(&start.x, &end.x)?.is_eq()
                && !required_order(&start.y, &end.y)?.is_eq()
        }
        SchematicGraphic::Circle {
            radius,
            stroke_width,
            ..
        } => positive(radius)? && positive(stroke_width)?,
        SchematicGraphic::Arc {
            start,
            mid,
            end,
            stroke_width,
        } => {
            let cross = (mid.x.clone() - start.x.clone()) * (end.y.clone() - start.y.clone())
                - (mid.y.clone() - start.y.clone()) * (end.x.clone() - start.x.clone());
            positive(stroke_width)?
                && schematic_points_ne(start, mid)?
                && schematic_points_ne(mid, end)?
                && schematic_points_ne(start, end)?
                && !required_order(&cross, &Real::zero())?.is_eq()
        }
        SchematicGraphic::Polyline {
            points,
            closed,
            stroke_width,
            ..
        } => {
            positive(stroke_width)? && points.len() >= if *closed { 3 } else { 2 } && {
                for pair in points.windows(2) {
                    if !schematic_points_ne(&pair[0], &pair[1])? {
                        return Ok(false);
                    }
                }
                true
            }
        }
        SchematicGraphic::Text { text, size, .. } => !text.is_empty() && positive(size)?,
    })
}

/// Either axis can independently prove separation. Compare both in order,
/// retaining the first refusal only when neither axis proves a difference.
fn schematic_points_ne(
    first: &SchematicPoint,
    second: &SchematicPoint,
) -> Result<bool, UndecidedOrder> {
    match (
        required_order(&first.x, &second.x),
        required_order(&first.y, &second.y),
    ) {
        (Ok(Ordering::Less | Ordering::Greater), _)
        | (_, Ok(Ordering::Less | Ordering::Greater)) => Ok(true),
        (Err(reason), _) | (_, Err(reason)) => Err(reason),
        _ => Ok(false),
    }
}

/// Last declared owner of each item after reporting duplicate assignments.
/// Maps stay empty for the implicit page. Boundary ports carry their own owner.
#[derive(Default)]
struct SheetMembership {
    /// Page used to check a wire's symbol pin.
    symbols: BTreeMap<SchematicSymbolId, SchematicSheetId>,
    /// Page used to check a circuit-boundary endpoint.
    ports: BTreeMap<PortId, SchematicSheetId>,
    /// Page against which both endpoints are checked.
    wires: BTreeMap<SchematicWireId, SchematicSheetId>,
    /// Annotation ownership for duplicate and omission checks.
    labels: BTreeMap<SchematicLabelId, SchematicSheetId>,
}

/// Check page identities, root count and parent walks before indexing items.
/// Report missing or repeated memberships, then validate boundary ports and links.
/// Parent walks use a fresh visited set per sheet and can revisit a long chain
/// quadratically. No sheets permits ordinary content but no explicit boundaries.
fn validate_sheet_hierarchy(
    layout: &SchematicLayout,
    net_ids: &BTreeSet<NetId>,
    issues: &mut Vec<SchematicValidationIssue>,
) -> SheetMembership {
    let mut membership = SheetMembership::default();
    let mut sheet_ids = BTreeSet::new();
    for sheet in &layout.sheets {
        if !sheet_ids.insert(sheet.id.clone()) {
            issues.push(SchematicValidationIssue::DuplicateSheet(sheet.id.clone()));
        }
        if sheet.title.trim().is_empty() {
            issues.push(SchematicValidationIssue::InvalidSheetTitle(
                sheet.id.clone(),
            ));
        }
    }
    if layout.sheets.is_empty() {
        for port in &layout.sheet_ports {
            issues.push(SchematicValidationIssue::UnknownSheetPortSheet(
                port.id.clone(),
            ));
        }
        for link in &layout.sheet_links {
            issues.push(SchematicValidationIssue::UnknownSheetLinkPort(
                link.id.clone(),
            ));
        }
        return membership;
    }
    let root_count = layout
        .sheets
        .iter()
        .filter(|sheet| sheet.parent.is_none())
        .count();
    if root_count != 1 {
        issues.push(SchematicValidationIssue::InvalidRootSheetCount(root_count));
    }
    let parents = layout
        .sheets
        .iter()
        .filter_map(|sheet| {
            sheet
                .parent
                .as_ref()
                .map(|parent| (sheet.id.clone(), parent.clone()))
        })
        .collect::<BTreeMap<_, _>>();
    for sheet in &layout.sheets {
        if let Some(parent) = &sheet.parent
            && !sheet_ids.contains(parent)
        {
            issues.push(SchematicValidationIssue::UnknownSheetParent {
                sheet: sheet.id.clone(),
                parent: parent.clone(),
            });
        }
        let mut visited = BTreeSet::new();
        let mut cursor = sheet.id.clone();
        while let Some(parent) = parents.get(&cursor) {
            if !visited.insert(cursor.clone()) {
                issues.push(SchematicValidationIssue::SheetHierarchyCycle(
                    sheet.id.clone(),
                ));
                break;
            }
            if !sheet_ids.contains(parent) {
                break;
            }
            cursor = parent.clone();
        }
    }

    let symbol_ids = layout
        .symbols
        .iter()
        .map(|symbol| symbol.id.clone())
        .collect::<BTreeSet<_>>();
    let port_ids = layout
        .ports
        .iter()
        .map(|port| port.port.clone())
        .collect::<BTreeSet<_>>();
    let wire_ids = layout
        .wires
        .iter()
        .map(|wire| wire.id.clone())
        .collect::<BTreeSet<_>>();
    let label_ids = layout
        .labels
        .iter()
        .map(|label| label.id.clone())
        .collect::<BTreeSet<_>>();
    for sheet in &layout.sheets {
        for symbol in &sheet.symbols {
            if !symbol_ids.contains(symbol) {
                issues.push(SchematicValidationIssue::UnknownSheetSymbol {
                    sheet: sheet.id.clone(),
                    symbol: symbol.clone(),
                });
            }
            if membership
                .symbols
                .insert(symbol.clone(), sheet.id.clone())
                .is_some()
            {
                issues.push(SchematicValidationIssue::DuplicateSheetContent(format!(
                    "symbol:{}",
                    symbol.as_str()
                )));
            }
        }
        for port in &sheet.ports {
            if !port_ids.contains(port) {
                issues.push(SchematicValidationIssue::UnknownSheetPortPlacement {
                    sheet: sheet.id.clone(),
                    port: port.clone(),
                });
            }
            if membership
                .ports
                .insert(port.clone(), sheet.id.clone())
                .is_some()
            {
                issues.push(SchematicValidationIssue::DuplicateSheetContent(format!(
                    "port:{}",
                    port.as_str()
                )));
            }
        }
        for wire in &sheet.wires {
            if !wire_ids.contains(wire) {
                issues.push(SchematicValidationIssue::UnknownSheetWire {
                    sheet: sheet.id.clone(),
                    wire: wire.clone(),
                });
            }
            if membership
                .wires
                .insert(wire.clone(), sheet.id.clone())
                .is_some()
            {
                issues.push(SchematicValidationIssue::DuplicateSheetContent(format!(
                    "wire:{}",
                    wire.as_str()
                )));
            }
        }
        for label in &sheet.labels {
            if !label_ids.contains(label) {
                issues.push(SchematicValidationIssue::UnknownSheetLabel {
                    sheet: sheet.id.clone(),
                    label: label.clone(),
                });
            }
            if membership
                .labels
                .insert(label.clone(), sheet.id.clone())
                .is_some()
            {
                issues.push(SchematicValidationIssue::DuplicateSheetContent(format!(
                    "label:{}",
                    label.as_str()
                )));
            }
        }
    }
    for symbol in &layout.symbols {
        if !membership.symbols.contains_key(&symbol.id) {
            issues.push(SchematicValidationIssue::UnassignedSheetContent(format!(
                "symbol:{}",
                symbol.id.as_str()
            )));
        }
    }
    for port in &layout.ports {
        if !membership.ports.contains_key(&port.port) {
            issues.push(SchematicValidationIssue::UnassignedSheetContent(format!(
                "port:{}",
                port.port.as_str()
            )));
        }
    }
    for wire in &layout.wires {
        if !membership.wires.contains_key(&wire.id) {
            issues.push(SchematicValidationIssue::UnassignedSheetContent(format!(
                "wire:{}",
                wire.id.as_str()
            )));
        }
    }
    for label in &layout.labels {
        if !membership.labels.contains_key(&label.id) {
            issues.push(SchematicValidationIssue::UnassignedSheetContent(format!(
                "label:{}",
                label.id.as_str()
            )));
        }
    }

    let mut sheet_port_ids = BTreeSet::new();
    for port in &layout.sheet_ports {
        if !sheet_port_ids.insert(port.id.clone()) {
            issues.push(SchematicValidationIssue::DuplicateSheetPort(
                port.id.clone(),
            ));
        }
        if !sheet_ids.contains(&port.sheet) {
            issues.push(SchematicValidationIssue::UnknownSheetPortSheet(
                port.id.clone(),
            ));
        }
        if !net_ids.contains(&port.net) {
            issues.push(SchematicValidationIssue::UnknownSheetPortNet {
                port: port.id.clone(),
                net: port.net.clone(),
            });
        }
        if port.name.trim().is_empty() {
            issues.push(SchematicValidationIssue::InvalidSheetPortName(
                port.id.clone(),
            ));
        }
    }
    let ports = layout
        .sheet_ports
        .iter()
        .map(|port| (port.id.clone(), port))
        .collect::<BTreeMap<_, _>>();
    let sheets = layout
        .sheets
        .iter()
        .map(|sheet| (sheet.id.clone(), sheet))
        .collect::<BTreeMap<_, _>>();
    let mut link_ids = BTreeSet::new();
    let mut linked_ports = BTreeSet::new();
    for link in &layout.sheet_links {
        if !link_ids.insert(link.id.clone()) {
            issues.push(SchematicValidationIssue::DuplicateSheetLink(
                link.id.clone(),
            ));
        }
        let (Some(parent), Some(child)) =
            (ports.get(&link.parent_port), ports.get(&link.child_port))
        else {
            issues.push(SchematicValidationIssue::UnknownSheetLinkPort(
                link.id.clone(),
            ));
            continue;
        };
        let direct = sheets
            .get(&child.sheet)
            .and_then(|sheet| sheet.parent.as_ref())
            == Some(&parent.sheet);
        if !direct {
            issues.push(SchematicValidationIssue::InvalidSheetLinkRelation(
                link.id.clone(),
            ));
        }
        if parent.net != child.net {
            issues.push(SchematicValidationIssue::SheetLinkNetMismatch(
                link.id.clone(),
            ));
        }
        for port in [&link.parent_port, &link.child_port] {
            if !linked_ports.insert(port.clone()) {
                issues.push(SchematicValidationIssue::DuplicateSheetPortLink(
                    port.clone(),
                ));
            }
        }
    }
    membership
}

/// Resolve one endpoint in the drawing and then in the circuit. Require a
/// binding for a visible pin even if the model allows it to be left unwired.
/// A free junction contributes its wire's own net without a page lookup.
/// Keep the resolved placement even when the pin or binding is missing.
fn validate_endpoint<'a>(
    layout: &'a SchematicLayout,
    circuit: &'a Circuit,
    wire: &'a SchematicWire,
    origin: &mut EndpointOrigin<'a>,
    sheet_membership: &SheetMembership,
    issues: &mut Vec<SchematicValidationIssue>,
) {
    let endpoint_net = match origin.endpoint {
        SchematicEndpoint::Pin { symbol, pin } => {
            let Some(symbol) = layout
                .symbols
                .iter()
                .find(|candidate| &candidate.id == symbol)
            else {
                issues.push(SchematicValidationIssue::UnknownWirePinEndpoint {
                    wire: wire.id.clone(),
                });
                return;
            };
            origin.symbol = Some(symbol);
            if !layout
                .symbol_unit(symbol)
                .is_some_and(|unit| unit.pins.iter().any(|candidate| &candidate.pin == pin))
            {
                issues.push(SchematicValidationIssue::UnknownWirePinEndpoint {
                    wire: wire.id.clone(),
                });
                return;
            }
            validate_endpoint_sheet(
                wire,
                sheet_membership.wires.get(&wire.id),
                sheet_membership.symbols.get(&symbol.id),
                issues,
            );
            let binding = circuit
                .instances
                .iter()
                .find(|instance| instance.id == symbol.instance)
                .and_then(|instance| instance.pins.iter().find(|binding| &binding.pin == pin));
            let Some(binding) = binding else {
                issues.push(SchematicValidationIssue::UnboundWirePin {
                    wire: wire.id.clone(),
                    symbol: symbol.id.clone(),
                    pin: pin.clone(),
                });
                return;
            };
            Some(&binding.net)
        }
        SchematicEndpoint::Port(port) => {
            if !layout.ports.iter().any(|candidate| &candidate.port == port) {
                issues.push(SchematicValidationIssue::UnknownWirePortEndpoint {
                    wire: wire.id.clone(),
                });
                return;
            }
            validate_endpoint_sheet(
                wire,
                sheet_membership.wires.get(&wire.id),
                sheet_membership.ports.get(port),
                issues,
            );
            circuit
                .ports
                .iter()
                .find(|candidate| &candidate.id == port)
                .map(|port| &port.net)
        }
        SchematicEndpoint::SheetPort(port) => {
            let Some(port) = layout
                .sheet_ports
                .iter()
                .find(|candidate| &candidate.id == port)
            else {
                issues.push(SchematicValidationIssue::UnknownWireSheetPortEndpoint {
                    wire: wire.id.clone(),
                });
                return;
            };
            validate_endpoint_sheet(
                wire,
                sheet_membership.wires.get(&wire.id),
                Some(&port.sheet),
                issues,
            );
            Some(&port.net)
        }
        SchematicEndpoint::Junction(_) => Some(&wire.net),
    };
    origin.net = endpoint_net;
    if endpoint_net.is_some_and(|net| net != &wire.net) {
        issues.push(SchematicValidationIssue::WireEndpointNetMismatch {
            wire: wire.id.clone(),
            net: wire.net.clone(),
        });
    }
}

/// Compare known page owners. Missing assignments are diagnosed while
/// indexing the book and neither side needs an owner on an implicit page.
fn validate_endpoint_sheet(
    wire: &SchematicWire,
    wire_sheet: Option<&SchematicSheetId>,
    endpoint_sheet: Option<&SchematicSheetId>,
    issues: &mut Vec<SchematicValidationIssue>,
) {
    if let (Some(wire_sheet), Some(endpoint_sheet)) = (wire_sheet, endpoint_sheet)
        && wire_sheet != endpoint_sheet
    {
        issues.push(SchematicValidationIssue::WireEndpointSheetMismatch {
            wire: wire.id.clone(),
        });
    }
}

/// Finite review-rendering policy.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct SchematicSvgOptions {
    /// Fractional digits for projected source scalars (1 through 1,000,000).
    /// Zero fails validation. Hyperreal rejects larger requests on projection.
    pub decimal_places: usize,
    /// Display margin around computed content bounds.
    pub margin: usize,
}

impl Default for SchematicSvgOptions {
    /// Use six decimal places and twenty drawing units of padding on each side.
    fn default() -> Self {
        Self {
            decimal_places: 6,
            margin: 20,
        }
    }
}

/// Audit record for one exact schematic scalar projected to SVG.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SchematicSvgProjection {
    /// Semantic source field.
    pub field: String,
    /// Diagnostic display of the source, unsuitable for exact replay.
    pub source: String,
    /// Fixed decimal token for the field. Dimensions used only for bounds
    /// and an arc's intermediate point need not appear in the markup.
    pub emitted: String,
}

/// SVG review artifact and its finite projection audit.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SchematicSvgReport {
    /// Standalone SVG document.
    pub svg: String,
    /// Every exact-to-finite coordinate or dimension projection.
    pub projections: Vec<SchematicSvgProjection>,
}

/// One page of a hierarchical schematic SVG book.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SchematicSheetSvgReport {
    /// Explicit sheet identity, or `None` for the legacy implicit page.
    pub sheet: Option<SchematicSheetId>,
    /// Human-readable page title.
    pub title: String,
    /// Standalone page SVG and numeric projection audit.
    pub report: SchematicSvgReport,
}

/// Deterministic root-first set of independently reviewable schematic pages.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SchematicBookSvgReport {
    /// One standalone artifact per explicit or implicit page.
    pub pages: Vec<SchematicSheetSvgReport>,
}

/// Failure to render a structurally faithful schematic review artifact.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SchematicSvgError {
    /// Circuit or schematic validation failed, or zero digits were requested.
    InvalidLayout,
    /// A coordinate or the derived viewport exceeds finite display range.
    NonFinite(
        /// Source path or `viewBox` for overflow in the combined bounds.
        String,
    ),
    /// A scalar calculation or fixed decimal rounding failed.
    Projection {
        /// Source path, including a derived arc radius where applicable.
        field: String,
        /// The original arithmetic, refinement or resource failure.
        source: hyperreal::Problem,
    },
    /// A strict decision about the source arc was unavailable.
    UndecidedArc {
        /// Graphic whose sweep or inscribed angle could not be classified.
        field: String,
        /// Additional capability requested by Hyperlimit.
        needed: hyperlimit::RefinementNeed,
        /// Last comparison stage reached.
        stage: hyperlimit::Escalation,
    },
    /// A positive dimension or viewport vanished or the arc lost its orientation.
    DegenerateProjection(
        /// Dimension or graphic that cannot be displayed at this precision.
        String,
    ),
    /// No renderable symbol, port, wire, or label was present.
    Empty,
}

impl Display for SchematicSvgError {
    /// Include the failed field and available scalar or predicate evidence.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidLayout => formatter.write_str("cannot render an invalid schematic"),
            Self::NonFinite(field) => write!(formatter, "non-finite schematic field: {field}"),
            Self::UndecidedArc {
                field,
                needed,
                stage,
            } => write!(
                formatter,
                "cannot classify arc {field} at {stage:?}: {needed:?}"
            ),
            Self::Projection { field, source } => {
                write!(formatter, "cannot project {field}: {source}")
            }
            Self::DegenerateProjection(field) => {
                write!(formatter, "degenerate schematic projection at {field}")
            }
            Self::Empty => formatter.write_str("schematic has no renderable content"),
        }
    }
}

impl std::error::Error for SchematicSvgError {
    /// Retain the reason for arithmetic and decimal conversion failures.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Projection { source, .. } => Some(source),
            _ => None,
        }
    }
}

impl SchematicLayout {
    /// Renders every explicit sheet as an independent SVG review page.
    ///
    /// A layout without explicit sheets retains one legacy implicit page.
    /// Otherwise walk depth first with siblings sorted by sheet ID. Validate
    /// the complete layout before filtering each page. Any [`Self::to_svg`]
    /// failure, including a single empty page, fails the whole book.
    pub fn to_svg_book(
        &self,
        circuit: &Circuit,
        options: SchematicSvgOptions,
    ) -> Result<SchematicBookSvgReport, SchematicSvgError> {
        if !self.validate(circuit).is_valid() {
            return Err(SchematicSvgError::InvalidLayout);
        }
        if self.sheets.is_empty() {
            return Ok(SchematicBookSvgReport {
                pages: vec![SchematicSheetSvgReport {
                    sheet: None,
                    title: circuit.id.as_str().to_owned(),
                    report: self.to_svg(circuit, options)?,
                }],
            });
        }
        let ordered = ordered_sheets(&self.sheets);
        let mut pages = Vec::with_capacity(ordered.len());
        for sheet in ordered {
            let symbol_ids = sheet.symbols.iter().cloned().collect::<BTreeSet<_>>();
            let port_ids = sheet.ports.iter().cloned().collect::<BTreeSet<_>>();
            let wire_ids = sheet.wires.iter().cloned().collect::<BTreeSet<_>>();
            let label_ids = sheet.labels.iter().cloned().collect::<BTreeSet<_>>();
            let page_sheet = SchematicSheet {
                parent: None,
                ..sheet.clone()
            };
            let page = SchematicLayout {
                symbol_definitions: self
                    .symbol_definitions
                    .iter()
                    .filter(|definition| {
                        self.symbols.iter().any(|symbol| {
                            symbol_ids.contains(&symbol.id) && symbol.definition == definition.id
                        })
                    })
                    .cloned()
                    .collect(),
                symbols: self
                    .symbols
                    .iter()
                    .filter(|symbol| symbol_ids.contains(&symbol.id))
                    .cloned()
                    .collect(),
                ports: self
                    .ports
                    .iter()
                    .filter(|port| port_ids.contains(&port.port))
                    .cloned()
                    .collect(),
                wires: self
                    .wires
                    .iter()
                    .filter(|wire| wire_ids.contains(&wire.id))
                    .cloned()
                    .collect(),
                labels: self
                    .labels
                    .iter()
                    .filter(|label| label_ids.contains(&label.id))
                    .cloned()
                    .collect(),
                sheets: vec![page_sheet],
                sheet_ports: self
                    .sheet_ports
                    .iter()
                    .filter(|port| port.sheet == sheet.id)
                    .cloned()
                    .collect(),
                sheet_links: Vec::new(),
            };
            pages.push(SchematicSheetSvgReport {
                sheet: Some(sheet.id.clone()),
                title: sheet.title.clone(),
                report: page.to_svg(circuit, options)?,
            });
        }
        Ok(SchematicBookSvgReport { pages })
    }

    /// Overlay all sheets in one Y-down frame. Use [`Self::to_svg_book`] to
    /// separate them. The drawing follows logical bindings, not presentation styles.
    ///
    /// Project source scalars with [`Real::try_fixed_decimal`] (nearest, ties
    /// to even, refinement floor −4096). Receipts cover those tokens, including
    /// the derived radius of each arc. Bounds, label offsets and decorations
    /// use binary64 and may lose detail. Text extents and strokes can clip.
    /// Neither coincident pixels nor distinct pixels establish connectivity.
    ///
    /// # Errors
    ///
    /// Reject invalid circuits or drawings, empty content, zero precision,
    /// failed scalar projections, nonfinite bounds and detected collapses
    /// of positive sizes or arc orientation. Other features may still merge
    /// at display precision. No partial SVG is returned.
    pub fn to_svg(
        &self,
        circuit: &Circuit,
        options: SchematicSvgOptions,
    ) -> Result<SchematicSvgReport, SchematicSvgError> {
        if options.decimal_places == 0
            || !circuit.validate().is_valid()
            || !self.validate(circuit).is_valid()
        {
            return Err(SchematicSvgError::InvalidLayout);
        }
        let mut projector = SvgProjector::new(options);
        let mut symbols = Vec::new();
        let mut bounds = Bounds::default();
        for symbol in &self.symbols {
            let unit = self
                .symbol_unit(symbol)
                .expect("validated symbol definition and unit");
            let center =
                projector.point(&format!("symbol.{}", symbol.id.as_str()), &symbol.position)?;
            let mut width = projector
                .dimension(
                    &format!("symbol.{}.width", symbol.id.as_str()),
                    &unit.body_width,
                )?
                .value;
            let mut height = projector
                .dimension(
                    &format!("symbol.{}.height", symbol.id.as_str()),
                    &unit.body_height,
                )?
                .value;
            if symbol.quarter_turns.rem_euclid(2) == 1 {
                std::mem::swap(&mut width, &mut height);
            }
            bounds.include(center.0.value - width / 2.0, center.1.value - height / 2.0);
            bounds.include(center.0.value + width / 2.0, center.1.value + height / 2.0);
            let pins = unit
                .pins
                .iter()
                .map(|pin| {
                    let point = endpoint_pin_point(symbol, pin);
                    projector.point(
                        &format!("symbol.{}.pin.{}", symbol.id.as_str(), pin.pin.as_str()),
                        &point,
                    )
                })
                .collect::<Result<Vec<_>, _>>()?;
            for point in &pins {
                bounds.include(point.0.value, point.1.value);
            }
            let graphics = unit
                .graphics
                .iter()
                .enumerate()
                .map(|(index, graphic)| {
                    project_symbol_graphic(&mut projector, symbol, graphic, index)
                })
                .collect::<Result<Vec<_>, _>>()?;
            for graphic in &graphics {
                graphic.include_bounds(&mut bounds);
            }
            symbols.push((symbol, unit, center, pins, graphics));
        }
        let mut ports = Vec::new();
        for port in &self.ports {
            let point = projector.point(&format!("port.{}", port.port.as_str()), &port.position)?;
            bounds.include(point.0.value, point.1.value);
            ports.push((port, point));
        }
        let mut sheet_ports = Vec::new();
        for port in &self.sheet_ports {
            let point =
                projector.point(&format!("sheet_port.{}", port.id.as_str()), &port.position)?;
            bounds.include(point.0.value - 3.0, point.1.value - 3.0);
            bounds.include(point.0.value + 3.0, point.1.value + 3.0);
            sheet_ports.push((port, point));
        }
        let mut wires = Vec::new();
        for wire in &self.wires {
            let mut points = vec![endpoint_point(self, &wire.from).expect("validated endpoint")];
            points.extend(wire.waypoints.clone());
            points.push(endpoint_point(self, &wire.to).expect("validated endpoint"));
            let points = points
                .iter()
                .enumerate()
                .map(|(index, point)| {
                    projector.point(&format!("wire.{}.point[{index}]", wire.id.as_str()), point)
                })
                .collect::<Result<Vec<_>, _>>()?;
            for point in &points {
                bounds.include(point.0.value, point.1.value);
            }
            wires.push((wire, points));
        }
        let mut labels = Vec::new();
        for label in &self.labels {
            let point =
                projector.point(&format!("label.{}", label.id.as_str()), &label.position)?;
            bounds.include(point.0.value, point.1.value);
            labels.push((label, point));
        }
        if !bounds.valid {
            return Err(SchematicSvgError::Empty);
        }
        let margin = options.margin as f64;
        let min_x = bounds.min_x - margin;
        let min_y = bounds.min_y - margin;
        let width = (bounds.max_x - bounds.min_x) + 2.0 * margin;
        let height = (bounds.max_y - bounds.min_y) + 2.0 * margin;
        if ![min_x, min_y, width, height].iter().all(|v| v.is_finite()) {
            return Err(SchematicSvgError::NonFinite("viewBox".into()));
        }
        if width <= 0.0 || height <= 0.0 {
            return Err(SchematicSvgError::DegenerateProjection("viewBox".into()));
        }
        let mut svg = format!(
            "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"{min_x} {min_y} {width} {height}\">\n"
        );
        svg.push_str("<g fill=\"none\" stroke=\"#222\" stroke-width=\"1\">\n");
        for (_, points) in &wires {
            svg.push_str("<polyline points=\"");
            projector.write_points(&mut svg, points);
            svg.push_str("\" stroke=\"#087f23\"/>\n");
        }
        for (symbol, unit, (x, y), pins, graphics) in &symbols {
            let (x, y) = (projector.token(x), projector.token(y));
            for graphic in graphics {
                graphic.write_svg(&mut svg, &projector);
            }
            for (pin, (px, py)) in unit.pins.iter().zip(pins) {
                writeln!(
                    svg,
                    "<circle cx=\"{}\" cy=\"{}\" r=\"1.5\" fill=\"#fff\"/>",
                    projector.token(px),
                    projector.token(py)
                )
                .expect("writing to String cannot fail");
                writeln!(
                    svg,
                    "<text x=\"{}\" y=\"{}\" fill=\"#222\" stroke=\"none\" font-size=\"7\">{}</text>",
                    px.value + 2.0,
                    py.value - 2.0,
                    xml(pin.pin.as_str())
                )
                .expect("writing to String cannot fail");
            }
            writeln!(
                svg,
                "<text x=\"{x}\" y=\"{y}\" text-anchor=\"middle\" fill=\"#111\" stroke=\"none\" font-size=\"8\">{}</text>",
                xml(symbol.instance.as_str())
            )
            .expect("writing to String cannot fail");
        }
        for (port, (x, y)) in &ports {
            writeln!(
                svg,
                "<circle cx=\"{}\" cy=\"{}\" r=\"2\" fill=\"#fff\"/>",
                projector.token(x),
                projector.token(y)
            )
            .expect("writing to String cannot fail");
            writeln!(
                svg,
                "<text x=\"{}\" y=\"{}\" fill=\"#111\" stroke=\"none\" font-size=\"8\">{}</text>",
                x.value + 3.0,
                y.value - 3.0,
                xml(port.port.as_str())
            )
            .expect("writing to String cannot fail");
        }
        for (port, (x, y)) in &sheet_ports {
            writeln!(
                svg,
                "<polygon data-sheet=\"{}\" data-sheet-port=\"{}\" points=\"{},{} {},{} {},{} {},{}\" fill=\"#fff\"/>",
                xml(port.sheet.as_str()),
                xml(port.id.as_str()),
                x.value - 3.0,
                projector.token(y),
                projector.token(x),
                y.value - 3.0,
                x.value + 3.0,
                projector.token(y),
                projector.token(x),
                y.value + 3.0
            )
            .expect("writing to String cannot fail");
            writeln!(
                svg,
                "<text x=\"{}\" y=\"{}\" fill=\"#7b2cbf\" stroke=\"none\" font-size=\"8\">{}</text>",
                x.value + 4.0,
                y.value - 3.0,
                xml(&port.name)
            )
            .expect("writing to String cannot fail");
        }
        for (label, (x, y)) in &labels {
            let (x, y) = (projector.token(x), projector.token(y));
            writeln!(
                svg,
                "<text x=\"{x}\" y=\"{y}\" fill=\"#0645ad\" stroke=\"none\" font-size=\"8\">{}</text>",
                xml(&label.text)
            )
            .expect("writing to String cannot fail");
        }
        svg.push_str("</g>\n</svg>\n");
        Ok(SchematicSvgReport {
            svg,
            projections: projector.projections,
        })
    }
}

/// Traverse the validated root and its descendants in depth-first order.
/// Push siblings in reverse ID order to visit the lowest first without recursion.
pub(crate) fn ordered_sheets(sheets: &[SchematicSheet]) -> Vec<&SchematicSheet> {
    let mut children = BTreeMap::<Option<SchematicSheetId>, Vec<&SchematicSheet>>::new();
    for sheet in sheets {
        children
            .entry(sheet.parent.clone())
            .or_default()
            .push(sheet);
    }
    for siblings in children.values_mut() {
        siblings.sort_by(|left, right| left.id.cmp(&right.id));
    }
    let mut ordered = Vec::with_capacity(sheets.len());
    let mut stack = children.remove(&None).unwrap_or_default();
    stack.reverse();
    while let Some(sheet) = stack.pop() {
        ordered.push(sheet);
        if let Some(mut nested) = children.remove(&Some(sheet.id.clone())) {
            nested.reverse();
            stack.extend(nested);
        }
    }
    ordered
}

/// Resolve a retained endpoint in page coordinates. A missing placement,
/// symbol unit or pin has no point and must be handled by the caller.
pub(crate) fn endpoint_point(
    layout: &SchematicLayout,
    endpoint: &SchematicEndpoint,
) -> Option<SchematicPoint> {
    match endpoint {
        SchematicEndpoint::Pin { symbol, pin } => {
            let symbol = layout
                .symbols
                .iter()
                .find(|candidate| &candidate.id == symbol)?;
            let pin = layout
                .symbol_unit(symbol)?
                .pins
                .iter()
                .find(|candidate| &candidate.pin == pin)?;
            Some(endpoint_pin_point(symbol, pin))
        }
        SchematicEndpoint::Port(port) => layout
            .ports
            .iter()
            .find(|candidate| &candidate.port == port)
            .map(|placement| placement.position.clone()),
        SchematicEndpoint::SheetPort(port) => layout
            .sheet_ports
            .iter()
            .find(|candidate| &candidate.id == port)
            .map(|port| port.position.clone()),
        SchematicEndpoint::Junction(point) => Some(point.clone()),
    }
}

/// Place a pin in the same drawing frame as the unit graphics.
pub(crate) fn endpoint_pin_point(
    symbol: &SchematicSymbol,
    pin: &SchematicPinPlacement,
) -> SchematicPoint {
    symbol_local_point(symbol, &pin.position)
}

/// Convert signed quarter turns to degrees in [0, 360). Widen before
/// multiplication because a half turn already exceeds `i8::MAX`.
pub(crate) fn drawing_degrees(turns: i8) -> i32 {
    i32::from(turns.rem_euclid(4)) * 90
}

/// SVG primitives in page coordinates after checked decimal projection.
enum ProjectedSymbolGraphic {
    /// Line, rectangle perimeter or authored vertex chain.
    Polyline {
        /// Placed vertices in traversal order.
        points: Vec<(SvgScalar, SvgScalar)>,
        /// Select a polygon with a closing stroke instead of a polyline.
        closed: bool,
        /// Positive projected pen width.
        stroke_width: SvgScalar,
        /// Interior paint independent of stroke color.
        fill: SchematicGraphicFill,
    },
    /// Full circle retained as one SVG primitive.
    Circle {
        /// Placed center after rotation and translation.
        center: (SvgScalar, SvgScalar),
        /// Positive projected support radius.
        radius: SvgScalar,
        /// Positive projected pen width.
        stroke_width: SvgScalar,
        /// Interior paint independent of stroke color.
        fill: SchematicGraphicFill,
    },
    /// One endpoint arc selected by the source triple.
    Arc {
        /// Initial point of the SVG path.
        start: (SvgScalar, SvgScalar),
        /// Positive projected support radius.
        radius: SvgScalar,
        /// True for a sweep greater than a half turn.
        large: bool,
        /// True for clockwise traversal in the Y-down page frame.
        sweep: bool,
        /// Destination of the arc command.
        end: (SvgScalar, SvgScalar),
        /// Positive projected pen width.
        stroke_width: SvgScalar,
    },
    /// Annotation rotated about its placed anchor.
    Text {
        /// Page anchor and rotation pivot.
        position: (SvgScalar, SvgScalar),
        /// Literal annotation escaped on output.
        text: String,
        /// Projected font size in drawing units.
        size: SvgScalar,
        /// Combined placement and local rotation reduced when converted to degrees.
        quarter_turns: i8,
    },
}

impl ProjectedSymbolGraphic {
    /// Extend the viewport estimate by vertices, circle or arc bounds, or
    /// a nominal text box. Stroke and actual glyph metrics are excluded.
    fn include_bounds(&self, bounds: &mut Bounds) {
        match self {
            Self::Polyline { points, .. } => {
                for (x, y) in points {
                    bounds.include(x.value, y.value);
                }
            }
            Self::Circle { center, radius, .. } => {
                bounds.include(center.0.value - radius.value, center.1.value - radius.value);
                bounds.include(center.0.value + radius.value, center.1.value + radius.value);
            }
            Self::Arc {
                start,
                end,
                radius,
                large,
                ..
            } => {
                // A minor arc stays within one chord length of its start.
                // For a major arc bound the complete circle by its diameter.
                let dx = end.0.value - start.0.value;
                let dy = end.1.value - start.1.value;
                let chord = dx.hypot(dy);
                let reach = if *large {
                    chord.max(2.0 * radius.value)
                } else {
                    chord
                };
                bounds.include(start.0.value - reach, start.1.value - reach);
                bounds.include(start.0.value + reach, start.1.value + reach);
            }
            Self::Text { position, size, .. } => {
                bounds.include(position.0.value - size.value, position.1.value - size.value);
                bounds.include(position.0.value + size.value, position.1.value + size.value);
            }
        }
    }

    /// Write one primitive into the open SVG group using the audited tokens,
    /// source-selected arc flags and escaped annotation text.
    fn write_svg(&self, svg: &mut String, projector: &SvgProjector) {
        match self {
            Self::Polyline {
                points,
                closed,
                stroke_width,
                fill,
            } => {
                let tag = if *closed { "polygon" } else { "polyline" };
                write!(svg, "<{tag} points=\"").expect("writing to String cannot fail");
                projector.write_points(svg, points);
                writeln!(
                    svg,
                    "\" stroke-width=\"{}\" fill=\"{}\"/>",
                    projector.token(stroke_width),
                    svg_fill(*fill)
                )
                .expect("writing to String cannot fail");
            }
            Self::Circle {
                center,
                radius,
                stroke_width,
                fill,
            } => {
                let radius = projector.token(radius);
                let stroke_width = projector.token(stroke_width);
                writeln!(
                    svg,
                    "<circle cx=\"{}\" cy=\"{}\" r=\"{radius}\" stroke-width=\"{stroke_width}\" fill=\"{}\"/>",
                    projector.token(&center.0),
                    projector.token(&center.1),
                    svg_fill(*fill)
                )
                .expect("writing to String cannot fail");
            }
            Self::Arc {
                start,
                end,
                radius,
                large,
                sweep,
                stroke_width,
            } => {
                let radius = projector.token(radius);
                let stroke_width = projector.token(stroke_width);
                writeln!(
                    svg,
                    "<path d=\"M {} {} A {radius} {radius} 0 {} {} {} {}\" stroke-width=\"{stroke_width}\"/>",
                    projector.token(&start.0), projector.token(&start.1), u8::from(*large), u8::from(*sweep), projector.token(&end.0), projector.token(&end.1)
                )
                .expect("writing to String cannot fail");
            }
            Self::Text {
                position,
                text,
                size,
                quarter_turns,
            } => {
                let size = projector.token(size);
                let angle = drawing_degrees(*quarter_turns);
                writeln!(
                    svg,
                    "<text x=\"{}\" y=\"{}\" font-size=\"{size}\" transform=\"rotate({angle} {} {})\" fill=\"#222\" stroke=\"none\">{}</text>",
                    projector.token(&position.0),
                    projector.token(&position.1),
                    projector.token(&position.0),
                    projector.token(&position.1),
                    xml(text)
                )
                .expect("writing to String cannot fail");
            }
        }
    }
}

/// Place local geometry before rounding. Expand rectangles into four ordered
/// corners and combine text rotations modulo four. Refuse a flattened or
/// reversed arc in the finite viewport even when the source triple is valid.
fn project_symbol_graphic(
    projector: &mut SvgProjector,
    symbol: &SchematicSymbol,
    graphic: &SchematicGraphic,
    index: usize,
) -> Result<ProjectedSymbolGraphic, SchematicSvgError> {
    let field = format!("symbol.{}.graphics[{index}]", symbol.id.as_str());
    let point = |projector: &mut SvgProjector,
                 name: &str,
                 value: &SchematicPoint|
     -> Result<(SvgScalar, SvgScalar), SchematicSvgError> {
        projector.point(
            &format!("{field}.{name}"),
            &symbol_local_point(symbol, value),
        )
    };
    Ok(match graphic {
        SchematicGraphic::Line {
            from,
            to,
            stroke_width,
        } => ProjectedSymbolGraphic::Polyline {
            points: vec![point(projector, "from", from)?, point(projector, "to", to)?],
            closed: false,
            stroke_width: projector.dimension(&format!("{field}.stroke_width"), stroke_width)?,
            fill: SchematicGraphicFill::None,
        },
        SchematicGraphic::Rectangle {
            start,
            end,
            stroke_width,
            fill,
        } => {
            let corners = [
                start.clone(),
                SchematicPoint::new(end.x.clone(), start.y.clone()),
                end.clone(),
                SchematicPoint::new(start.x.clone(), end.y.clone()),
            ];
            ProjectedSymbolGraphic::Polyline {
                points: corners
                    .iter()
                    .enumerate()
                    .map(|(corner, value)| point(projector, &format!("corners[{corner}]"), value))
                    .collect::<Result<Vec<_>, _>>()?,
                closed: true,
                stroke_width: projector
                    .dimension(&format!("{field}.stroke_width"), stroke_width)?,
                fill: *fill,
            }
        }
        SchematicGraphic::Circle {
            center,
            radius,
            stroke_width,
            fill,
        } => ProjectedSymbolGraphic::Circle {
            center: point(projector, "center", center)?,
            radius: projector.dimension(&format!("{field}.radius"), radius)?,
            stroke_width: projector.dimension(&format!("{field}.stroke_width"), stroke_width)?,
            fill: *fill,
        },
        SchematicGraphic::Arc {
            start,
            mid,
            end,
            stroke_width,
        } => {
            let (radius, large, sweep) = arc_parameters(start, mid, end, &field)?;
            let start = point(projector, "start", start)?;
            let mid = point(projector, "mid", mid)?;
            let end = point(projector, "end", end)?;
            // Reject a projection that loses or flips the selected winding.
            // Only the source decides which branch is emitted.
            let cross = (mid.0.value - start.0.value) * (end.1.value - start.1.value)
                - (mid.1.value - start.1.value) * (end.0.value - start.0.value);
            if !cross.is_finite() || cross == 0.0 || (cross > 0.0) != sweep {
                return Err(SchematicSvgError::DegenerateProjection(field));
            }
            ProjectedSymbolGraphic::Arc {
                start,
                end,
                large,
                sweep,
                radius: projector.dimension(&format!("{field}.radius"), &radius)?,
                stroke_width: projector
                    .dimension(&format!("{field}.stroke_width"), stroke_width)?,
            }
        }
        SchematicGraphic::Polyline {
            points,
            closed,
            stroke_width,
            fill,
        } => ProjectedSymbolGraphic::Polyline {
            points: points
                .iter()
                .enumerate()
                .map(|(vertex, value)| point(projector, &format!("points[{vertex}]"), value))
                .collect::<Result<Vec<_>, _>>()?,
            closed: *closed,
            stroke_width: projector.dimension(&format!("{field}.stroke_width"), stroke_width)?,
            fill: *fill,
        },
        SchematicGraphic::Text {
            position,
            text,
            size,
            quarter_turns,
        } => ProjectedSymbolGraphic::Text {
            position: point(projector, "position", position)?,
            text: text.clone(),
            size: projector.dimension(&format!("{field}.size"), size)?,
            quarter_turns: symbol.quarter_turns.rem_euclid(4) + quarter_turns.rem_euclid(4),
        },
    })
}

/// Rotate a unit-local point clockwise in the Y-down drawing frame,
/// then translate it to the placed symbol center without projection.
pub(crate) fn symbol_local_point(
    symbol: &SchematicSymbol,
    point: &SchematicPoint,
) -> SchematicPoint {
    let (x, y) = match symbol.quarter_turns.rem_euclid(4) {
        0 => (point.x.clone(), point.y.clone()),
        1 => (-point.y.clone(), point.x.clone()),
        2 => (-point.x.clone(), -point.y.clone()),
        _ => (point.y.clone(), -point.x.clone()),
    };
    SchematicPoint::new(x + symbol.position.x.clone(), y + symbol.position.y.clone())
}

/// Map the three schematic paint choices to the review palette.
fn svg_fill(fill: SchematicGraphicFill) -> &'static str {
    match fill {
        SchematicGraphicFill::None => "none",
        SchematicGraphicFill::Background => "#fff",
        SchematicGraphicFill::Foreground => "#222",
    }
}

/// The inscribed angle at `mid` is acute for a major arc. The cross
/// product fixes clockwise sweep in Y-down coordinates. Neither decision
/// changes under the placement's translation and quarter turns. Compute
/// the circumradius as the product of chord lengths over four times area.
fn arc_parameters(
    start: &SchematicPoint,
    mid: &SchematicPoint,
    end: &SchematicPoint,
    field: &str,
) -> Result<(Real, bool, bool), SchematicSvgError> {
    let ax = &start.x - &mid.x;
    let ay = &start.y - &mid.y;
    let bx = &end.x - &mid.x;
    let by = &end.y - &mid.y;
    let cross = &ay * &bx - &ax * &by;
    let dot = &ax * &bx + &ay * &by;
    let sign = |v: &Real| {
        required_order(v, &Real::zero()).map_err(|reason| SchematicSvgError::UndecidedArc {
            field: field.to_owned(),
            needed: reason.needed,
            stage: reason.stage,
        })
    };
    let sweep = sign(&cross)?.is_gt();
    let large = sign(&dot)?.is_gt();
    let dx = &end.x - &start.x;
    let dy = &end.y - &start.y;
    let product = (&ax * &ax + &ay * &ay) * (&bx * &bx + &by * &by) * (&dx * &dx + &dy * &dy);
    let radius = (product / (Real::from(4) * &cross * &cross))
        .and_then(Real::sqrt)
        .map_err(|source| SchematicSvgError::Projection {
            field: format!("{field}.radius"),
            source,
        })?;
    Ok((radius, large, sweep))
}

/// One rounded drawing scalar with separate markup and viewport uses.
struct SvgScalar {
    /// Index of the one owned spelling in this page's append-only audit.
    receipt: usize,
    /// Approximation for viewport arithmetic, offsets and collapse checks.
    value: f64,
}

/// Per-page precision and ordered evidence for each scalar conversion.
struct SvgProjector {
    /// Shared fractional precision for this page.
    options: SchematicSvgOptions,
    /// Receipts in conversion order, including values used only for bounds.
    projections: Vec<SchematicSvgProjection>,
}

impl SvgProjector {
    /// Begin an empty projection record for a validated drawing.
    fn new(options: SchematicSvgOptions) -> Self {
        Self {
            options,
            projections: Vec::new(),
        }
    }

    /// Borrow a markup token from the receipt created on this page.
    fn token(&self, scalar: &SvgScalar) -> &str {
        &self.projections[scalar.receipt].emitted
    }

    /// Stream a wire or symbol vertex list without allocating point strings.
    fn write_points(&self, svg: &mut String, points: &[(SvgScalar, SvgScalar)]) {
        for (index, (x, y)) in points.iter().enumerate() {
            if index != 0 {
                svg.push(' ');
            }
            svg.push_str(self.token(x));
            svg.push(',');
            svg.push_str(self.token(y));
        }
    }

    /// Round X then Y with separate field paths, stopping on the first failure.
    fn point(
        &mut self,
        field: &str,
        point: &SchematicPoint,
    ) -> Result<(SvgScalar, SvgScalar), SchematicSvgError> {
        Ok((
            self.value(&format!("{field}.x"), &point.x)?,
            self.value(&format!("{field}.y"), &point.y)?,
        ))
    }

    /// Require positive strokes, radii, body dimensions and type sizes
    /// to survive decimal rounding and the finite display frame.
    fn dimension(&mut self, field: &str, value: &Real) -> Result<SvgScalar, SchematicSvgError> {
        let scalar = self.value(field, value)?;
        if scalar.value <= 0.0 {
            return Err(SchematicSvgError::DegenerateProjection(field.to_owned()));
        }
        Ok(scalar)
    }

    /// Round from the original real. Never reformat the binary approximation
    /// to recover the markup token. A failed projection publishes no report.
    fn value(&mut self, field: &str, value: &Real) -> Result<SvgScalar, SchematicSvgError> {
        let emitted = value
            .try_fixed_decimal(self.options.decimal_places, -4096)
            .map_err(|source| SchematicSvgError::Projection {
                field: field.to_owned(),
                source,
            })?;
        let finite = emitted
            .parse::<f64>()
            .ok()
            .filter(|v| v.is_finite())
            .ok_or_else(|| SchematicSvgError::NonFinite(field.to_owned()))?;
        let receipt = self.projections.len();
        self.projections.push(SchematicSvgProjection {
            field: field.to_owned(),
            source: value.to_string(),
            emitted,
        });
        Ok(SvgScalar {
            receipt,
            value: finite,
        })
    }
}

/// Binary64 extent of the review drawing before the display margin.
#[derive(Default)]
struct Bounds {
    /// Whether any geometry has seeded the extrema.
    valid: bool,
    /// Leftmost included coordinate before padding.
    min_x: f64,
    /// Topmost included coordinate before padding.
    min_y: f64,
    /// Rightmost included coordinate before padding.
    max_x: f64,
    /// Bottommost included coordinate before padding.
    max_y: f64,
}

impl Bounds {
    /// Seed both corners on the first point and accumulate axis extrema thereafter.
    fn include(&mut self, x: f64, y: f64) {
        if self.valid {
            self.min_x = self.min_x.min(x);
            self.min_y = self.min_y.min(y);
            self.max_x = self.max_x.max(x);
            self.max_y = self.max_y.max(y);
        } else {
            self.valid = true;
            self.min_x = x;
            self.min_y = y;
            self.max_x = x;
            self.max_y = y;
        }
    }
}

/// Escape literal text for a quoted SVG attribute or text node.
pub(crate) fn xml(value: &str) -> String {
    value
        .replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
        .replace('\'', "&apos;")
}
