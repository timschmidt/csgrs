//! Reviewable KiCad PCB export from retained circuit and layout intent.
//!
//! Board, project and custom rule dimensions share checked fixed-point
//! rounding. [`KiCadNumericProjection`] pairs the source display text with
//! each projected number. The output can collapse small features or change
//! incidences. Keep the exact source for modeling and inspect the omissions
//! before using the board. Export does not validate the rounded layout.

use crate::predicate::RealPredicateExt as _;

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::{Display, Formatter, Write};

use hyperlattice::Point2;
use hyperlimit::{PredicateOutcome, PredicatePolicy, Sign, orient2};
use hyperpath::{ArcDirection, ExplicitCircularArc, TraceLayer};
use hyperreal::Real;
use serde_json::value::{RawValue, to_raw_value};

use crate::{
    BoardSide, Circuit, CopperZoneConnection, CopperZoneFill, DrillShape, LandPatternGraphic,
    LandPatternGraphicPrimitive, LandPatternPad, LayerRole, NetId, PadShape, PcbLayout, Plating,
    StackupLayerKind,
};

/// Reserve a local identifier during board or footprint import. Keep a
/// first occurrence unchanged. Try the source index on repeats, then
/// disambiguate again if the source already contains that suffix.
pub(crate) fn unique_text(base: &str, used: &mut BTreeSet<String>, index: usize) -> String {
    if used.insert(base.to_owned()) {
        return base.to_owned();
    }
    let mut candidate = format!("{base}#{index}");
    let mut suffix = 0_usize;
    while !used.insert(candidate.clone()) {
        candidate = format!("{base}#{index}#{suffix}");
        suffix += 1;
    }
    candidate
}

/// Expand a board or library copper selector into the caller's routing
/// indices. Outer and inner membership depend on the native names, never
/// the numeric order of the configured indices. Leave sorting and duplicate
/// removal to the caller. Return false only for an unmapped explicit copper
/// name, which a board rejects and a library records as an omission.
pub(crate) fn expand_copper_layer(
    name: &str,
    declared: &BTreeMap<String, TraceLayer>,
    layers: &mut Vec<TraceLayer>,
) -> bool {
    match name {
        "*.Cu" => layers.extend(declared.values().copied()),
        "F&B.Cu" => layers.extend(
            ["F.Cu", "B.Cu"]
                .iter()
                .filter_map(|key| declared.get(*key).copied()),
        ),
        "*In.Cu" => layers.extend(declared.iter().filter_map(|(key, layer)| {
            let number = key.strip_prefix("In")?.strip_suffix(".Cu")?;
            number
                .parse::<u16>()
                .is_ok_and(|index| index > 0)
                .then_some(*layer)
        })),
        name if name.ends_with(".Cu") => {
            let Some(layer) = declared.get(name) else {
                return false;
            };
            layers.push(*layer);
        }
        _ => {}
    }
    true
}

/// KiCad keeps the board's numeric X and Y axes, but positive file angles
/// map (x, y) to (y, -x) at 90 degrees. The file already reflects rear
/// coordinates. Pad and text angles are absolute in the file and local in
/// a native land pattern. Preserve signed turns without reducing modulo 360.
#[derive(Clone, Copy)]
pub(crate) struct FootprintFrame<'a> {
    /// Face on which the pattern is mounted.
    pub(crate) side: BoardSide,
    /// Footprint angle in KiCad degrees, opposite to the native placement angle.
    pub(crate) rotation: &'a Real,
}

impl FootprintFrame<'_> {
    /// Convert a local X coordinate in either direction. Reflection is its own inverse.
    pub(crate) fn x(self, value: Real) -> Real {
        match self.side {
            BoardSide::Front => value,
            BoardSide::Back => -value,
        }
    }

    /// Undo the footprint turn, accounting for the reversal of local angles
    /// under the rear reflection. The file default of zero is board-relative.
    pub(crate) fn local_angle(self, absolute: &Real) -> Real {
        match self.side {
            BoardSide::Front => self.rotation - absolute,
            BoardSide::Back => absolute - self.rotation,
        }
    }

    /// Apply the inverse of [`Self::local_angle`] before decimal projection.
    fn absolute_angle(self, local: &Real) -> Real {
        match self.side {
            BoardSide::Front => self.rotation - local,
            BoardSide::Back => self.rotation + local,
        }
    }
}

/// Walk the four corners of a local, axis-aligned KiCad rectangle from its authored start.
pub(crate) fn rectangle_vertices(start: Point2, end: Point2) -> [Point2; 4] {
    let second = Point2::new(end.x.clone(), start.y.clone());
    let fourth = Point2::new(start.x.clone(), end.y.clone());
    [start, second, end, fourth]
}

/// Finite-decimal output policy for KiCad interchange.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct KiCadExportOptions {
    /// Fractional digits before trimming, from 1 through 1,000,000.
    /// Round to nearest with exact ties going to even. Memory and output
    /// also depend on the integer digits and number of projected fields.
    pub decimal_places: usize,
}

impl Default for KiCadExportOptions {
    /// Request nine fractional digits across all three files.
    fn default() -> Self {
        Self { decimal_places: 9 }
    }
}

/// Audit record for one exact scalar projected into KiCad decimal syntax.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct KiCadNumericProjection {
    /// Semantic source field.
    pub field: String,
    /// Display of the retained scalar before conversion to the file's axes
    /// and angles. It can include symbolic expressions.
    pub source: String,
    /// Trimmed token before any unit suffix. Omitted segments can still have projected fields.
    pub emitted: String,
}

/// One retained net class lowered into a KiCad custom-design-rule companion.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct KiCadDesignRuleProjection {
    /// Stable hypercircuit net-class identity.
    pub net_class: String,
    /// Logical nets selected directly by the emitted KiCad condition.
    pub nets: Vec<String>,
    /// KiCad constraint tokens emitted for the class.
    pub constraints: Vec<String>,
    /// Whether inherited values were flattened into the emitted effective rule.
    pub flattened_inheritance: bool,
}

/// One retained net class projected into native KiCad project settings.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct KiCadProjectNetClassProjection {
    /// Stable hypercircuit net-class identity.
    pub net_class: String,
    /// Exact logical net names assigned in `netclass_assignments`.
    pub nets: Vec<String>,
    /// Native KiCad class fields emitted for this class.
    pub fields: Vec<String>,
    /// Whether inherited values were flattened into the emitted class.
    pub flattened_inheritance: bool,
}

/// Retained intent not represented by the current KiCad writer.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum KiCadExportOmission {
    /// The writer substituted a fixed radius ratio of one quarter.
    RoundedRectangleRadius {
        /// Source footprint identifier.
        land_pattern: String,
        /// Local identifier of the affected pad.
        pad: String,
    },
    /// The slot lacked a certified centered, axis-aligned form and became a round drill.
    RoutedSlotProjectedToRound {
        /// Source footprint identifier.
        land_pattern: String,
        /// Local identifier of the affected pad.
        pad: String,
    },
    /// The emitted pad number preserves a logical pin. The distinct
    /// physical pad identifier is absent from the board.
    PadIdentifier {
        /// Source pattern.
        land_pattern: String,
        /// Local physical identifier.
        pad: String,
        /// Shared logical number emitted for this pad.
        pin: String,
    },
    /// Per-pad mask or paste margin is retained but not written yet.
    PadMaskOrPasteMargin {
        /// Source footprint identifier.
        land_pattern: String,
        /// Local identifier of the affected pad.
        pad: String,
    },
    /// Keepout source geometry needs a typed KiCad keepout mapping.
    Keepouts(
        /// Number of retained keepouts absent from the board.
        usize,
    ),
    /// Relational placement constraints are resolved externally but not written.
    PlacementConstraints(
        /// Number of constraints absent from the placement records.
        usize,
    ),
    /// A physical stackup layer kind was projected to KiCad's dielectric vocabulary.
    StackupLayerKindLowered {
        /// Authored stackup name.
        layer: String,
        /// Original custom kind or interior mask description projected to core.
        kind: String,
    },
    /// A physical layer name was projected to KiCad's required canonical stackup name.
    StackupLayerNameLowered {
        /// Authored stackup name.
        layer: String,
        /// Canonical emitted name for the conductor, dielectric or outside mask.
        emitted: String,
    },
    /// Net-class inheritance was flattened into one effective custom rule.
    NetClassInheritanceLowered {
        /// Class whose resolved bounds were written directly.
        net_class: String,
    },
    /// A named via construction has no native KiCad net-class identity mapping.
    NetClassViaStylePreference {
        /// Class with an effective via style.
        net_class: String,
        /// Style identifier absent from the rule.
        via_style: String,
    },
    /// Impedance/reference-plane intent remains retained outside the KiCad rule subset.
    NetClassSignalIntegrityPolicy {
        /// Class with impedance or reference-plane requirements.
        net_class: String,
    },
    /// A net name could not be embedded safely in a KiCad rule expression.
    DesignRuleNetName {
        /// Class whose generated condition omits this name.
        net_class: String,
        /// Net containing a quote or line break.
        net: String,
    },
    /// These retained rule families remain outside the current KiCad companion subset.
    AdvancedDesignRules {
        /// Named via definitions without companion records.
        via_styles: usize,
        /// Pair policies outside single-net bounds.
        differential_pairs: usize,
        /// Regions with routing constraints.
        route_constraint_regions: usize,
        /// Regions with local design rules.
        route_rule_regions: usize,
        /// Terminal escape policies.
        escape_policies: usize,
        /// Length tuning requests.
        length_tuning_patterns: usize,
        /// Groups of coupled tuning requests.
        phase_tuning_groups: usize,
    },
    /// Artwork omitted a stroke width, so the review writer applied its documented default.
    DefaultGraphicStroke {
        /// Source pattern containing the drawing.
        land_pattern: String,
        /// Graphic receiving a 0.15 mm stroke.
        graphic: String,
    },
    /// Explicit via mask opening/tenting intent is retained but not written yet.
    ViaMaskIntent {
        /// Authored or generated via with an explicit front or back mask setting.
        via: String,
    },
    /// Cubic route centerline has no native KiCad PCB track primitive.
    CubicRouteBezier {
        /// Route identifier in the retained layout.
        route: String,
        /// Zero-based position of the skipped segment.
        segment: usize,
    },
    /// A straight endpoint chord replaces the cubic board edge without a deviation bound.
    CubicBoardContourBezier {
        /// Exterior or indexed cutout field prefix.
        contour: String,
        /// Zero-based position of the chord substitution.
        segment: usize,
    },
    /// KiCad's zone record does not retain a non-four thermal spoke count.
    ZoneThermalSpokeCount {
        /// Zone using thermal relief.
        zone: String,
        /// Retained number of spokes.
        spoke_count: u8,
    },
    /// Stitching generation was capped or contained an indeterminate/id-collision decision.
    ZoneStitchingIncomplete {
        /// Zone whose accepted vias may cover only part of the requested grid.
        zone: String,
    },
    /// Only realized vias can appear on the board. The generating policy is absent.
    ZoneStitchingPolicyLowered {
        /// Zone that supplied the generation policy.
        zone: String,
        /// Accepted candidates, possibly zero.
        generated_vias: usize,
    },
}

/// KiCad board text plus an auditable finite/loss boundary.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct KiCadExportReport {
    /// Standalone `.kicad_pcb` content.
    pub board: String,
    /// Optional `.kicad_dru` companion containing retained enforceable rules.
    pub design_rules: Option<String>,
    /// Optional `.kicad_pro` companion containing native class defaults and assignments.
    pub project: Option<String>,
    /// Every exact-to-decimal scalar projection.
    pub numeric_projections: Vec<KiCadNumericProjection>,
    /// Net-class-to-custom-rule lowering evidence.
    pub design_rule_projections: Vec<KiCadDesignRuleProjection>,
    /// Net-class-to-project-settings lowering evidence.
    pub project_net_class_projections: Vec<KiCadProjectNetClassProjection>,
    /// Semantic details not represented in `board`.
    pub omissions: Vec<KiCadExportOmission>,
}

/// Failure before a structurally meaningful KiCad board can be written.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum KiCadExportError {
    /// Stitching resources were denied before the complete via inventory was available.
    Stitching(
        /// Original grid limit or solver denial.
        crate::ZoneStitchingError,
    ),
    /// One pad maps to several pins, or an unmapped pad would take the
    /// number of a mapped pin. KiCad replay would change connectivity.
    AmbiguousPad {
        /// Source pattern.
        land_pattern: String,
        /// Physical pad without an unambiguous number.
        pad: String,
    },
    /// This writer requires at least one fractional place.
    ZeroDecimalPlaces,
    /// Logical validation failed before layout validation.
    InvalidCircuit(
        /// Circuit issues in validation order.
        Vec<crate::CircuitValidationIssue>,
    ),
    /// The circuit passed but the board failed structural checks.
    InvalidLayout(
        /// Board issues including any undecided predicate receipts.
        Vec<crate::LayoutValidationIssue>,
    ),
    /// The selected 20240108 board format has only 32 copper slots.
    TooManyConductors(
        /// Number of conductors requested by the stackup.
        usize,
    ),
    /// A feature requested a routing index absent from the exported stackup.
    UnknownCopperLayer(
        /// Exact index on the retained feature.
        TraceLayer,
    ),
    /// Net-class resolution failed after the initial structural checks.
    NetClassResolution(
        /// Identity or inheritance conflict from the layout resolver.
        crate::NetClassResolutionError,
    ),
    /// The retained arc cannot supply a certified point halfway along its sweep.
    ArcMidpoint {
        /// Midpoint path in the source outline, cutout or copper route.
        field: String,
        /// Original incidence decisions or failed exact arithmetic.
        source: hyperpath::ArcMidpointError,
    },
    /// The decimal triple collapses, reverses or lacks a certified turn.
    /// Retry from the original layout with more fractional digits.
    ProjectedArc {
        /// Path to the through point of the affected output arc.
        field: String,
        /// Traversal selected by the retained source arc.
        expected: ArcDirection,
        /// Strict orientation of the three emitted decimal points in order.
        orientation: PredicateOutcome<Sign>,
    },
    /// A required nonzero dimension or model scale rounded to zero.
    /// Retry the original layout with more fractional digits.
    DegenerateDimension(
        /// Field in the numeric projection audit, including its owner.
        String,
    ),
    /// Checked decimal rounding failed before the report could be published.
    DecimalProjection {
        /// Semantic field used for the numeric audit.
        field: String,
        /// Hyperreal refusal, including ambiguous rounding or exhaustion.
        source: hyperreal::Problem,
    },
    /// A formatting, JSON encoding or class priority conversion failed.
    Formatting,
}

impl Display for KiCadExportError {
    /// Name the failed field when available and preserve the underlying scalar or stitching
    /// diagnostic.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Stitching(error) => std::fmt::Display::fmt(error, formatter),
            Self::AmbiguousPad { land_pattern, pad } => write!(
                formatter,
                "ambiguous KiCad pad number for {land_pattern:?} pad {pad:?}"
            ),
            Self::ZeroDecimalPlaces => {
                formatter.write_str("KiCad export requires at least one fractional place")
            }
            Self::InvalidCircuit(issues) => write!(
                formatter,
                "KiCad export found {} circuit issue(s)",
                issues.len()
            ),
            Self::InvalidLayout(issues) => write!(
                formatter,
                "KiCad export found {} layout issue(s)",
                issues.len()
            ),
            Self::TooManyConductors(count) => write!(
                formatter,
                "KiCad export needs {count} copper slots but has 32"
            ),
            Self::UnknownCopperLayer(index) => write!(
                formatter,
                "no KiCad copper layer for routing index {}",
                index.0
            ),
            Self::NetClassResolution(source) => {
                write!(formatter, "KiCad net class resolution failed: {source}")
            }
            Self::ArcMidpoint { field, source } => {
                write!(formatter, "KiCad arc midpoint failed for {field}: {source}")
            }
            Self::ProjectedArc {
                field,
                expected,
                orientation,
            } => write!(
                formatter,
                "KiCad arc at {field} requires {expected:?} traversal, projected orientation {orientation:?}"
            ),
            Self::DegenerateDimension(field) => {
                write!(formatter, "KiCad dimension {field} rounded to zero")
            }
            Self::DecimalProjection { field, source } => write!(
                formatter,
                "KiCad decimal projection failed for {field}: {source}"
            ),
            Self::Formatting => formatter.write_str("KiCad board formatting failed"),
        }
    }
}

impl std::error::Error for KiCadExportError {
    /// Expose the class, stitching, midpoint or scalar failure that prevented publication.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::NetClassResolution(source) => Some(source),
            Self::ArcMidpoint { source, .. } => Some(source),
            Self::Stitching(error) => Some(error),
            Self::DecimalProjection { source, .. } => Some(source),
            _ => None,
        }
    }
}

impl PcbLayout {
    /// Validate circuit and layout, then assemble a review board and optional
    /// project and rule companions in memory. Inspect [`KiCadExportReport::omissions`]
    /// for skipped geometry, chord substitutions and unsupported process intent.
    ///
    /// The 20240108 writer assigns up to 32 conductors in stack order.
    /// It reports canonical name changes and fails on missing copper indices.
    /// Pad and artwork copper names refer to physical conductors after placement.
    /// The board retains numeric X and Y coordinates. A footprint carries the
    /// opposite rotation in KiCad degrees. Rear geometry already includes the
    /// local X reflection in the file. Pad and text angles are board-relative.
    /// Both companions use the same resolved net classes. Inspect policy
    /// omissions even when the report has no custom rules.
    ///
    /// Dimensions use [`Real::try_fixed_decimal`] with a refinement floor of
    /// `-4096` bits for the underlying computable. The floor bounds each rounding
    /// search separately. It does not limit total work. A required nonzero
    /// thickness, width, drill or pad size, model scale, text height or
    /// net-class dimension that rounds to zero returns
    /// [`KiCadExportError::DegenerateDimension`] before publication.
    ///
    /// Require certified arc endpoints and chord order before projecting.
    /// Split full copper turns into two tracks at the antipode with the
    /// same net, layer and width. Each decimal start, through point and end
    /// must still turn in the source direction. This local check cannot
    /// establish preservation of radius, tangency or board topology.
    /// Distinct coordinates can coincide and a bend can lose its inner
    /// radius. Review the projected geometry before use. Stitching denial,
    /// scalar refusal and formatting failure return no partial report.
    pub fn export_kicad(
        &self,
        circuit: &Circuit,
        options: KiCadExportOptions,
    ) -> Result<KiCadExportReport, KiCadExportError> {
        if options.decimal_places == 0 {
            return Err(KiCadExportError::ZeroDecimalPlaces);
        }
        let logical = circuit.validate();
        if !logical.is_valid() {
            return Err(KiCadExportError::InvalidCircuit(logical.issues));
        }
        let physical = self.validate(circuit);
        if let Some(layer) = physical
            .issues
            .first()
            .and_then(crate::LayoutValidationIssue::unknown_feature_layer)
        {
            return Err(KiCadExportError::UnknownCopperLayer(layer));
        }
        if !physical.is_valid() {
            return Err(KiCadExportError::InvalidLayout(physical.issues));
        }
        let mut emitter = Emitter::new(options);
        let net_numbers = circuit
            .nets
            .iter()
            .enumerate()
            .map(|(index, net)| (net.id.clone(), index + 1))
            .collect::<BTreeMap<_, _>>();
        let conductor_layers = conductor_layers(self, &mut emitter)?;
        let thickness = self
            .stackup
            .layers
            .iter()
            .fold(Real::zero(), |sum, layer| sum + layer.thickness.clone());

        writeln!(emitter.board, "(kicad_pcb").map_err(|_| KiCadExportError::Formatting)?;
        writeln!(emitter.board, "  (version 20240108)")
            .map_err(|_| KiCadExportError::Formatting)?;
        writeln!(emitter.board, "  (generator \"hypercircuit\")")
            .map_err(|_| KiCadExportError::Formatting)?;
        let thickness = emitter.dimension("stackup.finished_thickness", &thickness)?;
        writeln!(emitter.board, "  (general (thickness {thickness}))")
            .map_err(|_| KiCadExportError::Formatting)?;
        writeln!(emitter.board, "  (paper \"A4\")").map_err(|_| KiCadExportError::Formatting)?;
        writeln!(emitter.board, "  (layers").map_err(|_| KiCadExportError::Formatting)?;
        for (slot, name, _) in &conductor_layers {
            writeln!(emitter.board, "    ({slot} {} signal)", quote(name))
                .map_err(|_| KiCadExportError::Formatting)?;
        }
        writeln!(emitter.board, "    (36 \"B.SilkS\" user \"b.silkscreen\")")
            .map_err(|_| KiCadExportError::Formatting)?;
        writeln!(emitter.board, "    (37 \"F.SilkS\" user \"f.silkscreen\")")
            .map_err(|_| KiCadExportError::Formatting)?;
        writeln!(emitter.board, "    (34 \"B.Paste\" user)")
            .map_err(|_| KiCadExportError::Formatting)?;
        writeln!(emitter.board, "    (35 \"F.Paste\" user)")
            .map_err(|_| KiCadExportError::Formatting)?;
        writeln!(emitter.board, "    (38 \"B.Mask\" user)")
            .map_err(|_| KiCadExportError::Formatting)?;
        writeln!(emitter.board, "    (39 \"F.Mask\" user)")
            .map_err(|_| KiCadExportError::Formatting)?;
        writeln!(emitter.board, "    (44 \"Edge.Cuts\" user)")
            .map_err(|_| KiCadExportError::Formatting)?;
        writeln!(emitter.board, "    (46 \"B.Fab\" user)")
            .map_err(|_| KiCadExportError::Formatting)?;
        writeln!(emitter.board, "    (47 \"F.Fab\" user)")
            .map_err(|_| KiCadExportError::Formatting)?;
        writeln!(emitter.board, "    (48 \"B.CrtYd\" user)")
            .map_err(|_| KiCadExportError::Formatting)?;
        writeln!(emitter.board, "    (49 \"F.CrtYd\" user)")
            .map_err(|_| KiCadExportError::Formatting)?;
        writeln!(emitter.board, "  )").map_err(|_| KiCadExportError::Formatting)?;
        emit_stackup(&mut emitter, self, &conductor_layers)?;
        let resolved = self
            .rules
            .resolve_net_classes()
            .map_err(KiCadExportError::NetClassResolution)?;
        emit_design_rules(&mut emitter, self, &resolved)?;
        emit_project_settings(&mut emitter, self, &resolved)?;
        for net in &circuit.nets {
            writeln!(
                emitter.board,
                "  (net {} {})",
                net_numbers[&net.id],
                quote(net.id.as_str())
            )
            .map_err(|_| KiCadExportError::Formatting)?;
        }

        emit_contour(&mut emitter, "outline", &self.outline.exterior)?;
        for (index, cutout) in self.outline.cutouts.iter().enumerate() {
            emit_contour(&mut emitter, &format!("cutout[{index}]"), cutout)?;
        }

        for placement in &self.placements {
            let pattern = self
                .land_patterns
                .iter()
                .find(|pattern| pattern.id == placement.land_pattern)
                .expect("validated land pattern must exist");
            let instance = circuit
                .instances
                .iter()
                .find(|instance| instance.id == placement.instance)
                .expect("validated circuit instance must exist");
            let side_layer = match placement.side {
                BoardSide::Front => conductor_layers.first(),
                BoardSide::Back => conductor_layers.last(),
            }
            .map(|(_, name, _)| name.as_str())
            .expect("layout validation requires a conductor");
            let x = emitter.number(
                &format!("placement.{}.x", placement.instance.as_str()),
                &placement.position.x,
            )?;
            let y = emitter.number(
                &format!("placement.{}.y", placement.instance.as_str()),
                &placement.position.y,
            )?;
            let file_angle = -&placement.rotation_degrees;
            let rotation = emitter.projected_number(
                &format!("placement.{}.rotation", placement.instance.as_str()),
                &placement.rotation_degrees,
                &file_angle,
            )?;
            writeln!(
                emitter.board,
                "  (footprint {} (layer {}) (at {x} {y} {rotation})",
                quote(pattern.id.as_str()),
                quote(side_layer)
            )
            .map_err(|_| KiCadExportError::Formatting)?;
            writeln!(
                emitter.board,
                "    (property \"Reference\" {})",
                quote(instance.id.as_str())
            )
            .map_err(|_| KiCadExportError::Formatting)?;
            let layers = FootprintLayers {
                stackup: &self.stackup,
                frame: FootprintFrame {
                    side: placement.side,
                    rotation: &file_angle,
                },
                conductors: &conductor_layers,
            };
            for pad in &pattern.pads {
                emit_pad(&mut emitter, pattern, instance, pad, &net_numbers, &layers)?;
            }
            for graphic in &pattern.graphics {
                emit_land_pattern_graphic(&mut emitter, pattern, graphic, &layers)?;
            }
            for (model_index, model) in pattern.models.iter().enumerate() {
                let prefix = format!("land_pattern.{}.models[{model_index}]", pattern.id.as_str());
                let x = emitter.number(&format!("{prefix}.offset_x"), &model.transform.offset_x)?;
                let y = emitter.number(&format!("{prefix}.offset_y"), &model.transform.offset_y)?;
                let z = emitter.number(&format!("{prefix}.offset_z"), &model.transform.offset_z)?;
                let rx = emitter.number(
                    &format!("{prefix}.rotate_x_degrees"),
                    &model.transform.rotate_x_degrees,
                )?;
                let ry = emitter.number(
                    &format!("{prefix}.rotate_y_degrees"),
                    &model.transform.rotate_y_degrees,
                )?;
                let rz = emitter.number(
                    &format!("{prefix}.rotate_z_degrees"),
                    &model.transform.rotate_z_degrees,
                )?;
                let sx =
                    emitter.dimension(&format!("{prefix}.scale_x"), &model.transform.scale_x)?;
                let sy =
                    emitter.dimension(&format!("{prefix}.scale_y"), &model.transform.scale_y)?;
                let sz =
                    emitter.dimension(&format!("{prefix}.scale_z"), &model.transform.scale_z)?;
                writeln!(
                    emitter.board,
                    "    (model {} (offset (xyz {x} {y} {z})) (scale (xyz {sx} {sy} {sz})) (rotate (xyz {rx} {ry} {rz})))",
                    quote(&model.uri)
                )
                .map_err(|_| KiCadExportError::Formatting)?;
            }
            writeln!(emitter.board, "  )").map_err(|_| KiCadExportError::Formatting)?;
        }

        for route in &self.routes {
            for (index, segment) in route.segments.iter().enumerate() {
                let prefix = format!("route.{}.segment[{index}]", route.id.as_str());
                let width_field = format!("route.{}.width", route.id.as_str());
                if let crate::PcbRouteSegment::CircularArc(arc) = segment {
                    emitter.arc(
                        &prefix,
                        arc,
                        ArcTarget::Track {
                            width: &route.width,
                            width_field: &width_field,
                            layer: layer_name(&conductor_layers, route.layer)?,
                            net: net_numbers[&route.net],
                        },
                    )?;
                    continue;
                }
                let x0 = emitter.number(&format!("{prefix}.start.x"), &segment.start().x)?;
                let y0 = emitter.number(&format!("{prefix}.start.y"), &segment.start().y)?;
                let x1 = emitter.number(&format!("{prefix}.end.x"), &segment.end().x)?;
                let y1 = emitter.number(&format!("{prefix}.end.y"), &segment.end().y)?;
                let width = emitter.number(&width_field, &route.width)?;
                // Keep the numeric audit even for omitted cubic tracks.
                if matches!(segment, crate::PcbRouteSegment::CubicBezier(_)) {
                    emitter
                        .omissions
                        .push(KiCadExportOmission::CubicRouteBezier {
                            route: route.id.as_str().to_owned(),
                            segment: index,
                        });
                    continue;
                }
                writeln!(
                    emitter.board,
                    "  (segment (start {x0} {y0}) (end {x1} {y1}) (width {width}) (layer {}) (net {}))",
                    quote(layer_name(&conductor_layers, route.layer)?),
                    net_numbers[&route.net]
                )
                .map_err(|_| KiCadExportError::Formatting)?;
                check_dimension(&width_field, &width)?;
            }
        }
        let stitching = self
            .realize_stitching_vias()
            .map_err(KiCadExportError::Stitching)?;
        for evidence in &stitching.evidence {
            emitter
                .omissions
                .push(KiCadExportOmission::ZoneStitchingPolicyLowered {
                    zone: evidence.zone.clone(),
                    generated_vias: evidence.accepted,
                });
            if !evidence.is_complete() {
                emitter
                    .omissions
                    .push(KiCadExportOmission::ZoneStitchingIncomplete {
                        zone: evidence.zone.clone(),
                    });
            }
        }
        for via in self.vias.iter().chain(&stitching.vias) {
            let x = emitter.number(&format!("via.{}.x", via.id.as_str()), &via.center.x)?;
            let y = emitter.number(&format!("via.{}.y", via.id.as_str()), &via.center.y)?;
            let size = emitter.dimension(
                &format!("via.{}.land_diameter", via.id.as_str()),
                &via.land_diameter,
            )?;
            let drill = emitter.dimension(
                &format!("via.{}.drill_diameter", via.id.as_str()),
                &via.drill_diameter,
            )?;
            writeln!(
                emitter.board,
                "  (via (at {x} {y}) (size {size}) (drill {drill}) (layers {} {}) (net {}))",
                quote(layer_name(&conductor_layers, via.start_layer)?),
                quote(layer_name(&conductor_layers, via.end_layer)?),
                net_numbers[&via.net]
            )
            .map_err(|_| KiCadExportError::Formatting)?;
            if !matches!(via.mask.front, crate::ViaMaskDisposition::Unspecified)
                || !matches!(via.mask.back, crate::ViaMaskDisposition::Unspecified)
            {
                emitter.omissions.push(KiCadExportOmission::ViaMaskIntent {
                    via: via.id.as_str().to_owned(),
                });
            }
        }
        for zone in &self.zones {
            let clearance = emitter.number(
                &format!("zone.{}.clearance", zone.id.as_str()),
                &zone.clearance,
            )?;
            writeln!(
                emitter.board,
                "  (zone (net {}) (net_name {}) (layer {}) (hatch edge 0.5)",
                net_numbers[&zone.net],
                quote(zone.net.as_str()),
                quote(layer_name(&conductor_layers, zone.layer)?)
            )
            .map_err(|_| KiCadExportError::Formatting)?;
            writeln!(emitter.board, "    (priority {})", zone.priority)
                .map_err(|_| KiCadExportError::Formatting)?;
            match zone.connection {
                CopperZoneConnection::Solid => writeln!(
                    emitter.board,
                    "    (connect_pads yes (clearance {clearance}))"
                ),
                CopperZoneConnection::Isolated => writeln!(
                    emitter.board,
                    "    (connect_pads no (clearance {clearance}))"
                ),
                CopperZoneConnection::ThermalRelief { .. } => {
                    writeln!(emitter.board, "    (connect_pads (clearance {clearance}))")
                }
            }
            .map_err(|_| KiCadExportError::Formatting)?;
            write!(emitter.board, "    (fill yes").map_err(|_| KiCadExportError::Formatting)?;
            if let CopperZoneFill::Hatched {
                line_width,
                gap,
                angle_degrees,
            } = &zone.fill
            {
                let width = emitter.dimension(
                    &format!("zone.{}.hatch.line_width", zone.id.as_str()),
                    line_width,
                )?;
                let gap = emitter.number(&format!("zone.{}.hatch.gap", zone.id.as_str()), gap)?;
                let angle = emitter.number(
                    &format!("zone.{}.hatch.angle", zone.id.as_str()),
                    angle_degrees,
                )?;
                write!(
                    emitter.board,
                    " (mode hatch) (hatch_thickness {width}) (hatch_gap {gap}) (hatch_orientation {angle})"
                )
                .map_err(|_| KiCadExportError::Formatting)?;
            }
            if let CopperZoneConnection::ThermalRelief {
                air_gap,
                spoke_width,
                spoke_count,
            } = &zone.connection
            {
                let gap = emitter.number(
                    &format!("zone.{}.thermal.air_gap", zone.id.as_str()),
                    air_gap,
                )?;
                let width = emitter.dimension(
                    &format!("zone.{}.thermal.spoke_width", zone.id.as_str()),
                    spoke_width,
                )?;
                write!(
                    emitter.board,
                    " (thermal_gap {gap}) (thermal_bridge_width {width})"
                )
                .map_err(|_| KiCadExportError::Formatting)?;
                if *spoke_count != 4 {
                    emitter
                        .omissions
                        .push(KiCadExportOmission::ZoneThermalSpokeCount {
                            zone: zone.id.as_str().into(),
                            spoke_count: *spoke_count,
                        });
                }
            }
            match (zone.islands.remove_unconnected, &zone.islands.minimum_area) {
                (false, None) => write!(emitter.board, " (island_removal_mode 1)"),
                (true, None) => write!(emitter.board, " (island_removal_mode 0)"),
                (true, Some(minimum_area)) => {
                    let minimum_area = emitter.number(
                        &format!("zone.{}.islands.minimum_area", zone.id.as_str()),
                        minimum_area,
                    )?;
                    write!(
                        emitter.board,
                        " (island_removal_mode 2) (island_area_min {minimum_area})"
                    )
                }
                (false, Some(_)) => unreachable!("validated zone island policy"),
            }
            .map_err(|_| KiCadExportError::Formatting)?;
            writeln!(emitter.board, ")").map_err(|_| KiCadExportError::Formatting)?;
            write!(emitter.board, "    (polygon (pts").map_err(|_| KiCadExportError::Formatting)?;
            for (index, point) in zone.boundary.iter().enumerate() {
                let x = emitter.number(
                    &format!("zone.{}.point[{index}].x", zone.id.as_str()),
                    &point.x,
                )?;
                let y = emitter.number(
                    &format!("zone.{}.point[{index}].y", zone.id.as_str()),
                    &point.y,
                )?;
                write!(emitter.board, " (xy {x} {y})").map_err(|_| KiCadExportError::Formatting)?;
            }
            writeln!(emitter.board, "))").map_err(|_| KiCadExportError::Formatting)?;
            writeln!(emitter.board, "  )").map_err(|_| KiCadExportError::Formatting)?;
        }
        if !self.keepouts.is_empty() {
            emitter
                .omissions
                .push(KiCadExportOmission::Keepouts(self.keepouts.len()));
        }
        if !self.placement_constraints.is_empty() {
            emitter
                .omissions
                .push(KiCadExportOmission::PlacementConstraints(
                    self.placement_constraints.len(),
                ));
        }
        writeln!(emitter.board, ")").map_err(|_| KiCadExportError::Formatting)?;
        Ok(KiCadExportReport {
            board: emitter.board,
            design_rules: emitter.design_rules,
            project: emitter.project,
            numeric_projections: emitter.projections,
            design_rule_projections: emitter.design_rule_projections,
            project_net_class_projections: emitter.project_net_class_projections,
            omissions: emitter.omissions,
        })
    }
}

/// Board syntax and connectivity shared by all pieces of one circular sweep.
enum ArcTarget<'a> {
    /// A fixed 0.1 mm stroke on Edge.Cuts.
    Edge,
    /// Copper on one mapped conductor, with a checked nonzero width.
    Track {
        /// Exact native width before decimal projection.
        width: &'a Real,
        /// Route-level path used for the width audit.
        width_field: &'a str,
        /// Physical copper layer in the emitted stack.
        layer: &'a str,
        /// File-local net number shared by the generated tracks.
        net: usize,
    },
}

/// One projected point paired with the exact value of its output tokens.
struct ArcPoint {
    /// Coordinate pair copied verbatim into the board.
    text: String,
    /// Decimal rationals used only to check the projected traversal.
    exact: Point2,
}

/// Buffer one export and its evidence together until every required stage succeeds.
struct Emitter {
    /// Shared fractional precision for the board and its companions.
    options: KiCadExportOptions,
    /// Board S-expression under construction.
    board: String,
    /// Generated version 1 rules when at least one condition has bounds.
    design_rules: Option<String>,
    /// Native class defaults when the layout declares classes.
    project: Option<String>,
    /// Each projected value in evaluation order, including repeated fields.
    projections: Vec<KiCadNumericProjection>,
    /// Conditions and flattened constraints actually written.
    design_rule_projections: Vec<KiCadDesignRuleProjection>,
    /// Class fields and exact net names used for native assignments.
    project_net_class_projections: Vec<KiCadProjectNetClassProjection>,
    /// Detected skips, substitutions and policy losses in encounter order.
    omissions: Vec<KiCadExportOmission>,
}

/// Check the canonical token after rounding and signed-zero normalization.
/// Use only for fields whose source admission excludes zero.
fn check_dimension(field: &str, token: &str) -> Result<(), KiCadExportError> {
    if token == "0" {
        return Err(KiCadExportError::DegenerateDimension(field.to_owned()));
    }
    Ok(())
}

impl Emitter {
    /// Start an empty board without companions or projection evidence.
    fn new(options: KiCadExportOptions) -> Self {
        Self {
            options,
            board: String::new(),
            design_rules: None,
            project: None,
            projections: Vec::new(),
            design_rule_projections: Vec::new(),
            project_net_class_projections: Vec::new(),
            omissions: Vec::new(),
        }
    }

    /// Require certified nearest-even fixed digits, trim fractional zeros and normalize
    /// rounded negative zero. Only successful conversions append an audit row.
    fn number(&mut self, field: &str, value: &Real) -> Result<String, KiCadExportError> {
        self.projected_number(field, value, value)
    }

    /// Project a required nonzero size or scale. Preserve the scalar
    /// diagnostic when rounding itself cannot be certified.
    fn dimension(&mut self, field: &str, value: &Real) -> Result<String, KiCadExportError> {
        let token = self.number(field, value)?;
        check_dimension(field, &token)?;
        Ok(token)
    }

    /// Record each rounded coordinate once and recover its decimal
    /// rational for orientation checks, including at shared joins.
    fn arc_point(&mut self, path: &str, point: &Point2) -> Result<ArcPoint, KiCadExportError> {
        let mut coordinate = |axis: &str, value: &Real| {
            let field = format!("{path}.{axis}");
            let token = self.number(&field, value)?;
            let rational = token
                .parse::<Real>()
                .map_err(|source| KiCadExportError::DecimalProjection { field, source })?;
            Ok::<_, KiCadExportError>((token, rational))
        };
        let (x, px) = coordinate("x", &point.x)?;
        let (y, py) = coordinate("y", &point.y)?;
        Ok(ArcPoint {
            text: format!("{x} {y}"),
            exact: Point2::new(px, py),
        })
    }

    /// Select the exact through point before rounding any arc coordinates.
    /// A full turn uses two directed halves sharing one projected antipode.
    /// Reject a collapsed or reversed decimal triple before publishing.
    fn arc(
        &mut self,
        prefix: &str,
        arc: &ExplicitCircularArc,
        target: ArcTarget<'_>,
    ) -> Result<(), KiCadExportError> {
        let midpoint = arc
            .midpoint()
            .map_err(|source| KiCadExportError::ArcMidpoint {
                field: format!("{prefix}.mid"),
                source,
            })?;
        let start = self.arc_point(&format!("{prefix}.start"), arc.start())?;
        let end = self.arc_point(&format!("{prefix}.end"), arc.end())?;
        let (kind, suffix) = match target {
            ArcTarget::Edge => (
                "gr_arc",
                r#"(stroke (width 0.1) (type default)) (layer "Edge.Cuts")"#.to_owned(),
            ),
            ArcTarget::Track {
                width,
                width_field,
                layer,
                net,
            } => {
                let width = self.dimension(width_field, width)?;
                (
                    "arc",
                    format!("(width {width}) (layer {}) (net {net})", quote(layer)),
                )
            }
        };
        let mid = self.arc_point(&format!("{prefix}.mid"), &midpoint)?;
        let expected = arc.direction();
        let sign = match expected {
            ArcDirection::Ccw => Sign::Positive,
            ArcDirection::Cw => Sign::Negative,
        };
        let emit =
            |board: &mut String, through: &str, from: &ArcPoint, via: &ArcPoint, to: &ArcPoint| {
                let orientation =
                    orient2(&from.exact, &via.exact, &to.exact, PredicatePolicy::STRICT);
                if orientation.value() != Some(sign) {
                    return Err(KiCadExportError::ProjectedArc {
                        field: format!("{prefix}.{through}"),
                        expected,
                        orientation,
                    });
                }
                writeln!(
                    board,
                    "  ({kind} (start {}) (mid {}) (end {}) {suffix})",
                    from.text, via.text, to.text
                )
                .map_err(|_| KiCadExportError::Formatting)
            };
        if arc.facts().known_full_circle {
            let c = arc.center();
            let t = arc.start_tangent();
            let first = Point2::new(c.x.clone() + t.x.clone(), c.y.clone() + t.y.clone());
            let last = Point2::new(c.x.clone() - t.x, c.y.clone() - t.y);
            let quarter = self.arc_point(&format!("{prefix}.quarter"), &first)?;
            let three_quarter = self.arc_point(&format!("{prefix}.three_quarter"), &last)?;
            emit(&mut self.board, "quarter", &start, &quarter, &mid)?;
            emit(&mut self.board, "three_quarter", &mid, &three_quarter, &end)
        } else {
            emit(&mut self.board, "mid", &start, &mid, &end)
        }
    }

    /// Round the converted scalar once while keeping the native source in the audit.
    fn projected_number(
        &mut self,
        field: &str,
        source: &Real,
        value: &Real,
    ) -> Result<String, KiCadExportError> {
        let mut emitted = value
            .try_fixed_decimal(self.options.decimal_places, -4096)
            .map_err(|source| KiCadExportError::DecimalProjection {
                field: field.to_owned(),
                source,
            })?;
        if emitted.contains('.') {
            while emitted.ends_with('0') {
                emitted.pop();
            }
            if emitted.ends_with('.') {
                emitted.pop();
            }
        }
        if emitted == "-0" {
            emitted = "0".into();
        }
        self.projections.push(KiCadNumericProjection {
            field: field.to_owned(),
            source: source.to_string(),
            emitted: emitted.clone(),
        });
        Ok(emitted)
    }
}

/// Write retained layer thicknesses and materials in order. Canonicalize outside mask
/// names and project internal masks and custom kinds to numbered dielectric cores.
fn emit_stackup(
    emitter: &mut Emitter,
    layout: &PcbLayout,
    conductors: &[ConductorLayer],
) -> Result<(), KiCadExportError> {
    let conductor_positions = layout
        .stackup
        .layers
        .iter()
        .enumerate()
        .filter_map(|(index, layer)| {
            matches!(layer.kind, StackupLayerKind::Conductor(_)).then_some(index)
        })
        .collect::<Vec<_>>();
    let first_conductor = conductor_positions.first().copied().unwrap_or(0);
    let last_conductor = conductor_positions.last().copied().unwrap_or(0);
    let mut dielectric_index = 0_usize;

    writeln!(emitter.board, "  (setup").map_err(|_| KiCadExportError::Formatting)?;
    writeln!(emitter.board, "    (stackup").map_err(|_| KiCadExportError::Formatting)?;
    for (index, layer) in layout.stackup.layers.iter().enumerate() {
        let (name, kind) = match &layer.kind {
            StackupLayerKind::Conductor(index) => {
                (layer_name(conductors, *index)?.into(), "copper".to_owned())
            }
            StackupLayerKind::Dielectric => {
                dielectric_index += 1;
                let canonical = format!("dielectric {dielectric_index}");
                if layer.name != canonical {
                    emitter
                        .omissions
                        .push(KiCadExportOmission::StackupLayerNameLowered {
                            layer: layer.name.clone(),
                            emitted: canonical.clone(),
                        });
                }
                (canonical, "core".to_owned())
            }
            StackupLayerKind::SolderMask if index < first_conductor => {
                if layer.name != "F.Mask" {
                    emitter
                        .omissions
                        .push(KiCadExportOmission::StackupLayerNameLowered {
                            layer: layer.name.clone(),
                            emitted: "F.Mask".into(),
                        });
                }
                ("F.Mask".into(), "Top Solder Mask".into())
            }
            StackupLayerKind::SolderMask if index > last_conductor => {
                if layer.name != "B.Mask" {
                    emitter
                        .omissions
                        .push(KiCadExportOmission::StackupLayerNameLowered {
                            layer: layer.name.clone(),
                            emitted: "B.Mask".into(),
                        });
                }
                ("B.Mask".into(), "Bottom Solder Mask".into())
            }
            StackupLayerKind::SolderMask => {
                dielectric_index += 1;
                let canonical = format!("dielectric {dielectric_index}");
                emitter
                    .omissions
                    .push(KiCadExportOmission::StackupLayerKindLowered {
                        layer: layer.name.clone(),
                        kind: "interior solder mask".into(),
                    });
                (canonical, "core".into())
            }
            StackupLayerKind::Custom(kind) => {
                dielectric_index += 1;
                let canonical = format!("dielectric {dielectric_index}");
                emitter
                    .omissions
                    .push(KiCadExportOmission::StackupLayerKindLowered {
                        layer: layer.name.clone(),
                        kind: kind.clone(),
                    });
                (canonical, "core".into())
            }
        };
        let thickness = emitter.dimension(
            &format!("stackup.layer[{index}].thickness"),
            &layer.thickness,
        )?;
        write!(
            emitter.board,
            "      (layer {} (type {}) (thickness {thickness})",
            quote(&name),
            quote(&kind)
        )
        .map_err(|_| KiCadExportError::Formatting)?;
        if let Some(material) = &layer.material {
            write!(emitter.board, " (material {})", quote(material))
                .map_err(|_| KiCadExportError::Formatting)?;
        }
        writeln!(emitter.board, ")").map_err(|_| KiCadExportError::Formatting)?;
    }
    writeln!(emitter.board, "    )").map_err(|_| KiCadExportError::Formatting)?;
    writeln!(emitter.board, "    (pad_to_mask_clearance 0)")
        .map_err(|_| KiCadExportError::Formatting)?;
    writeln!(emitter.board, "  )").map_err(|_| KiCadExportError::Formatting)?;
    Ok(())
}

/// Build version 1 net-name conditions for expressible names with effective width,
/// clearance, length or via-count limits. Skip empty conditions and classes without
/// bounds. Report inherited, via-style and signal-integrity intent for every
/// class, even if the writer cannot emit a condition or constraint.
fn emit_design_rules(
    emitter: &mut Emitter,
    layout: &PcbLayout,
    resolved: &[crate::ResolvedNetClass],
) -> Result<(), KiCadExportError> {
    let mut contents = String::from("(version 1)\n");
    for (authored, effective) in layout.rules.net_classes.iter().zip(resolved) {
        if authored.parent.is_some() {
            emitter
                .omissions
                .push(KiCadExportOmission::NetClassInheritanceLowered {
                    net_class: authored.id.as_str().into(),
                });
        }
        if let Some(via_style) = &effective.preferred_via_style {
            emitter
                .omissions
                .push(KiCadExportOmission::NetClassViaStylePreference {
                    net_class: authored.id.as_str().into(),
                    via_style: via_style.as_str().into(),
                });
        }
        if effective.target_impedance_ohms.is_some()
            || effective.impedance_tolerance_ohms.is_some()
            || effective.requires_reference_plane
        {
            emitter
                .omissions
                .push(KiCadExportOmission::NetClassSignalIntegrityPolicy {
                    net_class: authored.id.as_str().into(),
                });
        }
        let nets = authored
            .nets
            .iter()
            .filter_map(|net| {
                if net.as_str().contains(['\'', '\n', '\r']) {
                    emitter
                        .omissions
                        .push(KiCadExportOmission::DesignRuleNetName {
                            net_class: authored.id.as_str().into(),
                            net: net.as_str().into(),
                        });
                    None
                } else {
                    Some(net.as_str().to_owned())
                }
            })
            .collect::<Vec<_>>();
        if nets.is_empty() {
            continue;
        }
        let mut constraints = Vec::new();
        if let Some(value) = &effective.min_trace_width {
            let value = emitter.dimension(
                &format!("net_class.{}.min_trace_width", authored.id.as_str()),
                value,
            )?;
            constraints.push(format!("track_width (min {value}mm)"));
        }
        if let Some(value) = &effective.min_clearance {
            let value = emitter.dimension(
                &format!("net_class.{}.min_clearance", authored.id.as_str()),
                value,
            )?;
            constraints.push(format!("clearance (min {value}mm)"));
        }
        if let Some(value) = &effective.max_length {
            let value = emitter.dimension(
                &format!("net_class.{}.max_length", authored.id.as_str()),
                value,
            )?;
            constraints.push(format!("length (max {value}mm)"));
        }
        if let Some(value) = effective.max_via_count {
            constraints.push(format!("via_count (max {value})"));
        }
        if constraints.is_empty() {
            continue;
        }
        let condition = nets
            .iter()
            .map(|net| format!("A.NetName == '{net}'"))
            .collect::<Vec<_>>()
            .join(" || ");
        writeln!(
            contents,
            "(rule {}\n  (condition {})",
            quote(&format!("hypercircuit.netclass.{}", authored.id.as_str())),
            quote(&condition)
        )
        .map_err(|_| KiCadExportError::Formatting)?;
        for constraint in &constraints {
            writeln!(contents, "  (constraint {constraint})")
                .map_err(|_| KiCadExportError::Formatting)?;
        }
        writeln!(contents, ")").map_err(|_| KiCadExportError::Formatting)?;
        emitter
            .design_rule_projections
            .push(KiCadDesignRuleProjection {
                net_class: authored.id.as_str().into(),
                nets,
                constraints,
                flattened_inheritance: authored.parent.is_some(),
            });
    }
    let advanced = &layout.rules;
    if !advanced.via_styles.is_empty()
        || !advanced.differential_pairs.is_empty()
        || !advanced.route_constraint_regions.is_empty()
        || !advanced.route_rule_regions.is_empty()
        || !advanced.escape_policies.is_empty()
        || !advanced.length_tuning_patterns.is_empty()
        || !advanced.phase_tuning_groups.is_empty()
    {
        emitter
            .omissions
            .push(KiCadExportOmission::AdvancedDesignRules {
                via_styles: advanced.via_styles.len(),
                differential_pairs: advanced.differential_pairs.len(),
                route_constraint_regions: advanced.route_constraint_regions.len(),
                route_rule_regions: advanced.route_rule_regions.len(),
                escape_policies: advanced.escape_policies.len(),
                length_tuning_patterns: advanced.length_tuning_patterns.len(),
                phase_tuning_groups: advanced.phase_tuning_groups.len(),
            });
    }
    if !emitter.design_rule_projections.is_empty() {
        emitter.design_rules = Some(contents);
    }
    Ok(())
}

/// Serialize directly to the project string so the class numbers never
/// pass through a floating-point JSON value or a second rounding step.
#[derive(serde::Serialize)]
struct Project {
    /// Output filename and top-level format version.
    meta: serde_json::Value,
    /// Native routing dimensions and explicit assignments.
    net_settings: ProjectSettings,
}

/// KiCad v4 net settings with raw class values ordered by field name.
#[derive(serde::Serialize)]
struct ProjectSettings {
    /// Flattened classes in layout order, with checked decimal tokens for dimensions.
    classes: Vec<BTreeMap<&'static str, Box<RawValue>>>,
    /// Version of the net settings schema, independent of the file version.
    meta: serde_json::Value,
    /// No retained net colours. Serialize as JSON null.
    net_colors: (),
    /// A one-element class-name array for each assigned net.
    netclass_assignments: serde_json::Map<String, serde_json::Value>,
    /// All retained assignments are explicit, so the pattern list is empty.
    netclass_patterns: [(); 0],
}

/// Write native class defaults and net assignments only when a class exists.
/// Resolve inheritance and fall back to the minimum for an absent preferred
/// track width. Record the fallback and each flattened class in the report.
fn emit_project_settings(
    emitter: &mut Emitter,
    layout: &PcbLayout,
    resolved: &[crate::ResolvedNetClass],
) -> Result<(), KiCadExportError> {
    if layout.rules.net_classes.is_empty() {
        return Ok(());
    }
    let mut classes = Vec::new();
    let mut assignments = serde_json::Map::new();
    for (index, (authored, effective)) in layout.rules.net_classes.iter().zip(resolved).enumerate()
    {
        let priority = if authored.id.as_str() == "Default" {
            i32::MAX
        } else {
            i32::try_from(index).map_err(|_| KiCadExportError::Formatting)?
        };
        let mut class = BTreeMap::new();
        class.insert(
            "name",
            to_raw_value(authored.id.as_str()).map_err(|_| KiCadExportError::Formatting)?,
        );
        class.insert(
            "priority",
            to_raw_value(&priority).map_err(|_| KiCadExportError::Formatting)?,
        );
        let mut fields = vec!["name".into(), "priority".into()];
        if let Some(value) = effective
            .preferred_trace_width
            .as_ref()
            .or(effective.min_trace_width.as_ref())
        {
            class.insert(
                "track_width",
                project_number(
                    emitter,
                    &format!("project.net_class.{}.track_width", authored.id.as_str()),
                    value,
                )?,
            );
            fields.push(if effective.preferred_trace_width.is_some() {
                "track_width".into()
            } else {
                "track_width<-min_trace_width".into()
            });
        }
        if let Some(value) = &effective.min_clearance {
            class.insert(
                "clearance",
                project_number(
                    emitter,
                    &format!("project.net_class.{}.clearance", authored.id.as_str()),
                    value,
                )?,
            );
            fields.push("clearance".into());
        }
        if let Some(value) = &effective.preferred_via_land_diameter {
            class.insert(
                "via_diameter",
                project_number(
                    emitter,
                    &format!("project.net_class.{}.via_diameter", authored.id.as_str()),
                    value,
                )?,
            );
            fields.push("via_diameter".into());
        }
        if let Some(value) = &effective.preferred_via_drill_diameter {
            class.insert(
                "via_drill",
                project_number(
                    emitter,
                    &format!("project.net_class.{}.via_drill", authored.id.as_str()),
                    value,
                )?,
            );
            fields.push("via_drill".into());
        }
        let nets = authored
            .nets
            .iter()
            .map(|net| net.as_str().to_owned())
            .collect::<Vec<_>>();
        for net in &nets {
            assignments.insert(
                net.clone(),
                serde_json::Value::Array(vec![serde_json::Value::String(
                    authored.id.as_str().into(),
                )]),
            );
        }
        classes.push(class);
        emitter
            .project_net_class_projections
            .push(KiCadProjectNetClassProjection {
                net_class: authored.id.as_str().into(),
                nets,
                fields,
                flattened_inheritance: authored.parent.is_some(),
            });
    }
    let project = Project {
        meta: serde_json::json!({
            "filename": format!("{}.kicad_pro", layout.id.as_str()),
            "version": 1
        }),
        net_settings: ProjectSettings {
            classes,
            meta: serde_json::json!({ "version": 4 }),
            net_colors: (),
            netclass_assignments: assignments,
            netclass_patterns: [],
        },
    };
    let mut contents =
        serde_json::to_string_pretty(&project).map_err(|_| KiCadExportError::Formatting)?;
    contents.push('\n');
    emitter.project = Some(contents);
    Ok(())
}

/// Validate the recorded decimal as a JSON value and retain its exact bytes.
fn project_number(
    emitter: &mut Emitter,
    field: &str,
    value: &Real,
) -> Result<Box<RawValue>, KiCadExportError> {
    let token = emitter.dimension(field, value)?;
    RawValue::from_string(token).map_err(|_| KiCadExportError::Formatting)
}

/// KiCad slot, canonical board name and source routing index in stackup order.
type ConductorLayer = (usize, String, TraceLayer);

/// The selected board version assigns front copper to slot 0, back copper
/// to slot 31 and inner layers to slots 1 through 30. A one-layer board
/// uses only the front slot. Reject overflow before assigning any names.
fn conductor_layers(
    layout: &PcbLayout,
    emitter: &mut Emitter,
) -> Result<Vec<ConductorLayer>, KiCadExportError> {
    let conductors = layout
        .stackup
        .layers
        .iter()
        .filter_map(|layer| match layer.kind {
            StackupLayerKind::Conductor(index) => Some((&layer.name, index)),
            _ => None,
        });
    let count = conductors.clone().count();
    if count > 32 {
        return Err(KiCadExportError::TooManyConductors(count));
    }
    let mut layers = Vec::with_capacity(count);
    for (position, (source, index)) in conductors.enumerate() {
        let (slot, name) = if position == 0 {
            (0, "F.Cu".to_owned())
        } else if position + 1 == count {
            (31, "B.Cu".to_owned())
        } else {
            (position, format!("In{position}.Cu"))
        };
        if source != &name {
            emitter
                .omissions
                .push(KiCadExportOmission::StackupLayerNameLowered {
                    layer: source.clone(),
                    emitted: name.clone(),
                });
        }
        layers.push((slot, name, index));
    }
    Ok(layers)
}

/// Resolve the validated routing index without inventing a front copper connection.
fn layer_name(layers: &[ConductorLayer], index: TraceLayer) -> Result<&str, KiCadExportError> {
    layers
        .iter()
        .find(|(_, _, candidate)| *candidate == index)
        .map(|(_, name, _)| name.as_str())
        .ok_or(KiCadExportError::UnknownCopperLayer(index))
}

/// Write lines and directed midpoint arcs to Edge.Cuts with a 0.1 mm
/// stroke. Reject unproved midpoints and lost turns. Each cubic produces
/// a chord and an omission record.
fn emit_contour(
    emitter: &mut Emitter,
    prefix: &str,
    contour: &crate::BoardContour,
) -> Result<(), KiCadExportError> {
    for (index, segment) in contour.segments().iter().enumerate() {
        if let crate::BoardContourSegment::CircularArc(arc) = segment {
            emitter.arc(&format!("{prefix}[{index}]"), arc, ArcTarget::Edge)?;
            continue;
        }
        let x0 = emitter.number(&format!("{prefix}[{index}].start.x"), &segment.start().x)?;
        let y0 = emitter.number(&format!("{prefix}[{index}].start.y"), &segment.start().y)?;
        let x1 = emitter.number(&format!("{prefix}[{index}].end.x"), &segment.end().x)?;
        let y1 = emitter.number(&format!("{prefix}[{index}].end.y"), &segment.end().y)?;
        if matches!(segment, crate::BoardContourSegment::CubicBezier(_)) {
            emitter
                .omissions
                .push(KiCadExportOmission::CubicBoardContourBezier {
                    contour: prefix.to_owned(),
                    segment: index,
                });
        }
        writeln!(
            emitter.board,
            "  (gr_line (start {x0} {y0}) (end {x1} {y1}) (stroke (width 0.1) (type default)) (layer \"Edge.Cuts\"))"
        )
        .map_err(|_| KiCadExportError::Formatting)?;
    }
    Ok(())
}

/// Resolve pattern-local copper against the same physical stack and names
/// used by the board layer table. Process roles also depend on the side.
struct FootprintLayers<'a> {
    /// Validated front-to-back stack, including nonconductors.
    stackup: &'a crate::PcbStackup,
    /// Side and board rotation shared by this instance's pads and graphics.
    frame: FootprintFrame<'a>,
    /// Canonical board names keyed by routing ID.
    conductors: &'a [ConductorLayer],
}

impl FootprintLayers<'_> {
    /// Emit one local abscissa after applying the mounting face exactly once.
    fn emit_x(
        &self,
        emitter: &mut Emitter,
        field: &str,
        x: &Real,
    ) -> Result<String, KiCadExportError> {
        match self.frame.side {
            BoardSide::Front => emitter.number(field, x),
            BoardSide::Back => emitter.projected_number(field, x, &self.frame.x(x.clone())),
        }
    }

    /// Look up a copper name after placement. Report an absent local ID
    /// before it can become a reference to an unrelated conductor.
    fn copper(&self, layer: TraceLayer) -> Result<&str, KiCadExportError> {
        let placed = self
            .stackup
            .placed_layer(layer, self.frame.side)
            .ok_or(KiCadExportError::UnknownCopperLayer(layer))?;
        layer_name(self.conductors, placed)
    }
}

/// Number mapped pads by logical pin, preserving shared terminals.
/// Keep an unmapped pad's identifier unless that would connect it to
/// a mapped pin. Drilled pads use mask openings on both sides but
/// retain exactly their selected copper lands. Custom polygons receive a unit anchor. Record substituted
/// drills, radius ratios and omitted margins.
fn emit_pad(
    emitter: &mut Emitter,
    pattern: &crate::LandPattern,
    instance: &crate::CircuitInstance,
    pad: &LandPatternPad,
    net_numbers: &BTreeMap<NetId, usize>,
    layers: &FootprintLayers<'_>,
) -> Result<(), KiCadExportError> {
    let ambiguous = || KiCadExportError::AmbiguousPad {
        land_pattern: pattern.id.as_str().into(),
        pad: pad.id.as_str().into(),
    };
    let mut mappings = pattern
        .pin_map
        .iter()
        .filter(|mapping| mapping.pad == pad.id);
    let (number, net) = if let Some(mapping) = mappings.next() {
        if mappings.next().is_some() {
            return Err(ambiguous());
        }
        let pin = mapping.pin.as_str();
        if pin != pad.id.as_str() {
            emitter.omissions.push(KiCadExportOmission::PadIdentifier {
                land_pattern: pattern.id.as_str().into(),
                pad: pad.id.as_str().into(),
                pin: pin.into(),
            });
        }
        let binding = instance
            .pins
            .iter()
            .find(|binding| binding.pin == mapping.pin);
        (pin, binding.map(|binding| &binding.net))
    } else {
        if pattern
            .pin_map
            .iter()
            .any(|mapping| mapping.pin.as_str() == pad.id.as_str())
        {
            return Err(ambiguous());
        }
        (pad.id.as_str(), None)
    };
    let x = layers.emit_x(
        emitter,
        &format!(
            "land_pattern.{}.pad.{}.x",
            pattern.id.as_str(),
            pad.id.as_str()
        ),
        &pad.center.x,
    )?;
    let y = emitter.number(
        &format!(
            "land_pattern.{}.pad.{}.y",
            pattern.id.as_str(),
            pad.id.as_str()
        ),
        &pad.center.y,
    )?;
    let rotation = emitter.projected_number(
        &format!(
            "land_pattern.{}.pad.{}.rotation",
            pattern.id.as_str(),
            pad.id.as_str()
        ),
        &pad.rotation_degrees,
        &layers.frame.absolute_angle(&pad.rotation_degrees),
    )?;
    let (shape, width, height) = match &pad.shape {
        PadShape::Circle { diameter } => ("circle", diameter, diameter),
        PadShape::Rectangle { width, height } => ("rect", width, height),
        PadShape::RoundedRectangle { width, height, .. } => {
            emitter
                .omissions
                .push(KiCadExportOmission::RoundedRectangleRadius {
                    land_pattern: pattern.id.as_str().to_owned(),
                    pad: pad.id.as_str().to_owned(),
                });
            ("roundrect", width, height)
        }
        PadShape::Obround { width, height } => ("oval", width, height),
        PadShape::Polygon { .. } => ("custom", &Real::one(), &Real::one()),
    };
    let width = emitter.dimension(
        &format!(
            "land_pattern.{}.pad.{}.width",
            pattern.id.as_str(),
            pad.id.as_str()
        ),
        width,
    )?;
    let height = emitter.dimension(
        &format!(
            "land_pattern.{}.pad.{}.height",
            pattern.id.as_str(),
            pad.id.as_str()
        ),
        height,
    )?;
    let pad_type = match (&pad.drill, pad.plating) {
        (None, _) => "smd",
        (Some(_), Plating::NonPlated) => "np_thru_hole",
        (Some(_), _) => "thru_hole",
    };
    write!(
        emitter.board,
        "    (pad {} {pad_type} {shape} (at {x} {y} {rotation}) (size {width} {height}) (layers",
        quote(number)
    )
    .map_err(|_| KiCadExportError::Formatting)?;
    if pad.drill.is_some()
        && pad.copper_layers.len() == layers.conductors.len()
        && layers
            .conductors
            .iter()
            .all(|(_, _, index)| pad.copper_layers.contains(index))
    {
        write!(emitter.board, " \"*.Cu\"").map_err(|_| KiCadExportError::Formatting)?;
    } else {
        for layer in &pad.copper_layers {
            write!(emitter.board, " {}", quote(layers.copper(*layer)?))
                .map_err(|_| KiCadExportError::Formatting)?;
        }
    }
    if pad.drill.is_some() {
        write!(emitter.board, " \"*.Mask\"").map_err(|_| KiCadExportError::Formatting)?;
    }
    write!(emitter.board, ")").map_err(|_| KiCadExportError::Formatting)?;
    if let Some(net) = net {
        write!(
            emitter.board,
            " (net {} {})",
            net_numbers[net],
            quote(net.as_str())
        )
        .map_err(|_| KiCadExportError::Formatting)?;
    }
    if let Some(drill) = &pad.drill {
        match drill {
            DrillShape::Round { diameter } => {
                let diameter = emitter.dimension(
                    &format!(
                        "land_pattern.{}.pad.{}.drill",
                        pattern.id.as_str(),
                        pad.id.as_str()
                    ),
                    diameter,
                )?;
                write!(emitter.board, " (drill {diameter})")
                    .map_err(|_| KiCadExportError::Formatting)?;
            }
            DrillShape::Slot { start, end, width } => {
                if let Some((drill_width, drill_height)) =
                    kicad_oval_slot_dimensions(start, end, width)
                {
                    let drill_width = emitter.dimension(
                        &format!(
                            "land_pattern.{}.pad.{}.drill.width",
                            pattern.id.as_str(),
                            pad.id.as_str()
                        ),
                        &drill_width,
                    )?;
                    let drill_height = emitter.dimension(
                        &format!(
                            "land_pattern.{}.pad.{}.drill.height",
                            pattern.id.as_str(),
                            pad.id.as_str()
                        ),
                        &drill_height,
                    )?;
                    write!(emitter.board, " (drill oval {drill_width} {drill_height})")
                        .map_err(|_| KiCadExportError::Formatting)?;
                } else {
                    let diameter = emitter.dimension(
                        &format!(
                            "land_pattern.{}.pad.{}.drill.projected_diameter",
                            pattern.id.as_str(),
                            pad.id.as_str()
                        ),
                        width,
                    )?;
                    write!(emitter.board, " (drill {diameter})")
                        .map_err(|_| KiCadExportError::Formatting)?;
                    emitter
                        .omissions
                        .push(KiCadExportOmission::RoutedSlotProjectedToRound {
                            land_pattern: pattern.id.as_str().to_owned(),
                            pad: pad.id.as_str().to_owned(),
                        });
                }
            }
        }
    }
    if shape == "roundrect" {
        write!(emitter.board, " (roundrect_rratio 0.25)")
            .map_err(|_| KiCadExportError::Formatting)?;
    }
    if let PadShape::Polygon { vertices } = &pad.shape {
        write!(emitter.board, " (primitives (gr_poly (pts")
            .map_err(|_| KiCadExportError::Formatting)?;
        for (index, point) in vertices.iter().enumerate() {
            let x = layers.emit_x(
                emitter,
                &format!(
                    "land_pattern.{}.pad.{}.vertex[{index}].x",
                    pattern.id.as_str(),
                    pad.id.as_str()
                ),
                &point.x,
            )?;
            let y = emitter.number(
                &format!(
                    "land_pattern.{}.pad.{}.vertex[{index}].y",
                    pattern.id.as_str(),
                    pad.id.as_str()
                ),
                &point.y,
            )?;
            write!(emitter.board, " (xy {x} {y})").map_err(|_| KiCadExportError::Formatting)?;
        }
        write!(emitter.board, ") (width 0) (fill yes)))")
            .map_err(|_| KiCadExportError::Formatting)?;
    }
    if pad.solder_mask_margin.is_some() || pad.paste_margin.is_some() {
        emitter
            .omissions
            .push(KiCadExportOmission::PadMaskOrPasteMargin {
                land_pattern: pattern.id.as_str().to_owned(),
                pad: pad.id.as_str().to_owned(),
            });
    }
    writeln!(emitter.board, ")").map_err(|_| KiCadExportError::Formatting)?;
    Ok(())
}

/// Return overall width and height only when both endpoints are certified opposite and
/// axis aligned through the origin. Add cutter width to the centerline length.
fn kicad_oval_slot_dimensions(
    start: &hyperlattice::Point2,
    end: &hyperlattice::Point2,
    cutter_width: &Real,
) -> Option<(Real, Real)> {
    let centered =
        start.x.predicate_eq(&(-end.x.clone()))? && start.y.predicate_eq(&(-end.y.clone()))?;
    if !centered {
        return None;
    }
    if start.y.predicate_eq(&Real::zero())? && end.y.predicate_eq(&Real::zero())? {
        let length = (end.x.clone() - start.x.clone()).abs();
        return Some((length + cutter_width.clone(), cutter_width.clone()));
    }
    if start.x.predicate_eq(&Real::zero())? && end.x.predicate_eq(&Real::zero())? {
        let length = (end.y.clone() - start.y.clone()).abs();
        return Some((cutter_width.clone(), length + cutter_width.clone()));
    }
    None
}

/// Emit local line, circle, polygon or text artwork on its side-specific layer. The circle
/// end is one radius to the right of its center.
fn emit_land_pattern_graphic(
    emitter: &mut Emitter,
    pattern: &crate::LandPattern,
    graphic: &LandPatternGraphic,
    layers: &FootprintLayers<'_>,
) -> Result<(), KiCadExportError> {
    let prefix = format!(
        "land_pattern.{}.graphic.{}",
        pattern.id.as_str(),
        graphic.id.as_str()
    );
    let layer = quote(&graphic_layer(&graphic.layer, layers)?);
    let stroke = graphic_stroke(emitter, pattern, graphic, &prefix)?;
    match &graphic.primitive {
        LandPatternGraphicPrimitive::Line { start, end } => {
            let x0 = layers.emit_x(emitter, &format!("{prefix}.start.x"), &start.x)?;
            let y0 = emitter.number(&format!("{prefix}.start.y"), &start.y)?;
            let x1 = layers.emit_x(emitter, &format!("{prefix}.end.x"), &end.x)?;
            let y1 = emitter.number(&format!("{prefix}.end.y"), &end.y)?;
            writeln!(
                emitter.board,
                "    (fp_line (start {x0} {y0}) (end {x1} {y1}) (stroke (width {stroke}) (type default)) (layer {layer}))"
            )
            .map_err(|_| KiCadExportError::Formatting)?;
        }
        LandPatternGraphicPrimitive::Circle { center, radius } => {
            let center_x = layers.emit_x(emitter, &format!("{prefix}.center.x"), &center.x)?;
            let center_y = emitter.number(&format!("{prefix}.center.y"), &center.y)?;
            let end_x = emitter.projected_number(
                &format!("{prefix}.end.x"),
                &(&center.x + radius),
                &(layers.frame.x(center.x.clone()) + radius),
            )?;
            writeln!(
                emitter.board,
                "    (fp_circle (center {center_x} {center_y}) (end {end_x} {center_y}) (stroke (width {stroke}) (type default)) (fill none) (layer {layer}))"
            )
            .map_err(|_| KiCadExportError::Formatting)?;
        }
        LandPatternGraphicPrimitive::Polygon { vertices, filled } => {
            write!(emitter.board, "    (fp_poly (pts").map_err(|_| KiCadExportError::Formatting)?;
            for (index, point) in vertices.iter().enumerate() {
                let x = layers.emit_x(emitter, &format!("{prefix}.vertex[{index}].x"), &point.x)?;
                let y = emitter.number(&format!("{prefix}.vertex[{index}].y"), &point.y)?;
                write!(emitter.board, " (xy {x} {y})").map_err(|_| KiCadExportError::Formatting)?;
            }
            let fill = if *filled { "solid" } else { "none" };
            writeln!(
                emitter.board,
                ") (stroke (width {stroke}) (type default)) (fill {fill}) (layer {layer}))"
            )
            .map_err(|_| KiCadExportError::Formatting)?;
        }
        LandPatternGraphicPrimitive::Text {
            text,
            position,
            height,
            rotation_degrees,
        } => {
            let x = layers.emit_x(emitter, &format!("{prefix}.position.x"), &position.x)?;
            let y = emitter.number(&format!("{prefix}.position.y"), &position.y)?;
            let rotation = emitter.projected_number(
                &format!("{prefix}.rotation"),
                rotation_degrees,
                &layers.frame.absolute_angle(rotation_degrees),
            )?;
            let justify = match layers.frame.side {
                BoardSide::Front => "",
                BoardSide::Back => " (justify mirror)",
            };
            let height = emitter.dimension(&format!("{prefix}.height"), height)?;
            writeln!(
                emitter.board,
                "    (fp_text user {} (at {x} {y} {rotation}) (layer {layer}) (effects (font (size {height} {height}) (thickness {stroke})){justify}))",
                quote(text)
            )
            .map_err(|_| KiCadExportError::Formatting)?;
        }
    }
    Ok(())
}

/// Project the explicit width or record the fallback of 0.15 mm before projection.
fn graphic_stroke(
    emitter: &mut Emitter,
    pattern: &crate::LandPattern,
    graphic: &LandPatternGraphic,
    prefix: &str,
) -> Result<String, KiCadExportError> {
    let stroke = if let Some(stroke) = &graphic.stroke_width {
        stroke.clone()
    } else {
        emitter
            .omissions
            .push(KiCadExportOmission::DefaultGraphicStroke {
                land_pattern: pattern.id.as_str().into(),
                graphic: graphic.id.as_str().into(),
            });
        (Real::from(15) / Real::from(100)).expect("100 is a nonzero exact denominator")
    };
    emitter.dimension(&format!("{prefix}.stroke_width"), &stroke)
}

/// Swap mask, paste and silkscreen roles on rear placements. Select fabrication and
/// courtyard by side. Reflect local copper through the stack and preserve
/// Edge.Cuts and custom names.
fn graphic_layer(
    role: &LayerRole,
    layers: &FootprintLayers<'_>,
) -> Result<String, KiCadExportError> {
    let swap = |front: &str, back: &str| match layers.frame.side {
        BoardSide::Front => front.to_owned(),
        BoardSide::Back => back.to_owned(),
    };
    Ok(match role {
        LayerRole::Copper(layer) => layers.copper(*layer)?.into(),
        LayerRole::FrontSolderMask => swap("F.Mask", "B.Mask"),
        LayerRole::BackSolderMask => swap("B.Mask", "F.Mask"),
        LayerRole::FrontPaste => swap("F.Paste", "B.Paste"),
        LayerRole::BackPaste => swap("B.Paste", "F.Paste"),
        LayerRole::FrontSilkscreen => swap("F.SilkS", "B.SilkS"),
        LayerRole::BackSilkscreen => swap("B.SilkS", "F.SilkS"),
        LayerRole::EdgeCuts => "Edge.Cuts".into(),
        LayerRole::Fabrication => swap("F.Fab", "B.Fab"),
        LayerRole::Courtyard => swap("F.CrtYd", "B.CrtYd"),
        LayerRole::Custom(name) => name.clone(),
    })
}

/// Surround text in double quotes and escape backslashes and double quotes in that order.
fn quote(value: &str) -> String {
    format!("\"{}\"", value.replace('\\', "\\\\").replace('"', "\\\""))
}
