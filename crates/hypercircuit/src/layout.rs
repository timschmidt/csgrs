//! Declarative PCB connectivity and layout intent.
//!
//! These objects retain electrical identity, package intent, placement, and
//! manufacturable feature parameters before geometry is materialized. Routes
//! and vias lower to `hyperpath` carriers for certification; the optional
//! `geometry` feature lowers the same retained objects to native Hypercurve regions.

use crate::predicate::{RealPredicateExt as _, UndecidedOrder, required_order};
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

mod route_validation;
/// Strict copper path comparisons and evidence of incomplete validation.
pub use route_validation::{RouteCheck, RouteGeometryError};

mod board_boundary;
/// Retained outline segments and the geometry used for board containment.
pub use board_boundary::{
    BoardBoundaryGeometry, BoardBoundaryGeometryError, BoardContour, BoardContourSegment,
    BoardOutline,
};

use hyperlattice::Point2;

use hyperpath::{
    CubicBezier, ExplicitCircularArc, LinePathSegment, NetId as RoutingNetId, PcbTrace,
    PcbViaStack, SpecctraRoute, SpecctraRouteArc, SpecctraRouteBezier, SweptLineSegment,
    TraceLayer, ViaDrillIntent,
};
use hyperreal::{Real, RealSign};

use crate::{
    BoardId, Circuit, CircuitInstanceId, DifferentialPairId, EscapePolicyId, KeepoutId,
    LandPatternGraphicId, LandPatternId, LengthTuningPatternId, NetClassId, NetId, PadId,
    PhaseTuningGroupId, PinRef, PlacementConstraintId, RouteConstraintRegionId, RouteId,
    RouteRuleRegionId, ViaId, ViaStyleId, ZoneId,
};

/// Manufacturing/display role of a non-routing or routing layer.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum LayerRole {
    /// Copper routing or plane layer.
    Copper(
        /// Footprint-local conductor ID. Rear placement reflects its position
        /// in the physical stack, just as for pad lands.
        #[cfg_attr(
            feature = "interchange",
            serde(with = "crate::interchange::trace_layer")
        )]
        TraceLayer,
    ),
    /// Front solder mask.
    FrontSolderMask,
    /// Back solder mask.
    BackSolderMask,
    /// Front solder paste stencil.
    FrontPaste,
    /// Back solder paste stencil.
    BackPaste,
    /// Front silkscreen.
    FrontSilkscreen,
    /// Back silkscreen.
    BackSilkscreen,
    /// Board outline and routed cut geometry.
    EdgeCuts,
    /// Fabrication documentation.
    Fabrication,
    /// Component courtyard geometry.
    Courtyard,
    /// Named source-specific layer.
    Custom(
        /// Source layer name retained for interchange.
        String,
    ),
}

/// Retained footprint artwork primitive in land-pattern-local coordinates.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub enum LandPatternGraphicPrimitive {
    /// Straight documentation or process line.
    Line {
        /// Local start point.
        #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::point"))]
        start: Point2,
        /// Local end point.
        #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::point"))]
        end: Point2,
    },
    /// Circle defined by center and exact radius.
    Circle {
        /// Local center.
        #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::point"))]
        center: Point2,
        /// Exact radius.
        radius: Real,
    },
    /// Closed polygon, optionally filled by the target layer process.
    Polygon {
        /// Local vertices.
        #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::points"))]
        vertices: Vec<Point2>,
        /// Whether the polygon interior is authored as filled.
        filled: bool,
    },
    /// Retained documentation text.
    Text {
        /// Authored string.
        text: String,
        /// Local anchor.
        #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::point"))]
        position: Point2,
        /// Exact text height.
        height: Real,
        /// Counter-clockwise local rotation in degrees.
        rotation_degrees: Real,
    },
}

/// One source-addressable footprint artwork item.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct LandPatternGraphic {
    /// Stable identity within the land pattern.
    pub id: LandPatternGraphicId,
    /// Manufacturing/documentation layer role.
    pub layer: LayerRole,
    /// Optional exact stroke width; filled polygons need no stroke.
    pub stroke_width: Option<Real>,
    /// Retained local primitive.
    pub primitive: LandPatternGraphicPrimitive,
}

/// Physical kind of one ordered stackup layer.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum StackupLayerKind {
    /// Conductive layer with a stable routing index.
    Conductor(
        /// Index used by traces, zones and contiguous via spans.
        #[cfg_attr(
            feature = "interchange",
            serde(with = "crate::interchange::trace_layer")
        )]
        TraceLayer,
    ),
    /// Nonconductive laminate, prepreg, or core.
    Dielectric,
    /// Solder-mask or coverlay dielectric.
    SolderMask,
    /// Other retained material layer.
    Custom(
        /// Material classification supplied by the source stackup.
        String,
    ),
}

/// One exact-thickness layer in an ordered board stackup.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct StackupLayer {
    /// Human-readable stable layer name.
    pub name: String,
    /// Physical layer kind.
    pub kind: StackupLayerKind,
    /// Exact thickness in the design's authored length unit.
    pub thickness: Real,
    /// Material-library handle, such as `hyperphysics:material/fr4`.
    pub material: Option<String>,
}

/// Ordered physical PCB stackup.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PcbStackup {
    /// Layers ordered from the front surface to the back surface.
    pub layers: Vec<StackupLayer>,
}

impl PcbStackup {
    /// Map a local copper ID to the board, or invert that mapping on import.
    /// On a stack with distinct IDs this is an involution. Front placement
    /// preserves each position and rear placement exchanges opposite positions,
    /// skipping all nonconductors. A lone or middle conductor maps to itself.
    /// Return `None` for an absent ID. Layout validation rejects duplicate IDs.
    pub(crate) fn placed_layer(&self, layer: TraceLayer, side: BoardSide) -> Option<TraceLayer> {
        match side {
            BoardSide::Front => self.conductor_ids().find(|&id| id == layer),
            BoardSide::Back => self
                .reflected_layers()
                .find_map(|(local, board)| (local == layer).then_some(board)),
        }
    }

    /// Enumerate conductors in physical stack order, skipping dielectric,
    /// mask and custom layers regardless of their names or thicknesses.
    fn conductor_ids(&self) -> impl DoubleEndedIterator<Item = TraceLayer> + '_ {
        self.layers.iter().filter_map(|entry| match entry.kind {
            StackupLayerKind::Conductor(id) => Some(id),
            _ => None,
        })
    }

    /// Pair local and rear-mounted conductors by opposite physical positions.
    /// A layout assembly can index the same permutation once for all modules.
    pub(crate) fn reflected_layers(&self) -> impl Iterator<Item = (TraceLayer, TraceLayer)> + '_ {
        self.conductor_ids().zip(self.conductor_ids().rev())
    }

    /// Creates a one-copper-layer stackup for simple prototypes.
    pub fn single_layer(thickness: Real, material: Option<String>) -> Self {
        Self {
            layers: vec![StackupLayer {
                name: "F.Cu".into(),
                kind: StackupLayerKind::Conductor(TraceLayer(0)),
                thickness,
                material,
            }],
        }
    }

    /// Creates a conventional two-copper-layer stackup with one dielectric core.
    pub fn two_layer(
        copper_thickness: Real,
        dielectric_thickness: Real,
        copper_material: Option<String>,
        dielectric_material: Option<String>,
    ) -> Self {
        Self {
            layers: vec![
                StackupLayer {
                    name: "F.Cu".into(),
                    kind: StackupLayerKind::Conductor(TraceLayer(0)),
                    thickness: copper_thickness.clone(),
                    material: copper_material.clone(),
                },
                StackupLayer {
                    name: "dielectric 1".into(),
                    kind: StackupLayerKind::Dielectric,
                    thickness: dielectric_thickness,
                    material: dielectric_material,
                },
                StackupLayer {
                    name: "B.Cu".into(),
                    kind: StackupLayerKind::Conductor(TraceLayer(1)),
                    thickness: copper_thickness,
                    material: copper_material,
                },
            ],
        }
    }
}

/// Compare contour or artwork endpoints under the strict policy.
/// An undecided X comparison returns early, as does a proved X mismatch.
fn points_equal(first: &Point2, second: &Point2) -> Option<bool> {
    Some(first.x.predicate_eq(&second.x)? && first.y.predicate_eq(&second.y)?)
}

/// Board side used for component placement and generated documentation.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BoardSide {
    /// Front/top surface.
    Front,
    /// Back/bottom surface.
    Back,
}

impl BoardSide {
    /// Return the mounted face after a physical local-X reflection of the containing board.
    pub(crate) fn after_reflection(self, reflected: bool) -> Self {
        match (reflected, self) {
            (false, side) => side,
            (true, Self::Front) => Self::Back,
            (true, Self::Back) => Self::Front,
        }
    }
}

/// Retained pad land shape in footprint-local coordinates.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub enum PadShape {
    /// Circular land with exact diameter.
    Circle {
        /// Full copper diameter about the pad center.
        diameter: Real,
    },
    /// Axis-aligned rectangular land before placement rotation.
    Rectangle {
        /// Full extent along the unrotated pad X axis.
        width: Real,
        /// Full extent along the unrotated pad Y axis.
        height: Real,
    },
    /// Rounded rectangle with an exact corner radius.
    RoundedRectangle {
        /// Full extent along the unrotated pad X axis.
        width: Real,
        /// Full extent along the unrotated pad Y axis.
        height: Real,
        /// Radius of each circular corner before rotation.
        corner_radius: Real,
    },
    /// Capsule/obround land.
    Obround {
        /// Full extent along the unrotated pad X axis.
        width: Real,
        /// Full extent along the unrotated pad Y axis.
        height: Real,
    },
    /// Arbitrary retained polygon relative to the pad center.
    Polygon {
        /// Ordered boundary points in the local pad frame.
        #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::points"))]
        vertices: Vec<Point2>,
    },
}

/// Fabrication intent for a drilled or routed hole.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Plating {
    /// Hole wall is plated and electrically conductive.
    Plated,
    /// Hole is explicitly non-plated.
    NonPlated,
    /// Source did not retain plating intent.
    Unspecified,
}

/// Solder-mask treatment for one via on one board surface.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub enum ViaMaskDisposition {
    /// The source did not retain whether this surface is opened or tented.
    Unspecified,
    /// Solder mask covers the via land on this surface.
    Tented,
    /// Emit a circular opening around the copper land with this exact radial margin.
    Open {
        /// Added to the land radius. The resulting diameter must be positive.
        margin: Real,
    },
}

/// Independently retained front/back solder-mask intent for a via.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct ViaMaskIntent {
    /// Front surface treatment when the via reaches the front copper layer.
    pub front: ViaMaskDisposition,
    /// Back surface treatment when the via reaches the back copper layer.
    pub back: ViaMaskDisposition,
}

impl Default for ViaMaskIntent {
    /// Leave both surfaces unspecified so no opening or tent is inferred.
    fn default() -> Self {
        Self {
            front: ViaMaskDisposition::Unspecified,
            back: ViaMaskDisposition::Unspecified,
        }
    }
}

impl ViaMaskIntent {
    /// Explicitly tents the via on both board surfaces.
    pub fn tented() -> Self {
        Self {
            front: ViaMaskDisposition::Tented,
            back: ViaMaskDisposition::Tented,
        }
    }

    /// Opens the via on both surfaces with one exact radial margin.
    pub fn open(margin: Real) -> Self {
        Self {
            front: ViaMaskDisposition::Open {
                margin: margin.clone(),
            },
            back: ViaMaskDisposition::Open { margin },
        }
    }
}

/// Drill or routed-slot shape attached to a pad stack.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub enum DrillShape {
    /// Round drill hit.
    Round {
        /// Circular opening diameter at the pad center.
        diameter: Real,
    },
    /// Routed slot described by a local centerline and cutter width.
    Slot {
        /// First cutter center relative to the pad center before rotation.
        #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::point"))]
        start: Point2,
        /// Last cutter center in the same pad frame.
        #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::point"))]
        end: Point2,
        /// Cutter diameter along the slot, including both round ends.
        width: Real,
    },
}

/// One pad in a reusable land pattern.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct LandPatternPad {
    /// Stable pad name/number.
    pub id: PadId,
    /// Footprint-local pad center.
    #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::point"))]
    pub center: Point2,
    /// Counter-clockwise rotation around the pad center in exact degrees.
    pub rotation_degrees: Real,
    /// Conductor IDs carrying lands in the front-facing pattern. Rear placement
    /// reflects conductor positions in stack order. IDs need not be consecutive.
    /// A drilled pad may select only a subset of the stack.
    #[cfg_attr(
        feature = "interchange",
        serde(with = "crate::interchange::trace_layers")
    )]
    pub copper_layers: Vec<TraceLayer>,
    /// Retained copper shape.
    pub shape: PadShape,
    /// Optional drill or routed slot.
    pub drill: Option<DrillShape>,
    /// Retained plating intent for the drill.
    pub plating: Plating,
    /// Exact solder-mask expansion; `None` delegates to downstream policy.
    pub solder_mask_margin: Option<Real>,
    /// Exact paste expansion/reduction; `None` delegates to downstream policy.
    pub paste_margin: Option<Real>,
}

/// Physical quantity checked in the local pad frame.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PadDimension {
    /// Diameter of a circular land.
    Diameter,
    /// Full extent of the land along local X.
    Width,
    /// Full extent of the land along local Y.
    Height,
    /// Corner radius bounded by half of each extent.
    CornerRadius,
    /// Finished diameter of a round opening.
    DrillDiameter,
    /// Diameter of the cutter along a routed slot.
    SlotWidth,
}

impl std::fmt::Display for PadDimension {
    /// Distinguish copper dimensions from the size of an opening.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::Diameter => "diameter",
            Self::Width => "width",
            Self::Height => "height",
            Self::CornerRadius => "corner radius",
            Self::DrillDiameter => "drill diameter",
            Self::SlotWidth => "slot width",
        })
    }
}

/// First failed condition on a retained pad, independent of any particular stackup.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PadGeometryError {
    /// A land extent or cutter size is zero or negative.
    NonPositive(
        /// Dimension whose positive sign was disproved.
        PadDimension,
    ),
    /// A rounded corner is negative or exceeds half of either extent.
    CornerRadius,
    /// Fewer than three vertices were supplied for a polygonal land.
    TooFewVertices,
    /// The strict policy could not certify a required comparison.
    Undecided {
        /// Dimension whose validity is still open.
        field: PadDimension,
        /// Refinement or proof requested by Hyperlimit.
        needed: hyperlimit::RefinementNeed,
        /// Stage reached before the decision stopped.
        stage: hyperlimit::Escalation,
    },
    /// A shared work limit or cancellation stopped the check.
    WorkDenied(
        /// First denial in the enclosing solver scope.
        hypersolve::work_budget::BudgetExceeded,
    ),
}

impl std::fmt::Display for PadGeometryError {
    /// Identify the failed dimension, unresolved predicate or work limit.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NonPositive(field) => write!(f, "pad {field} must be positive"),
            Self::CornerRadius => {
                f.write_str("pad radius must lie between zero and half the shorter extent")
            }
            Self::TooFewVertices => f.write_str("pad polygon requires at least three vertices"),
            Self::Undecided {
                field,
                needed,
                stage,
            } => write!(f, "pad {field} needs {needed:?} at {stage:?}"),
            Self::WorkDenied(error) => error.fmt(f),
        }
    }
}

impl std::error::Error for PadGeometryError {
    /// Preserve the solver's original receipt on work denial.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::WorkDenied(error) => Some(error),
            _ => None,
        }
    }
}

/// Source of a failed geometry check, shared by board consumers even for unplaced patterns.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PadGeometryIssue {
    /// Pattern containing the affected land.
    pub land_pattern: LandPatternId,
    /// Local pad to correct or retry.
    pub pad: PadId,
    /// Original failure before placement or conversion.
    pub error: PadGeometryError,
}

impl std::fmt::Display for PadGeometryIssue {
    /// Prefix the dimension diagnostic with the local pad and footprint names.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "pattern {} pad {} ({})",
            self.land_pattern.as_str(),
            self.pad.as_str(),
            self.error
        )
    }
}

impl std::error::Error for PadGeometryIssue {
    /// Keep the original decision or solver diagnostic inspectable.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        Some(&self.error)
    }
}

impl LandPatternPad {
    /// Require positive spans and cutter sizes under STRICT. A zero corner
    /// radius gives square corners. Check polygon arity here, leaving filled
    /// topology, annular rings and clearance to geometry and process checks.
    /// Stackup references require a board and are checked by `PcbLayout::validate`.
    pub(crate) fn validate_geometry(&self) -> Result<(), PadGeometryError> {
        let check_work = || {
            hypersolve::work_budget::exhaustion()
                .map_or(Ok(()), |error| Err(PadGeometryError::WorkDenied(error)))
        };
        check_work()?;
        let decide = |field, result: Result<bool, UndecidedOrder>| {
            check_work()?;
            result.map_err(
                |UndecidedOrder { needed, stage }| PadGeometryError::Undecided {
                    field,
                    needed,
                    stage,
                },
            )
        };
        // Compare against a shared zero through the same strict order
        // used for radius bounds. Rational inputs take the borrowed path.
        let zero = Real::zero();
        let positive = |field, value: &Real| {
            if decide(field, required_order(value, &zero).map(Ordering::is_gt))? {
                Ok(())
            } else {
                Err(PadGeometryError::NonPositive(field))
            }
        };
        match &self.shape {
            PadShape::Circle { diameter } => positive(PadDimension::Diameter, diameter)?,
            PadShape::Rectangle { width, height }
            | PadShape::Obround { width, height }
            | PadShape::RoundedRectangle { width, height, .. } => {
                positive(PadDimension::Width, width)?;
                positive(PadDimension::Height, height)?;
                if let PadShape::RoundedRectangle { corner_radius, .. } = &self.shape {
                    let twice = corner_radius + corner_radius;
                    if !decide(
                        PadDimension::CornerRadius,
                        orders_hold(
                            [(&zero, corner_radius), (&twice, width), (&twice, height)],
                            |order| !order.is_gt(),
                        ),
                    )? {
                        return Err(PadGeometryError::CornerRadius);
                    }
                }
            }
            PadShape::Polygon { vertices } => {
                if vertices.len() < 3 {
                    return Err(PadGeometryError::TooFewVertices);
                }
            }
        }
        match &self.drill {
            Some(DrillShape::Round { diameter }) => positive(PadDimension::DrillDiameter, diameter),
            Some(DrillShape::Slot { width, .. }) => positive(PadDimension::SlotWidth, width),
            None => Ok(()),
        }
    }

    /// Check a physical layer filter after placement. An absent filter shows
    /// even pads without copper. Validate every reference, including those
    /// after a match, and return `None` on an unknown conductor.
    pub(crate) fn visible_on_layer(
        &self,
        stackup: &PcbStackup,
        side: BoardSide,
        selected: Option<TraceLayer>,
    ) -> Option<bool> {
        let mut visible = selected.is_none();
        for &layer in &self.copper_layers {
            visible |= Some(stackup.placed_layer(layer, side)?) == selected;
        }
        Some(visible)
    }
}

/// Mapping from an electrical pin to one or more physical pads.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PadPinMap {
    /// Logical package pin.
    pub pin: PinRef,
    /// Physical pad implementing that pin.
    pub pad: PadId,
}

/// Retained external package-model container.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Pcb3dModelFormat {
    /// Legacy handle whose container was not declared.
    Unspecified,
    /// Wavefront OBJ triangle/polygon mesh.
    WavefrontObj,
    /// ISO 10303 STEP B-rep or assembly.
    Step,
    /// VRML/WRL scene.
    Vrml,
    /// glTF 2.0 scene.
    Gltf,
}

/// Infer a container from the ASCII case-insensitive suffix of the entire handle.
/// Recognizes OBJ, STEP/STP, WRL/VRML and glTF/GLB. Other endings, including
/// trailing queries, can leave the format unspecified. No content is read.
pub(crate) fn pcb_3d_model_format_from_uri(uri: &str) -> Pcb3dModelFormat {
    let lower = uri.to_ascii_lowercase();
    if lower.ends_with(".obj") {
        Pcb3dModelFormat::WavefrontObj
    } else if lower.ends_with(".step") || lower.ends_with(".stp") {
        Pcb3dModelFormat::Step
    } else if lower.ends_with(".wrl") || lower.ends_with(".vrml") {
        Pcb3dModelFormat::Vrml
    } else if lower.ends_with(".gltf") || lower.ends_with(".glb") {
        Pcb3dModelFormat::Gltf
    } else {
        Pcb3dModelFormat::Unspecified
    }
}

/// Exact footprint-local transform applied after loading an external model.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct Pcb3dModelTransform {
    /// Translation along footprint-local X.
    pub offset_x: Real,
    /// Translation along footprint-local Y.
    pub offset_y: Real,
    /// Translation above the local mounting plane.
    pub offset_z: Real,
    /// Rotation around local X in degrees.
    pub rotate_x_degrees: Real,
    /// Rotation around local Y in degrees.
    pub rotate_y_degrees: Real,
    /// Rotation around local Z in degrees.
    pub rotate_z_degrees: Real,
    /// Nonzero local X scale.
    pub scale_x: Real,
    /// Nonzero local Y scale.
    pub scale_y: Real,
    /// Nonzero local Z scale.
    pub scale_z: Real,
}

impl Default for Pcb3dModelTransform {
    /// Apply unit scale and zero rotation and translation on every axis.
    fn default() -> Self {
        Self {
            offset_x: Real::zero(),
            offset_y: Real::zero(),
            offset_z: Real::zero(),
            rotate_x_degrees: Real::zero(),
            rotate_y_degrees: Real::zero(),
            rotate_z_degrees: Real::zero(),
            scale_x: Real::one(),
            scale_y: Real::one(),
            scale_z: Real::one(),
        }
    }
}

/// Resolver-addressable external package model with explicit format/transform.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct Pcb3dModelReference {
    /// Stable URI or package-store handle; HyperCircuit does not assume a filesystem.
    pub uri: String,
    /// Retained container, which an importer may infer from the URI suffix.
    pub format: Pcb3dModelFormat,
    /// Exact transform from model coordinates into footprint-local coordinates.
    pub transform: Pcb3dModelTransform,
}

/// Review envelope for a package body.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct LandPatternBody {
    /// Footprint-local closed body envelope used for native 3D review.
    #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::points"))]
    pub outline: Vec<Point2>,
    /// Exact body height above its mounting standoff.
    pub height: Real,
    /// Exact standoff from the board surface to the body envelope.
    pub standoff: Real,
}

/// Reusable PCB land pattern independent of component placement and nets.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct LandPattern {
    /// Stable land-pattern id or library handle.
    pub id: LandPatternId,
    /// Physical pads.
    pub pads: Vec<LandPatternPad>,
    /// Logical pin-to-pad mapping. Multiple pads may intentionally map to one pin.
    pub pin_map: Vec<PadPinMap>,
    /// Silkscreen, fabrication, courtyard, mask, paste, or custom artwork.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub graphics: Vec<LandPatternGraphic>,
    /// Optional native fallback envelope for review and DRC.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub body: Option<LandPatternBody>,
    /// Zero or more resolver-addressable package models, independent of the fallback envelope.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub models: Vec<Pcb3dModelReference>,
}

/// Placement of one logical circuit instance using a retained land pattern.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct PcbPlacement {
    /// Logical circuit instance being placed.
    pub instance: CircuitInstanceId,
    /// Reusable land pattern used by the instance.
    pub land_pattern: LandPatternId,
    /// Board-space origin of the footprint.
    #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::point"))]
    pub position: Point2,
    /// Counter-clockwise rotation in exact degrees.
    pub rotation_degrees: Real,
    /// Physical board side.
    pub side: BoardSide,
}

impl PcbPlacement {
    /// Transforms a footprint-local point into exact board coordinates.
    ///
    /// Back-side placement mirrors local X before applying the authored
    /// counter-clockwise rotation, matching pad materialization.
    pub fn transform_point(&self, point: &Point2) -> Point2 {
        let local_x = match self.side {
            BoardSide::Front => point.x.clone(),
            BoardSide::Back => -point.x.clone(),
        };
        let radians = self.rotation_degrees.clone().to_radians();
        let sin = radians.clone().sin();
        let cos = radians.cos();
        Point2::new(
            local_x.clone() * cos.clone() - point.y.clone() * sin.clone() + self.position.x.clone(),
            local_x * sin + point.y.clone() * cos + self.position.y.clone(),
        )
    }

    /// Maps a board-space point back into this footprint's exact local coordinates.
    ///
    /// This is the exact inverse of [`Self::transform_point`], including the
    /// back-side mirror. It lets placement-aware clearance and editing logic
    /// consume the same retained transform semantics as materialization.
    pub fn inverse_transform_point(&self, point: &Point2) -> Point2 {
        let dx = point.x.clone() - self.position.x.clone();
        let dy = point.y.clone() - self.position.y.clone();
        let radians = self.rotation_degrees.clone().to_radians();
        let sin = radians.clone().sin();
        let cos = radians.cos();
        let mut x = dx.clone() * cos.clone() + dy.clone() * sin.clone();
        let y = -dx * sin + dy * cos;
        if self.side == BoardSide::Back {
            x = -x;
        }
        Point2::new(x, y)
    }
}

/// Physical reference point for a placement distance constraint.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum PlacementAnchor {
    /// The retained footprint origin of one placed instance.
    Instance(
        /// Placed component whose footprint origin serves as the anchor.
        CircuitInstanceId,
    ),
    /// The centroid of every physical pad mapped to one logical pin.
    Pin {
        /// Placed component carrying the logical pin.
        instance: CircuitInstanceId,
        /// Bound pin whose mapped pad centers receive equal weight.
        pin: PinRef,
    },
    /// The transformed center of one named physical pad.
    Pad {
        /// Placed component selecting the land pattern.
        instance: CircuitInstanceId,
        /// Local pad identity within that pattern.
        pad: PadId,
    },
}

impl PlacementAnchor {
    /// Borrow the placement key without looking up a pad or computing a centroid.
    pub(crate) fn instance(&self) -> &CircuitInstanceId {
        match self {
            Self::Instance(instance) | Self::Pin { instance, .. } | Self::Pad { instance, .. } => {
                instance
            }
        }
    }
}

/// Exact relational or regional component-placement intent.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub enum PlacementConstraintKind {
    /// Pin one instance origin to an exact board coordinate.
    Fixed {
        /// Component whose origin this equation drives.
        instance: CircuitInstanceId,
        /// Absolute origin in board coordinates, independent of rotation.
        #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::point"))]
        position: Point2,
    },
    /// Place one instance at an exact offset from another resolved instance.
    Relative {
        /// Component whose origin this equation drives.
        instance: CircuitInstanceId,
        /// Distinct component whose resolved origin supplies the reference.
        anchor: CircuitInstanceId,
        /// Displacement in board axes, independent of anchor orientation.
        #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::point"))]
        offset: Point2,
    },
    /// Require instance origins to share one X coordinate.
    AlignX {
        /// At least two entries whose resolved X coordinates must coincide.
        instances: Vec<CircuitInstanceId>,
    },
    /// Require instance origins to share one Y coordinate.
    AlignY {
        /// At least two entries whose resolved Y coordinates must coincide.
        instances: Vec<CircuitInstanceId>,
    },
    /// Require an instance origin inside an inclusive axis-aligned region.
    Within {
        /// Component tested at its origin, regardless of body extent.
        instance: CircuitInstanceId,
        /// Inclusive lower bounds on both board coordinates.
        #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::point"))]
        min: Point2,
        /// Inclusive upper bounds, each at least its corresponding minimum.
        #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::point"))]
        max: Point2,
    },
    /// Require two physical placement anchors to be no farther apart than `maximum`.
    WithinDistance {
        /// First transformed origin, pad center or pin centroid.
        subject: PlacementAnchor,
        /// Second point in the same board frame.
        anchor: PlacementAnchor,
        /// Positive inclusive distance limit, squared for comparison.
        maximum: Real,
    },
    /// Restrict one instance to an authored set of exact rotations.
    AllowedRotations {
        /// Component whose placement angle is constrained.
        instance: CircuitInstanceId,
        /// Nonempty list of literal angles compared without reduction modulo 360.
        rotations_degrees: Vec<Real>,
    },
    /// Restrict one instance to one or both physical board sides.
    AllowedSides {
        /// Component whose mounting face is constrained.
        instance: CircuitInstanceId,
        /// Nonempty list of accepted mounting faces.
        sides: Vec<BoardSide>,
    },
}

/// Stable source-addressable placement constraint.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct PlacementConstraint {
    /// Stable authored constraint identity.
    pub id: PlacementConstraintId,
    /// Retained constraint equation/predicate.
    pub kind: PlacementConstraintKind,
}

/// Unsatisfied result from exact placement resolution.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum PlacementResolutionIssue {
    /// Source layout failed structural validation.
    InvalidLayout,
    /// Local land or drill geometry could not be admitted.
    PadGeometry(
        /// Pattern, pad and original geometry failure.
        Box<crate::PadGeometryIssue>,
    ),
    /// Structural route validation stopped before placement could begin.
    RouteGeometry(
        /// Original path identity and comparison or solver refusal.
        RouteGeometryError,
    ),
    /// Strict comparison did not determine whether a constraint holds.
    Undecided {
        /// Constraint whose first unresolved comparison remains necessary.
        constraint: PlacementConstraintId,
        /// Additional capability requested by Hyperlimit.
        needed: hyperlimit::RefinementNeed,
        /// Last decision stage.
        stage: hyperlimit::Escalation,
    },
    /// Relative placement dependencies contain a cycle.
    RelativeCycle(
        /// First repeated instance on the offending dependency path.
        CircuitInstanceId,
    ),
    /// Resolved origins do not share the required X coordinate.
    MisalignedX(
        /// Alignment rule with a proved X mismatch.
        PlacementConstraintId,
    ),
    /// Resolved origins do not share the required Y coordinate.
    MisalignedY(
        /// Alignment rule with a proved Y mismatch.
        PlacementConstraintId,
    ),
    /// Resolved origin is outside the required region.
    OutsideRegion(
        /// Region rule with at least one violated coordinate bound.
        PlacementConstraintId,
    ),
    /// Resolved physical anchors are farther apart than the authored maximum.
    OutsideDistance(
        /// Distance rule whose squared limit was exceeded.
        PlacementConstraintId,
    ),
    /// Resolved rotation is absent from the allowed set.
    DisallowedRotation(
        /// Rule for which every listed angle differs from the placement.
        PlacementConstraintId,
    ),
    /// Resolved physical side is absent from the allowed set.
    DisallowedSide(
        /// Rule omitting the mounted face.
        PlacementConstraintId,
    ),
}

/// Deterministically resolved placements plus exact constraint evidence.
#[derive(Clone, Debug, PartialEq)]
pub struct PlacementResolutionReport {
    /// Placements in authored order. Unresolved origins keep their input values.
    pub placements: Vec<PcbPlacement>,
    /// Validation failures, dependency cycles, proved violations and undecided checks.
    pub issues: Vec<PlacementResolutionIssue>,
}

impl PlacementResolutionReport {
    /// True when every retained placement constraint was exactly satisfied.
    pub fn is_satisfied(&self) -> bool {
        self.issues.is_empty()
    }
}

/// Retained routed copper centerline with one exact width and net identity.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct PcbRoute {
    /// Stable route id.
    pub id: RouteId,
    /// Logical net carried by the route.
    pub net: NetId,
    /// Copper routing layer.
    #[cfg_attr(
        feature = "interchange",
        serde(with = "crate::interchange::trace_layer")
    )]
    pub layer: TraceLayer,
    /// Exact finished copper width.
    pub width: Real,
    /// Ordered connected centerline segments.
    #[cfg_attr(
        feature = "interchange",
        serde(with = "crate::interchange::route_segments")
    )]
    pub segments: Vec<PcbRouteSegment>,
}

/// One ordered exact centerline segment in a semantic PCB route.
#[derive(Clone, Debug, PartialEq)]
pub enum PcbRouteSegment {
    /// Straight segment owned by hyperpath.
    Line(
        /// Directed endpoints of the straight centerline.
        LinePathSegment,
    ),
    /// Directed circular arc with Hyperpath incidence and chord receipts.
    /// Exact native replay requires certified endpoints.
    CircularArc(
        /// Retained circle, endpoints and traversal direction.
        ExplicitCircularArc,
    ),
    /// Exact polynomial cubic Bezier owned by hyperpath.
    CubicBezier(
        /// Ordered control points defining the cubic centerline.
        CubicBezier,
    ),
}

impl From<LinePathSegment> for PcbRouteSegment {
    /// Wrap the directed line without changing its endpoints.
    fn from(segment: LinePathSegment) -> Self {
        Self::Line(segment)
    }
}

impl From<ExplicitCircularArc> for PcbRouteSegment {
    /// Retain the selected circular arc and its direction.
    fn from(arc: ExplicitCircularArc) -> Self {
        Self::CircularArc(arc)
    }
}

impl From<CubicBezier> for PcbRouteSegment {
    /// Keep the cubic control polygon without tessellation.
    fn from(bezier: CubicBezier) -> Self {
        Self::CubicBezier(bezier)
    }
}

impl PcbRouteSegment {
    /// Exact start point.
    pub fn start(&self) -> &Point2 {
        match self {
            Self::Line(segment) => segment.start(),
            Self::CircularArc(arc) => arc.start(),
            Self::CubicBezier(bezier) => bezier.start(),
        }
    }

    /// Exact end point.
    pub fn end(&self) -> &Point2 {
        match self {
            Self::Line(segment) => segment.end(),
            Self::CircularArc(arc) => arc.end(),
            Self::CubicBezier(bezier) => bezier.end(),
        }
    }
}

impl PcbRoute {
    /// Assign the supplied net alias and collect lines, arcs and cubics separately.
    /// Order survives within each family. Keep the source for mixed traversal
    /// and route identity. A rejected line sweep returns its construction error.
    /// Curve widths and segment junctions need separate layout validation.
    pub fn to_hyperpath(&self, net: RoutingNetId) -> Result<SpecctraRoute, &'static str> {
        let mut traces = Vec::new();
        let mut arcs = Vec::new();
        let mut beziers = Vec::new();
        for segment in &self.segments {
            match segment {
                PcbRouteSegment::Line(segment) => {
                    let swept = SweptLineSegment::new(
                        segment.clone(),
                        self.width.clone(),
                        crate::PREDICATE_POLICY,
                    )?;
                    traces.push(PcbTrace::new(
                        net,
                        self.layer,
                        swept,
                        crate::PREDICATE_POLICY,
                    ));
                }
                PcbRouteSegment::CircularArc(arc) => arcs.push(SpecctraRouteArc {
                    net,
                    layer: self.layer,
                    arc: arc.clone(),
                    width: self.width.clone(),
                }),
                PcbRouteSegment::CubicBezier(bezier) => beziers.push(SpecctraRouteBezier {
                    net,
                    layer: self.layer,
                    bezier: bezier.clone(),
                    width: self.width.clone(),
                }),
            }
        }
        Ok(SpecctraRoute::with_curves(
            traces,
            Vec::new(),
            arcs,
            beziers,
        ))
    }
}

/// Require a land on every indexed conductor in the inclusive span.
/// The caller chooses whether a single-layer span is meaningful.
pub(crate) fn conductor_span_present(
    first: TraceLayer,
    last: TraceLayer,
    has_conductor: impl Fn(TraceLayer) -> bool,
) -> bool {
    first <= last && (first.0..=last.0).all(|index| has_conductor(TraceLayer(index)))
}

/// Retained via connecting a contiguous copper-layer span.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct PcbVia {
    /// Stable via id.
    pub id: ViaId,
    /// Logical net carried by the via.
    pub net: NetId,
    /// Inclusive first connected copper layer.
    #[cfg_attr(
        feature = "interchange",
        serde(with = "crate::interchange::trace_layer")
    )]
    pub start_layer: TraceLayer,
    /// Inclusive last connected copper layer.
    #[cfg_attr(
        feature = "interchange",
        serde(with = "crate::interchange::trace_layer")
    )]
    pub end_layer: TraceLayer,
    /// Board-space via center.
    #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::point"))]
    pub center: Point2,
    /// Exact copper land diameter.
    pub land_diameter: Real,
    /// Exact drill diameter.
    pub drill_diameter: Real,
    /// Retained plating intent.
    pub plating: Plating,
    /// Independent front/back solder-mask opening or tenting intent.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub mask: ViaMaskIntent,
}

impl PcbVia {
    /// Build a via stack using the supplied alias, span, geometry and plating.
    /// Forward construction failures. Retain the source for the via identity,
    /// mask treatments and validation against the actual board stackup.
    pub fn to_hyperpath(&self, net: RoutingNetId) -> Result<PcbViaStack, &'static str> {
        let intent = match self.plating {
            Plating::Plated => ViaDrillIntent::Plated,
            Plating::NonPlated => ViaDrillIntent::NonPlated,
            Plating::Unspecified => ViaDrillIntent::Unspecified,
        };
        PcbViaStack::with_drill_intent(
            net,
            self.start_layer,
            self.end_layer,
            self.center.clone(),
            self.land_diameter.clone(),
            self.drill_diameter.clone(),
            intent,
            crate::PREDICATE_POLICY,
        )
    }
}

/// Retained fill pattern for a copper zone.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub enum CopperZoneFill {
    /// Continuous copper after clearance and connection realization.
    Solid,
    /// Parallel exact-width copper stripes clipped to the zone boundary.
    Hatched {
        /// Exact copper stripe width.
        line_width: Real,
        /// Exact clear gap between adjacent stripes.
        gap: Real,
        /// Counter-clockwise stripe angle in exact degrees.
        angle_degrees: Real,
    },
}

/// Connection policy between a zone and same-net pads or vias.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub enum CopperZoneConnection {
    /// Same-net pads and vias merge directly into the pour.
    Solid,
    /// Same-net pads and vias receive the ordinary zone clearance.
    Isolated,
    /// Same-net pads and vias connect through equally spaced radial spokes.
    ThermalRelief {
        /// Exact air gap surrounding the land outside spokes.
        air_gap: Real,
        /// Exact spoke width.
        spoke_width: Real,
        /// Number of equally spaced spokes.
        spoke_count: u8,
    },
}

/// Deterministic removal policy for disconnected or undersized pour islands.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct CopperZoneIslandPolicy {
    /// Remove islands that do not intersect retained same-net copper on this layer.
    pub remove_unconnected: bool,
    /// When present, remove only unconnected islands smaller than this exact area.
    pub minimum_area: Option<Real>,
}

impl CopperZoneIslandPolicy {
    /// Retains every island produced by clearance and connection realization.
    pub const fn retain_all() -> Self {
        Self {
            remove_unconnected: false,
            minimum_area: None,
        }
    }

    /// Removes islands without a same-net pad, via, route, or prior zone connection.
    pub const fn remove_unconnected() -> Self {
        Self {
            remove_unconnected: true,
            minimum_area: None,
        }
    }

    /// Limits removal to unconnected islands below an exact filled-area threshold.
    pub fn with_minimum_area(mut self, minimum_area: Real) -> Self {
        self.minimum_area = Some(minimum_area);
        self
    }
}

impl Default for CopperZoneIslandPolicy {
    /// Keep disconnected islands without imposing a minimum area.
    fn default() -> Self {
        Self::retain_all()
    }
}

/// Deterministic square-grid stitching-via realization policy for one zone.
/// The span must include the zone and have a conductor at every index.
/// Copper keepouts on any of those conductors constrain the land clearance.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct CopperZoneStitchingPolicy {
    /// Exact center-to-center pitch in both board axes.
    pub pitch: Real,
    /// Exact copper/keepout inset beyond the generated via land radius.
    pub edge_clearance: Real,
    /// Inclusive first connected copper layer.
    #[cfg_attr(
        feature = "interchange",
        serde(with = "crate::interchange::trace_layer")
    )]
    pub start_layer: TraceLayer,
    /// Inclusive last connected copper layer.
    #[cfg_attr(
        feature = "interchange",
        serde(with = "crate::interchange::trace_layer")
    )]
    pub end_layer: TraceLayer,
    /// Exact generated copper land diameter.
    pub land_diameter: Real,
    /// Exact generated plated drill diameter.
    pub drill_diameter: Real,
    /// Independent surface mask intent copied to every generated via.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub mask: ViaMaskIntent,
    /// Hard deterministic output bound. Reaching it before a remaining candidate yields a partial grid.
    pub maximum_vias: usize,
    /// Optional limit on examined centers for this zone in one realization,
    /// counting accepted and rejected sites. An additional required site fails
    /// the realization atomically. Omitted in historical layouts.
    #[cfg_attr(
        feature = "interchange",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub maximum_candidates: Option<usize>,
}

/// Authored copper-pour boundary and retained fill/connection policy.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct CopperZone {
    /// Stable zone id.
    pub id: ZoneId,
    /// Logical net assigned to the zone.
    pub net: NetId,
    /// Copper layer receiving the zone.
    #[cfg_attr(
        feature = "interchange",
        serde(with = "crate::interchange::trace_layer")
    )]
    pub layer: TraceLayer,
    /// Closed authored boundary.
    #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::points"))]
    pub boundary: Vec<Point2>,
    /// Exact clearance from foreign-net copper and lower-priority zones.
    pub clearance: Real,
    /// Fill realization policy.
    pub fill: CopperZoneFill,
    /// Same-net pad/via connection policy.
    pub connection: CopperZoneConnection,
    /// Post-realization island cleanup policy.
    pub islands: CopperZoneIslandPolicy,
    /// Optional deterministic plated stitching-via grid.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub stitching: Option<CopperZoneStitchingPolicy>,
    /// Higher values claim overlapping copper before lower values.
    pub priority: i32,
}

impl CopperZone {
    /// Constructs a solid, solid-connected zone with zero clearance and priority.
    pub fn solid(id: ZoneId, net: NetId, layer: TraceLayer, boundary: Vec<Point2>) -> Self {
        Self {
            id,
            net,
            layer,
            boundary,
            clearance: Real::zero(),
            fill: CopperZoneFill::Solid,
            connection: CopperZoneConnection::Solid,
            islands: CopperZoneIslandPolicy::retain_all(),
            stitching: None,
            priority: 0,
        }
    }
}

/// Which generated features a keepout constrains.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum KeepoutScope {
    /// All physical feature types and layers.
    All,
    /// Copper on exactly the selected routing layers. An empty list selects none.
    Copper(
        /// Conductor IDs to which the restriction applies.
        #[cfg_attr(
            feature = "interchange",
            serde(with = "crate::interchange::trace_layers")
        )]
        Vec<TraceLayer>,
    ),
    /// Via placement and drilling.
    Vias,
    /// Component placement.
    Components,
}

impl KeepoutScope {
    /// Test the entire inclusive copper span, in either traversal direction.
    /// Each intervening conductor carries a land. Component exclusions do
    /// not constrain drill sites.
    pub(crate) fn applies_to_via(&self, first: TraceLayer, last: TraceLayer) -> bool {
        match self {
            Self::All | Self::Vias => true,
            Self::Copper(layers) => {
                let span = first.min(last)..=first.max(last);
                layers.iter().any(|layer| span.contains(layer))
            }
            Self::Components => false,
        }
    }

    /// An explicit empty copper selection places no restriction on any feature.
    pub(crate) fn is_empty(&self) -> bool {
        matches!(self, Self::Copper(layers) if layers.is_empty())
    }
}

/// Retained physical-layout keepout boundary and scope.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct PcbKeepout {
    /// Stable keepout id.
    pub id: KeepoutId,
    /// Closed authored boundary.
    #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::points"))]
    pub boundary: Vec<Point2>,
    /// Feature scope.
    pub scope: KeepoutScope,
}

/// Authored routing and verification policy for a named set of nets.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct NetClass {
    /// Stable net-class identity.
    pub id: NetClassId,
    /// Optional base class supplying unspecified policy fields.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub parent: Option<NetClassId>,
    /// Nets assigned to the class.
    pub nets: Vec<NetId>,
    /// Minimum trace width.
    pub min_trace_width: Option<Real>,
    /// Preferred trace width used by routing tools when no stronger choice is supplied.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub preferred_trace_width: Option<Real>,
    /// Minimum same-layer copper clearance to other nets.
    pub min_clearance: Option<Real>,
    /// Preferred via land diameter.
    pub preferred_via_land_diameter: Option<Real>,
    /// Preferred finished via drill diameter.
    pub preferred_via_drill_diameter: Option<Real>,
    /// Preferred named layer-transition construction.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub preferred_via_style: Option<ViaStyleId>,
    /// Maximum routed length.
    pub max_length: Option<Real>,
    /// Maximum number of vias in one routed net.
    pub max_via_count: Option<usize>,
    /// Target single-ended impedance in ohms.
    pub target_impedance_ohms: Option<Real>,
    /// Allowed impedance deviation in ohms.
    pub impedance_tolerance_ohms: Option<Real>,
    /// Whether routing must have a qualified reference plane.
    pub requires_reference_plane: bool,
}

/// Effective net-class policy plus deterministic inheritance provenance.
#[derive(Clone, Debug, PartialEq)]
pub struct ResolvedNetClass {
    /// Most-derived class identity.
    pub id: NetClassId,
    /// Base-to-derived inheritance chain, including `id`.
    pub lineage: Vec<NetClassId>,
    /// Nets assigned directly to the most-derived class.
    pub nets: Vec<NetId>,
    /// Effective minimum trace width.
    pub min_trace_width: Option<Real>,
    /// Effective preferred trace width.
    pub preferred_trace_width: Option<Real>,
    /// Effective minimum same-layer clearance.
    pub min_clearance: Option<Real>,
    /// Effective preferred via land diameter.
    pub preferred_via_land_diameter: Option<Real>,
    /// Effective preferred finished drill diameter.
    pub preferred_via_drill_diameter: Option<Real>,
    /// Effective preferred named via construction.
    pub preferred_via_style: Option<ViaStyleId>,
    /// Effective maximum routed length.
    pub max_length: Option<Real>,
    /// Effective maximum via count.
    pub max_via_count: Option<usize>,
    /// Effective target single-ended impedance.
    pub target_impedance_ohms: Option<Real>,
    /// Effective allowed impedance deviation.
    pub impedance_tolerance_ohms: Option<Real>,
    /// Effective reference-plane requirement.
    pub requires_reference_plane: bool,
}

/// Why a net-class inheritance graph could not resolve.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum NetClassResolutionError {
    /// Two source classes share one stable identity.
    DuplicateClass(
        /// Repeated identity that prevents an unambiguous parent lookup.
        NetClassId,
    ),
    /// A class references an absent base class.
    UnknownParent {
        /// Derived class.
        class: NetClassId,
        /// Missing base class.
        parent: NetClassId,
    },
    /// A base-class cycle includes this class.
    InheritanceCycle(
        /// First repeated class while following parent references.
        NetClassId,
    ),
}

/// One layer span on which a named via construction may be used.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ViaStyleSpan {
    /// Inclusive first connected copper layer.
    #[cfg_attr(
        feature = "interchange",
        serde(with = "crate::interchange::trace_layer")
    )]
    pub start_layer: TraceLayer,
    /// Inclusive last connected copper layer.
    #[cfg_attr(
        feature = "interchange",
        serde(with = "crate::interchange::trace_layer")
    )]
    pub end_layer: TraceLayer,
}

/// Named manufacturable via construction selected by net classes.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct ViaStyle {
    /// Stable rule identity.
    pub id: ViaStyleId,
    /// Exact copper land diameter.
    pub land_diameter: Real,
    /// Exact finished drill diameter.
    pub drill_diameter: Real,
    /// Retained plating intent.
    pub plating: Plating,
    /// Independent front/back surface-mask policy.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub mask: ViaMaskIntent,
    /// Allowed layer spans. Empty permits any adjacent-layer transition.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub allowed_spans: Vec<ViaStyleSpan>,
}

/// Reduced-width and reduced-spacing terminal fanout policy for one differential pair.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct DifferentialPairNeckdown {
    /// Exact trace width used by both members through the terminal fanout.
    pub trace_width: Real,
    /// Reduced edge-to-edge spacing accepted only at paired terminals.
    pub spacing: Real,
    /// Maximum exact centerline transition length for each member.
    pub maximum_transition_length: Real,
}

/// Coupled routing constraint for two complementary nets.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct DifferentialPair {
    /// Stable pair identity.
    pub id: DifferentialPairId,
    /// Positive member net.
    pub positive: NetId,
    /// Negative member net.
    pub negative: NetId,
    /// Preferred edge-to-edge pair spacing.
    pub spacing: Real,
    /// Maximum allowed length skew.
    pub max_skew: Option<Real>,
    /// Target differential (odd-mode) impedance in ohms.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub target_impedance_ohms: Option<Real>,
    /// Allowed absolute differential-impedance deviation in ohms.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub impedance_tolerance_ohms: Option<Real>,
    /// Optional bounded symmetric fanout from reduced to nominal pair spacing.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub neckdown: Option<DifferentialPairNeckdown>,
}

/// Planar direction permitted by retained routing intent.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum RouteDirection {
    /// Trace motion parallel to the board X axis.
    Horizontal,
    /// Trace motion parallel to the board Y axis.
    Vertical,
    /// Exact 45-degree motion whose X and Y coordinates change with the same sign.
    DiagonalRising,
    /// Exact 45-degree motion whose X and Y coordinates change with opposite signs.
    DiagonalFalling,
    /// Straight planar motion at an angle outside the axis/45-degree families.
    Arbitrary,
}

/// Polygonal region applying stricter width and clearance to selected nets.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct RouteRuleRegion {
    /// Stable source identity.
    pub id: RouteRuleRegionId,
    /// Closed board-space boundary. An edge touching the boundary is governed.
    #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::points"))]
    pub boundary: Vec<Point2>,
    /// Logical nets governed by the region; empty applies to every routed net.
    pub nets: Vec<NetId>,
    /// Regional minimum trace width; combined with other rules by exact maximum.
    pub min_trace_width: Option<Real>,
    /// Regional minimum copper clearance; combined with other rules by exact maximum.
    pub min_clearance: Option<Real>,
}

/// Polygonal region that restricts selected nets to authored layers and directions.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct RouteConstraintRegion {
    /// Stable source identity.
    pub id: RouteConstraintRegionId,
    /// Closed board-space boundary. An edge touching the boundary is constrained.
    #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::points"))]
    pub boundary: Vec<Point2>,
    /// Logical nets governed by the region; empty applies to every routed net.
    pub nets: Vec<NetId>,
    /// Copper layers permitted while a governed route touches the region.
    #[cfg_attr(
        feature = "interchange",
        serde(with = "crate::interchange::trace_layers")
    )]
    pub allowed_layers: Vec<TraceLayer>,
    /// Permitted planar motion while a governed route touches the region.
    pub allowed_directions: Vec<RouteDirection>,
    /// Whether an adjacent-layer transition may be centered in the region.
    pub allow_vias: bool,
}

/// Terminal-local fanout policy enforced inside an exact Manhattan radius.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct EscapePolicy {
    /// Stable source identity.
    pub id: EscapePolicyId,
    /// Placed instances whose matching terminals receive this policy.
    pub instances: Vec<CircuitInstanceId>,
    /// Logical nets governed on those instances; empty selects every bound net.
    pub nets: Vec<NetId>,
    /// Exact Manhattan distance from each pad center over which policy applies.
    pub max_distance: Real,
    /// Copper layers permitted in the escape envelope.
    #[cfg_attr(
        feature = "interchange",
        serde(with = "crate::interchange::trace_layers")
    )]
    pub allowed_layers: Vec<TraceLayer>,
    /// Permitted planar escape directions.
    pub allowed_directions: Vec<RouteDirection>,
    /// Whether the fanout may transition layers inside the escape envelope.
    pub allow_vias: bool,
}

/// Side of a directed orthogonal route span used for exact serpentine insertion.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LengthTuningSide {
    /// Offset to the left of the selected span's authored direction.
    Left,
    /// Offset to the right of the selected span's authored direction.
    Right,
}

/// Bounded exact serpentine intent for one routed logical net.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct LengthTuningPattern {
    /// Stable source identity.
    pub id: LengthTuningPatternId,
    /// Logical net whose total orthogonal centerline length is targeted.
    pub net: NetId,
    /// Optional stable route selector; `None` chooses deterministically by capacity.
    pub route: Option<RouteId>,
    /// Board-space region that must contain every generated tuning segment.
    #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::points"))]
    pub region: Vec<Point2>,
    /// Desired exact total centerline length over every route carrying `net`.
    pub target_length: Real,
    /// Accepted absolute deviation from the target.
    pub tolerance: Real,
    /// Exact perpendicular excursion for each serpentine cycle.
    pub amplitude: Real,
    /// Exact forward run before each perpendicular excursion.
    pub pitch: Real,
    /// Hard bound on generated cycles.
    pub maximum_cycles: usize,
    /// Directed side on which the serpentine is generated.
    pub side: LengthTuningSide,
}

/// Atomic length/phase-matching intent over two or more tuning patterns.
///
/// Member patterns retain their own route selector, region, target, and
/// serpentine geometry. The group adds an all-or-nothing application boundary,
/// a final member-skew contract, and retained-copper/keepout clearance
/// certification.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct PhaseTuningGroup {
    /// Stable group identity.
    pub id: PhaseTuningGroupId,
    /// Member tuning requests applied in retained source order.
    pub patterns: Vec<LengthTuningPatternId>,
    /// Optional differential pair whose two member nets must be covered exactly.
    pub differential_pair: Option<DifferentialPairId>,
    /// Maximum exact centerline-length skew across all member nets.
    pub maximum_skew: Real,
    /// Minimum exact edge clearance to foreign retained copper and keepouts.
    pub minimum_clearance: Real,
}

/// Circuit-owned design intent consumed by routing and `hyperdrc` adapters.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PcbDesignRules {
    /// Named per-net routing classes.
    pub net_classes: Vec<NetClass>,
    /// Named manufacturable via constructions selected by net classes.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub via_styles: Vec<ViaStyle>,
    /// Differential-pair declarations.
    pub differential_pairs: Vec<DifferentialPair>,
    /// Polygonal layer/direction constraints consumed by retained routers.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub route_constraint_regions: Vec<RouteConstraintRegion>,
    /// Polygonal width/clearance overrides consumed by retained routers.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub route_rule_regions: Vec<RouteRuleRegion>,
    /// Terminal-local package escape/fanout policies.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub escape_policies: Vec<EscapePolicy>,
    /// Exact post-route serpentine requests.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub length_tuning_patterns: Vec<LengthTuningPattern>,
    /// Atomic multi-pattern phase/length matching requests.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub phase_tuning_groups: Vec<PhaseTuningGroup>,
}

impl PcbDesignRules {
    /// Resolve classes in source order, retaining the base-to-derived lineage.
    ///
    /// Nearest explicit values win. Net membership stays local and a required
    /// reference plane remains required in descendants. Duplicate identities
    /// fail before traversal. Missing parents and cycles abort the result.
    /// Iterative traversal uses linear scratch space. The sum of returned
    /// lineage lengths can be quadratic for a chain.
    pub fn resolve_net_classes(&self) -> Result<Vec<ResolvedNetClass>, NetClassResolutionError> {
        let mut indices = BTreeMap::new();
        for (index, class) in self.net_classes.iter().enumerate() {
            if indices.insert(class.id.clone(), index).is_some() {
                return Err(NetClassResolutionError::DuplicateClass(class.id.clone()));
            }
        }
        let mut visiting = vec![false; self.net_classes.len()];
        let mut resolved = vec![None; self.net_classes.len()];
        let mut path = Vec::new();
        for start in 0..self.net_classes.len() {
            let mut current = start;
            while resolved[current].is_none() {
                let class = &self.net_classes[current];
                if visiting[current] {
                    return Err(NetClassResolutionError::InheritanceCycle(class.id.clone()));
                }
                visiting[current] = true;
                path.push(current);
                let Some(parent) = &class.parent else { break };
                current =
                    *indices
                        .get(parent)
                        .ok_or_else(|| NetClassResolutionError::UnknownParent {
                            class: class.id.clone(),
                            parent: parent.clone(),
                        })?;
            }
            while let Some(index) = path.pop() {
                let class = &self.net_classes[index];
                let parent = class.parent.as_ref().map(|id| {
                    resolved[indices[id]]
                        .as_ref()
                        .expect("parent resolves before its child")
                });
                resolved[index] = Some(resolve_net_class(class, parent));
                visiting[index] = false;
            }
        }
        Ok(resolved
            .into_iter()
            .map(|class| class.expect("every source class was resolved"))
            .collect())
    }
}

/// Merge one class with its already resolved parent. Clone only the fields
/// retained by this output, including the complete path to its base.
fn resolve_net_class(class: &NetClass, parent: Option<&ResolvedNetClass>) -> ResolvedNetClass {
    let inherit = |child: &Option<Real>, parent: Option<&Option<Real>>| {
        child.clone().or_else(|| parent.and_then(Clone::clone))
    };
    let mut lineage = parent.map_or_else(Vec::new, |parent| parent.lineage.clone());
    lineage.push(class.id.clone());
    ResolvedNetClass {
        id: class.id.clone(),
        lineage,
        nets: class.nets.clone(),
        min_trace_width: inherit(
            &class.min_trace_width,
            parent.map(|parent| &parent.min_trace_width),
        ),
        preferred_trace_width: inherit(
            &class.preferred_trace_width,
            parent.map(|parent| &parent.preferred_trace_width),
        ),
        min_clearance: inherit(
            &class.min_clearance,
            parent.map(|parent| &parent.min_clearance),
        ),
        preferred_via_land_diameter: inherit(
            &class.preferred_via_land_diameter,
            parent.map(|parent| &parent.preferred_via_land_diameter),
        ),
        preferred_via_drill_diameter: inherit(
            &class.preferred_via_drill_diameter,
            parent.map(|parent| &parent.preferred_via_drill_diameter),
        ),
        preferred_via_style: class
            .preferred_via_style
            .clone()
            .or_else(|| parent.and_then(|parent| parent.preferred_via_style.clone())),
        max_length: inherit(&class.max_length, parent.map(|parent| &parent.max_length)),
        max_via_count: class
            .max_via_count
            .or_else(|| parent.and_then(|parent| parent.max_via_count)),
        target_impedance_ohms: inherit(
            &class.target_impedance_ohms,
            parent.map(|parent| &parent.target_impedance_ohms),
        ),
        impedance_tolerance_ohms: inherit(
            &class.impedance_tolerance_ohms,
            parent.map(|parent| &parent.impedance_tolerance_ohms),
        ),
        requires_reference_plane: class.requires_reference_plane
            || parent.is_some_and(|parent| parent.requires_reference_plane),
    }
}

/// Stable mapping between circuit net identities and `hyperpath` numeric ids.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct RoutingNetAliases {
    /// Logical keys ordered by identity, each mapped to its declaration index.
    aliases: BTreeMap<NetId, RoutingNetId>,
}

impl RoutingNetAliases {
    /// Assign zero-based aliases in circuit net declaration order.
    /// Reject duplicate net identities or an index that exceeds `u32`.
    pub fn from_circuit(circuit: &Circuit) -> Result<Self, &'static str> {
        let mut aliases = BTreeMap::new();
        for (index, net) in circuit.nets.iter().enumerate() {
            let numeric = u32::try_from(index).map_err(|_| "too many nets for hyperpath ids")?;
            if aliases
                .insert(net.id.clone(), RoutingNetId(numeric))
                .is_some()
            {
                return Err("duplicate circuit net cannot receive a routing alias");
            }
        }
        Ok(Self { aliases })
    }

    /// Returns the routing alias for one logical net.
    pub fn get(&self, net: &NetId) -> Option<RoutingNetId> {
        self.aliases.get(net).copied()
    }

    /// Returns the logical identity for one numeric routing alias.
    pub fn logical(&self, routing_net: RoutingNetId) -> Option<&NetId> {
        self.aliases
            .iter()
            .find_map(|(logical, numeric)| (*numeric == routing_net).then_some(logical))
    }

    /// Iterates logical/numeric aliases in stable logical-id order.
    pub fn iter(&self) -> impl Iterator<Item = (&NetId, RoutingNetId)> {
        self.aliases
            .iter()
            .map(|(logical, numeric)| (logical, *numeric))
    }
}

/// Complete declarative PCB layout associated with a circuit.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct PcbLayout {
    /// Stable board id.
    pub id: BoardId,
    /// Substrate boundary and cutouts.
    pub outline: BoardOutline,
    /// Ordered physical stackup.
    pub stackup: PcbStackup,
    /// Reusable physical package definitions.
    pub land_patterns: Vec<LandPattern>,
    /// Placements of logical circuit instances.
    pub placements: Vec<PcbPlacement>,
    /// Authored fixed, relative, alignment and regional placement intent.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub placement_constraints: Vec<PlacementConstraint>,
    /// Routed copper.
    pub routes: Vec<PcbRoute>,
    /// Layer transitions and plated/non-plated drilled lands.
    pub vias: Vec<PcbVia>,
    /// Copper-pour source boundaries.
    pub zones: Vec<CopperZone>,
    /// Physical-layout keepouts.
    pub keepouts: Vec<PcbKeepout>,
    /// Authored routing and verification constraints.
    pub rules: PcbDesignRules,
}

/// Structural issue discovered before geometry or DRC lowering.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum LayoutValidationIssue {
    /// An exterior or cutout failed `BoardContour::is_valid`, including
    /// undecided edge distinctness or cyclic adjacency.
    InvalidBoardContour,
    /// Stackup is empty or has no conductor.
    MissingCopperStackup,
    /// Stackup layer thickness could not be proved positive.
    NonPositiveLayerThickness(
        /// Stackup name of the layer whose thickness failed admission.
        String,
    ),
    /// Two conductor layers use one routing index.
    DuplicateRoutingLayer(
        /// Conductor index claimed by multiple stackup entries.
        TraceLayer,
    ),
    /// Two land patterns share one id.
    DuplicateLandPattern(
        /// Repeated footprint key, which makes placement lookup ambiguous.
        LandPatternId,
    ),
    /// Two pads in one land pattern share one id.
    DuplicatePad {
        /// Footprint that scopes the local identity.
        land_pattern: LandPatternId,
        /// Local pad named by the offending entry.
        pad: PadId,
    },
    /// Local land or drill geometry could not be admitted.
    PadGeometry(
        /// Pattern, pad and original geometry failure.
        Box<crate::PadGeometryIssue>,
    ),
    /// A pad selects a conductor absent from the physical stack.
    UnknownPadLayer {
        /// Pattern containing the layer selection.
        land_pattern: LandPatternId,
        /// Local land with the unresolved reference.
        pad: PadId,
        /// Original conductor ID before any rear-side reflection.
        layer: TraceLayer,
    },
    /// Footprint artwork targets a conductor absent from the physical stack.
    UnknownGraphicLayer {
        /// Pattern containing the artwork.
        land_pattern: LandPatternId,
        /// Local artwork key.
        graphic: LandPatternGraphicId,
        /// Unresolved front-facing conductor ID.
        layer: TraceLayer,
    },
    /// A copper restriction selects a missing board layer.
    UnknownKeepoutLayer {
        /// Restriction with an invalid selection.
        keepout: KeepoutId,
        /// Missing conductor ID in board coordinates.
        layer: TraceLayer,
    },
    /// Pin map references a pad absent from its land pattern.
    UnknownMappedPad {
        /// Footprint that scopes the local identity.
        land_pattern: LandPatternId,
        /// Local pad named by the offending entry.
        pad: PadId,
    },
    /// Two artwork primitives share one identity in a land pattern.
    DuplicateLandPatternGraphic {
        /// Footprint that scopes the local identity.
        land_pattern: LandPatternId,
        /// Local artwork key within that pattern.
        graphic: LandPatternGraphicId,
    },
    /// Artwork dimensions or required vertex counts are invalid.
    InvalidLandPatternGraphic {
        /// Footprint that scopes the local identity.
        land_pattern: LandPatternId,
        /// Local artwork key within that pattern.
        graphic: LandPatternGraphicId,
    },
    /// Package body outline or dimensions are invalid.
    InvalidLandPatternBody(
        /// Pattern with too few body vertices or unverified height or standoff.
        LandPatternId,
    ),
    /// One independently retained package-model reference is invalid.
    InvalidPcb3dModelReference {
        /// Land pattern owning the reference.
        land_pattern: LandPatternId,
        /// Zero-based authored model record.
        model_index: usize,
    },
    /// One logical pin/pad pair is repeated in a land pattern.
    DuplicatePinPadMapping {
        /// Footprint that scopes the local identity.
        land_pattern: LandPatternId,
        /// Logical pin referenced by the binding or pad mapping.
        pin: PinRef,
        /// Local pad named by the offending entry.
        pad: PadId,
    },
    /// Placement references a logical instance absent from the circuit.
    UnknownPlacedInstance(
        /// Placement key missing from the circuit.
        CircuitInstanceId,
    ),
    /// Placement references an absent land pattern.
    UnknownPlacementLandPattern(
        /// Footprint requested by a placement but absent from the board.
        LandPatternId,
    ),
    /// One logical instance is placed more than once.
    DuplicatePlacement(
        /// Circuit component with multiple board positions.
        CircuitInstanceId,
    ),
    /// Two placement constraints share one stable id.
    DuplicatePlacementConstraint(
        /// Repeated key that prevents unique constraint attribution.
        PlacementConstraintId,
    ),
    /// A placement constraint references an unplaced logical instance.
    UnknownPlacementConstraintInstance {
        /// Placement rule requiring the missing origin.
        constraint: PlacementConstraintId,
        /// Circuit component whose placement or pin mapping is required.
        instance: CircuitInstanceId,
    },
    /// A region bound or positive distance requirement could not be verified.
    UndecidedPlacementConstraint {
        /// Constraint that could not be admitted.
        constraint: PlacementConstraintId,
        /// Requested arithmetic refinement.
        needed: hyperlimit::RefinementNeed,
        /// Last strict decision stage.
        stage: hyperlimit::Escalation,
    },
    /// Constraint has invalid arity, references, region ordering or admissible choices.
    InvalidPlacementConstraint(
        /// Rule to inspect for malformed parameters or unavailable anchors.
        PlacementConstraintId,
    ),
    /// More than one fixed/relative equation drives one instance origin.
    MultiplePlacementDrivers(
        /// Origin with competing equations, even if the positions coincide.
        CircuitInstanceId,
    ),
    /// A connected pin on a placed instance has no physical pad mapping.
    MissingPlacedPinPad {
        /// Circuit component whose placement or pin mapping is required.
        instance: CircuitInstanceId,
        /// Logical pin referenced by the binding or pad mapping.
        pin: PinRef,
    },
    /// A placed land pattern maps a pin absent from the instance device model.
    UnknownPlacedPatternPin {
        /// Circuit component whose placement or pin mapping is required.
        instance: CircuitInstanceId,
        /// Logical pin referenced by the binding or pad mapping.
        pin: PinRef,
    },
    /// Route references an absent logical net.
    UnknownRouteNet {
        /// Route carrying the unresolved reference.
        route: RouteId,
        /// Logical net absent from the circuit.
        net: NetId,
    },
    /// Route references a conductor layer absent from the stackup.
    UnknownRouteLayer {
        /// Route carrying the unresolved reference.
        route: RouteId,
        /// Routing index missing from the conductor stack.
        layer: TraceLayer,
    },
    /// Route has no centerline segments.
    EmptyRoute(
        /// Route requiring at least one centerline segment.
        RouteId,
    ),
    /// A required strict predicate or the enclosing work scope stopped admission.
    RouteGeometry(
        /// Path identity and the original arithmetic or resource refusal.
        RouteGeometryError,
    ),
    /// The strict sign test proved zero or negative width.
    NonPositiveRouteWidth(
        /// Route with a nonpositive finished width.
        RouteId,
    ),
    /// Consecutive segments have provably distinct endpoints.
    DisconnectedRoute(
        /// Route containing the disconnected junction.
        RouteId,
    ),
    /// A circular segment has width at least its diameter.
    InvalidRouteArcWidth(
        /// Route containing the collapsed or inverted inner bend.
        RouteId,
    ),
    /// Two routes share one id.
    DuplicateRoute(
        /// Repeated key in the retained route list.
        RouteId,
    ),
    /// Via references an absent logical net.
    UnknownViaNet {
        /// Via requesting the missing connection.
        via: ViaId,
        /// Logical net absent from the circuit.
        net: NetId,
    },
    /// Via span, diameters, drill fit or mask opening failed validation.
    InvalidVia(
        /// Via whose span, drill fit, diameters or mask openings failed admission.
        ViaId,
    ),
    /// Two vias share one id.
    DuplicateVia(
        /// Repeated key in the retained via list.
        ViaId,
    ),
    /// Zone references an absent logical net.
    UnknownZoneNet {
        /// Copper fill carrying the unresolved reference.
        zone: ZoneId,
        /// Logical net absent from the circuit.
        net: NetId,
    },
    /// Zone references a conductor layer absent from the stackup.
    UnknownZoneLayer {
        /// Copper fill carrying the unresolved reference.
        zone: ZoneId,
        /// Routing index missing from the conductor stack.
        layer: TraceLayer,
    },
    /// Zone boundary has fewer than three vertices.
    InvalidZoneBoundary(
        /// Zone whose outline has fewer than three points.
        ZoneId,
    ),
    /// A zone fabrication or connectivity policy failed validation.
    InvalidZonePolicy(
        /// Zone with a rejected fill, clearance, connection, island or stitching rule.
        ZoneId,
    ),
    /// Two zones share one id.
    DuplicateZone(
        /// Repeated key among copper fills.
        ZoneId,
    ),
    /// Keepout boundary has fewer than three vertices.
    InvalidKeepoutBoundary(
        /// Exclusion with fewer than three polygon vertices.
        KeepoutId,
    ),
    /// Two keepouts share one id.
    DuplicateKeepout(
        /// Repeated key among board exclusions.
        KeepoutId,
    ),
    /// Two net classes share one identity.
    DuplicateNetClass(
        /// Repeated key that prevents class inheritance resolution.
        NetClassId,
    ),
    /// A net class references an absent base class.
    UnknownNetClassParent {
        /// Class declaring the unresolved reference.
        class: NetClassId,
        /// Base class missing from the rule set.
        parent: NetClassId,
    },
    /// Net-class inheritance contains a cycle.
    NetClassInheritanceCycle(
        /// Class revisited while tracing base classes.
        NetClassId,
    ),
    /// A net occurs more than once in the direct class assignments.
    NetInMultipleClasses(
        /// Net repeated within or across direct membership lists.
        NetId,
    ),
    /// Two named via constructions share one identity.
    DuplicateViaStyle(
        /// Repeated key that makes named via selection ambiguous.
        ViaStyleId,
    ),
    /// A named via construction has invalid geometry, mask, or layer spans.
    InvalidViaStyle(
        /// Construction whose geometry, mask or permitted span failed admission.
        ViaStyleId,
    ),
    /// A net class references an absent net.
    UnknownNetClassNet {
        /// Class declaring the unresolved reference.
        class: NetClassId,
        /// Logical net absent from the circuit.
        net: NetId,
    },
    /// A net class selects an absent named via construction.
    UnknownNetClassViaStyle {
        /// Class declaring the unresolved reference.
        class: NetClassId,
        /// Preferred construction missing from the named via styles.
        style: ViaStyleId,
    },
    /// The preferred drill and land selected through inheritance could not be ordered.
    UndecidedViaDimensions {
        /// Derived class using the two dimensions.
        class: NetClassId,
        /// Refinement requested by the strict drill-to-land comparison.
        needed: hyperlimit::RefinementNeed,
        /// Last comparison stage.
        stage: hyperlimit::Escalation,
    },
    /// A positive rule dimension was unproved or an effective drill exceeded its land.
    InvalidNetClassConstraint(
        /// Class with an inadmissible dimension or an oversized effective drill.
        NetClassId,
    ),
    /// Two differential pairs share one identity.
    DuplicateDifferentialPair(
        /// Repeated key for a paired routing request.
        DifferentialPairId,
    ),
    /// A differential pair references an absent net, repeats a net, or has invalid dimensions.
    InvalidDifferentialPair(
        /// Pair whose nets, dimensions or impedance specification failed validation.
        DifferentialPairId,
    ),
    /// Two route-constraint regions share one identity.
    DuplicateRouteConstraintRegion(
        /// Repeated key among local layer and direction constraints.
        RouteConstraintRegionId,
    ),
    /// A route-constraint region references an absent logical net.
    UnknownRouteConstraintRegionNet {
        /// Local routing region selecting the missing net.
        region: RouteConstraintRegionId,
        /// Logical net absent from the circuit.
        net: NetId,
    },
    /// Region boundary, layer set, or direction set is invalid.
    InvalidRouteConstraintRegion(
        /// Region with a rejected boundary, layer or direction selection.
        RouteConstraintRegionId,
    ),
    /// Two regional width/clearance rules share one identity.
    DuplicateRouteRuleRegion(
        /// Repeated key among local sizing overrides.
        RouteRuleRegionId,
    ),
    /// A regional rule references an absent logical net.
    UnknownRouteRuleRegionNet {
        /// Local routing region selecting the missing net.
        region: RouteRuleRegionId,
        /// Logical net absent from the circuit.
        net: NetId,
    },
    /// Regional boundary or width/clearance override is invalid.
    InvalidRouteRuleRegion(
        /// Region whose boundary or override failed admission.
        RouteRuleRegionId,
    ),
    /// Two escape policies share one identity.
    DuplicateEscapePolicy(
        /// Repeated key among terminal escape rules.
        EscapePolicyId,
    ),
    /// An escape policy references an unplaced instance.
    UnknownEscapePolicyInstance {
        /// Escape rule selecting the missing target.
        policy: EscapePolicyId,
        /// Circuit component whose placement or pin mapping is required.
        instance: CircuitInstanceId,
    },
    /// An escape policy references an absent logical net.
    UnknownEscapePolicyNet {
        /// Escape rule selecting the missing target.
        policy: EscapePolicyId,
        /// Logical net absent from the circuit.
        net: NetId,
    },
    /// Escape distance, layer set, direction set, or instance set is invalid.
    InvalidEscapePolicy(
        /// Policy with an inadmissible selection or escape distance.
        EscapePolicyId,
    ),
    /// Two tuning requests share one identity.
    DuplicateLengthTuningPattern(
        /// Repeated key among length correction requests.
        LengthTuningPatternId,
    ),
    /// A tuning request references an absent net or a route on another net.
    InvalidLengthTuningTarget(
        /// Request that cannot identify a matching logical net and route.
        LengthTuningPatternId,
    ),
    /// Tuning geometry, tolerance, or generation bound is invalid.
    InvalidLengthTuningPattern(
        /// Request whose tuning parameters failed admission.
        LengthTuningPatternId,
    ),
    /// Two phase-tuning groups share one identity.
    DuplicatePhaseTuningGroup(
        /// Repeated key among phase matching requests.
        PhaseTuningGroupId,
    ),
    /// A phase group references absent/repeated patterns or the wrong pair members.
    InvalidPhaseTuningTarget(
        /// Group with missing, repeated or mismatched tuning targets.
        PhaseTuningGroupId,
    ),
    /// A phase group has too few members or invalid skew/clearance dimensions.
    InvalidPhaseTuningGroup(
        /// Group whose size or numeric limits failed admission.
        PhaseTuningGroupId,
    ),
}

/// Deterministic structural validation result for a PCB layout.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct LayoutValidationReport {
    /// Issues in validation order. Class traversal stops at its first graph error.
    pub issues: Vec<LayoutValidationIssue>,
}

impl LayoutValidationIssue {
    /// Recover the unresolved source conductor for adapters with an existing
    /// layer-specific diagnostic. Route and zone errors retain their own paths.
    pub(crate) fn unknown_feature_layer(&self) -> Option<TraceLayer> {
        match self {
            Self::UnknownPadLayer { layer, .. }
            | Self::UnknownGraphicLayer { layer, .. }
            | Self::UnknownKeepoutLayer { layer, .. } => Some(*layer),
            _ => None,
        }
    }
}

impl LayoutValidationReport {
    /// Keep placement, pad and route refusals. Collapse other structural
    /// failures to one invalid-layout marker for resolution and search.
    pub(crate) fn into_placement_issues(self) -> Vec<PlacementResolutionIssue> {
        let mut issues = Vec::new();
        let mut invalid = false;
        for issue in self.issues {
            if let LayoutValidationIssue::UndecidedPlacementConstraint {
                constraint,
                needed,
                stage,
            } = issue
            {
                issues.push(PlacementResolutionIssue::Undecided {
                    constraint,
                    needed,
                    stage,
                });
            } else if let LayoutValidationIssue::PadGeometry(issue) = issue {
                issues.push(PlacementResolutionIssue::PadGeometry(issue));
            } else if let LayoutValidationIssue::RouteGeometry(issue) = issue {
                issues.push(PlacementResolutionIssue::RouteGeometry(issue));
            } else if !invalid {
                invalid = true;
                issues.push(PlacementResolutionIssue::InvalidLayout);
            }
        }
        issues
    }

    /// True when `PcbLayout::validate` recorded no structural issues.
    pub fn is_valid(&self) -> bool {
        self.issues.is_empty()
    }
}

impl PcbLayout {
    /// Creates an empty retained board around an authored outline and stackup.
    pub fn new(id: BoardId, outline: BoardOutline, stackup: PcbStackup) -> Self {
        Self {
            id,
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
        }
    }

    /// Validates retained layout identity and references against its circuit.
    ///
    /// Checks include bound pin coverage, route junctions, via spans and
    /// selected rule dimensions. For route widths, junctions and bends,
    /// [RouteGeometryError] distinguishes missing proofs and work denials
    /// from proved defects. Elsewhere a failed numeric check can mean the strict
    /// policy lacked a proof. Only some issues carry the arithmetic receipt.
    /// Every declared pattern must satisfy the pad dimension, polygon arity
    /// and conductor checks even before placement. Empty copper selections
    /// remain valid. Validate the circuit, filled topology, placement
    /// satisfaction and physical clearance separately before release.
    pub fn validate(&self, circuit: &Circuit) -> LayoutValidationReport {
        let mut issues = Vec::new();
        if !self.outline.exterior.is_valid()
            || self.outline.cutouts.iter().any(|cutout| !cutout.is_valid())
        {
            issues.push(LayoutValidationIssue::InvalidBoardContour);
        }

        let mut routing_layers = BTreeSet::new();
        let mut conductor_count = 0_usize;
        for layer in &self.stackup.layers {
            if !is_strictly_positive(&layer.thickness) {
                issues.push(LayoutValidationIssue::NonPositiveLayerThickness(
                    layer.name.clone(),
                ));
            }
            if let StackupLayerKind::Conductor(index) = layer.kind {
                conductor_count += 1;
                if !routing_layers.insert(index) {
                    issues.push(LayoutValidationIssue::DuplicateRoutingLayer(index));
                }
            }
        }
        if conductor_count == 0 {
            issues.push(LayoutValidationIssue::MissingCopperStackup);
        }

        let mut land_pattern_ids = BTreeSet::new();
        for pattern in &self.land_patterns {
            if !land_pattern_ids.insert(pattern.id.clone()) {
                issues.push(LayoutValidationIssue::DuplicateLandPattern(
                    pattern.id.clone(),
                ));
            }
            let mut pads = BTreeSet::new();
            for pad in &pattern.pads {
                if !pads.insert(pad.id.clone()) {
                    issues.push(LayoutValidationIssue::DuplicatePad {
                        land_pattern: pattern.id.clone(),
                        pad: pad.id.clone(),
                    });
                }
                if let Err(error) = pad.validate_geometry() {
                    issues.push(LayoutValidationIssue::PadGeometry(Box::new(
                        PadGeometryIssue {
                            land_pattern: pattern.id.clone(),
                            pad: pad.id.clone(),
                            error,
                        },
                    )));
                }
                for &layer in &pad.copper_layers {
                    if !routing_layers.contains(&layer) {
                        issues.push(LayoutValidationIssue::UnknownPadLayer {
                            land_pattern: pattern.id.clone(),
                            pad: pad.id.clone(),
                            layer,
                        });
                    }
                }
            }
            for mapping in &pattern.pin_map {
                if !pads.contains(&mapping.pad) {
                    issues.push(LayoutValidationIssue::UnknownMappedPad {
                        land_pattern: pattern.id.clone(),
                        pad: mapping.pad.clone(),
                    });
                }
            }
            let mut graphic_ids = BTreeSet::new();
            for graphic in &pattern.graphics {
                if !graphic_ids.insert(graphic.id.clone()) {
                    issues.push(LayoutValidationIssue::DuplicateLandPatternGraphic {
                        land_pattern: pattern.id.clone(),
                        graphic: graphic.id.clone(),
                    });
                }
                if let LayerRole::Copper(layer) = graphic.layer
                    && !routing_layers.contains(&layer)
                {
                    issues.push(LayoutValidationIssue::UnknownGraphicLayer {
                        land_pattern: pattern.id.clone(),
                        graphic: graphic.id.clone(),
                        layer,
                    });
                }
                let valid_stroke = graphic
                    .stroke_width
                    .as_ref()
                    .is_none_or(is_strictly_positive);
                let valid_primitive = match &graphic.primitive {
                    LandPatternGraphicPrimitive::Line { start, end } => {
                        points_equal(start, end) == Some(false)
                    }
                    LandPatternGraphicPrimitive::Circle { radius, .. } => {
                        is_strictly_positive(radius)
                    }
                    LandPatternGraphicPrimitive::Polygon { vertices, .. } => vertices.len() >= 3,
                    LandPatternGraphicPrimitive::Text { text, height, .. } => {
                        !text.is_empty() && is_strictly_positive(height)
                    }
                };
                if !valid_stroke || !valid_primitive {
                    issues.push(LayoutValidationIssue::InvalidLandPatternGraphic {
                        land_pattern: pattern.id.clone(),
                        graphic: graphic.id.clone(),
                    });
                }
            }
            if let Some(body) = &pattern.body {
                let valid = body.outline.len() >= 3
                    && is_strictly_positive(&body.height)
                    && is_non_negative(&body.standoff);
                if !valid {
                    issues.push(LayoutValidationIssue::InvalidLandPatternBody(
                        pattern.id.clone(),
                    ));
                }
            }
            for (model_index, model) in pattern.models.iter().enumerate() {
                if model.uri.trim().is_empty()
                    || !matches!(
                        model.transform.scale_x.predicate_cmp(&Real::zero()),
                        Some(std::cmp::Ordering::Less | std::cmp::Ordering::Greater)
                    )
                    || !matches!(
                        model.transform.scale_y.predicate_cmp(&Real::zero()),
                        Some(std::cmp::Ordering::Less | std::cmp::Ordering::Greater)
                    )
                    || !matches!(
                        model.transform.scale_z.predicate_cmp(&Real::zero()),
                        Some(std::cmp::Ordering::Less | std::cmp::Ordering::Greater)
                    )
                {
                    issues.push(LayoutValidationIssue::InvalidPcb3dModelReference {
                        land_pattern: pattern.id.clone(),
                        model_index,
                    });
                }
            }
            let mut mappings = BTreeSet::new();
            for mapping in &pattern.pin_map {
                if !mappings.insert((mapping.pin.clone(), mapping.pad.clone())) {
                    issues.push(LayoutValidationIssue::DuplicatePinPadMapping {
                        land_pattern: pattern.id.clone(),
                        pin: mapping.pin.clone(),
                        pad: mapping.pad.clone(),
                    });
                }
            }
        }

        let instance_ids = circuit
            .instances
            .iter()
            .map(|instance| instance.id.clone())
            .collect::<BTreeSet<_>>();
        let mut placed_instances = BTreeSet::new();
        for placement in &self.placements {
            if !placed_instances.insert(placement.instance.clone()) {
                issues.push(LayoutValidationIssue::DuplicatePlacement(
                    placement.instance.clone(),
                ));
            }
            if !instance_ids.contains(&placement.instance) {
                issues.push(LayoutValidationIssue::UnknownPlacedInstance(
                    placement.instance.clone(),
                ));
            }
            if !land_pattern_ids.contains(&placement.land_pattern) {
                issues.push(LayoutValidationIssue::UnknownPlacementLandPattern(
                    placement.land_pattern.clone(),
                ));
            }
            let instance = circuit
                .instances
                .iter()
                .find(|instance| instance.id == placement.instance);
            let pattern = self
                .land_patterns
                .iter()
                .find(|pattern| pattern.id == placement.land_pattern);
            if let (Some(instance), Some(pattern)) = (instance, pattern) {
                let mapped_pins = pattern
                    .pin_map
                    .iter()
                    .map(|mapping| mapping.pin.clone())
                    .collect::<BTreeSet<_>>();
                for binding in &instance.pins {
                    if !mapped_pins.contains(&binding.pin) {
                        issues.push(LayoutValidationIssue::MissingPlacedPinPad {
                            instance: instance.id.clone(),
                            pin: binding.pin.clone(),
                        });
                    }
                }
                if let Some(model) = circuit
                    .device_models
                    .iter()
                    .find(|model| model.id == instance.model)
                {
                    for pin in mapped_pins {
                        if !model.pins.iter().any(|candidate| candidate.pin == pin) {
                            issues.push(LayoutValidationIssue::UnknownPlacedPatternPin {
                                instance: instance.id.clone(),
                                pin,
                            });
                        }
                    }
                }
            }
        }

        let mut constraint_ids = BTreeSet::new();
        let mut driven_instances = BTreeSet::new();
        for constraint in &self.placement_constraints {
            if !constraint_ids.insert(constraint.id.clone()) {
                issues.push(LayoutValidationIssue::DuplicatePlacementConstraint(
                    constraint.id.clone(),
                ));
            }
            let referenced = match &constraint.kind {
                PlacementConstraintKind::Fixed { instance, .. } => vec![instance],
                PlacementConstraintKind::Relative {
                    instance, anchor, ..
                } => vec![instance, anchor],
                PlacementConstraintKind::AlignX { instances }
                | PlacementConstraintKind::AlignY { instances } => instances.iter().collect(),
                PlacementConstraintKind::Within { instance, .. } => vec![instance],
                PlacementConstraintKind::WithinDistance {
                    subject, anchor, ..
                } => vec![subject.instance(), anchor.instance()],
                PlacementConstraintKind::AllowedRotations { instance, .. }
                | PlacementConstraintKind::AllowedSides { instance, .. } => vec![instance],
            };
            for instance in referenced {
                if !placed_instances.contains(instance) {
                    issues.push(LayoutValidationIssue::UnknownPlacementConstraintInstance {
                        constraint: constraint.id.clone(),
                        instance: instance.clone(),
                    });
                }
            }
            let invalid = match &constraint.kind {
                PlacementConstraintKind::Fixed { instance, .. } => {
                    if !driven_instances.insert(instance.clone()) {
                        issues.push(LayoutValidationIssue::MultiplePlacementDrivers(
                            instance.clone(),
                        ));
                    }
                    false
                }
                PlacementConstraintKind::Relative {
                    instance, anchor, ..
                } => {
                    if !driven_instances.insert(instance.clone()) {
                        issues.push(LayoutValidationIssue::MultiplePlacementDrivers(
                            instance.clone(),
                        ));
                    }
                    instance == anchor
                }
                PlacementConstraintKind::AlignX { instances }
                | PlacementConstraintKind::AlignY { instances } => instances.len() < 2,
                PlacementConstraintKind::Within { min, max, .. } => {
                    match orders_hold([(&min.x, &max.x), (&min.y, &max.y)], |order| !order.is_gt())
                    {
                        Ok(valid) => !valid,
                        Err(UndecidedOrder { needed, stage }) => {
                            issues.push(LayoutValidationIssue::UndecidedPlacementConstraint {
                                constraint: constraint.id.clone(),
                                needed,
                                stage,
                            });
                            false
                        }
                    }
                }
                PlacementConstraintKind::WithinDistance {
                    subject,
                    anchor,
                    maximum,
                } => match hyperlimit::classify_real_sign(maximum, crate::PREDICATE_POLICY) {
                    hyperlimit::PredicateOutcome::Decided { value, .. } => {
                        value != hyperlimit::Sign::Positive
                            || !placement_anchor_exists(self, circuit, subject)
                            || !placement_anchor_exists(self, circuit, anchor)
                    }
                    hyperlimit::PredicateOutcome::Unknown { needed, stage } => {
                        issues.push(LayoutValidationIssue::UndecidedPlacementConstraint {
                            constraint: constraint.id.clone(),
                            needed,
                            stage,
                        });
                        false
                    }
                },
                PlacementConstraintKind::AllowedRotations {
                    rotations_degrees, ..
                } => rotations_degrees.is_empty(),
                PlacementConstraintKind::AllowedSides { sides, .. } => sides.is_empty(),
            };
            if invalid {
                issues.push(LayoutValidationIssue::InvalidPlacementConstraint(
                    constraint.id.clone(),
                ));
            }
        }

        let net_ids = circuit
            .nets
            .iter()
            .map(|net| net.id.clone())
            .collect::<BTreeSet<_>>();
        let mut route_ids = BTreeSet::new();
        for route in &self.routes {
            if !route_ids.insert(route.id.clone()) {
                issues.push(LayoutValidationIssue::DuplicateRoute(route.id.clone()));
            }
            if !net_ids.contains(&route.net) {
                issues.push(LayoutValidationIssue::UnknownRouteNet {
                    route: route.id.clone(),
                    net: route.net.clone(),
                });
            }
            if !routing_layers.contains(&route.layer) {
                issues.push(LayoutValidationIssue::UnknownRouteLayer {
                    route: route.id.clone(),
                    layer: route.layer,
                });
            }
            if route.segments.is_empty() {
                issues.push(LayoutValidationIssue::EmptyRoute(route.id.clone()));
            }
            if let Err(error) = route.validate_geometry(&mut issues) {
                issues.push(LayoutValidationIssue::RouteGeometry(
                    RouteGeometryError::WorkDenied {
                        route: route.id.clone(),
                        error,
                    },
                ));
            }
        }

        let mut via_ids = BTreeSet::new();
        for via in &self.vias {
            if !via_ids.insert(via.id.clone()) {
                issues.push(LayoutValidationIssue::DuplicateVia(via.id.clone()));
            }
            if !net_ids.contains(&via.net) {
                issues.push(LayoutValidationIssue::UnknownViaNet {
                    via: via.id.clone(),
                    net: via.net.clone(),
                });
            }
            if !conductor_span_present(via.start_layer, via.end_layer, |layer| {
                routing_layers.contains(&layer)
            }) || !is_strictly_positive(&via.land_diameter)
                || !is_strictly_positive(&via.drill_diameter)
                || !matches!(
                    via.drill_diameter.predicate_cmp(&via.land_diameter),
                    Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
                )
                || [&via.mask.front, &via.mask.back]
                    .into_iter()
                    .any(|mask| match mask {
                        ViaMaskDisposition::Open { margin } => {
                            !is_strictly_positive(&(via.land_diameter.clone() + margin + margin))
                        }
                        ViaMaskDisposition::Unspecified | ViaMaskDisposition::Tented => false,
                    })
            {
                issues.push(LayoutValidationIssue::InvalidVia(via.id.clone()));
            }
        }

        let mut zone_ids = BTreeSet::new();
        for zone in &self.zones {
            if !zone_ids.insert(zone.id.clone()) {
                issues.push(LayoutValidationIssue::DuplicateZone(zone.id.clone()));
            }
            if !net_ids.contains(&zone.net) {
                issues.push(LayoutValidationIssue::UnknownZoneNet {
                    zone: zone.id.clone(),
                    net: zone.net.clone(),
                });
            }
            if !routing_layers.contains(&zone.layer) {
                issues.push(LayoutValidationIssue::UnknownZoneLayer {
                    zone: zone.id.clone(),
                    layer: zone.layer,
                });
            }
            if zone.boundary.len() < 3 {
                issues.push(LayoutValidationIssue::InvalidZoneBoundary(zone.id.clone()));
            }
            let fill_valid = match &zone.fill {
                CopperZoneFill::Solid => true,
                CopperZoneFill::Hatched {
                    line_width, gap, ..
                } => is_strictly_positive(line_width) && is_non_negative(gap),
            };
            let connection_valid = match &zone.connection {
                CopperZoneConnection::Solid | CopperZoneConnection::Isolated => true,
                CopperZoneConnection::ThermalRelief {
                    air_gap,
                    spoke_width,
                    spoke_count,
                } => {
                    is_non_negative(air_gap)
                        && is_strictly_positive(spoke_width)
                        && *spoke_count >= 2
                }
            };
            let islands_valid = zone
                .islands
                .minimum_area
                .as_ref()
                .is_none_or(is_non_negative)
                && (zone.islands.remove_unconnected || zone.islands.minimum_area.is_none());
            let stitching_valid = zone.stitching.as_ref().is_none_or(|stitching| {
                stitching.admits(zone.layer, |layer| routing_layers.contains(&layer)) == Some(true)
            });
            if !is_non_negative(&zone.clearance)
                || !fill_valid
                || !connection_valid
                || !islands_valid
                || !stitching_valid
            {
                issues.push(LayoutValidationIssue::InvalidZonePolicy(zone.id.clone()));
            }
        }

        let mut keepout_ids = BTreeSet::new();
        for keepout in &self.keepouts {
            if !keepout_ids.insert(keepout.id.clone()) {
                issues.push(LayoutValidationIssue::DuplicateKeepout(keepout.id.clone()));
            }
            if let KeepoutScope::Copper(layers) = &keepout.scope {
                for &layer in layers {
                    if !routing_layers.contains(&layer) {
                        issues.push(LayoutValidationIssue::UnknownKeepoutLayer {
                            keepout: keepout.id.clone(),
                            layer,
                        });
                    }
                }
            }
            if keepout.boundary.len() < 3 {
                issues.push(LayoutValidationIssue::InvalidKeepoutBoundary(
                    keepout.id.clone(),
                ));
            }
        }

        let mut via_style_ids = BTreeSet::new();
        for style in &self.rules.via_styles {
            if !via_style_ids.insert(style.id.clone()) {
                issues.push(LayoutValidationIssue::DuplicateViaStyle(style.id.clone()));
            }
            let mut spans = BTreeSet::new();
            let spans_valid = style.allowed_spans.iter().all(|span| {
                span.start_layer < span.end_layer
                    && conductor_span_present(span.start_layer, span.end_layer, |layer| {
                        routing_layers.contains(&layer)
                    })
                    && spans.insert((span.start_layer, span.end_layer))
            });
            let mask_valid =
                [&style.mask.front, &style.mask.back]
                    .into_iter()
                    .all(|mask| match mask {
                        ViaMaskDisposition::Open { margin } => {
                            is_strictly_positive(&(style.land_diameter.clone() + margin + margin))
                        }
                        ViaMaskDisposition::Unspecified | ViaMaskDisposition::Tented => true,
                    });
            if !is_strictly_positive(&style.land_diameter)
                || !is_strictly_positive(&style.drill_diameter)
                || !matches!(
                    style.drill_diameter.predicate_cmp(&style.land_diameter),
                    Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
                )
                || style.plating != Plating::Plated
                || !spans_valid
                || !mask_valid
            {
                issues.push(LayoutValidationIssue::InvalidViaStyle(style.id.clone()));
            }
        }

        let mut class_ids = BTreeSet::new();
        let mut classified_nets = BTreeSet::new();
        for class in &self.rules.net_classes {
            if !class_ids.insert(class.id.clone()) {
                issues.push(LayoutValidationIssue::DuplicateNetClass(class.id.clone()));
            }
            for net in &class.nets {
                if !classified_nets.insert(net.clone()) {
                    issues.push(LayoutValidationIssue::NetInMultipleClasses(net.clone()));
                }
                if !net_ids.contains(net) {
                    issues.push(LayoutValidationIssue::UnknownNetClassNet {
                        class: class.id.clone(),
                        net: net.clone(),
                    });
                }
            }
            if let Some(style) = &class.preferred_via_style
                && !via_style_ids.contains(style)
            {
                issues.push(LayoutValidationIssue::UnknownNetClassViaStyle {
                    class: class.id.clone(),
                    style: style.clone(),
                });
            }
            let dimensions = [
                &class.min_trace_width,
                &class.preferred_trace_width,
                &class.min_clearance,
                &class.preferred_via_land_diameter,
                &class.preferred_via_drill_diameter,
                &class.max_length,
                &class.target_impedance_ohms,
                &class.impedance_tolerance_ohms,
            ];
            if dimensions
                .into_iter()
                .flatten()
                .any(|value| !is_strictly_positive(value))
            {
                issues.push(LayoutValidationIssue::InvalidNetClassConstraint(
                    class.id.clone(),
                ));
            }
        }
        if class_ids.len() == self.rules.net_classes.len() {
            match self.rules.resolve_net_classes() {
                Err(NetClassResolutionError::DuplicateClass(class)) => {
                    issues.push(LayoutValidationIssue::DuplicateNetClass(class));
                }
                Err(NetClassResolutionError::UnknownParent { class, parent }) => {
                    issues.push(LayoutValidationIssue::UnknownNetClassParent { class, parent });
                }
                Err(NetClassResolutionError::InheritanceCycle(class)) => {
                    issues.push(LayoutValidationIssue::NetClassInheritanceCycle(class));
                }
                Ok(classes) => {
                    for class in classes {
                        // A named style supplies its own independently validated dimensions.
                        if class.preferred_via_style.is_some() {
                            continue;
                        }
                        if let (Some(drill), Some(land)) = (
                            &class.preferred_via_drill_diameter,
                            &class.preferred_via_land_diameter,
                        ) {
                            match required_order(drill, land) {
                                Ok(Ordering::Greater) => issues.push(
                                    LayoutValidationIssue::InvalidNetClassConstraint(class.id),
                                ),
                                Ok(_) => {}
                                Err(UndecidedOrder { needed, stage }) => {
                                    issues.push(LayoutValidationIssue::UndecidedViaDimensions {
                                        class: class.id,
                                        needed,
                                        stage,
                                    })
                                }
                            }
                        }
                    }
                }
            }
        }

        let mut pair_ids = BTreeSet::new();
        for pair in &self.rules.differential_pairs {
            if !pair_ids.insert(pair.id.clone()) {
                issues.push(LayoutValidationIssue::DuplicateDifferentialPair(
                    pair.id.clone(),
                ));
            }
            if pair.positive == pair.negative
                || !net_ids.contains(&pair.positive)
                || !net_ids.contains(&pair.negative)
                || !is_strictly_positive(&pair.spacing)
                || pair
                    .max_skew
                    .as_ref()
                    .is_some_and(|value| !is_strictly_positive(value))
                || pair
                    .target_impedance_ohms
                    .as_ref()
                    .is_some_and(|value| !is_strictly_positive(value))
                || pair
                    .impedance_tolerance_ohms
                    .as_ref()
                    .is_some_and(|value| !is_strictly_positive(value))
                || pair.target_impedance_ohms.is_some() != pair.impedance_tolerance_ohms.is_some()
                || pair.neckdown.as_ref().is_some_and(|neckdown| {
                    !is_strictly_positive(&neckdown.trace_width)
                        || !is_strictly_positive(&neckdown.spacing)
                        || !is_strictly_positive(&neckdown.maximum_transition_length)
                        || neckdown.spacing.predicate_cmp(&pair.spacing)
                            != Some(std::cmp::Ordering::Less)
                })
            {
                issues.push(LayoutValidationIssue::InvalidDifferentialPair(
                    pair.id.clone(),
                ));
            }
        }

        let mut region_ids = BTreeSet::new();
        for region in &self.rules.route_constraint_regions {
            if !region_ids.insert(region.id.clone()) {
                issues.push(LayoutValidationIssue::DuplicateRouteConstraintRegion(
                    region.id.clone(),
                ));
            }
            for net in &region.nets {
                if !net_ids.contains(net) {
                    issues.push(LayoutValidationIssue::UnknownRouteConstraintRegionNet {
                        region: region.id.clone(),
                        net: net.clone(),
                    });
                }
            }
            let unique_nets = region.nets.iter().collect::<BTreeSet<_>>();
            let unique_layers = region.allowed_layers.iter().collect::<BTreeSet<_>>();
            let unique_directions = region.allowed_directions.iter().collect::<BTreeSet<_>>();
            if region.boundary.len() < 3
                || region.allowed_layers.is_empty()
                || region.allowed_directions.is_empty()
                || unique_nets.len() != region.nets.len()
                || unique_layers.len() != region.allowed_layers.len()
                || unique_directions.len() != region.allowed_directions.len()
                || region
                    .allowed_layers
                    .iter()
                    .any(|layer| !routing_layers.contains(layer))
            {
                issues.push(LayoutValidationIssue::InvalidRouteConstraintRegion(
                    region.id.clone(),
                ));
            }
        }

        let mut rule_region_ids = BTreeSet::new();
        for region in &self.rules.route_rule_regions {
            if !rule_region_ids.insert(region.id.clone()) {
                issues.push(LayoutValidationIssue::DuplicateRouteRuleRegion(
                    region.id.clone(),
                ));
            }
            for net in &region.nets {
                if !net_ids.contains(net) {
                    issues.push(LayoutValidationIssue::UnknownRouteRuleRegionNet {
                        region: region.id.clone(),
                        net: net.clone(),
                    });
                }
            }
            let unique_nets = region.nets.iter().collect::<BTreeSet<_>>();
            if region.boundary.len() < 3
                || unique_nets.len() != region.nets.len()
                || region.min_trace_width.is_none() && region.min_clearance.is_none()
                || region
                    .min_trace_width
                    .as_ref()
                    .is_some_and(|width| !is_strictly_positive(width))
                || region
                    .min_clearance
                    .as_ref()
                    .is_some_and(|clearance| !is_non_negative(clearance))
            {
                issues.push(LayoutValidationIssue::InvalidRouteRuleRegion(
                    region.id.clone(),
                ));
            }
        }

        let mut escape_ids = BTreeSet::new();
        for policy in &self.rules.escape_policies {
            if !escape_ids.insert(policy.id.clone()) {
                issues.push(LayoutValidationIssue::DuplicateEscapePolicy(
                    policy.id.clone(),
                ));
            }
            for instance in &policy.instances {
                if !placed_instances.contains(instance) {
                    issues.push(LayoutValidationIssue::UnknownEscapePolicyInstance {
                        policy: policy.id.clone(),
                        instance: instance.clone(),
                    });
                }
            }
            for net in &policy.nets {
                if !net_ids.contains(net) {
                    issues.push(LayoutValidationIssue::UnknownEscapePolicyNet {
                        policy: policy.id.clone(),
                        net: net.clone(),
                    });
                }
            }
            let unique_instances = policy.instances.iter().collect::<BTreeSet<_>>();
            let unique_nets = policy.nets.iter().collect::<BTreeSet<_>>();
            let unique_layers = policy.allowed_layers.iter().collect::<BTreeSet<_>>();
            let unique_directions = policy.allowed_directions.iter().collect::<BTreeSet<_>>();
            if policy.instances.is_empty()
                || !is_strictly_positive(&policy.max_distance)
                || policy.allowed_layers.is_empty()
                || policy.allowed_directions.is_empty()
                || unique_instances.len() != policy.instances.len()
                || unique_nets.len() != policy.nets.len()
                || unique_layers.len() != policy.allowed_layers.len()
                || unique_directions.len() != policy.allowed_directions.len()
                || policy
                    .allowed_layers
                    .iter()
                    .any(|layer| !routing_layers.contains(layer))
            {
                issues.push(LayoutValidationIssue::InvalidEscapePolicy(
                    policy.id.clone(),
                ));
            }
        }

        let mut tuning_ids = BTreeSet::new();
        for pattern in &self.rules.length_tuning_patterns {
            if !tuning_ids.insert(pattern.id.clone()) {
                issues.push(LayoutValidationIssue::DuplicateLengthTuningPattern(
                    pattern.id.clone(),
                ));
            }
            let selected_route = pattern
                .route
                .as_ref()
                .and_then(|route| self.routes.iter().find(|candidate| &candidate.id == route));
            if !net_ids.contains(&pattern.net)
                || pattern.route.is_some()
                    && selected_route.is_none_or(|route| route.net != pattern.net)
            {
                issues.push(LayoutValidationIssue::InvalidLengthTuningTarget(
                    pattern.id.clone(),
                ));
            }
            if pattern.region.len() < 3
                || !is_strictly_positive(&pattern.target_length)
                || !is_non_negative(&pattern.tolerance)
                || !is_strictly_positive(&pattern.amplitude)
                || !is_strictly_positive(&pattern.pitch)
                || pattern.maximum_cycles == 0
            {
                issues.push(LayoutValidationIssue::InvalidLengthTuningPattern(
                    pattern.id.clone(),
                ));
            }
        }

        let mut phase_group_ids = BTreeSet::new();
        for group in &self.rules.phase_tuning_groups {
            if !phase_group_ids.insert(group.id.clone()) {
                issues.push(LayoutValidationIssue::DuplicatePhaseTuningGroup(
                    group.id.clone(),
                ));
            }
            let unique_patterns = group.patterns.iter().collect::<BTreeSet<_>>();
            let member_patterns = group
                .patterns
                .iter()
                .filter_map(|id| {
                    self.rules
                        .length_tuning_patterns
                        .iter()
                        .find(|pattern| &pattern.id == id)
                })
                .collect::<Vec<_>>();
            let unique_nets = member_patterns
                .iter()
                .map(|pattern| &pattern.net)
                .collect::<BTreeSet<_>>();
            let differential_pair_is_valid = group.differential_pair.as_ref().is_none_or(|id| {
                self.rules
                    .differential_pairs
                    .iter()
                    .find(|pair| &pair.id == id)
                    .is_some_and(|pair| {
                        member_patterns.len() == 2
                            && unique_nets.len() == 2
                            && unique_nets.contains(&pair.positive)
                            && unique_nets.contains(&pair.negative)
                    })
            });
            if unique_patterns.len() != group.patterns.len()
                || member_patterns.len() != group.patterns.len()
                || unique_nets.len() != group.patterns.len()
                || !differential_pair_is_valid
            {
                issues.push(LayoutValidationIssue::InvalidPhaseTuningTarget(
                    group.id.clone(),
                ));
            }
            if group.patterns.len() < 2
                || !is_non_negative(&group.maximum_skew)
                || !is_non_negative(&group.minimum_clearance)
            {
                issues.push(LayoutValidationIssue::InvalidPhaseTuningGroup(
                    group.id.clone(),
                ));
            }
        }

        LayoutValidationReport { issues }
    }

    /// Apply fixed and relative equations and check the remaining constraints
    /// with strict predicates. Origins retain authored order. A dependency cycle
    /// leaves its members and dependents at their authored positions and skips
    /// checks requiring their origins. Independent placements still resolve.
    ///
    /// Inspect [`PlacementResolutionReport::is_satisfied`] before using the
    /// coordinates. Structural failures leave every origin unchanged.
    pub fn resolve_placement_constraints(&self, circuit: &Circuit) -> PlacementResolutionReport {
        let validation = self.validate(circuit);
        if !validation.is_valid() {
            let issues = validation.into_placement_issues();
            return PlacementResolutionReport {
                placements: self.placements.clone(),
                issues,
            };
        }
        let authored = self
            .placements
            .iter()
            .map(|placement| (placement.instance.clone(), placement.position.clone()))
            .collect::<BTreeMap<_, _>>();
        let drivers = self
            .placement_constraints
            .iter()
            .filter_map(|constraint| match &constraint.kind {
                PlacementConstraintKind::Fixed { instance, .. }
                | PlacementConstraintKind::Relative { instance, .. } => {
                    Some((instance.clone(), &constraint.kind))
                }
                _ => None,
            })
            .collect::<BTreeMap<_, _>>();
        let mut issues = Vec::new();
        let resolved = resolve_positions(&authored, &drivers, &mut issues);
        let mut placements = self.placements.clone();
        for placement in &mut placements {
            if let Some(position) = resolved.get(&placement.instance) {
                placement.position.clone_from(position);
            }
        }
        for constraint in &self.placement_constraints {
            let (decision, violation) = match &constraint.kind {
                PlacementConstraintKind::AlignX { instances }
                | PlacementConstraintKind::AlignY { instances } => {
                    if instances.iter().any(|id| !resolved.contains_key(id)) {
                        continue;
                    }
                    let (coordinate, issue): (fn(&Point2) -> &Real, _) =
                        if matches!(constraint.kind, PlacementConstraintKind::AlignX { .. }) {
                            (
                                |point| &point.x,
                                PlacementResolutionIssue::MisalignedX(constraint.id.clone()),
                            )
                        } else {
                            (
                                |point| &point.y,
                                PlacementResolutionIssue::MisalignedY(constraint.id.clone()),
                            )
                        };
                    let first = coordinate(&resolved[&instances[0]]);
                    (
                        orders_hold(
                            instances[1..]
                                .iter()
                                .map(|id| (coordinate(&resolved[id]), first)),
                            Ordering::is_eq,
                        ),
                        issue,
                    )
                }
                PlacementConstraintKind::Within { instance, min, max } => {
                    let Some(point) = resolved.get(instance) else {
                        continue;
                    };
                    (
                        placement_in_region(point, min, max),
                        PlacementResolutionIssue::OutsideRegion(constraint.id.clone()),
                    )
                }
                PlacementConstraintKind::WithinDistance {
                    subject,
                    anchor,
                    maximum,
                } => {
                    if !resolved.contains_key(subject.instance())
                        || !resolved.contains_key(anchor.instance())
                    {
                        continue;
                    }
                    let Some(decision) = placement_within_distance(
                        self,
                        |id| {
                            placements
                                .iter()
                                .find(|placement| &placement.instance == id)
                        },
                        subject,
                        anchor,
                        maximum,
                    ) else {
                        issues.push(PlacementResolutionIssue::InvalidLayout);
                        continue;
                    };
                    (
                        decision,
                        PlacementResolutionIssue::OutsideDistance(constraint.id.clone()),
                    )
                }
                PlacementConstraintKind::AllowedRotations {
                    instance,
                    rotations_degrees,
                } => {
                    let placement = placements
                        .iter()
                        .find(|p| &p.instance == instance)
                        .expect("validated rotation constraint has a placement");
                    (
                        crate::placement::real_slice_contains(
                            rotations_degrees,
                            &placement.rotation_degrees,
                        ),
                        PlacementResolutionIssue::DisallowedRotation(constraint.id.clone()),
                    )
                }
                PlacementConstraintKind::AllowedSides { instance, sides } => {
                    let allowed = placements.iter().any(|placement| {
                        placement.instance == *instance && sides.contains(&placement.side)
                    });
                    (
                        Ok(allowed),
                        PlacementResolutionIssue::DisallowedSide(constraint.id.clone()),
                    )
                }
                PlacementConstraintKind::Fixed { .. }
                | PlacementConstraintKind::Relative { .. } => continue,
            };
            match decision {
                Ok(true) => {}
                Ok(false) => issues.push(violation),
                Err(UndecidedOrder { needed, stage }) => {
                    issues.push(PlacementResolutionIssue::Undecided {
                        constraint: constraint.id.clone(),
                        needed,
                        stage,
                    })
                }
            }
        }
        PlacementResolutionReport { placements, issues }
    }
}

/// Require a placement and footprint. Pin anchors also require a binding and
/// at least one pad mapping. Pad anchors require the named pad itself.
fn placement_anchor_exists(
    layout: &PcbLayout,
    circuit: &Circuit,
    anchor: &PlacementAnchor,
) -> bool {
    let Some(placement) = layout
        .placements
        .iter()
        .find(|placement| placement.instance == *anchor.instance())
    else {
        return false;
    };
    let Some(pattern) = layout
        .land_patterns
        .iter()
        .find(|pattern| pattern.id == placement.land_pattern)
    else {
        return false;
    };
    match anchor {
        PlacementAnchor::Instance(_) => true,
        PlacementAnchor::Pin { instance, pin } => {
            circuit
                .instances
                .iter()
                .find(|candidate| candidate.id == *instance)
                .is_some_and(|instance| instance.pins.iter().any(|binding| binding.pin == *pin))
                && pattern.pin_map.iter().any(|mapping| mapping.pin == *pin)
        }
        PlacementAnchor::Pad { pad, .. } => {
            pattern.pads.iter().any(|candidate| candidate.id == *pad)
        }
    }
}

/// Test both inclusive coordinate ranges. A proved violation decides
/// the result even if a preceding comparison was uncertain.
pub(crate) fn placement_in_region(
    point: &Point2,
    min: &Point2,
    max: &Point2,
) -> Result<bool, UndecidedOrder> {
    orders_hold(
        [
            (&min.x, &point.x),
            (&point.x, &max.x),
            (&min.y, &point.y),
            (&point.y, &max.y),
        ],
        |order| !order.is_gt(),
    )
}

/// Compare squared anchor distance against a validated positive limit.
/// The lookup supplies one consistent placement snapshot, including any
/// trial substitution. Missing geometry returns `None`, whereas a refused
/// arithmetic comparison returns `Some(Err(_))`.
pub(crate) fn placement_within_distance<'a>(
    layout: &PcbLayout,
    lookup: impl Fn(&CircuitInstanceId) -> Option<&'a PcbPlacement>,
    subject: &PlacementAnchor,
    anchor: &PlacementAnchor,
    maximum: &Real,
) -> Option<Result<bool, UndecidedOrder>> {
    let point = |anchor: &PlacementAnchor| {
        placement_anchor_point(layout, lookup(anchor.instance())?, anchor)
    };
    let subject = point(subject)?;
    let anchor = point(anchor)?;
    let dx = subject.x - anchor.x;
    let dy = subject.y - anchor.y;
    Some(required_order(&(&dx * &dx + &dy * &dy), &(maximum * maximum)).map(|order| !order.is_gt()))
}

/// Resolve an anchor on its selected component. Pin anchors average
/// transformed pad centers with equal weight. Validate the layout first,
/// since missing pads drop out of that mean. Return `None` for an
/// unavailable pad, missing footprint or empty set of centers.
fn placement_anchor_point(
    layout: &PcbLayout,
    placement: &PcbPlacement,
    anchor: &PlacementAnchor,
) -> Option<Point2> {
    match anchor {
        PlacementAnchor::Instance(_) => Some(placement.position.clone()),
        PlacementAnchor::Pin { pin, .. } => {
            let pattern = layout
                .land_patterns
                .iter()
                .find(|pattern| pattern.id == placement.land_pattern)?;
            let points = pattern
                .pin_map
                .iter()
                .filter(|mapping| mapping.pin == *pin)
                .filter_map(|mapping| {
                    pattern
                        .pads
                        .iter()
                        .find(|pad| pad.id == mapping.pad)
                        .map(|pad| placement.transform_point(&pad.center))
                })
                .collect::<Vec<_>>();
            let count = points.len();
            (!points.is_empty()).then(|| {
                let (x, y) = points
                    .into_iter()
                    .fold((Real::zero(), Real::zero()), |(x, y), point| {
                        (x + point.x, y + point.y)
                    });
                let count = Real::from(count as u64);
                Point2::new(
                    (x / count.clone()).expect("a pin centroid has at least one pad"),
                    (y / count).expect("a pin centroid has at least one pad"),
                )
            })
        }
        PlacementAnchor::Pad { pad, .. } => {
            let pattern = layout
                .land_patterns
                .iter()
                .find(|pattern| pattern.id == placement.land_pattern)?;
            let pad = pattern.pads.iter().find(|candidate| candidate.id == *pad)?;
            Some(placement.transform_point(&pad.center))
        }
    }
}

/// Follow each single-driver path iteratively. Once a cycle is reached,
/// exclude its entire dependent path from the map of usable coordinates.
/// The first repeated instance identifies that cycle exactly once.
fn resolve_positions(
    authored: &BTreeMap<CircuitInstanceId, Point2>,
    drivers: &BTreeMap<CircuitInstanceId, &PlacementConstraintKind>,
    issues: &mut Vec<PlacementResolutionIssue>,
) -> BTreeMap<CircuitInstanceId, Point2> {
    let mut resolved = BTreeMap::new();
    let mut blocked = BTreeSet::new();
    let mut visiting = BTreeSet::new();
    let mut path = Vec::new();
    for start in authored.keys() {
        let mut current = start;
        while !resolved.contains_key(current) && !blocked.contains(current) {
            if !visiting.insert(current) {
                issues.push(PlacementResolutionIssue::RelativeCycle(current.clone()));
                blocked.insert(current);
                break;
            }
            match drivers.get(current) {
                Some(PlacementConstraintKind::Relative { anchor, offset, .. }) => {
                    path.push((current, offset));
                    current = anchor;
                }
                Some(PlacementConstraintKind::Fixed { position, .. }) => {
                    resolved.insert(current.clone(), position.clone());
                }
                _ => {
                    resolved.insert(current.clone(), authored[current].clone());
                }
            }
        }
        if blocked.contains(current) {
            blocked.extend(std::mem::take(&mut visiting));
            path.clear();
            continue;
        }
        visiting.clear();
        while let Some((instance, offset)) = path.pop() {
            let anchor = &resolved[current];
            let position = Point2::new(&anchor.x + &offset.x, &anchor.y + &offset.y);
            resolved.insert(instance.clone(), position);
            current = instance;
        }
    }
    resolved
}

/// Test a conjunction in source order. A later counterexample suffices
/// after an unresolved comparison. Otherwise preserve the first refusal.
/// Stop immediately if the shared solver scope has denied further work.
pub(crate) fn orders_hold<'a>(
    pairs: impl IntoIterator<Item = (&'a Real, &'a Real)>,
    accepts: impl Fn(Ordering) -> bool,
) -> Result<bool, UndecidedOrder> {
    let mut unresolved = None;
    for (left, right) in pairs {
        match required_order(left, right) {
            Ok(order) if !accepts(order) => return Ok(false),
            Ok(_) => {}
            Err(error) if hypersolve::work_budget::exhaustion().is_some() => return Err(error),
            Err(error) => {
                unresolved.get_or_insert(error);
            }
        }
    }
    unresolved.map_or(Ok(true), Err)
}

/// Admit only a certified positive sign under the circuit predicate policy.
fn is_strictly_positive(value: &Real) -> bool {
    value.predicate_sign() == Some(RealSign::Positive)
}

/// Require proof of zero or positivity. An unresolved sign fails admission.
fn is_non_negative(value: &Real) -> bool {
    matches!(
        value.predicate_sign(),
        Some(RealSign::Zero | RealSign::Positive)
    )
}
