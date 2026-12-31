//! Lower a validated circuit and layout into board-space features, optional
//! layer images and a separate 3D review assembly.
//!
//! Keep [`PcbMaterializationReport::predicate_certainty`] with the result.
//! It describes decisions consumed under the selected predicate policy.
//! Inspect [`PcbMaterializationReport::projections`] separately. A certified
//! predicate on a projected path says nothing about the error in the path.
//! Curved routes use binary64 centerlines and polygonal strokes. Zone thermal
//! spokes terminate at clearance bounds. Mesh and glTF output add their own
//! discretization. None of those artifacts can restore an exact source.
//!
//! The retained layout remains authoritative. Materialized profiles are output
//! products with source ids and net identities, so a boolean union never
//! destroys the information needed by `hyperdrc` or an interchange adapter.

pub(crate) mod projection;
#[cfg(test)]
mod storage_tests;

use std::cell::Cell;
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::{Display, Formatter};
use std::io::{BufReader, Cursor};

use csgrs::curve;
use csgrs::errors::CurveOperationError;
use csgrs::solid::{self, SolidExt};
use csgrs::{AttributedMesh, GeometryCertainty, GeometryContext, GeometryOutcome};
use hypercurve::{
    CircularArc2, Contour2, Curve2, CurveCertainty, CurvePath2, CurveRegion2, CurveRegionLoopRole,
    ExactCurveError, FillRule, LineSeg2, OffsetCap, OffsetCornerStyle2, Point2 as CurvePoint2,
};
use hyperlattice::Point2;
use hyperlimit::{Certainty, PredicateOutcome, PredicatePolicy};
use hyperpath::TraceLayer;
use hyperreal::Real;
use sha2::{Digest, Sha256};

use crate::layout::{
    BoardBoundaryGeometryError, BoardSide, CopperZone, CopperZoneConnection, CopperZoneFill,
    DrillShape, KeepoutScope, LandPatternGraphic, LandPatternGraphicPrimitive, LandPatternPad,
    LayerRole, PadShape, Pcb3dModelFormat, Pcb3dModelReference, PcbLayout, PcbPlacement, Plating,
    ViaMaskDisposition,
};
use crate::{
    Circuit, CircuitInstanceId, LandPatternGraphicId, LandPatternId, NetId, PadId, PinRef, RouteId,
    ViaId, ZoneId,
};

/// Immutable predicate policy selected for one PCB materialization operation.
#[repr(transparent)]
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
pub struct MaterializationContext {
    /// Policy forwarded to the operation’s scalar and curve decisions.
    predicates: PredicatePolicy,
}

impl MaterializationContext {
    /// Require certified predicate decisions. Explicit finite projections still apply.
    pub const STRICT: Self = Self::new(PredicatePolicy::STRICT);

    /// Materialization may consume Hyperlimit's terminal 512-bit interpretation.
    pub const APPROXIMATE_512: Self = Self::new(PredicatePolicy::APPROXIMATE_512);

    /// Construct a materialization context with the selected predicate policy.
    pub const fn new(predicates: PredicatePolicy) -> Self {
        Self { predicates }
    }

    /// Return the selected Hyperlimit predicate policy.
    pub const fn predicate_policy(self) -> PredicatePolicy {
        self.predicates
    }

    /// Derive the matching CSG curve/mesh operation context.
    pub const fn geometry_context(self) -> GeometryContext {
        GeometryContext::new(self.predicates)
    }
}

/// Track the weakest decision consumed across one lowering or assembly operation.
struct MaterializationDecisions {
    /// Policy shared by scalar comparisons and context-aware kernel calls.
    predicates: PredicatePolicy,
    /// Sticky terminal flag, including any qualification inherited by a preview.
    certainty: Cell<GeometryCertainty>,
}

impl MaterializationDecisions {
    /// Start with certified decisions under the requested policy. A consumer
    /// of prior geometry must separately observe its inherited certainty.
    fn new(context: &MaterializationContext) -> Self {
        Self {
            predicates: context.predicate_policy(),
            certainty: Cell::new(GeometryCertainty::Certified),
        }
    }

    /// Pass the same predicate policy to csgrs constructors and transforms.
    fn geometry_context(&self) -> GeometryContext {
        GeometryContext::new(self.predicates)
    }

    /// Read the weakest predicate receipt accumulated so far.
    fn certainty(&self) -> GeometryCertainty {
        self.certainty.get()
    }

    /// Latch an approximate terminal. Later certified decisions cannot clear it.
    fn observe(&self, certainty: GeometryCertainty) {
        if certainty == GeometryCertainty::Approximate512Consumed {
            self.certainty
                .set(GeometryCertainty::Approximate512Consumed);
        }
    }

    /// Transfer Hypercurve’s terminal qualification into the board receipt.
    fn observe_curve(&self, certainty: CurveCertainty) {
        if certainty == CurveCertainty::Approximate512Consumed {
            self.observe(GeometryCertainty::Approximate512Consumed);
        }
    }

    /// Runs principal exact Hypercurve operations under this materialization's
    /// predicate policy through [`hypercurve::evaluate_under`], recording any
    /// approximate terminal they consumed.
    fn exact_curve<T>(&self, operation: impl FnOnce() -> T) -> T {
        let provisional = hypercurve::evaluate_under(self.predicates, operation);
        self.observe_curve(provisional.certainty());
        provisional.into_unverified()
    }

    /// Observe successful geometry before returning the value. Pass errors through unchanged.
    fn consume_geometry<T, E>(&self, result: Result<GeometryOutcome<T>, E>) -> Result<T, E> {
        result.map(|outcome| {
            self.observe(outcome.certainty);
            outcome.value
        })
    }

    /// Build a lower-left-origin rectangle, preserving dimension checks and empty results.
    fn rectangle(
        &self,
        width: Real,
        height: Real,
    ) -> Result<CurveRegion2, GeometryMaterializationError> {
        self.consume_geometry(curve::rectangle(
            width,
            height,
            GeometryContext::new(self.predicates),
        ))
        .map_err(GeometryMaterializationError::Construction)
    }

    /// Shift the planar region without discarding transform validation or certainty.
    fn translated(
        &self,
        input: &CurveRegion2,
        x: Real,
        y: Real,
    ) -> Result<CurveRegion2, GeometryMaterializationError> {
        self.consume_geometry(curve::translated(input, x, y, self.geometry_context()))
            .map_err(GeometryMaterializationError::Construction)
    }

    /// Apply signed axis factors, including rear-side reflection, with the selected policy.
    fn scaled(
        &self,
        input: &CurveRegion2,
        x: Real,
        y: Real,
    ) -> Result<CurveRegion2, GeometryMaterializationError> {
        self.consume_geometry(curve::scaled(input, x, y, self.geometry_context()))
            .map_err(GeometryMaterializationError::Construction)
    }

    /// Rotate around the local origin in degrees and retain the consumed decision receipt.
    fn rotated(
        &self,
        input: &CurveRegion2,
        z_degrees: Real,
    ) -> Result<CurveRegion2, GeometryMaterializationError> {
        self.consume_geometry(curve::rotated(input, z_degrees, self.geometry_context()))
            .map_err(GeometryMaterializationError::Construction)
    }

    /// Record a consumed terminal and return the selected order, or None for an undecided comparison.
    fn compare_reals(&self, left: &Real, right: &Real) -> Option<Ordering> {
        self.compare_with_refinement(left, right).ok()
    }

    /// Observe terminal use and retain the reason and stage of a refusal.
    /// Storage denial stops capsule admission and island area ordering.
    fn compare_with_refinement(
        &self,
        left: &Real,
        right: &Real,
    ) -> Result<Ordering, hyperlimit::PredicateRefinement> {
        match hyperlimit::compare_reals(left, right, self.predicates) {
            PredicateOutcome::Decided {
                value, certainty, ..
            } => {
                if certainty == Certainty::Approximate {
                    self.certainty
                        .set(GeometryCertainty::Approximate512Consumed);
                }
                Ok(value)
            }
            PredicateOutcome::Unknown { needed, stage } => {
                Err(hyperlimit::PredicateRefinement { needed, stage })
            }
        }
    }
}

/// Source-unit process margins, layer aggregation, font selection and route projection.
#[derive(Clone, Debug, PartialEq)]
pub struct MaterializationOptions {
    /// Build boolean-unioned copper and process-layer images.
    ///
    /// DRC consumers that inspect source-addressable features can disable this
    /// aggregation while retaining each source-addressable
    /// pad, route, via, drill, and process feature.
    pub aggregate_layer_images: bool,
    /// Default exact expansion applied to pad solder-mask openings when the pad delegates policy.
    pub default_solder_mask_margin: Real,
    /// Default exact expansion/reduction applied to SMD paste apertures when delegated by the pad.
    pub default_paste_margin: Real,
    /// Caller-selected font bytes and stable identity for production text lowering.
    pub production_text: Option<ProductionTextPolicy>,
    /// Finite positive sagitta target for route arc centerlines in source units.
    pub route_arc_chord_error: f64,
    /// Finite positive distance in source units from each rounded subcurve's
    /// interior controls to its closed chord. This local test excludes input
    /// and subdivision rounding, stroke construction and topology changes.
    pub route_bezier_chord_error: f64,
}

impl Default for MaterializationOptions {
    /// Enable layer unions, use zero delegated margins, request 0.001 source
    /// units for curved routes and retain text without selecting a font.
    fn default() -> Self {
        Self {
            aggregate_layer_images: true,
            default_solder_mask_margin: Real::zero(),
            default_paste_margin: Real::zero(),
            production_text: None,
            route_arc_chord_error: 1.0e-3,
            route_bezier_chord_error: 1.0e-3,
        }
    }
}

/// Reproducible caller-selected font policy for production artwork.
///
/// Construction uses the selected materialization context and retains its
/// certainty receipt. Invalid fonts, missing glyphs and failed outlines return
/// [`GeometryMaterializationError::Construction`] with the typed source error;
/// they no longer produce a successful report with omitted artwork.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ProductionTextPolicy {
    /// Stable human-readable font identity recorded in release evidence.
    pub font_name: String,
    /// Complete OpenType/TrueType font bytes used by csgrs's outline importer.
    pub font_data: Vec<u8>,
}

/// Digest evidence for the exact font bytes used during materialization.
#[derive(Clone, Debug, Eq, PartialEq, serde::Deserialize, serde::Serialize)]
pub struct ProductionTextEvidence {
    /// Caller-declared font identity.
    pub font_name: String,
    /// Lowercase SHA-256 of the exact font bytes.
    pub sha256: String,
}

/// Finite projection at a geometry or output boundary.
///
/// Route entries identify each curved family present and its centerline
/// target. The entire route uses a polygonal stroke with twelve edges per
/// cap and miters limited to four half-widths. A zero-length outline edge
/// can trigger a retry as rectangles with sixteen-sided joints. These
/// entries do not distinguish the retry or bound the final copper error.
#[derive(Clone, Debug, Eq, PartialEq, serde::Deserialize, serde::Serialize)]
pub enum MaterializationProjection {
    /// Exact hyperpath arc projected to a polyline before stroke materialization.
    CircularRoutePolyline {
        /// Stable semantic route source.
        source: String,
        /// Requested maximum chord error, retained as a deterministic decimal string.
        chord_error: String,
    },
    /// Exact hyperpath cubic Bezier projected to a polyline before stroke materialization.
    CubicBezierRoutePolyline {
        /// Stable semantic route source.
        source: String,
        /// Requested local control-to-chord distance as a deterministic decimal string.
        chord_error: String,
    },
    /// Cubic board edge subdivided before the separate CAM decimal rounding.
    CubicBezierBoardContourPolyline {
        /// Stable semantic contour source (`board.exterior` or `board.cutout[n]`).
        source: String,
        /// Zero-based segment index within the retained contour.
        segment: usize,
        /// Requested local control-to-chord distance as a deterministic decimal string.
        chord_error: String,
        /// Number of emitted linear interpolation segments.
        generated_segments: usize,
    },
}

/// Audited realization summary for one retained copper zone.
#[derive(Clone, Debug, Eq, PartialEq, serde::Deserialize, serde::Serialize)]
pub struct ZoneMaterializationEvidence {
    /// Stable semantic zone source.
    pub source: String,
    /// Retained zone priority.
    pub priority: i32,
    /// `solid` or `hatched`.
    pub fill: String,
    /// `solid`, `isolated`, or `thermal-relief`.
    pub connection: String,
    /// Diagnostic rendering of the clearance. Retain the layout for the exact value.
    pub clearance: String,
    /// Foreign-net features considered for clearance, including disjoint ones.
    pub cleared_foreign_features: usize,
    /// Same-net pads/vias receiving isolated or thermal treatment.
    pub treated_same_net_lands: usize,
    /// Thermal lands whose spoke termination used the profile bounding box.
    pub thermal_bounding_box_projections: usize,
    /// Applicable keepouts, including cutters proved disjoint from the fill.
    pub applied_keepouts: usize,
    /// Islands present after fill, clearance, and connection realization.
    pub initial_islands: usize,
    /// Islands retained after applying the authored cleanup policy.
    pub retained_islands: usize,
    /// Islands rejected because they did not intersect same-net copper.
    pub pruned_unconnected_islands: usize,
    /// Unconnected islands rejected because their exact filled area was below the threshold.
    pub pruned_below_area_islands: usize,
}

/// Source kind retained for one materialized copper feature.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CopperFeatureKind {
    /// Component land-pattern pad.
    Pad,
    /// Routed trace chain.
    Route,
    /// Via land.
    Via,
    /// Copper-zone source boundary.
    Zone,
    /// Copper artwork retained by a reusable land pattern.
    Artwork,
}

/// Stable semantic owner of one materialized copper feature.
///
/// Geometry consumers may use [`MaterializedCopperFeature::source`] for
/// diagnostics, while circuit, DRC, and manufacturing adapters should use this
/// typed identity rather than parsing that display string.
#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum MaterializedCopperIdentity {
    /// One physical pad belonging to a placed logical instance.
    Pad {
        /// Placed circuit instance.
        instance: CircuitInstanceId,
        /// Reusable land pattern.
        land_pattern: LandPatternId,
        /// Physical pad identity.
        pad: PadId,
        /// Logical pin mapped to the pad, when one is retained.
        pin: Option<PinRef>,
    },
    /// Authored route identity.
    Route(
        /// Stable route ID, shared by all segments in its stroke.
        RouteId,
    ),
    /// Authored or deterministically generated via identity.
    Via(
        /// Identity of the via whose land occupies this layer.
        ViaId,
    ),
    /// Authored copper-zone identity.
    Zone(
        /// Pour identity from the source layout.
        ZoneId,
    ),
    /// Copper artwork attached to a placed land pattern.
    Artwork {
        /// Placed circuit instance.
        instance: CircuitInstanceId,
        /// Reusable land pattern.
        land_pattern: LandPatternId,
        /// Land-pattern graphic identity.
        graphic: LandPatternGraphicId,
    },
}

/// One source-addressable copper feature before per-layer union.
#[derive(Clone, Debug)]
pub struct MaterializedCopperFeature {
    /// Stable source handle, prefixed by feature kind.
    pub source: String,
    /// Logical net when the source retained one.
    pub net: Option<NetId>,
    /// Copper layer receiving this feature.
    pub layer: TraceLayer,
    /// Semantic source kind.
    pub kind: CopperFeatureKind,
    /// Stable typed semantic owner.
    pub identity: MaterializedCopperIdentity,
    /// Exact board-space source anchor for diagnostics and spatial policies.
    pub anchor: Point2,
    /// Materialized board-space region. A curved trace retains the
    /// projected polygon here. Its source curves remain in the layout.
    pub profile: CurveRegion2,
}

/// Why a layer cannot supply its requested manufacturing image.
/// A completed empty union is a usable profile. A blocker takes
/// precedence even if a caller has left a profile in the report.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum LayerImageError {
    /// The signed composition failed during boundary extraction,
    /// role classification, table allocation or region construction.
    Composition(
        /// Original operation or native table failure.
        Box<CurveOperationError>,
    ),
    /// A layer entry has neither a completed union nor a diagnostic.
    MissingUnion,
    /// The requested layer is missing, duplicated, disabled or has
    /// a source count inconsistent with the materialized features.
    Inventory(
        /// Affected key and observed inventory discrepancy.
        String,
    ),
}

impl Display for LayerImageError {
    /// Keep the original cause visible in readiness and measurement reports.
    fn fmt(&self, f: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Composition(error) => Display::fmt(error, f),
            Self::MissingUnion => f.write_str("missing layer union"),
            Self::Inventory(detail) => f.write_str(detail),
        }
    }
}

impl std::error::Error for LayerImageError {
    /// Follow a failed composition to its native or principal operation.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Composition(source) => Some(source.as_ref()),
            Self::MissingUnion | Self::Inventory(_) => None,
        }
    }
}

/// Unioned copper image for one routing layer.
#[derive(Clone, Debug)]
pub struct LayerImage {
    /// Copper routing layer.
    pub layer: TraceLayer,
    /// Union of the source profiles under the report policy, possibly empty.
    pub copper: Option<CurveRegion2>,
    /// Number of retained source features represented by this layer image.
    pub source_feature_count: usize,
    /// Failed composition. A populated blocker always prevents use of the image.
    pub blocker: Option<LayerImageError>,
}

/// Side-aware non-copper production image role.
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub enum ProcessLayerRole {
    /// Front solder-mask opening image.
    FrontSolderMask,
    /// Back solder-mask opening image.
    BackSolderMask,
    /// Front stencil-paste aperture image.
    FrontPaste,
    /// Back stencil-paste aperture image.
    BackPaste,
    /// Front legend/silkscreen image.
    FrontSilkscreen,
    /// Back legend/silkscreen image.
    BackSilkscreen,
}

/// Semantic origin of one non-copper production feature.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ProcessFeatureKind {
    /// Pad-derived solder-mask opening.
    PadMaskOpening,
    /// Pad-derived stencil-paste aperture.
    PadPasteAperture,
    /// Explicit via solder-mask opening.
    ViaMaskOpening,
    /// Explicit land-pattern artwork.
    Artwork,
}

/// One independently source-addressable non-copper production feature.
#[derive(Clone, Debug)]
pub struct MaterializedProcessFeature {
    /// Stable source handle.
    pub source: String,
    /// Side/process image receiving the feature.
    pub role: ProcessLayerRole,
    /// Semantic source kind.
    pub kind: ProcessFeatureKind,
    /// Exact-aware board-space profile.
    pub profile: CurveRegion2,
}

/// Union or failed composition for one side and process.
#[derive(Clone, Debug)]
pub struct ProcessLayerImage {
    /// Side/process role.
    pub role: ProcessLayerRole,
    /// Union of the source profiles under the report policy, possibly empty.
    pub image: Option<CurveRegion2>,
    /// Number of retained source features represented by this image.
    pub source_feature_count: usize,
    /// Failed composition. A populated blocker always prevents use of the image.
    pub blocker: Option<LayerImageError>,
}

/// Retained artwork or process intent not materialized into production geometry.
#[derive(Clone, Debug, Eq, PartialEq, serde::Deserialize, serde::Serialize)]
#[serde(tag = "kind", rename_all = "kebab-case")]
pub enum ProcessMaterializationOmission {
    /// A stroked primitive omitted the required exact stroke width.
    MissingArtworkStroke {
        /// Graphic missing its line width.
        source: String,
    },
    /// Text remains retained because no production-font policy was selected.
    TextArtwork {
        /// Graphic retained for later font selection.
        source: String,
    },
    /// A valid selected font produced an empty outline for non-whitespace text.
    TextFontRejected {
        /// Graphic with no usable glyph outline.
        source: String,
    },
    /// Package-local edge-cut artwork was not merged with the authoritative board contour.
    PackageEdgeCuts {
        /// Graphic outside the board outline authority.
        source: String,
    },
    /// A custom layer has no declared production-file role.
    CustomArtworkLayer {
        /// Graphic with an unmapped layer.
        source: String,
        /// Authored layer name.
        layer: String,
    },
    /// One or more vias have no retained mask-tenting/opening policy on an applicable surface.
    ViaMaskIntentUnavailable {
        /// Vias counted once even when both faces lack intent.
        count: usize,
    },
    /// Legend geometry has not been clipped away from mask openings.
    SilkscreenNotClippedToMask,
}

/// Board-space drill or routed-slot handoff record.
#[derive(Clone, Debug, PartialEq)]
pub struct DrillHit {
    /// Stable source handle.
    pub source: String,
    /// Board-space center for round drills and placement origin for slots.
    pub center: Point2,
    /// Board-space drill/slot geometry.
    pub shape: DrillShape,
    /// Retained plating intent.
    pub plating: Plating,
}

/// Output of declarative PCB geometry materialization.
#[derive(Clone, Debug)]
pub struct PcbMaterializationReport {
    /// Substrate region after applying authored cutouts.
    pub substrate: CurveRegion2,
    /// Predicate policy selected for this materialization.
    pub predicate_policy: PredicatePolicy,
    /// Weakest predicate certainty consumed by completed materialization paths.
    pub predicate_certainty: GeometryCertainty,
    /// Whether CAM-oriented copper and process layer images were aggregated.
    ///
    /// Individual source features remain available when this is false,
    /// but fabrication consumers must reject the report as intentionally
    /// incomplete.
    pub layer_images_aggregated: bool,
    /// Individually addressable copper features with source and net identity.
    pub copper_features: Vec<MaterializedCopperFeature>,
    /// Per-layer union images suitable for Gerber or 3D lowering.
    pub copper_layers: Vec<LayerImage>,
    /// Individually source-addressable mask, paste, and legend features.
    pub process_features: Vec<MaterializedProcessFeature>,
    /// Per-side aggregates or their explicit union blockers.
    pub process_layers: Vec<ProcessLayerImage>,
    /// Explicitly retained production details not materialized.
    pub process_omissions: Vec<ProcessMaterializationOmission>,
    /// Exact font-byte identity when a production text policy was selected.
    pub production_text: Option<ProductionTextEvidence>,
    /// Curved-route centerline projections. Thermal bounds use separate zone counters.
    pub projections: Vec<MaterializationProjection>,
    /// Audited copper-zone fill/clearance/connection realizations.
    pub zone_realizations: Vec<ZoneMaterializationEvidence>,
    /// Deterministic generated stitching-via evidence.
    pub stitching_realizations: Vec<crate::ZoneStitchingEvidence>,
    /// Drill and routed-slot handoff records.
    pub drills: Vec<DrillHit>,
    /// Number of keepouts retained for downstream realization/DRC.
    pub retained_keepout_count: usize,
}

/// Physical role of one extruded stackup preview layer.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum Pcb3dLayerKind {
    /// Conductive image from a decided per-layer copper union.
    Copper {
        /// Physical conductor carrying this union.
        routing_layer: TraceLayer,
    },
    /// Uniform dielectric board planform.
    Dielectric,
    /// Solder-mask material with decided side-specific openings subtracted.
    SolderMask,
    /// Source-specific uniform board-planform layer.
    Custom(
        /// Authored custom stackup role.
        String,
    ),
}

/// Metadata attached to every triangle of one stackup preview solid.
#[derive(Clone, Debug, PartialEq)]
pub struct Pcb3dLayerMetadata {
    /// Authored stackup layer name.
    pub name: String,
    /// Physical layer role.
    pub kind: Pcb3dLayerKind,
    /// Exact elevation above the back surface, counting omitted layers too.
    pub z_start: Real,
    /// Exact layer thickness.
    pub thickness: Real,
}

/// One independently source-addressable extruded stackup layer.
#[derive(Clone, Debug)]
pub struct Pcb3dLayer {
    /// Layer metadata also cloned onto the mesh polygons.
    pub metadata: Pcb3dLayerMetadata,
    /// Exact-aware triangulated preview solid.
    pub solid: AttributedMesh<Pcb3dLayerMetadata>,
}

/// Metadata attached to a native package-body envelope preview.
#[derive(Clone, Debug, PartialEq)]
pub struct Pcb3dComponentBodyMetadata {
    /// Logical placed instance.
    pub instance: crate::CircuitInstanceId,
    /// Reusable land pattern supplying the body.
    pub land_pattern: crate::LandPatternId,
    /// Exact lower Z coordinate of the body envelope.
    pub z_start: Real,
    /// Exact body height.
    pub height: Real,
}

/// Independently inspectable native package-body envelope solid.
#[derive(Clone, Debug)]
pub struct Pcb3dComponentBody {
    /// Source identity and exact Z/model intent.
    pub metadata: Pcb3dComponentBodyMetadata,
    /// Exact-aware triangulated body envelope.
    pub solid: AttributedMesh<Pcb3dComponentBodyMetadata>,
}

/// Caller-controlled byte resolver for package-model URIs.
///
/// Filesystem, package registry, embedded asset, and authenticated fetch policy
/// remain outside HyperCircuit. The resolver returns the exact source bytes.
pub trait Pcb3dModelResolver {
    /// Resolves one retained reference or returns an audited diagnostic.
    fn resolve(&mut self, reference: &Pcb3dModelReference) -> Result<Vec<u8>, String>;
}

impl<F> Pcb3dModelResolver for F
where
    F: FnMut(&Pcb3dModelReference) -> Result<Vec<u8>, String>,
{
    /// Delegate one request directly to the caller's mutable closure.
    fn resolve(&mut self, reference: &Pcb3dModelReference) -> Result<Vec<u8>, String> {
        self(reference)
    }
}

/// Semantic metadata attached to one successfully loaded component mesh.
#[derive(Clone, Debug, PartialEq)]
pub struct Pcb3dComponentModelMetadata {
    /// Logical placed instance.
    pub instance: CircuitInstanceId,
    /// Reusable land pattern supplying the model reference.
    pub land_pattern: LandPatternId,
    /// Zero-based authored model record within the land pattern.
    pub model_index: usize,
    /// Exact retained URI, format, and local transform.
    pub reference: Pcb3dModelReference,
    /// Lowercase SHA-256 of the resolved source bytes.
    pub source_sha256: String,
}

/// Placed external package mesh after exact retained transforms.
#[derive(Clone, Debug)]
pub struct Pcb3dComponentModel {
    /// Source identity, transform, and digest evidence.
    pub metadata: Pcb3dComponentModelMetadata,
    /// Parsed and board-placed exact-aware triangle mesh.
    pub mesh: AttributedMesh<Pcb3dComponentModelMetadata>,
}

/// Successful external-model resolution and parse evidence.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Pcb3dModelResolutionEvidence {
    /// Logical placed instance.
    pub instance: CircuitInstanceId,
    /// Reusable land pattern supplying the reference.
    pub land_pattern: LandPatternId,
    /// Zero-based authored model record within the land pattern.
    pub model_index: usize,
    /// Stable source URI.
    pub uri: String,
    /// Explicit parsed source container.
    pub format: Pcb3dModelFormat,
    /// Lowercase SHA-256 of the exact resolved bytes.
    pub source_sha256: String,
    /// Triangle count after source-container triangulation.
    pub triangle_count: usize,
    /// Selected glTF scene index, or `None` for other source containers.
    pub source_scene_index: Option<usize>,
    /// Source mesh-node instances (or VRML shapes) visited.
    pub source_mesh_node_count: usize,
    /// Source triangle primitives (or VRML indexed face sets) flattened.
    pub source_primitive_count: usize,
    /// VRML line/point geometry omitted from the triangle mesh.
    pub ignored_non_mesh_geometry_count: usize,
    /// VRML polygons that could not form a surface.
    pub ignored_degenerate_polygon_count: usize,
    /// VRML triangles rejected by exact degeneracy checks.
    pub ignored_degenerate_triangle_count: usize,
}

/// Failure to subtract one admitted drill or slot. A round tool can
/// retry a blocked difference as four quarter disks. The first blocker
/// remains available if that retry fails. No partial cut is returned.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum DrillCutError {
    /// The whole cutter failed without a sector retry. Inspect the cause
    /// and the enclosing work result before deciding to retry.
    Whole(
        /// Original Boolean diagnostic.
        ExactCurveError,
    ),
    /// A round cutter could not be partitioned into four exact sectors.
    SectorConstruction {
        /// Geometric blocker from the whole cutter.
        whole: hypercurve::ExactCurveBlocker,
        /// Failed scalar, radial edge, arc, path or region construction.
        source: CurveOperationError,
    },
    /// The sector differences stopped before all four cuts completed.
    SectorDifference {
        /// Geometric blocker from the whole cutter.
        whole: hypercurve::ExactCurveBlocker,
        /// Zero-based sector in counterclockwise order starting at the
        /// northeast radius. Sector zero contains the north radial ray.
        index: usize,
        /// Boolean diagnostic for this sector.
        source: ExactCurveError,
    },
}

impl DrillCutError {
    /// Only a geometric blocker permits replay against individual
    /// copper features. A whole cut on a simpler feature can succeed
    /// even when the partition was blocked. Invalid input and resource
    /// refusals stop the cut.
    fn allows_copper_replay(&self) -> bool {
        match self {
            Self::Whole(error)
            | Self::SectorDifference { source: error, .. }
            | Self::SectorConstruction {
                source: CurveOperationError::Exact(error),
                ..
            } => {
                matches!(error, ExactCurveError::Blocked(b) if !b.reason().is_resource_failure())
            }
            Self::SectorConstruction {
                source: CurveOperationError::Native(_),
                ..
            } => false,
        }
    }
}

impl Display for DrillCutError {
    /// Describe both attempts when a partition was needed.
    fn fmt(&self, f: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Whole(error) => write!(f, "whole cutter: {error}"),
            Self::SectorConstruction { whole, source } => {
                write!(f, "whole cutter: {whole}, sector construction: {source}")
            }
            Self::SectorDifference {
                whole,
                index,
                source,
            } => {
                write!(f, "whole cutter: {whole}, sector {index}: {source}")
            }
        }
    }
}

impl std::error::Error for DrillCutError {
    /// Follow the last attempted operation. A sector error retains the
    /// whole-tool blocker separately in its `whole` field.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Whole(source) | Self::SectorDifference { source, .. } => Some(source),
            Self::SectorConstruction { source, .. } => Some(source),
        }
    }
}

/// Successfully applied semantic subtraction in one 3D preview layer.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum Pcb3dSubtractionKind {
    /// One retained round drill or routed slot.
    Drill {
        /// Stable pad/via drill source.
        source: String,
        /// Retained fabrication plating intent.
        plating: Plating,
    },
    /// One decided side-specific union of solder-mask openings.
    SolderMaskOpenings {
        /// Surface process image that supplied the opening geometry.
        role: ProcessLayerRole,
        /// Independently source-addressable features represented by the union.
        source_feature_count: usize,
    },
}

/// Evidence that a semantic tool image was subtracted from one physical layer.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Pcb3dSubtractionEvidence {
    /// Authored stackup layer receiving the subtraction.
    pub layer: String,
    /// Exact semantic tool family and source.
    pub kind: Pcb3dSubtractionKind,
}

/// Unmodeled detail or failed construction in a partial stackup review.
#[derive(Clone, Debug, PartialEq)]
pub enum Pcb3dAssemblyOmission {
    /// The supplied layout no longer contains a placed pattern.
    MissingLandPattern {
        /// Instance whose envelope and models could not be placed.
        instance: CircuitInstanceId,
        /// Unresolved library key retained by the placement.
        land_pattern: LandPatternId,
    },
    /// A populated copper image was unavailable, ambiguous or blocked. Skip this solid.
    BlockedCopperLayer {
        /// Physical routing ID.
        layer: u16,
        /// Union or aggregate inventory diagnostic.
        blocker: LayerImageError,
    },
    /// No source features or image were supplied for this conductor.
    EmptyCopperLayer {
        /// Bare physical routing ID.
        layer: u16,
    },
    /// A drill or slot could not produce a cutter. Review layers omit
    /// this cut and may show material at the intended opening.
    DrillProfileFailed {
        /// Drill source identity.
        source: String,
        /// Original profile failure, including any failed capsule retry.
        cause: Box<GeometryMaterializationError>,
    },
    /// A valid drill/slot cutter could not be subtracted from one physical layer.
    DrillSubtractionFailed {
        /// Drill source identity.
        source: String,
        /// Affected physical layer.
        layer: String,
        /// Failure of the cut against the current layer profile.
        cause: Box<DrillCutError>,
        /// First failure during per-feature copper replay, if attempted.
        /// Earlier successful cuts remain applied and recorded.
        replay: Option<Box<GeometryMaterializationError>>,
    },
    /// An ordered solder-mask layer was not outside the conductor stack.
    SolderMaskSideIndeterminate(
        /// Name of the layer whose outer face could not be inferred.
        String,
    ),
    /// A required mask union was blocked, missing or inconsistent. Skip this solid.
    SolderMaskImageBlocked {
        /// Affected physical mask layer.
        layer: String,
        /// Union or aggregate inventory diagnostic.
        blocker: LayerImageError,
    },
    /// A decided mask-opening image could not be subtracted from its physical layer.
    SolderMaskSubtractionFailed {
        /// Affected physical mask layer.
        layer: String,
        /// Planar difference failure.
        detail: String,
    },
    /// A custom physical layer used the board planform because no shape policy exists.
    CustomLayerUsesBoardPlanform(
        /// Name of the layer modeled using the substrate outline.
        String,
    ),
    /// A decided physical-layer profile could not be extruded without losing geometry.
    LayerExtrusionFailed {
        /// Authored stackup layer.
        layer: String,
        /// Native exact extrusion diagnostic.
        detail: String,
    },
    /// An extruded layer could not be positioned; no layer solid was published.
    LayerTransformFailed {
        /// Layer that could not be positioned.
        layer: String,
        /// Stable validation category.
        kind: csgrs::errors::ValidationErrorKind,
        /// Rendered transform error.
        detail: String,
    },
    /// A package body could not be positioned; no body solid was published.
    ComponentBodyTransformFailed {
        /// Placed instance.
        instance: String,
        /// Stable validation category.
        kind: csgrs::errors::ValidationErrorKind,
        /// Rendered transform error.
        detail: String,
    },
    /// The package body could not be admitted for extrusion. The review
    /// can retain other components and layers alongside this omission.
    ComponentBodyProfileFailed {
        /// Placement whose transformed outline was evaluated.
        instance: CircuitInstanceId,
        /// Native contour failure or exact region error, including blockers.
        source: CurveOperationError,
    },
    /// A valid package body profile could not be extruded without losing geometry.
    ComponentBodyExtrusionFailed {
        /// Logical placed instance.
        instance: String,
        /// Native exact extrusion diagnostic.
        detail: String,
    },
    /// An external package model was retained, but no resolver was supplied.
    ExternalPackageModelNotLoaded {
        /// Logical placed instance.
        instance: String,
        /// Zero-based authored model record.
        model_index: usize,
        /// Stable unresolved source URI.
        uri: String,
    },
    /// The resolver rejected or could not find the retained model URI.
    ExternalPackageModelResolutionFailed {
        /// Logical placed instance.
        instance: String,
        /// Zero-based authored model record.
        model_index: usize,
        /// Stable unresolved source URI.
        uri: String,
        /// Resolver-provided diagnostic.
        detail: String,
    },
    /// The source format is retained/exportable but has no native mesh loader.
    ExternalPackageModelFormatUnsupported {
        /// Logical placed instance.
        instance: String,
        /// Zero-based authored model record.
        model_index: usize,
        /// Stable unsupported source URI.
        uri: String,
        /// Explicit unsupported source container.
        format: Pcb3dModelFormat,
    },
    /// Resolved bytes were malformed for the declared source format.
    ExternalPackageModelParseFailed {
        /// Logical placed instance.
        instance: String,
        /// Zero-based authored model record.
        model_index: usize,
        /// Stable malformed source URI.
        uri: String,
        /// Native parser diagnostic.
        detail: String,
    },
    /// A parsed model could not be transformed; no placed model was published.
    ExternalPackageModelTransformFailed {
        /// Placed instance.
        instance: String,
        /// Zero-based model index in the pattern.
        model_index: usize,
        /// Retained source reference.
        uri: String,
        /// Stable validation category.
        kind: csgrs::errors::ValidationErrorKind,
        /// Rendered transform error.
        detail: String,
    },
}

/// Exact-Z 3D review assembly plus explicit unrealized detail.
#[derive(Clone, Debug)]
pub struct Pcb3dAssemblyReport {
    /// Predicate policy inherited from materialization and used by 3D realization.
    pub predicate_policy: PredicatePolicy,
    /// Weakest predicate certainty consumed by materialization and 3D realization.
    pub predicate_certainty: GeometryCertainty,
    /// Independently inspectable physical layers in front-to-back order.
    pub layers: Vec<Pcb3dLayer>,
    /// Successfully extruded body envelopes in placement order.
    pub component_bodies: Vec<Pcb3dComponentBody>,
    /// Successfully resolved and placed external component meshes.
    pub component_models: Vec<Pcb3dComponentModel>,
    /// Digest, format, and triangle evidence for resolved component models.
    pub model_resolutions: Vec<Pcb3dModelResolutionEvidence>,
    /// Exact total stackup thickness.
    pub total_thickness: Real,
    /// Successful planar subtractions in layer and tool order. A cut
    /// can succeed without removing any material. A successful replay
    /// records only the new cut. Prior omissions remain excluded.
    pub subtractions: Vec<Pcb3dSubtractionEvidence>,
    /// Details not represented by the preview solids.
    pub omissions: Vec<Pcb3dAssemblyOmission>,
}

/// Semantic identity for one named object in a glTF review scene.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum Pcb3dSceneObjectKind {
    /// One physical stackup layer.
    StackupLayer {
        /// Authored layer name.
        layer: String,
        /// Retained physical role.
        kind: Pcb3dLayerKind,
    },
    /// One native placed package-body envelope.
    ComponentBody {
        /// Logical circuit instance.
        instance: CircuitInstanceId,
        /// Reusable land pattern supplying the envelope.
        land_pattern: LandPatternId,
    },
    /// One resolved external component model.
    ComponentModel {
        /// Logical circuit instance.
        instance: CircuitInstanceId,
        /// Reusable land pattern supplying the reference.
        land_pattern: LandPatternId,
        /// Zero-based authored model record within the land pattern.
        model_index: usize,
        /// Stable resolved source URI.
        uri: String,
        /// SHA-256 of the exact resolved bytes.
        source_sha256: String,
    },
}

/// Audited named object emitted into a 3D review scene.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Pcb3dSceneObject {
    /// Collision-free glTF node and mesh name.
    pub name: String,
    /// Retained HyperCircuit semantic identity.
    pub kind: Pcb3dSceneObjectKind,
    /// Number of csgrs triangles serialized for this object.
    pub triangle_count: usize,
}

/// Finite coordinate encoding used at the glTF review boundary.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Pcb3dCoordinateEncoding {
    /// glTF 2.0 floating-point vertex attributes.
    Ieee754Binary32,
}

/// One complete named glTF scene plus semantic object and omission evidence.
#[derive(Clone, Debug, PartialEq)]
pub struct Pcb3dGltfReport {
    /// Predicate policy inherited from the source assembly.
    pub predicate_policy: PredicatePolicy,
    /// Weakest predicate certainty consumed by the source assembly.
    pub predicate_certainty: GeometryCertainty,
    /// Self-contained glTF 2.0 JSON with an embedded binary buffer.
    pub gltf: String,
    /// Stable semantic identity for every emitted node/mesh.
    pub objects: Vec<Pcb3dSceneObject>,
    /// Explicit finite-coordinate projection selected by the format.
    pub coordinate_encoding: Pcb3dCoordinateEncoding,
    /// Assembly details intentionally absent from the scene.
    pub assembly_omissions: Vec<Pcb3dAssemblyOmission>,
}

/// Failure to serialize an otherwise inspectable 3D review assembly.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum Pcb3dGltfError {
    /// No layer or component solid was available.
    EmptyAssembly,
    /// The geometry-format adapter rejected a named object or finite coordinate.
    Geometry(
        /// Diagnostic from object construction or scene serialization.
        String,
    ),
}

impl Display for Pcb3dGltfError {
    /// Distinguish an empty assembly from a scene adapter failure.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::EmptyAssembly => formatter.write_str("3D review assembly has no scene objects"),
            Self::Geometry(detail) => {
                write!(formatter, "glTF scene serialization failed: {detail}")
            }
        }
    }
}

impl std::error::Error for Pcb3dGltfError {}

/// Failure while lowering retained PCB intent into geometry.
#[derive(Clone, Debug, PartialEq)]
pub enum GeometryMaterializationError {
    /// Local land or drill geometry could not be admitted.
    PadGeometry(
        /// Pattern, pad and original geometry failure.
        Box<crate::PadGeometryIssue>,
    ),
    /// A board or routing rule dimension needs a proof or a fresh work scope.
    Dimension(
        /// Original source and predicate or solver refusal.
        crate::LayoutDimensionError,
    ),
    /// A retained route needs another proof or a fresh work scope.
    RouteGeometry(
        /// Original route identity and strict comparison or solver receipt.
        crate::RouteGeometryError,
    ),
    /// Stitching resources were denied before the complete via inventory was available.
    Stitching(
        /// Original grid limit or solver denial.
        crate::ZoneStitchingError,
    ),
    /// Structural circuit or layout validation failed.
    InvalidSourceModel,
    /// Checked rounding of a source scalar failed before constructing a stroke or CAM chord.
    Projection {
        /// Route or board segment and the affected coordinate or width.
        field: String,
        /// Original overflow, undecided rounding or resource failure.
        source: hyperreal::Problem,
    },
    /// An ordered projection table could not be reserved. No prefix is published.
    ProjectionStorage {
        /// Route or board contour and the affected table.
        field: String,
        /// Addressability failure or refused reservation with the total row count.
        source: csgrs::errors::ValidationError,
    },
    /// The strict control-to-chord comparison was inconclusive.
    UndecidedFlatness {
        /// Cubic segment undergoing subdivision.
        field: String,
        /// Requested refinement or unavailable resource.
        needed: hyperlimit::RefinementNeed,
        /// Last predicate stage reached.
        stage: hyperlimit::Escalation,
    },
    /// A derived coordinate or required division could not be represented.
    Arithmetic,
    /// The authoritative board exterior or one of its cutouts failed admission.
    BoardBoundary(
        /// Original boundary construction error.
        BoardBoundaryGeometryError,
    ),
    /// A required profile operation failed during feature construction,
    /// zone clipping, clearance, composition or island classification.
    /// A blocked operation does not establish that its input was invalid.
    Profile {
        /// Semantic source and, where applicable, the failing construction step.
        feature: String,
        /// Native or exact operation failure with the original cause.
        source: CurveOperationError,
    },
    /// A geometric blocker allowed a capsule retry. Its preconditions
    /// or construction failed. Inspect both attempts before retrying.
    StrokeRetry {
        /// Artwork edge, slot or route segment that needs the stroke.
        feature: String,
        /// Offset or topology decision that prevented a direct stroke.
        blocker: hypercurve::ExactCurveBlocker,
        /// Failure while constructing or positioning the capsule.
        source: Box<GeometryMaterializationError>,
    },
    /// Missing local geometry or an inapplicable polygon construction.
    InvalidPolygon(
        /// Source label or invalid contour description.
        String,
    ),
    /// Route centerline construction failed.
    InvalidRoute(
        /// Route or stroked primitive whose centerline is invalid.
        String,
    ),
    /// A projected route could not be sampled or outlined.
    RouteOutline(
        /// Stroke, subdivision or coordinate projection diagnostic.
        String,
    ),
    /// A thermal spoke or individual copper feature could not be drilled.
    DrillCut {
        /// Zone or source copper feature receiving the cut.
        feature: String,
        /// Drill or slot whose subtraction failed.
        drill: String,
        /// Whole cutter and any attempted sector construction or subtraction.
        source: Box<DrillCutError>,
    },
    /// A minimum-area rule needs an integral the retained boundary cannot supply.
    UnsupportedIslandArea {
        /// Pour whose threshold requires an exact filled area.
        zone: String,
        /// Zero-based material component in the regularized fill.
        component: usize,
    },
    /// A component's exact filled area could not be ordered against the threshold.
    UndecidedIslandArea {
        /// Pour whose threshold comparison failed.
        zone: String,
        /// Zero-based material component in the regularized fill.
        component: usize,
        /// Predicate stage and the proof or resource still needed.
        refinement: hyperlimit::PredicateRefinement,
    },
    /// Native bounds could not be established; retain the curve diagnostic.
    Bounds(
        /// Original curve bounds error.
        ExactCurveError,
    ),
    /// A modeling constructor failed; no replacement profile was published.
    Construction(
        /// Original constructor or transform validation failure.
        csgrs::errors::ValidationError,
    ),
}

impl Display for GeometryMaterializationError {
    /// Identify the failing stage and include the retained source diagnostic.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::PadGeometry(issue) => std::fmt::Display::fmt(issue, formatter),
            Self::Dimension(issue) => std::fmt::Display::fmt(issue, formatter),
            Self::RouteGeometry(issue) => std::fmt::Display::fmt(issue, formatter),
            Self::Stitching(error) => std::fmt::Display::fmt(error, formatter),
            Self::InvalidSourceModel => formatter.write_str("circuit or PCB layout is invalid"),
            Self::Projection { field, source } => {
                write!(formatter, "cannot project {field}: {source}")
            }
            Self::ProjectionStorage { field, source } => {
                write!(formatter, "cannot reserve {field}: {source}")
            }
            Self::UndecidedFlatness {
                field,
                needed,
                stage,
            } => write!(
                formatter,
                "undecided cubic flatness at {field} after {stage:?}: {needed:?}"
            ),
            Self::Arithmetic => formatter.write_str("PCB geometry arithmetic failed"),
            Self::BoardBoundary(source) => write!(formatter, "board outline: {source}"),
            Self::Profile { feature, source } => {
                write!(formatter, "PCB profile {feature}: {source}")
            }
            Self::StrokeRetry {
                feature,
                blocker,
                source,
            } => {
                write!(
                    formatter,
                    "line stroke {feature} blocked ({blocker}), capsule failed: {source}"
                )
            }
            Self::InvalidPolygon(source) => write!(formatter, "invalid PCB polygon: {source}"),
            Self::InvalidRoute(source) => write!(formatter, "invalid PCB route: {source}"),
            Self::RouteOutline(source) => {
                write!(formatter, "PCB outline construction failed: {source}")
            }
            Self::DrillCut {
                feature,
                drill,
                source,
            } => write!(formatter, "cannot cut {drill} from {feature}: {source}"),
            Self::UnsupportedIslandArea { zone, component } => write!(
                formatter,
                "{zone} component {component} has no supported area integral"
            ),
            Self::UndecidedIslandArea {
                zone,
                component,
                refinement,
            } => write!(
                formatter,
                "{zone} component {component} area ordering failed ({refinement})"
            ),
            Self::Bounds(source) => write!(formatter, "PCB geometry bounds failed: {source}"),
            Self::Construction(source) => {
                write!(formatter, "PCB profile construction failed: {source}")
            }
        }
    }
}

impl std::error::Error for GeometryMaterializationError {
    /// Expose the original scalar or geometry failure when retained.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Projection { source, .. } => Some(source),
            Self::Profile { source, .. } => Some(source),
            Self::UndecidedIslandArea { refinement, .. } => Some(refinement),
            Self::DrillCut { source, .. } => Some(source.as_ref()),
            Self::StrokeRetry { source, .. } => Some(source.as_ref()),
            Self::PadGeometry(issue) => Some(issue.as_ref()),
            Self::Dimension(issue) => Some(issue),
            Self::RouteGeometry(issue) => Some(issue),
            Self::Stitching(error) => Some(error),
            Self::BoardBoundary(source) => Some(source),
            Self::Bounds(source) => Some(source),
            Self::Construction(source) | Self::ProjectionStorage { source, .. } => Some(source),
            _ => None,
        }
    }
}

impl PcbLayout {
    /// Build substrate, copper, process features and drill hits for this circuit.
    /// Each placed pad land and copper graphic uses its physical conductor
    /// after placement. An unresolved layer on a generated feature returns
    /// [`GeometryMaterializationError::InvalidSourceModel`].
    ///
    /// Inspect the report for projection, omission and certainty records.
    /// Line-only routes use exact strokes with round caps. Work or
    /// storage refusal stops the stroke. Other blockers can permit a
    /// transformed capsule after positive radius and length checks.
    /// [`GeometryMaterializationError::StrokeRetry`] retains both failures.
    /// For [`GeometryMaterializationError::Profile`], inspect the feature
    /// and follow the error chain to the native or exact curve failure.
    /// Aggregation is optional. Inspect each requested image for a
    /// [composition failure](LayerImageError::Composition), even when
    /// the source features succeeded. Invalid options, failed feature
    /// construction or undecidable required zone operations abort the pass.
    /// A failed thermal via cut retains the zone, drill and kernel error
    /// in [`GeometryMaterializationError::DrillCut`].
    /// Process zones in descending priority, breaking ties by ascending ID.
    /// A geometric blocker during an optional intersection check keeps
    /// the cutter for composition. Resource refusals stop the fill.
    /// Removing disconnected islands needs a filled-area integral
    /// only when the zone sets a minimum area.
    /// A first layout issue of [dimension](crate::LayoutDimensionError)
    /// or [route geometry](crate::RouteGeometryError)
    /// stops the pass before any chord approximation.
    /// A curved segment selects the finite stroke for the entire route,
    /// including adjacent lines.
    pub fn materialize(
        &self,
        circuit: &Circuit,
        context: &MaterializationContext,
        options: MaterializationOptions,
    ) -> Result<PcbMaterializationReport, GeometryMaterializationError> {
        let decisions = MaterializationDecisions::new(context);
        if !circuit.validate().is_valid() {
            return Err(GeometryMaterializationError::InvalidSourceModel);
        }
        if let Some(issue) = self.validate(circuit).issues.into_iter().next() {
            return Err(match issue {
                crate::LayoutValidationIssue::PadGeometry(problem) => {
                    GeometryMaterializationError::PadGeometry(problem)
                }
                crate::LayoutValidationIssue::RouteGeometry(problem) => {
                    GeometryMaterializationError::RouteGeometry(problem)
                }
                issue => issue.dimension_error().map_or(
                    GeometryMaterializationError::InvalidSourceModel,
                    GeometryMaterializationError::Dimension,
                ),
            });
        }
        if !options.route_arc_chord_error.is_finite()
            || options.route_arc_chord_error <= 0.0
            || !options.route_bezier_chord_error.is_finite()
            || options.route_bezier_chord_error <= 0.0
        {
            return Err(GeometryMaterializationError::InvalidSourceModel);
        }

        let construction = self.outline.boundary_geometry(decisions.predicates);
        decisions.observe_curve(construction.certainty());
        let boundary = construction
            .into_unverified()
            .map_err(GeometryMaterializationError::BoardBoundary)?;
        let substrate = boundary.region().clone();

        let mut copper_features = Vec::new();
        let mut process_features = Vec::new();
        let mut process_omissions = Vec::new();
        let mut projections = Vec::new();
        let mut zone_realizations = Vec::new();
        let mut drills = Vec::new();
        let stitching = self
            .realize_stitching_vias()
            .map_err(GeometryMaterializationError::Stitching)?;
        {
            let mut placement_materialization = PlacementMaterialization {
                decisions: &decisions,
                copper_features: &mut copper_features,
                process_features: &mut process_features,
                process_omissions: &mut process_omissions,
                drills: &mut drills,
            };
            materialize_placements(self, circuit, &options, &mut placement_materialization)?;
        }

        for route in &self.routes {
            let (profile, route_projections) = route_profile(route, &options, &decisions)?;
            projections.extend(route_projections);
            copper_features.push(MaterializedCopperFeature {
                source: format!("route:{}", route.id.as_str()),
                net: Some(route.net.clone()),
                layer: route.layer,
                kind: CopperFeatureKind::Route,
                identity: MaterializedCopperIdentity::Route(route.id.clone()),
                anchor: route.segments[0].start().clone(),
                profile,
            });
        }

        let (front_layer, back_layer) = surface_copper_layers(self)?;
        let mut vias_with_unknown_mask_intent = 0;
        for via in self.vias.iter().chain(&stitching.vias) {
            let radius = half(&via.land_diameter)?;
            let source = format!("via:{}", via.id.as_str());
            let profile = decisions.translated(
                &exact_circle_profile(&radius, &source, &decisions)?,
                via.center.x.clone(),
                via.center.y.clone(),
            )?;
            for layer in via.start_layer.0..=via.end_layer.0 {
                copper_features.push(MaterializedCopperFeature {
                    source: source.clone(),
                    net: Some(via.net.clone()),
                    layer: TraceLayer(layer),
                    kind: CopperFeatureKind::Via,
                    identity: MaterializedCopperIdentity::Via(via.id.clone()),
                    anchor: via.center.clone(),
                    profile: profile.clone(),
                });
            }
            drills.push(DrillHit {
                source,
                center: via.center.clone(),
                shape: DrillShape::Round {
                    diameter: via.drill_diameter.clone(),
                },
                plating: via.plating,
            });
            let front_applicable = via.start_layer <= front_layer && front_layer <= via.end_layer;
            let back_applicable = via.start_layer <= back_layer && back_layer <= via.end_layer;
            let mut unknown_mask_intent = false;
            for (side, applicable, disposition) in [
                (BoardSide::Front, front_applicable, &via.mask.front),
                (BoardSide::Back, back_applicable, &via.mask.back),
            ] {
                if !applicable {
                    continue;
                }
                match disposition {
                    ViaMaskDisposition::Unspecified => unknown_mask_intent = true,
                    ViaMaskDisposition::Tented => {}
                    ViaMaskDisposition::Open { margin } => {
                        let opening_radius = radius.clone() + margin;
                        let profile = decisions.translated(
                            &exact_circle_profile(
                                &opening_radius,
                                &format!("mask:via:{}", via.id.as_str()),
                                &decisions,
                            )?,
                            via.center.x.clone(),
                            via.center.y.clone(),
                        )?;
                        process_features.push(MaterializedProcessFeature {
                            source: format!(
                                "mask:via:{}:{}",
                                via.id.as_str(),
                                match side {
                                    BoardSide::Front => "front",
                                    BoardSide::Back => "back",
                                }
                            ),
                            role: side_process_role(side, true),
                            kind: ProcessFeatureKind::ViaMaskOpening,
                            profile,
                        });
                    }
                }
            }
            if unknown_mask_intent {
                vias_with_unknown_mask_intent += 1;
            }
        }
        if vias_with_unknown_mask_intent != 0 {
            process_omissions.push(ProcessMaterializationOmission::ViaMaskIntentUnavailable {
                count: vias_with_unknown_mask_intent,
            });
        }

        let mut zones = self.zones.iter().collect::<Vec<_>>();
        zones.sort_by(|left, right| {
            right
                .priority
                .cmp(&left.priority)
                .then_with(|| left.id.as_str().cmp(right.id.as_str()))
        });
        for zone in zones {
            let (profile, evidence) = materialize_zone(
                self,
                zone,
                &substrate,
                &copper_features,
                &stitching.vias,
                &decisions,
            )?;
            copper_features.push(MaterializedCopperFeature {
                source: format!("zone:{}", zone.id.as_str()),
                net: Some(zone.net.clone()),
                layer: zone.layer,
                kind: CopperFeatureKind::Zone,
                identity: MaterializedCopperIdentity::Zone(zone.id.clone()),
                anchor: zone.boundary[0].clone(),
                profile,
            });
            zone_realizations.push(evidence);
        }

        let copper_layers = if options.aggregate_layer_images {
            union_layer_images(&copper_features, &decisions)
        } else {
            Vec::new()
        };
        let process_layers = if options.aggregate_layer_images {
            union_process_images(&process_features, &decisions)
        } else {
            Vec::new()
        };
        if process_features.iter().any(|feature| {
            matches!(
                feature.role,
                ProcessLayerRole::FrontSilkscreen | ProcessLayerRole::BackSilkscreen
            )
        }) {
            process_omissions.push(ProcessMaterializationOmission::SilkscreenNotClippedToMask);
        }
        Ok(PcbMaterializationReport {
            substrate,
            predicate_policy: context.predicate_policy(),
            predicate_certainty: decisions.certainty(),
            layer_images_aggregated: options.aggregate_layer_images,
            copper_features,
            copper_layers,
            process_features,
            process_layers,
            process_omissions,
            production_text: options.production_text.as_ref().map(|policy| {
                ProductionTextEvidence {
                    font_name: policy.font_name.clone(),
                    sha256: format!("{:x}", Sha256::digest(&policy.font_data)),
                }
            }),
            projections,
            zone_realizations,
            stitching_realizations: stitching.evidence,
            drills,
            retained_keepout_count: self.keepouts.len(),
        })
    }
}

/// Clip to substrate, apply fill, cut gaps and restore clipped spokes before
/// hard keepout and foreign-net cuts. Earlier zones participate as existing copper.
fn materialize_zone(
    layout: &PcbLayout,
    zone: &CopperZone,
    substrate: &CurveRegion2,
    existing: &[MaterializedCopperFeature],
    generated_vias: &[crate::PcbVia],
    decisions: &MaterializationDecisions,
) -> Result<(CurveRegion2, ZoneMaterializationEvidence), GeometryMaterializationError> {
    let source = format!("zone:{}", zone.id.as_str());
    let boundary = polygon_profile(&zone.boundary, &source, decisions)?;
    let boundary = profile_operation(
        &source,
        "clip to substrate",
        decisions.exact_curve(|| {
            boundary.boolean_region(substrate, hypercurve::BooleanOp::Intersection)
        }),
    )?;
    let profile = match &zone.fill {
        CopperZoneFill::Solid => boundary.clone(),
        CopperZoneFill::Hatched {
            line_width,
            gap,
            angle_degrees,
        } => hatch_zone(
            &source,
            &boundary,
            &zone.boundary,
            line_width,
            gap,
            angle_degrees,
            decisions,
        )?,
    };
    let mut applied_keepouts = 0;
    let mut hard_negative_profiles = Vec::new();
    let mut thermal_gap_profiles = Vec::new();
    let mut positive_additions = Vec::new();
    for keepout in &layout.keepouts {
        let applies = match &keepout.scope {
            KeepoutScope::All => true,
            KeepoutScope::Copper(layers) => layers.contains(&zone.layer),
            KeepoutScope::Vias | KeepoutScope::Components => false,
        };
        if !applies {
            continue;
        }
        let keepout_profile = polygon_profile(
            &keepout.boundary,
            &format!("zone {} keepout {}", zone.id.as_str(), keepout.id.as_str()),
            decisions,
        )?;
        hard_negative_profiles.push(keepout_profile);
        applied_keepouts += 1;
    }
    let mut cleared_foreign_features = 0;
    let mut treated_same_net_lands = 0;
    let mut thermal_bounding_box_projections = 0;
    for feature in existing
        .iter()
        .filter(|feature| feature.layer == zone.layer)
    {
        if feature.net.as_ref() != Some(&zone.net) {
            let clearance = round_offset(
                &source,
                &format!("foreign clearance for {}", feature.source),
                &feature.profile,
                &zone.clearance,
                decisions,
            )?;
            hard_negative_profiles.push(clearance);
            cleared_foreign_features += 1;
            continue;
        }
        if !matches!(
            feature.kind,
            CopperFeatureKind::Pad | CopperFeatureKind::Via
        ) {
            continue;
        }
        match &zone.connection {
            CopperZoneConnection::Solid => {}
            CopperZoneConnection::Isolated => {
                let clearance = round_offset(
                    &source,
                    &format!("same-net isolation for {}", feature.source),
                    &feature.profile,
                    &zone.clearance,
                    decisions,
                )?;
                hard_negative_profiles.push(clearance);
                treated_same_net_lands += 1;
            }
            CopperZoneConnection::ThermalRelief {
                air_gap,
                spoke_width,
                spoke_count,
            } => {
                let clearance = round_offset(
                    &source,
                    &format!("thermal air gap for {}", feature.source),
                    &feature.profile,
                    air_gap,
                    decisions,
                )?;
                thermal_gap_profiles.push(clearance.clone());
                let spokes = thermal_spoke_mask(
                    &feature.anchor,
                    spoke_width,
                    *spoke_count,
                    &clearance,
                    decisions,
                )?;
                // The authored boundary alone does not account for substrate cutouts.
                let mut spokes = profile_operation(
                    &source,
                    &format!(
                        "clip thermal spokes to board and zone for {}",
                        feature.source
                    ),
                    decisions.exact_curve(|| {
                        spokes.boolean_region(&boundary, hypercurve::BooleanOp::Intersection)
                    }),
                )?;
                if let MaterializedCopperIdentity::Via(via_id) = &feature.identity
                    && let Some(via) = layout
                        .vias
                        .iter()
                        .chain(generated_vias)
                        .find(|via| &via.id == via_id)
                {
                    let drill = DrillHit {
                        source: format!("via:{}", via.id.as_str()),
                        center: via.center.clone(),
                        shape: DrillShape::Round {
                            diameter: via.drill_diameter.clone(),
                        },
                        plating: via.plating,
                    };
                    let cutter = drill_profile(&drill, decisions)?;
                    spokes = subtract_drill_exact(&spokes, &drill, &cutter, decisions)
                        .map_err(|error| drill_cut_error(&source, &drill, error))?;
                }
                positive_additions.push(spokes);
                treated_same_net_lands += 1;
                thermal_bounding_box_projections += 1;
            }
        }
    }

    let regularize = zone.islands.remove_unconnected
        || zone.islands.minimum_area.is_some()
        || matches!(zone.fill, CopperZoneFill::Hatched { .. })
        || matches!(zone.connection, CopperZoneConnection::ThermalRelief { .. });
    let profile = if regularize {
        // Component policies and non-solid fills require regularized exact
        // topology for island evidence and downstream physical previews.
        regularized_zone_composition(
            &source,
            profile,
            &thermal_gap_profiles,
            &positive_additions,
            &hard_negative_profiles,
            decisions,
        )?
    } else {
        // Only solid, non-thermal pours reach this branch. One positive
        // region contributes depth one, so any retained cut dominates it.
        let mut cuts = Vec::new();
        for (index, cutter) in hard_negative_profiles.into_iter().enumerate() {
            if profiles_may_intersect(&profile, &cutter, decisions).map_err(|error| {
                profile_error(&format!("{source} hard cut {index} intersection"))(error)
            })? {
                cuts.try_reserve(1).map_err(|_| {
                    profile_error(&source)(hypercurve::CurveError::StorageUnavailable)
                })?;
                cuts.push(cutter);
            }
        }
        profile_operation(
            &source,
            "compose exact fill",
            exact_compound_composition(std::slice::from_ref(&profile), &cuts, decisions),
        )?
    };
    let (profile, islands) = apply_zone_island_policy(&source, zone, profile, existing, decisions)?;

    Ok((
        profile,
        ZoneMaterializationEvidence {
            source,
            priority: zone.priority,
            fill: match zone.fill {
                CopperZoneFill::Solid => "solid",
                CopperZoneFill::Hatched { .. } => "hatched",
            }
            .into(),
            connection: match zone.connection {
                CopperZoneConnection::Solid => "solid",
                CopperZoneConnection::Isolated => "isolated",
                CopperZoneConnection::ThermalRelief { .. } => "thermal-relief",
            }
            .into(),
            clearance: format!("{}", zone.clearance),
            cleared_foreign_features,
            treated_same_net_lands,
            thermal_bounding_box_projections,
            applied_keepouts,
            initial_islands: islands.initial,
            retained_islands: islands.retained,
            pruned_unconnected_islands: islands.pruned_unconnected,
            pruned_below_area_islands: islands.pruned_below_area,
        },
    ))
}

/// Local component accounting before copying counts into zone evidence.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
struct ZoneIslandRealization {
    /// Material loops before pruning, or normalized components when pruning.
    initial: usize,
    /// Components or loops surviving the policy.
    retained: usize,
    /// Discarded components with no same-net material intersection.
    pruned_unconnected: usize,
    /// Discarded components also subject to a strict area threshold.
    pruned_below_area: usize,
}

/// Count material loops when retaining everything. For pruning, require
/// regularized same-net intersection on this layer and discard disconnected
/// components only below the optional strict area threshold. With
/// a threshold, measure each component before checking connectivity.
/// Without one, a missing integral cannot prevent a connectivity decision.
fn apply_zone_island_policy(
    source: &str,
    zone: &CopperZone,
    profile: CurveRegion2,
    existing: &[MaterializedCopperFeature],
    decisions: &MaterializationDecisions,
) -> Result<(CurveRegion2, ZoneIslandRealization), GeometryMaterializationError> {
    let region = &profile;
    if !zone.islands.remove_unconnected && zone.islands.minimum_area.is_none() {
        let retained = profile_operation(
            source,
            "retained loop classification",
            decisions.exact_curve(|| region.loop_roles()),
        )?
        .iter()
        .filter(|role| **role == CurveRegionLoopRole::Material)
        .count();
        return Ok((
            profile,
            ZoneIslandRealization {
                initial: retained,
                retained,
                ..ZoneIslandRealization::default()
            },
        ));
    }
    // Normalized components keep their selected boundaries and certified hole
    // ownership; no component is reconstructed or re-intersected here.
    let components = profile_operation(
        source,
        "material component extraction",
        decisions.exact_curve(|| region.material_components()),
    )?;
    let mut realization = ZoneIslandRealization {
        initial: components.len(),
        ..ZoneIslandRealization::default()
    };

    let mut retained = None::<CurveRegion2>;
    for (index, region) in components.into_iter().enumerate() {
        let below_area = if let Some(minimum) = &zone.islands.minimum_area {
            let area = profile_operation(
                source,
                &format!("component {index} area"),
                decisions.exact_curve(|| region.filled_area()),
            )?
            .ok_or_else(|| GeometryMaterializationError::UnsupportedIslandArea {
                zone: source.into(),
                component: index,
            })?;
            decisions
                .compare_with_refinement(&area, minimum)
                .map_err(
                    |refinement| GeometryMaterializationError::UndecidedIslandArea {
                        zone: source.into(),
                        component: index,
                        refinement,
                    },
                )?
                == Ordering::Less
        } else {
            false
        };
        let component_profile = region;
        let connected = if zone.islands.remove_unconnected {
            let mut connected = false;
            for feature in existing.iter().filter(|feature| {
                feature.layer == zone.layer && feature.net.as_ref() == Some(&zone.net)
            }) {
                let intersection = profile_operation(
                    source,
                    &format!("classify island {index} connection to {}", feature.source),
                    decisions.exact_curve(|| {
                        component_profile
                            .boolean_region(&feature.profile, hypercurve::BooleanOp::Intersection)
                    }),
                )?;
                if !intersection.is_empty() {
                    connected = true;
                    break;
                }
            }
            connected
        } else {
            true
        };

        let remove = !connected
            && zone
                .islands
                .minimum_area
                .as_ref()
                .is_none_or(|_| below_area);
        if remove {
            realization.pruned_unconnected += 1;
            if zone.islands.minimum_area.is_some() {
                realization.pruned_below_area += 1;
            }
            continue;
        }
        retained = Some(match retained {
            Some(current) => profile_operation(
                source,
                &format!("merge retained island {index}"),
                decisions.exact_curve(|| {
                    current.boolean_region(&component_profile, hypercurve::BooleanOp::Union)
                }),
            )?,
            None => component_profile,
        });
        realization.retained += 1;
    }

    Ok((retained.unwrap_or_else(CurveRegion2::empty), realization))
}

/// Center horizontal strips at pitch intervals starting at the negative sum
/// of the bounding-box spans in local coordinates. Rotate about the zone center and
/// intersect their union with the board-clipped boundary.
fn hatch_zone(
    source: &str,
    boundary: &CurveRegion2,
    points: &[Point2],
    line_width: &Real,
    gap: &Real,
    angle_degrees: &Real,
    decisions: &MaterializationDecisions,
) -> Result<CurveRegion2, GeometryMaterializationError> {
    let (center, extent) = zone_center_extent(points, decisions)?;
    let pitch = line_width.clone() + gap.clone();
    let mut offset = -extent.clone();
    let stripe = decisions.rectangle(extent.clone() + extent.clone(), line_width.clone())?;
    let stripe = decisions.translated(&stripe, -extent.clone(), -half(line_width)?)?;
    let mut stripes: Option<CurveRegion2> = None;
    loop {
        match decisions.compare_reals(&offset, &extent) {
            Some(Ordering::Less | Ordering::Equal) => {}
            Some(Ordering::Greater) => break,
            None => return Err(GeometryMaterializationError::Arithmetic),
        }
        let stripe = decisions.translated(&stripe, Real::zero(), offset.clone())?;
        let stripe = match decisions.compare_reals(angle_degrees, &Real::zero()) {
            Some(Ordering::Equal) => stripe,
            Some(_) => decisions.rotated(&stripe, angle_degrees.clone())?,
            None => return Err(GeometryMaterializationError::Arithmetic),
        };
        let stripe = decisions.translated(&stripe, center.x.clone(), center.y.clone())?;
        stripes = Some(match stripes {
            None => stripe,
            Some(existing) => profile_operation(
                source,
                "merge hatch stripes",
                decisions
                    .exact_curve(|| existing.boolean_region(&stripe, hypercurve::BooleanOp::Union)),
            )?,
        });
        offset += pitch.clone();
    }
    let stripes = stripes.ok_or_else(|| {
        GeometryMaterializationError::InvalidPolygon(format!("{source} hatch produced no stripes"))
    })?;
    profile_operation(
        source,
        "clip hatch to boundary",
        decisions
            .exact_curve(|| stripes.boolean_region(boundary, hypercurve::BooleanOp::Intersection)),
    )
}

/// Intersect equally spaced radial strips with the clearance bounding box.
/// Even counts pair opposite rays. Empty clearance produces no spokes.
/// The caller clips to the board and cuts via drills.
fn thermal_spoke_mask(
    center: &Point2,
    width: &Real,
    count: u8,
    clearance: &CurveRegion2,
    decisions: &MaterializationDecisions,
) -> Result<CurveRegion2, GeometryMaterializationError> {
    let Some(bounds) = decisions
        .exact_curve(|| clearance.bounds())
        .map_err(GeometryMaterializationError::Bounds)?
    else {
        return Ok(CurveRegion2::empty());
    };
    let box_width = bounds.max_x() - bounds.min_x();
    let box_height = bounds.max_y() - bounds.min_y();
    let clip = decisions.translated(
        &decisions.rectangle(box_width.clone(), box_height.clone())?,
        bounds.min_x().clone(),
        bounds.min_y().clone(),
    )?;
    let half_width = half(width)?;
    // Opposite rays share a bar only for even counts. For odd counts the
    // local strip starts at x = 0 so it cannot add an unrequested antipode.
    let paired = count.is_multiple_of(2);
    let strips = if paired { count / 2 } else { count };
    let step = (Real::from(360) / Real::from(count))
        .map_err(|_| GeometryMaterializationError::Arithmetic)?;
    // An L1 upper bound reaches every corner even for an off-center pad.
    let reach = box_width
        + box_height
        + (&center.x - bounds.min_x()).abs()
        + (&center.y - bounds.min_y()).abs();
    let (start, length) = if paired {
        (-reach.clone(), &reach + &reach)
    } else {
        (Real::zero(), reach)
    };
    let strip = decisions.translated(
        &decisions.rectangle(length, width.clone())?,
        start,
        -half_width,
    )?;
    let mut spokes = None::<CurveRegion2>;
    for index in 0..strips {
        let rotated = if index == 0 {
            strip.clone()
        } else {
            decisions.rotated(&strip, step.clone() * Real::from(index))?
        };
        let placed = decisions.translated(&rotated, center.x.clone(), center.y.clone())?;
        let clipped = profile_operation(
            "thermal-spokes",
            "clip to clearance bounds",
            decisions
                .exact_curve(|| placed.boolean_region(&clip, hypercurve::BooleanOp::Intersection)),
        )?;
        spokes = Some(match spokes {
            None => clipped,
            Some(existing) => profile_operation(
                "thermal-spokes",
                "merge spoke masks",
                decisions.exact_curve(|| {
                    existing.boolean_region(&clipped, hypercurve::BooleanOp::Union)
                }),
            )?,
        });
    }
    spokes.ok_or(GeometryMaterializationError::Arithmetic)
}

/// Return the bounding-box center and the sum of its spans as a conservative
/// hatch reach. Reject empty input or undecided extrema.
fn zone_center_extent(
    points: &[Point2],
    decisions: &MaterializationDecisions,
) -> Result<(Point2, Real), GeometryMaterializationError> {
    let first = points
        .first()
        .ok_or_else(|| GeometryMaterializationError::InvalidPolygon("empty zone".into()))?;
    let mut min_x = first.x.clone();
    let mut min_y = first.y.clone();
    let mut max_x = first.x.clone();
    let mut max_y = first.y.clone();
    for point in points.iter().skip(1) {
        match decisions.compare_reals(&point.x, &min_x) {
            Some(Ordering::Less) => min_x = point.x.clone(),
            Some(_) => {}
            None => return Err(GeometryMaterializationError::Arithmetic),
        }
        match decisions.compare_reals(&point.y, &min_y) {
            Some(Ordering::Less) => min_y = point.y.clone(),
            Some(_) => {}
            None => return Err(GeometryMaterializationError::Arithmetic),
        }
        match decisions.compare_reals(&point.x, &max_x) {
            Some(Ordering::Greater) => max_x = point.x.clone(),
            Some(_) => {}
            None => return Err(GeometryMaterializationError::Arithmetic),
        }
        match decisions.compare_reals(&point.y, &max_y) {
            Some(Ordering::Greater) => max_y = point.y.clone(),
            Some(_) => {}
            None => return Err(GeometryMaterializationError::Arithmetic),
        }
    }
    let two = Real::from(2);
    let center = Point2::new(
        ((min_x.clone() + max_x.clone()) / two.clone())
            .map_err(|_| GeometryMaterializationError::Arithmetic)?,
        ((min_y.clone() + max_y.clone()) / two)
            .map_err(|_| GeometryMaterializationError::Arithmetic)?,
    );
    let extent = (max_x - min_x) + (max_y - min_y);
    Ok((center, extent))
}

/// Drop only cutters proved to have empty regularized intersection.
/// A geometric blocker keeps the cutter for the signed composition.
/// Invalid input and resource refusals abort before another attempt.
fn profiles_may_intersect(
    left: &CurveRegion2,
    right: &CurveRegion2,
    decisions: &MaterializationDecisions,
) -> hypercurve::ExactCurveResult<bool> {
    match decisions.exact_curve(|| left.boolean_region(right, hypercurve::BooleanOp::Intersection))
    {
        Ok(intersection) => Ok(!intersection.is_empty()),
        Err(ExactCurveError::Blocked(b)) if !b.reason().is_resource_failure() => Ok(true),
        Err(error) => Err(error),
    }
}

/// Apply the signed round offset used for clearance, mask, paste and artwork.
/// A successful erosion may leave an empty profile.
fn round_offset(
    source: &str,
    operation: &str,
    profile: &CurveRegion2,
    distance: &Real,
    decisions: &MaterializationDecisions,
) -> Result<CurveRegion2, GeometryMaterializationError> {
    profile_operation(
        source,
        operation,
        decisions.exact_curve(|| profile.offset(distance.clone(), &OffsetCornerStyle2::Round)),
    )
}

/// Label a required operation only on failure, keeping the original
/// curve diagnostic available through the feature's error chain.
fn profile_operation<T>(
    source: &str,
    operation: &str,
    result: Result<T, impl Into<CurveOperationError>>,
) -> Result<T, GeometryMaterializationError> {
    result.map_err(|error| profile_error(&format!("{source} {operation}"))(error))
}

/// Cut thermal gaps, add spokes, then subtract hard exclusions in order.
/// Abort on the first unresolved Boolean before publishing a partial fill.
fn regularized_zone_composition(
    source: &str,
    mut profile: CurveRegion2,
    thermal_gaps: &[CurveRegion2],
    positive_additions: &[CurveRegion2],
    hard_cuts: &[CurveRegion2],
    decisions: &MaterializationDecisions,
) -> Result<CurveRegion2, GeometryMaterializationError> {
    // Preserve authored CSG priority exactly: thermal gaps cut the base,
    // spokes restore selected material, and hard keepouts remain dominant.
    for (index, gap) in thermal_gaps.iter().enumerate() {
        profile = profile_operation(
            source,
            &format!("regularize thermal gap {index}"),
            decisions
                .exact_curve(|| profile.boolean_region(gap, hypercurve::BooleanOp::Difference)),
        )?;
    }
    for (index, addition) in positive_additions.iter().enumerate() {
        profile = profile_operation(
            source,
            &format!("regularize positive addition {index}"),
            decisions
                .exact_curve(|| profile.boolean_region(addition, hypercurve::BooleanOp::Union)),
        )?;
    }
    for (index, cut) in hard_cuts.iter().enumerate() {
        profile = profile_operation(
            source,
            &format!("regularize hard cut {index}"),
            decisions
                .exact_curve(|| profile.boolean_region(cut, hypercurve::BooleanOp::Difference)),
        )?;
    }
    Ok(profile)
}

/// Match aggregate multiplicities to source features. Collect all mismatches so
/// a partial preview can omit just the affected layers. Fabrication rejects
/// the whole inventory on any mismatch.
fn image_issues<K: Copy + Ord + std::fmt::Debug>(
    aggregated: bool,
    sources: impl Iterator<Item = K>,
    images: impl Iterator<Item = (K, usize)>,
) -> BTreeMap<K, LayerImageError> {
    let mut counts = BTreeMap::new();
    let mut issues = BTreeMap::new();
    for key in sources {
        *counts.entry(key).or_insert(0usize) += 1;
    }
    for (key, count) in images {
        if !aggregated || counts.remove(&key) != Some(count) {
            issues.insert(
                key,
                LayerImageError::Inventory(format!("unexpected image or source count for {key:?}")),
            );
        }
    }
    for key in counts.into_keys() {
        let reason = if aggregated {
            "missing image"
        } else {
            "aggregation disabled"
        };
        issues.insert(
            key,
            LayerImageError::Inventory(format!("{reason} for {key:?}")),
        );
    }
    issues
}

impl PcbMaterializationReport {
    /// Identify missing, repeated or miscounted copper aggregates by routing layer.
    pub(crate) fn copper_image_issues(&self) -> BTreeMap<TraceLayer, LayerImageError> {
        image_issues(
            self.layer_images_aggregated,
            self.copper_features.iter().map(|f| f.layer),
            self.copper_layers
                .iter()
                .map(|i| (i.layer, i.source_feature_count)),
        )
    }

    /// Identify unavailable or inconsistent process images by side and purpose.
    pub(crate) fn process_image_issues(&self) -> BTreeMap<ProcessLayerRole, LayerImageError> {
        image_issues(
            self.layer_images_aggregated,
            self.process_features.iter().map(|f| f.role),
            self.process_layers
                .iter()
                .map(|i| (i.role, i.source_feature_count)),
        )
    }

    /// Build a partial preview from this report and its matching layout.
    /// Stack order runs from the front at total thickness to the back at
    /// zero. Omitted layers still contribute thickness. A failed opening
    /// union or subtraction suppresses the affected mask solid. A failed
    /// drill can leave a layer visible with an omission. A later copper
    /// rebuild replays only the cuts recorded for that layer. Inspect
    /// [`Pcb3dAssemblyOmission::DrillSubtractionFailed`] for the original
    /// cut and any failed replay. A cut receipt applies to the planar
    /// profile even if extrusion later fails or the profile is empty.
    ///
    /// Layer solids remain separate so metadata and unresolved copper never
    /// disappear into a boolean assembly. Retained drills, routed slots, and
    /// decided side-specific solder-mask openings are subtracted before
    /// extrusion. Inspect [`Pcb3dAssemblyReport::omissions`] for failed
    /// subtractions and component outlines. A body profile failure retains
    /// the placed instance and kernel cause while other bodies can still
    /// appear. The result supports review and cannot certify production.
    pub fn stackup_3d(&self, layout: &PcbLayout) -> Pcb3dAssemblyReport {
        self.stackup_3d_internal(layout, None)
    }

    /// Extrudes the stackup and resolves supported external package models.
    ///
    /// Explicit Wavefront OBJ, VRML/WRL indexed-face scenes, and self-contained
    /// glTF/GLB triangle scenes are parsed today. STEP references remain typed
    /// omissions rather than being relabeled as mesh support.
    pub fn stackup_3d_with_model_resolver<R: Pcb3dModelResolver>(
        &self,
        layout: &PcbLayout,
        resolver: &mut R,
    ) -> Pcb3dAssemblyReport {
        self.stackup_3d_internal(layout, Some(resolver))
    }

    /// Start at the back plane, then present layers in authored order. Carry forward
    /// predicate qualification and report unavailable images, failed drill cuts,
    /// extrusions and missing placement references individually.
    fn stackup_3d_internal(
        &self,
        layout: &PcbLayout,
        mut resolver: Option<&mut dyn Pcb3dModelResolver>,
    ) -> Pcb3dAssemblyReport {
        let context = MaterializationContext::new(self.predicate_policy);
        let decisions = MaterializationDecisions::new(&context);
        decisions.observe(self.predicate_certainty);
        let mut layers = Vec::new();
        let mut omissions = Vec::new();
        let mut subtractions = Vec::new();
        let copper_issues = self.copper_image_issues();
        let process_issues = self.process_image_issues();
        // Back is Z=0 and the component mounting plane on the front is
        // Z=total_thickness. Keep the authored presentation and decision order.
        let mut total_thickness = Real::zero();
        let elevations = layout
            .stackup
            .layers
            .iter()
            .rev()
            .map(|layer| {
                let base = total_thickness.clone();
                total_thickness += layer.thickness.clone();
                base
            })
            .collect::<Vec<_>>();
        let first_conductor = layout
            .stackup
            .layers
            .iter()
            .position(|layer| matches!(layer.kind, crate::StackupLayerKind::Conductor(_)));
        let last_conductor = layout
            .stackup
            .layers
            .iter()
            .rposition(|layer| matches!(layer.kind, crate::StackupLayerKind::Conductor(_)));
        let mut drill_profiles = Vec::new();
        for drill in &self.drills {
            match drill_profile(drill, &decisions) {
                Ok(cutter) => drill_profiles.push(PreparedDrill {
                    drill,
                    cutter,
                    applied: false,
                }),
                Err(error) => omissions.push(Pcb3dAssemblyOmission::DrillProfileFailed {
                    source: drill.source.clone(),
                    cause: Box::new(error),
                }),
            }
        }

        for ((layer_index, layer), z_start) in layout
            .stackup
            .layers
            .iter()
            .enumerate()
            .zip(elevations.into_iter().rev())
        {
            let kind = match &layer.kind {
                crate::StackupLayerKind::Conductor(routing_layer) => Pcb3dLayerKind::Copper {
                    routing_layer: *routing_layer,
                },
                crate::StackupLayerKind::Dielectric => Pcb3dLayerKind::Dielectric,
                crate::StackupLayerKind::SolderMask => Pcb3dLayerKind::SolderMask,
                crate::StackupLayerKind::Custom(name) => {
                    omissions.push(Pcb3dAssemblyOmission::CustomLayerUsesBoardPlanform(
                        layer.name.clone(),
                    ));
                    Pcb3dLayerKind::Custom(name.clone())
                }
            };
            let mut profile = match &kind {
                Pcb3dLayerKind::Copper { routing_layer } => {
                    let layer = routing_layer.0;
                    if let Some(blocker) = copper_issues.get(routing_layer) {
                        omissions.push(Pcb3dAssemblyOmission::BlockedCopperLayer {
                            layer,
                            blocker: blocker.clone(),
                        });
                        continue;
                    }
                    let Some(image) = self
                        .copper_layers
                        .iter()
                        .find(|i| i.layer == *routing_layer)
                    else {
                        omissions.push(Pcb3dAssemblyOmission::EmptyCopperLayer { layer });
                        continue;
                    };
                    let (Some(copper), None) = (&image.copper, &image.blocker) else {
                        omissions.push(Pcb3dAssemblyOmission::BlockedCopperLayer {
                            layer,
                            blocker: image
                                .blocker
                                .clone()
                                .unwrap_or(LayerImageError::MissingUnion),
                        });
                        continue;
                    };
                    copper.clone()
                }
                Pcb3dLayerKind::SolderMask => {
                    let role = match (first_conductor, last_conductor) {
                        (Some(first), _) if layer_index < first => {
                            ProcessLayerRole::FrontSolderMask
                        }
                        (_, Some(last)) if layer_index > last => ProcessLayerRole::BackSolderMask,
                        _ => {
                            omissions.push(Pcb3dAssemblyOmission::SolderMaskSideIndeterminate(
                                layer.name.clone(),
                            ));
                            continue;
                        }
                    };
                    if let Some(blocker) = process_issues.get(&role) {
                        omissions.push(Pcb3dAssemblyOmission::SolderMaskImageBlocked {
                            layer: layer.name.clone(),
                            blocker: blocker.clone(),
                        });
                        continue;
                    }
                    if let Some(image) = self.process_layers.iter().find(|i| i.role == role) {
                        let (Some(openings), None) = (&image.image, &image.blocker) else {
                            omissions.push(Pcb3dAssemblyOmission::SolderMaskImageBlocked {
                                layer: layer.name.clone(),
                                blocker: image
                                    .blocker
                                    .clone()
                                    .unwrap_or(LayerImageError::MissingUnion),
                            });
                            continue;
                        };
                        match decisions.exact_curve(|| {
                            self.substrate
                                .boolean_region(openings, hypercurve::BooleanOp::Difference)
                        }) {
                            Ok(realized) => {
                                subtractions.push(Pcb3dSubtractionEvidence {
                                    layer: layer.name.clone(),
                                    kind: Pcb3dSubtractionKind::SolderMaskOpenings {
                                        role,
                                        source_feature_count: image.source_feature_count,
                                    },
                                });
                                realized
                            }
                            Err(error) => {
                                omissions.push(
                                    Pcb3dAssemblyOmission::SolderMaskSubtractionFailed {
                                        layer: layer.name.clone(),
                                        detail: format!("{error:?}"),
                                    },
                                );
                                continue;
                            }
                        }
                    } else {
                        self.substrate.clone()
                    }
                }
                Pcb3dLayerKind::Dielectric | Pcb3dLayerKind::Custom(_) => self.substrate.clone(),
            };
            for index in 0..drill_profiles.len() {
                // Only the prefix has been attempted on this layer. Overwrite
                // each bit before it can be read by a later tool on this layer.
                let (prior, remaining) = drill_profiles.split_at_mut(index);
                let current = &mut remaining[0];
                let drill = current.drill;
                current.applied = false;
                let result = subtract_drill_exact(&profile, drill, &current.cutter, &decisions);
                profile = match result {
                    Ok(realized) => realized,
                    Err(cause) => {
                        let replay = match kind {
                            Pcb3dLayerKind::Copper { routing_layer }
                                if cause.allows_copper_replay() =>
                            {
                                replay_copper_drills(
                                    self.copper_features
                                        .iter()
                                        .filter(|f| f.layer == routing_layer),
                                    prior,
                                    current,
                                    &decisions,
                                )
                            }
                            _ => Ok(None),
                        };
                        match replay {
                            Ok(Some(rebuilt)) => rebuilt,
                            failed => {
                                omissions.push(Pcb3dAssemblyOmission::DrillSubtractionFailed {
                                    source: drill.source.clone(),
                                    layer: layer.name.clone(),
                                    cause: Box::new(cause),
                                    replay: failed.err().map(Box::new),
                                });
                                continue;
                            }
                        }
                    }
                };
                current.applied = true;
                subtractions.push(Pcb3dSubtractionEvidence {
                    layer: layer.name.clone(),
                    kind: Pcb3dSubtractionKind::Drill {
                        source: drill.source.clone(),
                        plating: drill.plating,
                    },
                });
            }
            if profile.is_empty() {
                continue;
            }
            let metadata = Pcb3dLayerMetadata {
                name: layer.name.clone(),
                kind,
                z_start: z_start.clone(),
                thickness: layer.thickness.clone(),
            };
            match decisions.consume_geometry(curve::try_extrude(
                &profile,
                layer.thickness.clone(),
                decisions.geometry_context(),
            )) {
                Ok(geometry) => {
                    match geometry.translated(Real::zero(), Real::zero(), z_start.clone()) {
                        Ok(geometry) => {
                            let solid = AttributedMesh::from_uniform(geometry, metadata.clone());
                            layers.push(Pcb3dLayer { metadata, solid });
                        }
                        Err(error) => omissions.push(Pcb3dAssemblyOmission::LayerTransformFailed {
                            layer: layer.name.clone(),
                            kind: error.kind(),
                            detail: error.to_string(),
                        }),
                    }
                }
                Err(error) => {
                    omissions.push(Pcb3dAssemblyOmission::LayerExtrusionFailed {
                        layer: layer.name.clone(),
                        detail: error.to_string(),
                    });
                }
            }
        }
        let mut component_bodies = Vec::new();
        let mut component_models = Vec::new();
        let mut model_resolutions = Vec::new();
        for placement in &layout.placements {
            let Some(pattern) = layout
                .land_patterns
                .iter()
                .find(|pattern| pattern.id == placement.land_pattern)
            else {
                omissions.push(Pcb3dAssemblyOmission::MissingLandPattern {
                    instance: placement.instance.clone(),
                    land_pattern: placement.land_pattern.clone(),
                });
                continue;
            };
            if let Some(body) = &pattern.body {
                let outline = body
                    .outline
                    .iter()
                    .map(|point| placement.transform_point(point))
                    .collect::<Vec<_>>();
                match admit_polygon(&outline, &decisions) {
                    Ok(profile) => {
                        let body_z = match placement.side {
                            BoardSide::Front => total_thickness.clone() + body.standoff.clone(),
                            BoardSide::Back => -body.standoff.clone() - body.height.clone(),
                        };
                        let metadata = Pcb3dComponentBodyMetadata {
                            instance: placement.instance.clone(),
                            land_pattern: placement.land_pattern.clone(),
                            z_start: body_z.clone(),
                            height: body.height.clone(),
                        };
                        match decisions.consume_geometry(curve::try_extrude(
                            &profile,
                            body.height.clone(),
                            decisions.geometry_context(),
                        )) {
                            Ok(geometry) => {
                                match geometry.translated(Real::zero(), Real::zero(), body_z) {
                                    Ok(geometry) => {
                                        let solid = AttributedMesh::from_uniform(
                                            geometry,
                                            metadata.clone(),
                                        );
                                        component_bodies
                                            .push(Pcb3dComponentBody { metadata, solid });
                                    }
                                    Err(error) => omissions.push(
                                        Pcb3dAssemblyOmission::ComponentBodyTransformFailed {
                                            instance: placement.instance.as_str().into(),
                                            kind: error.kind(),
                                            detail: error.to_string(),
                                        },
                                    ),
                                }
                            }
                            Err(error) => omissions.push(
                                Pcb3dAssemblyOmission::ComponentBodyExtrusionFailed {
                                    instance: placement.instance.as_str().into(),
                                    detail: error.to_string(),
                                },
                            ),
                        }
                    }
                    Err(source) => {
                        omissions.push(Pcb3dAssemblyOmission::ComponentBodyProfileFailed {
                            instance: placement.instance.clone(),
                            source,
                        })
                    }
                }
            }
            for (model_index, reference) in pattern.models.iter().enumerate() {
                let Some(model_resolver) = resolver.as_deref_mut() else {
                    omissions.push(Pcb3dAssemblyOmission::ExternalPackageModelNotLoaded {
                        instance: placement.instance.as_str().into(),
                        model_index,
                        uri: reference.uri.clone(),
                    });
                    continue;
                };
                match resolve_component_model(
                    model_resolver,
                    reference,
                    placement,
                    &pattern.id,
                    model_index,
                    &total_thickness,
                ) {
                    Ok((model, evidence)) => {
                        component_models.push(model);
                        model_resolutions.push(evidence);
                    }
                    Err(omission) => omissions.push(omission),
                }
            }
        }
        Pcb3dAssemblyReport {
            predicate_policy: self.predicate_policy,
            predicate_certainty: decisions.certainty(),
            layers,
            component_bodies,
            component_models,
            model_resolutions,
            total_thickness,
            subtractions,
            omissions,
        }
    }
}

/// Fetch, hash and parse one supported external mesh. Apply model scale,
/// rotation and offset, reflect X and Z on the back, then apply board
/// rotation and mounting translation. Report unsupported, empty, malformed
/// and unplaceable inputs separately.
fn resolve_component_model(
    resolver: &mut dyn Pcb3dModelResolver,
    reference: &Pcb3dModelReference,
    placement: &PcbPlacement,
    land_pattern: &LandPatternId,
    model_index: usize,
    board_thickness: &Real,
) -> Result<(Pcb3dComponentModel, Pcb3dModelResolutionEvidence), Pcb3dAssemblyOmission> {
    if !matches!(
        reference.format,
        Pcb3dModelFormat::WavefrontObj | Pcb3dModelFormat::Vrml | Pcb3dModelFormat::Gltf
    ) {
        return Err(
            Pcb3dAssemblyOmission::ExternalPackageModelFormatUnsupported {
                instance: placement.instance.as_str().into(),
                model_index,
                uri: reference.uri.clone(),
                format: reference.format,
            },
        );
    }
    let bytes = resolver.resolve(reference).map_err(|detail| {
        Pcb3dAssemblyOmission::ExternalPackageModelResolutionFailed {
            instance: placement.instance.as_str().into(),
            model_index,
            uri: reference.uri.clone(),
            detail,
        }
    })?;
    let source_sha256 = format!("{:x}", Sha256::digest(&bytes));
    let metadata = Pcb3dComponentModelMetadata {
        instance: placement.instance.clone(),
        land_pattern: land_pattern.clone(),
        model_index,
        reference: reference.clone(),
        source_sha256: source_sha256.clone(),
    };
    let parse_failure = |error: String| Pcb3dAssemblyOmission::ExternalPackageModelParseFailed {
        instance: placement.instance.as_str().into(),
        model_index,
        uri: reference.uri.clone(),
        detail: error,
    };
    let (
        source_mesh,
        source_scene_index,
        source_mesh_node_count,
        source_primitive_count,
        ignored_non_mesh_geometry_count,
        ignored_degenerate_polygon_count,
        ignored_degenerate_triangle_count,
    ) = match reference.format {
        Pcb3dModelFormat::WavefrontObj => (
            csgrs::io::obj::from_obj(BufReader::new(Cursor::new(bytes.as_slice())))
                .map_err(|error| parse_failure(error.to_string()))?,
            None,
            1,
            1,
            0,
            0,
            0,
        ),
        Pcb3dModelFormat::Vrml => {
            let imported = csgrs::io::vrml::from_vrml(&bytes)
                .map_err(|error| parse_failure(error.to_string()))?;
            (
                imported.mesh,
                None,
                imported.shape_count,
                imported.indexed_face_set_count,
                imported.ignored_non_mesh_geometry_count,
                imported.ignored_degenerate_polygon_count,
                imported.ignored_degenerate_triangle_count,
            )
        }
        Pcb3dModelFormat::Gltf => {
            let imported = csgrs::io::gltf::from_gltf(&bytes)
                .map_err(|error| parse_failure(error.to_string()))?;
            (
                imported.mesh,
                Some(imported.scene_index),
                imported.mesh_node_count,
                imported.primitive_count,
                0,
                0,
                0,
            )
        }
        _ => unreachable!("unsupported formats return before resolution"),
    };
    if source_mesh.triangles.is_empty() {
        return Err(Pcb3dAssemblyOmission::ExternalPackageModelParseFailed {
            instance: placement.instance.as_str().into(),
            model_index,
            uri: reference.uri.clone(),
            detail: "source container contains no triangles".into(),
        });
    }
    let source_triangle_count = source_mesh.triangles.len();
    let transform_failure = |error: csgrs::errors::ValidationError| {
        Pcb3dAssemblyOmission::ExternalPackageModelTransformFailed {
            instance: placement.instance.as_str().into(),
            model_index,
            uri: reference.uri.clone(),
            kind: error.kind(),
            detail: error.to_string(),
        }
    };
    let transform = &reference.transform;
    let mut geometry = solid::scale(
        &source_mesh,
        transform.scale_x.clone(),
        transform.scale_y.clone(),
        transform.scale_z.clone(),
    )
    .map_err(transform_failure)?;
    geometry = solid::rotate(
        &geometry,
        transform.rotate_x_degrees.clone(),
        transform.rotate_y_degrees.clone(),
        transform.rotate_z_degrees.clone(),
    )
    .map_err(transform_failure)?;
    geometry = geometry
        .translated(
            transform.offset_x.clone(),
            transform.offset_y.clone(),
            transform.offset_z.clone(),
        )
        .map_err(transform_failure)?;
    let mounting_z = match placement.side {
        BoardSide::Front => board_thickness.clone(),
        BoardSide::Back => {
            geometry = solid::scale(&geometry, -Real::one(), Real::one(), -Real::one())
                .map_err(transform_failure)?;
            Real::zero()
        }
    };
    geometry = solid::rotate(
        &geometry,
        Real::zero(),
        Real::zero(),
        placement.rotation_degrees.clone(),
    )
    .map_err(transform_failure)?;
    geometry = geometry
        .translated(
            placement.position.x.clone(),
            placement.position.y.clone(),
            mounting_z,
        )
        .map_err(transform_failure)?;
    let mesh = AttributedMesh::from_uniform(geometry, metadata.clone());
    let evidence = Pcb3dModelResolutionEvidence {
        instance: placement.instance.clone(),
        land_pattern: land_pattern.clone(),
        model_index,
        uri: reference.uri.clone(),
        format: reference.format,
        source_sha256,
        triangle_count: source_triangle_count,
        source_scene_index,
        source_mesh_node_count,
        source_primitive_count,
        ignored_non_mesh_geometry_count,
        ignored_degenerate_polygon_count,
        ignored_degenerate_triangle_count,
    };
    Ok((Pcb3dComponentModel { metadata, mesh }, evidence))
}

impl Pcb3dAssemblyReport {
    /// Serialize realized layers and external models into a self-contained
    /// glTF 2.0 scene. A native body is included only when no external
    /// model resolved for that instance. Reject empty assemblies, invalid
    /// names and geometry the scene adapter cannot encode.
    ///
    /// Source meshes remain in this report. The returned artifact
    /// explicitly records glTF's finite binary32 coordinate projection and
    /// carries the assembly omissions alongside stable semantic node identity.
    pub fn to_gltf(&self, scene_name: &str) -> Result<Pcb3dGltfReport, Pcb3dGltfError> {
        let mut geometry = Vec::with_capacity(
            self.layers.len() + self.component_bodies.len() + self.component_models.len(),
        );
        let mut objects = Vec::with_capacity(geometry.capacity());
        for (index, layer) in self.layers.iter().enumerate() {
            let name = format!("layer:{index}:{}", layer.metadata.name);
            geometry.push(
                csgrs::io::gltf::GltfSceneObject::new(name.clone(), layer.solid.geometry())
                    .map_err(|error| Pcb3dGltfError::Geometry(error.to_string()))?,
            );
            objects.push(Pcb3dSceneObject {
                name,
                kind: Pcb3dSceneObjectKind::StackupLayer {
                    layer: layer.metadata.name.clone(),
                    kind: layer.metadata.kind.clone(),
                },
                triangle_count: layer.solid.geometry().triangles.len(),
            });
        }
        let resolved_instances = self
            .component_models
            .iter()
            .map(|model| &model.metadata.instance)
            .collect::<BTreeSet<_>>();
        for body in &self.component_bodies {
            if resolved_instances.contains(&body.metadata.instance) {
                continue;
            }
            let name = format!("component:{}", body.metadata.instance.as_str());
            geometry.push(
                csgrs::io::gltf::GltfSceneObject::new(name.clone(), body.solid.geometry())
                    .map_err(|error| Pcb3dGltfError::Geometry(error.to_string()))?,
            );
            objects.push(Pcb3dSceneObject {
                name,
                kind: Pcb3dSceneObjectKind::ComponentBody {
                    instance: body.metadata.instance.clone(),
                    land_pattern: body.metadata.land_pattern.clone(),
                },
                triangle_count: body.solid.geometry().triangles.len(),
            });
        }
        for model in &self.component_models {
            let name = format!(
                "component-model:{}:{}",
                model.metadata.instance.as_str(),
                model.metadata.model_index
            );
            geometry.push(
                csgrs::io::gltf::GltfSceneObject::new(name.clone(), model.mesh.geometry())
                    .map_err(|error| Pcb3dGltfError::Geometry(error.to_string()))?,
            );
            objects.push(Pcb3dSceneObject {
                name,
                kind: Pcb3dSceneObjectKind::ComponentModel {
                    instance: model.metadata.instance.clone(),
                    land_pattern: model.metadata.land_pattern.clone(),
                    model_index: model.metadata.model_index,
                    uri: model.metadata.reference.uri.clone(),
                    source_sha256: model.metadata.source_sha256.clone(),
                },
                triangle_count: model.mesh.geometry().triangles.len(),
            });
        }
        if geometry.is_empty() {
            return Err(Pcb3dGltfError::EmptyAssembly);
        }
        let gltf = csgrs::io::gltf::to_gltf_scene(scene_name, &geometry)
            .map_err(|error| Pcb3dGltfError::Geometry(error.to_string()))?;
        Ok(Pcb3dGltfReport {
            predicate_policy: self.predicate_policy,
            predicate_certainty: self.predicate_certainty,
            gltf,
            objects,
            coordinate_encoding: Pcb3dCoordinateEncoding::Ieee754Binary32,
            assembly_omissions: self.omissions.clone(),
        })
    }
}

/// Construct the board-space cutter shared by thermal relief and review.
/// Translate a circular profile to the drill center. A slot uses its own
/// endpoints and full width. Neither case samples the circular boundary.
fn drill_profile(
    drill: &DrillHit,
    decisions: &MaterializationDecisions,
) -> Result<CurveRegion2, GeometryMaterializationError> {
    match &drill.shape {
        DrillShape::Round { diameter } => {
            let profile = exact_rounded_rectangle_profile(
                diameter,
                diameter,
                &half(diameter)?,
                &drill.source,
                decisions,
            )?;
            decisions.translated(&profile, drill.center.x.clone(), drill.center.y.clone())
        }
        DrillShape::Slot { start, end, width } => {
            line_stroke_profile(start, end, width, &drill.source, decisions)
        }
    }
}

/// Reuse one admitted cutter across physical layers. Its application
/// status belongs only to the prefix already visited on the current layer.
struct PreparedDrill<'a> {
    /// Semantic tool, including its plating intent and board-space dimensions.
    drill: &'a DrillHit,
    /// Exact planar cutter used by both aggregate and per-feature passes.
    cutter: CurveRegion2,
    /// Whether the last attempt on this tool produced a subtraction receipt.
    applied: bool,
}

/// Distribute difference over the union of a conductor's source features.
/// Each feature receives the successful prefix in order, then the current
/// cutter. Earlier omissions must remain uncut even if a fresh attempt
/// would now succeed. Stop on the first failure and discard partial work.
/// No source features means no replacement for the aggregate.
fn replay_copper_drills<'a>(
    features: impl Iterator<Item = &'a MaterializedCopperFeature>,
    prior: &[PreparedDrill<'_>],
    current: &PreparedDrill<'_>,
    decisions: &MaterializationDecisions,
) -> Result<Option<CurveRegion2>, GeometryMaterializationError> {
    let mut rebuilt = None::<CurveRegion2>;
    for feature in features {
        let mut drilled = feature.profile.clone();
        for tool in prior
            .iter()
            .filter(|tool| tool.applied)
            .chain(std::iter::once(current))
        {
            drilled = subtract_drill_exact(&drilled, tool.drill, &tool.cutter, decisions)
                .map_err(|error| drill_cut_error(&feature.source, tool.drill, error))?;
        }
        rebuilt = Some(match rebuilt {
            None => drilled,
            Some(aggregate) => decisions
                .exact_curve(|| aggregate.boolean_region(&drilled, hypercurve::BooleanOp::Union))
                .map_err(profile_error(&feature.source))?,
        });
    }
    Ok(rebuilt)
}

/// Preserve the receiving zone or copper feature separately from the
/// drill that failed, which can be a prior tool during layer replay.
fn drill_cut_error(
    feature: &str,
    drill: &DrillHit,
    source: DrillCutError,
) -> GeometryMaterializationError {
    GeometryMaterializationError::DrillCut {
        feature: feature.into(),
        drill: drill.source.clone(),
        source: Box::new(source),
    }
}

/// Subtract a complete board-space cutter. Only a geometric blocker on
/// a round tool allows a second attempt from the original profile. Slots,
/// rejected inputs and resource failures retain the original diagnostic.
/// A successful difference may be empty.
fn subtract_drill_exact(
    profile: &CurveRegion2,
    drill: &DrillHit,
    cutter: &CurveRegion2,
    decisions: &MaterializationDecisions,
) -> Result<CurveRegion2, DrillCutError> {
    let whole = match decisions
        .exact_curve(|| profile.boolean_region(cutter, hypercurve::BooleanOp::Difference))
    {
        Ok(realized) => return Ok(realized),
        Err(ExactCurveError::Blocked(blocker)) if !blocker.reason().is_resource_failure() => {
            blocker
        }
        Err(error) => return Err(DrillCutError::Whole(error)),
    };
    let DrillShape::Round { diameter } = &drill.shape else {
        return Err(DrillCutError::Whole(ExactCurveError::Blocked(whole)));
    };
    let sectors = exact_round_drill_sectors(&drill.center, diameter, decisions)
        .map_err(|source| DrillCutError::SectorConstruction { whole, source })?;
    let mut realized = profile.clone();
    for (index, sector) in sectors.iter().enumerate() {
        realized = decisions
            .exact_curve(|| realized.boolean_region(sector, hypercurve::BooleanOp::Difference))
            .map_err(|source| DrillCutError::SectorDifference {
                whole,
                index,
                source,
            })?;
    }
    Ok(realized)
}

/// Split an admitted positive-diameter disk at diagonal radii. Each
/// diagonal coordinate differs from the center by radius divided by
/// the square root of two. Build all four closed sectors before cutting.
/// Their interiors are disjoint and their union is the original disk.
/// Stop at the first failed edge, arc, path or region admission.
fn exact_round_drill_sectors(
    origin: &Point2,
    diameter: &Real,
    decisions: &MaterializationDecisions,
) -> Result<[CurveRegion2; 4], CurveOperationError> {
    let radius = (diameter / Real::from(2)).map_err(hypercurve::CurveError::Scalar)?;
    let center = curve_point(origin);
    let diagonal = (radius
        / Real::from(2)
            .sqrt()
            .map_err(hypercurve::CurveError::Scalar)?)
    .map_err(hypercurve::CurveError::Scalar)?;
    let corners = [
        CurvePoint2::new(&origin.x + &diagonal, &origin.y + &diagonal),
        CurvePoint2::new(&origin.x - &diagonal, &origin.y + &diagonal),
        CurvePoint2::new(&origin.x - &diagonal, &origin.y - &diagonal),
        CurvePoint2::new(&origin.x + &diagonal, &origin.y - &diagonal),
    ];
    let sector = |index: usize| -> Result<CurveRegion2, CurveOperationError> {
        let start = corners[index].clone();
        let end = corners[(index + 1) % 4].clone();
        let curves = vec![
            Curve2::try_from(LineSeg2::try_new(center.clone(), start.clone())?)?,
            Curve2::try_from(CircularArc2::try_from_center(
                start,
                end.clone(),
                center.clone(),
                false,
            )?)?,
            Curve2::try_from(LineSeg2::try_new(end, center.clone())?)?,
        ];
        let path = decisions.exact_curve(|| CurvePath2::try_new(curves))?;
        decisions
            .exact_curve(|| CurveRegion2::try_from_boundary_paths(&[path], FillRule::EvenOdd))
            .map_err(CurveOperationError::Exact)
    };
    Ok([sector(0)?, sector(1)?, sector(2)?, sector(3)?])
}

/// Borrow one operation's decision context and feature buffers while placing patterns.
struct PlacementMaterialization<'a> {
    /// Predicate policy and accumulated certainty shared by placement operations.
    decisions: &'a MaterializationDecisions,
    /// Individual lands and unnetted artwork in board coordinates.
    copper_features: &'a mut Vec<MaterializedCopperFeature>,
    /// Mask openings, paste apertures and process artwork before aggregation.
    process_features: &'a mut Vec<MaterializedProcessFeature>,
    /// Source-specific process details that did not produce geometry.
    process_omissions: &'a mut Vec<ProcessMaterializationOmission>,
    /// One transformed hit per drilled pad regardless of its land count.
    drills: &'a mut Vec<DrillHit>,
}

/// Resolve the first mapped pin and its optional net for each pad. Place
/// each land on its physical layer and generate mask and undrilled paste
/// once per occupied face, applying margins locally. A missing reference,
/// failed shape, offset or transform aborts the enclosing materialization.
fn materialize_placements(
    layout: &PcbLayout,
    circuit: &Circuit,
    options: &MaterializationOptions,
    materialization: &mut PlacementMaterialization<'_>,
) -> Result<(), GeometryMaterializationError> {
    let decisions = materialization.decisions;
    let (front_layer, back_layer) = surface_copper_layers(layout)?;
    for placement in &layout.placements {
        let pattern = layout
            .land_patterns
            .iter()
            .find(|pattern| pattern.id == placement.land_pattern)
            .ok_or(GeometryMaterializationError::InvalidSourceModel)?;
        let instance = circuit
            .instances
            .iter()
            .find(|instance| instance.id == placement.instance)
            .ok_or(GeometryMaterializationError::InvalidSourceModel)?;
        for pad in &pattern.pads {
            let pin = pattern
                .pin_map
                .iter()
                .find(|mapping| mapping.pad == pad.id)
                .map(|mapping| mapping.pin.clone());
            let net = pin
                .as_ref()
                .and_then(|pin| instance.pins.iter().find(|binding| binding.pin == *pin))
                .map(|binding| binding.net.clone());
            let local_profile = pad_profile(pad, options, decisions)?;
            let profile = transform_pad_profile(local_profile.clone(), pad, placement, decisions)?;
            let source = format!(
                "pad:{}:{}:{}",
                placement.instance.as_str(),
                pattern.id.as_str(),
                pad.id.as_str()
            );
            let mut surface_roles = Vec::new();
            for layer in &pad.copper_layers {
                let placed = layout
                    .stackup
                    .placed_layer(*layer, placement.side)
                    .ok_or(GeometryMaterializationError::InvalidSourceModel)?;
                materialization
                    .copper_features
                    .push(MaterializedCopperFeature {
                        source: source.clone(),
                        net: net.clone(),
                        layer: placed,
                        kind: CopperFeatureKind::Pad,
                        identity: MaterializedCopperIdentity::Pad {
                            instance: placement.instance.clone(),
                            land_pattern: pattern.id.clone(),
                            pad: pad.id.clone(),
                            pin: pin.clone(),
                        },
                        anchor: transform_point(&pad.center, placement),
                        profile: profile.clone(),
                    });
                if placed == front_layer && !surface_roles.contains(&BoardSide::Front) {
                    surface_roles.push(BoardSide::Front);
                }
                if placed == back_layer
                    && back_layer != front_layer
                    && !surface_roles.contains(&BoardSide::Back)
                {
                    surface_roles.push(BoardSide::Back);
                }
            }
            for side in surface_roles {
                let mask_margin = pad
                    .solder_mask_margin
                    .as_ref()
                    .unwrap_or(&options.default_solder_mask_margin);
                let mask = if mask_margin.definitely_zero() {
                    local_profile.clone()
                } else {
                    round_offset(
                        &source,
                        "solder-mask offset",
                        &local_profile,
                        mask_margin,
                        decisions,
                    )?
                };
                if !mask.is_empty() {
                    materialization
                        .process_features
                        .push(MaterializedProcessFeature {
                            source: format!("mask:{source}"),
                            role: side_process_role(side, true),
                            kind: ProcessFeatureKind::PadMaskOpening,
                            profile: transform_pad_profile(mask, pad, placement, decisions)?,
                        });
                }
                if pad.drill.is_none() {
                    let paste_margin = pad
                        .paste_margin
                        .as_ref()
                        .unwrap_or(&options.default_paste_margin);
                    let paste = if paste_margin.definitely_zero() {
                        local_profile.clone()
                    } else {
                        round_offset(
                            &source,
                            "paste offset",
                            &local_profile,
                            paste_margin,
                            decisions,
                        )?
                    };
                    if !paste.is_empty() {
                        materialization
                            .process_features
                            .push(MaterializedProcessFeature {
                                source: format!("paste:{source}"),
                                role: side_process_role(side, false),
                                kind: ProcessFeatureKind::PadPasteAperture,
                                profile: transform_pad_profile(paste, pad, placement, decisions)?,
                            });
                    }
                }
            }
            if let Some(drill) = &pad.drill {
                materialization
                    .drills
                    .push(transform_drill(pad, drill, placement));
            }
        }
        materialize_pattern_graphics(layout, pattern, placement, options, materialization)?;
    }
    Ok(())
}

/// Take the outer conductor IDs in stack order. A single conductor supplies
/// both limits. A stack lacking copper is an invalid source model.
fn surface_copper_layers(
    layout: &PcbLayout,
) -> Result<(TraceLayer, TraceLayer), GeometryMaterializationError> {
    let layers = layout
        .stackup
        .layers
        .iter()
        .filter_map(|layer| match layer.kind {
            crate::StackupLayerKind::Conductor(layer) => Some(layer),
            _ => None,
        })
        .collect::<Vec<_>>();
    let Some(front) = layers.first().copied() else {
        return Err(GeometryMaterializationError::InvalidSourceModel);
    };
    Ok((front, layers.last().copied().unwrap_or(front)))
}

/// Choose the mask or paste image for a physical surface after reflection.
fn side_process_role(side: BoardSide, mask: bool) -> ProcessLayerRole {
    match (side, mask) {
        (BoardSide::Front, true) => ProcessLayerRole::FrontSolderMask,
        (BoardSide::Back, true) => ProcessLayerRole::BackSolderMask,
        (BoardSide::Front, false) => ProcessLayerRole::FrontPaste,
        (BoardSide::Back, false) => ProcessLayerRole::BackPaste,
    }
}

/// Skip fabrication and courtyard graphics, record custom layers and
/// package cuts as omissions and place supported artwork on its physical
/// layer. Construction failures and missing copper IDs stop the pass.
fn materialize_pattern_graphics(
    layout: &PcbLayout,
    pattern: &crate::LandPattern,
    placement: &PcbPlacement,
    options: &MaterializationOptions,
    materialization: &mut PlacementMaterialization<'_>,
) -> Result<(), GeometryMaterializationError> {
    let decisions = materialization.decisions;
    for graphic in &pattern.graphics {
        let source = format!(
            "graphic:{}:{}:{}",
            placement.instance.as_str(),
            pattern.id.as_str(),
            graphic.id.as_str()
        );
        match &graphic.layer {
            LayerRole::EdgeCuts => {
                materialization
                    .process_omissions
                    .push(ProcessMaterializationOmission::PackageEdgeCuts { source });
                continue;
            }
            LayerRole::Custom(layer) => {
                materialization.process_omissions.push(
                    ProcessMaterializationOmission::CustomArtworkLayer {
                        source,
                        layer: layer.clone(),
                    },
                );
                continue;
            }
            LayerRole::Fabrication | LayerRole::Courtyard => continue,
            _ => {}
        }
        let Some(profile) = graphic_profile(
            graphic,
            options,
            &source,
            materialization.process_omissions,
            decisions,
        )?
        else {
            continue;
        };
        let profile = transform_local_profile(profile, placement, decisions)?;
        match &graphic.layer {
            LayerRole::Copper(layer) => {
                materialization
                    .copper_features
                    .push(MaterializedCopperFeature {
                        source,
                        net: None,
                        layer: layout
                            .stackup
                            .placed_layer(*layer, placement.side)
                            .ok_or(GeometryMaterializationError::InvalidSourceModel)?,
                        kind: CopperFeatureKind::Artwork,
                        identity: MaterializedCopperIdentity::Artwork {
                            instance: placement.instance.clone(),
                            land_pattern: pattern.id.clone(),
                            graphic: graphic.id.clone(),
                        },
                        anchor: placement.position.clone(),
                        profile,
                    })
            }
            LayerRole::FrontSolderMask
            | LayerRole::BackSolderMask
            | LayerRole::FrontPaste
            | LayerRole::BackPaste
            | LayerRole::FrontSilkscreen
            | LayerRole::BackSilkscreen => {
                let role = placed_process_role(&graphic.layer, placement.side)
                    .expect("matched production artwork role");
                materialization
                    .process_features
                    .push(MaterializedProcessFeature {
                        source,
                        role,
                        kind: ProcessFeatureKind::Artwork,
                        profile,
                    });
            }
            LayerRole::EdgeCuts
            | LayerRole::Custom(_)
            | LayerRole::Fabrication
            | LayerRole::Courtyard => unreachable!("handled before geometry materialization"),
        }
    }
    Ok(())
}

/// Exchange front and back mask, paste and silkscreen for rear instances.
/// Other roles require separate handling and return `None`.
fn placed_process_role(role: &LayerRole, side: BoardSide) -> Option<ProcessLayerRole> {
    let role = match role {
        LayerRole::FrontSolderMask => ProcessLayerRole::FrontSolderMask,
        LayerRole::BackSolderMask => ProcessLayerRole::BackSolderMask,
        LayerRole::FrontPaste => ProcessLayerRole::FrontPaste,
        LayerRole::BackPaste => ProcessLayerRole::BackPaste,
        LayerRole::FrontSilkscreen => ProcessLayerRole::FrontSilkscreen,
        LayerRole::BackSilkscreen => ProcessLayerRole::BackSilkscreen,
        _ => return None,
    };
    if side == BoardSide::Front {
        return Some(role);
    }
    Some(match role {
        ProcessLayerRole::FrontSolderMask => ProcessLayerRole::BackSolderMask,
        ProcessLayerRole::BackSolderMask => ProcessLayerRole::FrontSolderMask,
        ProcessLayerRole::FrontPaste => ProcessLayerRole::BackPaste,
        ProcessLayerRole::BackPaste => ProcessLayerRole::FrontPaste,
        ProcessLayerRole::FrontSilkscreen => ProcessLayerRole::BackSilkscreen,
        ProcessLayerRole::BackSilkscreen => ProcessLayerRole::FrontSilkscreen,
    })
}

/// Lower local strokes, rings, polygons and text. Record missing stroke or
/// font intent, skip whitespace and propagate errors from selected font bytes.
fn graphic_profile(
    graphic: &LandPatternGraphic,
    options: &MaterializationOptions,
    source: &str,
    omissions: &mut Vec<ProcessMaterializationOmission>,
    decisions: &MaterializationDecisions,
) -> Result<Option<CurveRegion2>, GeometryMaterializationError> {
    match &graphic.primitive {
        LandPatternGraphicPrimitive::Line { start, end } => {
            let Some(width) = &graphic.stroke_width else {
                omissions.push(ProcessMaterializationOmission::MissingArtworkStroke {
                    source: source.to_owned(),
                });
                return Ok(None);
            };
            line_stroke_profile(start, end, width, source, decisions).map(Some)
        }
        LandPatternGraphicPrimitive::Circle { center, radius } => {
            let Some(width) = &graphic.stroke_width else {
                omissions.push(ProcessMaterializationOmission::MissingArtworkStroke {
                    source: source.to_owned(),
                });
                return Ok(None);
            };
            let half_width = half(width)?;
            let outer =
                exact_circle_profile(&(radius.clone() + half_width.clone()), source, decisions)?;
            let inner_radius = radius.clone() - half_width;
            let ring = match decisions.compare_reals(&inner_radius, &Real::zero()) {
                Some(Ordering::Less | Ordering::Equal) => outer,
                Some(Ordering::Greater) => {
                    let inner = exact_circle_profile(&inner_radius, source, decisions)?;
                    profile_operation(
                        source,
                        "artwork ring",
                        decisions.exact_curve(|| {
                            outer.boolean_region(&inner, hypercurve::BooleanOp::Difference)
                        }),
                    )?
                }
                None => return Err(GeometryMaterializationError::Arithmetic),
            };
            Ok(Some(decisions.translated(
                &ring,
                center.x.clone(),
                center.y.clone(),
            )?))
        }
        LandPatternGraphicPrimitive::Polygon { vertices, filled } => {
            if *filled {
                let profile = polygon_profile(vertices, source, decisions)?;
                if let Some(width) = &graphic.stroke_width {
                    let half_width = half(width)?;
                    round_offset(source, "artwork stroke", &profile, &half_width, decisions)
                        .map(Some)
                } else {
                    Ok(Some(profile))
                }
            } else {
                let Some(width) = &graphic.stroke_width else {
                    omissions.push(ProcessMaterializationOmission::MissingArtworkStroke {
                        source: source.to_owned(),
                    });
                    return Ok(None);
                };
                stroked_polygon_profile(vertices, width, source, decisions).map(Some)
            }
        }
        LandPatternGraphicPrimitive::Text {
            text,
            position,
            height,
            rotation_degrees,
        } => {
            let Some(policy) = &options.production_text else {
                omissions.push(ProcessMaterializationOmission::TextArtwork {
                    source: source.to_owned(),
                });
                return Ok(None);
            };
            if text.trim().is_empty() {
                return Ok(None);
            }
            // csgrs accepts typographic points per em. One point is exactly
            // 127/360 mm, so this converts the authored em height without a
            // floating policy at the hypercircuit boundary.
            let point_height = (height.clone() * Real::from(360) / Real::from(127))
                .map_err(|_| GeometryMaterializationError::Arithmetic)?;
            let profile = decisions
                .consume_geometry(curve::truetype_text(
                    text,
                    &policy.font_data,
                    point_height,
                    decisions.geometry_context(),
                ))
                .map_err(GeometryMaterializationError::Construction)?;
            let profile = decisions.rotated(&profile, rotation_degrees.clone())?;
            let profile = decisions.translated(&profile, position.x.clone(), position.y.clone())?;
            if profile.is_empty() {
                omissions.push(ProcessMaterializationOmission::TextFontRejected {
                    source: source.to_owned(),
                });
                Ok(None)
            } else {
                Ok(Some(profile))
            }
        }
    }
}

/// Sweep a disk of radius half the full width along one directed line.
/// Preserve native endpoint errors, path admission failures and exact
/// offset diagnostics separately. A slot, an artwork edge and a straight
/// route segment all use the same round caps.
fn line_stroke_profile(
    start: &Point2,
    end: &Point2,
    width: &Real,
    source: &str,
    decisions: &MaterializationDecisions,
) -> Result<CurveRegion2, GeometryMaterializationError> {
    let line =
        LineSeg2::try_new(curve_point(start), curve_point(end)).map_err(profile_error(source))?;
    let centerline = decisions
        .exact_curve(|| CurvePath2::try_from(hypercurve::CurveGeometry2::Line(line)))
        .map_err(profile_error(source))?;
    let half_width = (width / Real::from(2_u8))
        .map_err(|error| profile_error(source)(hypercurve::CurveError::Scalar(error)))?;
    match decisions.exact_curve(|| {
        CurveRegion2::stroke_path(
            &centerline,
            half_width.clone(),
            &OffsetCornerStyle2::Round,
            OffsetCap::Round,
        )
    }) {
        Ok(region) => Ok(region),
        Err(ExactCurveError::Blocked(blocker)) => {
            retry_line_stroke(start, end, width, half_width, source, decisions, blocker)
        }
        Err(error) => Err(profile_error(source)(error)),
    }
}

/// Never try another construction after work or storage refusal. A
/// geometric blocker may have occurred before the width sign was known.
/// Require a positive radius and squared length under the same policy
/// before building a capsule. If either proof is absent, keep the
/// original blocker. A failed storage reservation during those checks
/// retains the predicate stage too. The work scope distinguishes cancellation
/// from other budget refusals.
fn retry_line_stroke(
    start: &Point2,
    end: &Point2,
    width: &Real,
    half_width: Real,
    source: &str,
    decisions: &MaterializationDecisions,
    blocker: hypercurve::ExactCurveBlocker,
) -> Result<CurveRegion2, GeometryMaterializationError> {
    let refused = || profile_error(source)(ExactCurveError::Blocked(blocker));
    if blocker.reason().is_resource_failure() {
        return Err(refused());
    }
    let failed = |cause| GeometryMaterializationError::StrokeRetry {
        feature: source.into(),
        blocker,
        source: Box::new(cause),
    };
    let require_positive = |value: &Real, predicate: &'static str| match decisions
        .compare_with_refinement(value, &Real::zero())
    {
        Ok(Ordering::Greater) => Ok(()),
        Err(refinement) if refinement.needed == hyperlimit::RefinementNeed::StorageUnavailable => {
            Err(failed(GeometryMaterializationError::Construction(
                csgrs::errors::ValidationError::PredicateUndecided {
                    predicate,
                    policy: decisions.predicates,
                    refinement: Some(refinement),
                },
            )))
        }
        Ok(_) | Err(_) => Err(refused()),
    };
    require_positive(&half_width, "stroke radius")?;
    let dx = &end.x - &start.x;
    let dy = &end.y - &start.y;
    let length_squared = &dx * &dx + &dy * &dy;
    require_positive(&length_squared, "squared stroke length")?;
    // Rotate the horizontal capsule by the unit chord direction and
    // translate its center to the midpoint of the original segment.
    let scalar = |error| profile_error(source)(hypercurve::CurveError::Scalar(error));
    let capsule = || {
        let length = length_squared.sqrt().map_err(scalar)?;
        let capsule_width = &length + width;
        let capsule =
            exact_rounded_rectangle_profile(&capsule_width, width, &half_width, source, decisions)?;
        let direction_x = (dx / &length).map_err(scalar)?;
        let direction_y = (dy / &length).map_err(scalar)?;
        let midpoint_x = ((&start.x + &end.x) / Real::from(2_u8)).map_err(scalar)?;
        let midpoint_y = ((&start.y + &end.y) / Real::from(2_u8)).map_err(scalar)?;
        decisions
            .exact_curve(|| {
                capsule.transform_affine(
                    &direction_x,
                    &(-direction_y.clone()),
                    &direction_y,
                    &direction_x,
                    &midpoint_x,
                    &midpoint_y,
                )
            })
            .map_err(profile_error(source))
    };
    capsule().map_err(failed)
}

/// Union the round-ended strokes of all edges, including the closing edge.
fn stroked_polygon_profile(
    points: &[Point2],
    width: &Real,
    source: &str,
    decisions: &MaterializationDecisions,
) -> Result<CurveRegion2, GeometryMaterializationError> {
    if points.len() < 3 {
        return Err(GeometryMaterializationError::InvalidPolygon(
            source.to_owned(),
        ));
    }
    let mut outline: Option<CurveRegion2> = None;
    for index in 0..points.len() {
        let edge = line_stroke_profile(
            &points[index],
            &points[(index + 1) % points.len()],
            width,
            source,
            decisions,
        )?;
        outline = Some(match outline {
            Some(existing) => decisions
                .exact_curve(|| existing.boolean_region(&edge, hypercurve::BooleanOp::Union))
                .map_err(profile_error(source))?,
            None => edge,
        });
    }
    outline.ok_or_else(|| GeometryMaterializationError::InvalidPolygon(source.to_owned()))
}

/// Build centered primitive lands or use authored local polygon vertices.
/// A zero corner radius yields a rectangle without degenerate arcs.
/// For an obround, compare spans before selecting the semicircle radius.
fn pad_profile(
    pad: &LandPatternPad,
    _options: &MaterializationOptions,
    decisions: &MaterializationDecisions,
) -> Result<CurveRegion2, GeometryMaterializationError> {
    match &pad.shape {
        PadShape::Circle { diameter } => exact_rounded_rectangle_profile(
            diameter,
            diameter,
            &half(diameter)?,
            pad.id.as_str(),
            decisions,
        ),
        PadShape::Rectangle { width, height } => Ok(center_pad_profile(
            decisions.rectangle(width.clone(), height.clone())?,
            width,
            height,
            decisions,
        )?),
        PadShape::RoundedRectangle {
            width,
            height,
            corner_radius,
        } => match decisions.compare_reals(corner_radius, &Real::zero()) {
            Some(Ordering::Equal) => center_pad_profile(
                decisions.rectangle(width.clone(), height.clone())?,
                width,
                height,
                decisions,
            ),
            Some(Ordering::Greater) => exact_rounded_rectangle_profile(
                width,
                height,
                corner_radius,
                pad.id.as_str(),
                decisions,
            ),
            Some(Ordering::Less) => Err(GeometryMaterializationError::InvalidSourceModel),
            None => Err(GeometryMaterializationError::Arithmetic),
        },
        PadShape::Obround { width, height } => {
            let (profile_width, profile_height, radius) =
                match decisions.compare_reals(width, height) {
                    Some(Ordering::Less) => (width, height, half(width)?),
                    Some(Ordering::Greater) => (width, height, half(height)?),
                    Some(Ordering::Equal) => {
                        // Equality is a topology decision owned by this operation.
                        // Reuse one exact carrier after consuming that decision so
                        // downstream arc/path validation does not independently
                        // reinterpret two equivalent symbolic expressions.
                        (width, width, half(width)?)
                    }
                    None => return Err(GeometryMaterializationError::Arithmetic),
                };
            exact_rounded_rectangle_profile(
                profile_width,
                profile_height,
                &radius,
                pad.id.as_str(),
                decisions,
            )
        }
        PadShape::Polygon { vertices } => polygon_profile(vertices, pad.id.as_str(), decisions),
    }
}

/// Build four quarter arcs linked by noncollapsed tangent runs, then center
/// the region. Equal spans with half-span radius give a disk.
fn exact_rounded_rectangle_profile(
    width: &Real,
    height: &Real,
    radius: &Real,
    source: &str,
    decisions: &MaterializationDecisions,
) -> Result<CurveRegion2, GeometryMaterializationError> {
    let right = width - radius;
    let top = height - radius;
    let bottom_left = CurvePoint2::new(radius.clone(), Real::zero());
    let bottom_right = CurvePoint2::new(right.clone(), Real::zero());
    let right_bottom = CurvePoint2::new(width.clone(), radius.clone());
    let right_top = CurvePoint2::new(width.clone(), top.clone());
    let top_right = CurvePoint2::new(right.clone(), height.clone());
    let top_left = CurvePoint2::new(radius.clone(), height.clone());
    let left_top = CurvePoint2::new(Real::zero(), top.clone());
    let left_bottom = CurvePoint2::new(Real::zero(), radius.clone());
    let mut curves = Vec::with_capacity(8);
    push_exact_line(&mut curves, &bottom_left, &bottom_right, source, decisions)?;
    curves.push(
        CircularArc2::try_from_center(
            bottom_right,
            right_bottom.clone(),
            CurvePoint2::new(right.clone(), radius.clone()),
            false,
        )
        .and_then(Curve2::try_from)
        .map_err(profile_error(source))?,
    );
    push_exact_line(&mut curves, &right_bottom, &right_top, source, decisions)?;
    curves.push(
        CircularArc2::try_from_center(
            right_top,
            top_right.clone(),
            CurvePoint2::new(right, top.clone()),
            false,
        )
        .and_then(Curve2::try_from)
        .map_err(profile_error(source))?,
    );
    push_exact_line(&mut curves, &top_right, &top_left, source, decisions)?;
    curves.push(
        CircularArc2::try_from_center(
            top_left,
            left_top.clone(),
            CurvePoint2::new(radius.clone(), top),
            false,
        )
        .and_then(Curve2::try_from)
        .map_err(profile_error(source))?,
    );
    push_exact_line(&mut curves, &left_top, &left_bottom, source, decisions)?;
    curves.push(
        CircularArc2::try_from_center(
            left_bottom,
            bottom_left,
            CurvePoint2::new(radius.clone(), radius.clone()),
            false,
        )
        .and_then(Curve2::try_from)
        .map_err(profile_error(source))?,
    );
    let path = CurvePath2::try_new(curves).map_err(profile_error(source))?;
    let region = decisions
        .exact_curve(|| {
            CurveRegion2::try_from_boundary_paths(&[path], hypercurve::FillRule::EvenOdd)
        })
        .map_err(profile_error(source))?;
    center_pad_profile(region, width, height, decisions)
}

/// Specialize the rounded rectangle to a disk with the given radius.
fn exact_circle_profile(
    radius: &Real,
    source: &str,
    decisions: &MaterializationDecisions,
) -> Result<CurveRegion2, GeometryMaterializationError> {
    let diameter = Real::from(2_u8) * radius;
    exact_rounded_rectangle_profile(&diameter, &diameter, radius, source, decisions)
}

/// Append a validated tangent run only for distinct endpoints. Refuse undecided equality.
fn push_exact_line(
    curves: &mut Vec<Curve2>,
    start: &CurvePoint2,
    end: &CurvePoint2,
    source: &str,
    decisions: &MaterializationDecisions,
) -> Result<(), GeometryMaterializationError> {
    let same_point = curve_points_equal(start, end, decisions)
        .ok_or(GeometryMaterializationError::Arithmetic)?;
    if !same_point {
        curves.push(
            LineSeg2::try_new(start.clone(), end.clone())
                .and_then(Curve2::try_from)
                .map_err(profile_error(source))?,
        );
    }
    Ok(())
}

/// Compare X before Y under the operation policy, stopping on uncertainty or a mismatch.
fn curve_points_equal(
    first: &CurvePoint2,
    second: &CurvePoint2,
    decisions: &MaterializationDecisions,
) -> Option<bool> {
    Some(
        decisions.compare_reals(first.x(), second.x())? == Ordering::Equal
            && decisions.compare_reals(first.y(), second.y())? == Ordering::Equal,
    )
}

/// Move a lower-left-origin profile so the midpoint of the given dimensions is local zero.
fn center_pad_profile(
    profile: CurveRegion2,
    width: &Real,
    height: &Real,
    decisions: &MaterializationDecisions,
) -> Result<CurveRegion2, GeometryMaterializationError> {
    decisions.translated(&profile, -half(width)?, -half(height)?)
}

/// Rotate in pad coordinates, translate to its pattern center, then place on the board.
fn transform_pad_profile(
    profile: CurveRegion2,
    pad: &LandPatternPad,
    placement: &PcbPlacement,
    decisions: &MaterializationDecisions,
) -> Result<CurveRegion2, GeometryMaterializationError> {
    let local = decisions.rotated(&profile, pad.rotation_degrees.clone())?;
    let local = decisions.translated(&local, pad.center.x.clone(), pad.center.y.clone())?;
    transform_local_profile(local, placement, decisions)
}

/// Reflect rear artwork in local X before board rotation and translation.
fn transform_local_profile(
    profile: CurveRegion2,
    placement: &PcbPlacement,
    decisions: &MaterializationDecisions,
) -> Result<CurveRegion2, GeometryMaterializationError> {
    let sided = match placement.side {
        BoardSide::Front => profile,
        BoardSide::Back => decisions.scaled(&profile, -Real::one(), Real::one())?,
    };
    let rotated = decisions.rotated(&sided, placement.rotation_degrees.clone())?;
    decisions.translated(
        &rotated,
        placement.position.x.clone(),
        placement.position.y.clone(),
    )
}

/// Map the pad center and any slot endpoints to board space, preserving width and plating.
fn transform_drill(pad: &LandPatternPad, drill: &DrillShape, placement: &PcbPlacement) -> DrillHit {
    let center = transform_point(&pad.center, placement);
    let shape = match drill {
        DrillShape::Round { diameter } => DrillShape::Round {
            diameter: diameter.clone(),
        },
        DrillShape::Slot { start, end, width } => DrillShape::Slot {
            start: transform_point(
                &translate_pad_point(rotate_pad_point(start, pad), pad),
                placement,
            ),
            end: transform_point(
                &translate_pad_point(rotate_pad_point(end, pad), pad),
                placement,
            ),
            width: width.clone(),
        },
    };
    DrillHit {
        source: format!(
            "pad-drill:{}:{}",
            placement.instance.as_str(),
            pad.id.as_str()
        ),
        center,
        shape,
        plating: pad.plating,
    }
}

/// Rotate a slot endpoint about the pad origin by its local angle in degrees.
fn rotate_pad_point(point: &Point2, pad: &LandPatternPad) -> Point2 {
    let radians = pad.rotation_degrees.clone().to_radians();
    let sin = radians.clone().sin();
    let cos = radians.cos();
    Point2::new(
        point.x.clone() * cos.clone() - point.y.clone() * sin.clone(),
        point.x.clone() * sin + point.y.clone() * cos,
    )
}

/// Add the pad center to a rotated local endpoint in pattern coordinates.
fn translate_pad_point(point: Point2, pad: &LandPatternPad) -> Point2 {
    Point2::new(
        point.x + pad.center.x.clone(),
        point.y + pad.center.y.clone(),
    )
}

/// Apply the same side, orientation and origin used for the placed pattern.
fn transform_point(point: &Point2, placement: &PcbPlacement) -> Point2 {
    placement.transform_point(point)
}

/// Reserve one complete, empty profile table. Check the inline byte
/// layout before asking the allocator. This covers neither nested scalar
/// storage nor subsequent contour admission.
pub(crate) fn profile_table<T>(count: usize) -> Result<Vec<T>, csgrs::errors::ValidationError> {
    use csgrs::errors::ValidationError;
    std::alloc::Layout::array::<T>(count).map_err(|_| ValidationError::CapacityOverflow)?;
    let mut rows = Vec::new();
    rows.try_reserve_exact(count)
        .map_err(|_| ValidationError::AllocationFailed { elements: count })?;
    Ok(rows)
}

/// Union round strokes for line-only routes. A mixed route projects every
/// segment into one binary64 stroke, recording each curved family present.
/// Round inputs to nearest with even ties. Sample an arc by the requested
/// sagitta, using endpoint comparisons to identify full circles. Reject
/// collapsed radial vectors, unresolved steps and unavailable coordinates.
/// Each cubic uses the rounded control test in [`projection`]. The resulting
/// geometry carries no error bound relative to the exact stroke.
fn route_profile(
    route: &crate::layout::PcbRoute,
    options: &MaterializationOptions,
    decisions: &MaterializationDecisions,
) -> Result<(CurveRegion2, Vec<MaterializationProjection>), GeometryMaterializationError> {
    let source = route.id.as_str();
    let has_curve = route.segments.iter().any(|segment| {
        matches!(
            segment,
            crate::PcbRouteSegment::CircularArc(_) | crate::PcbRouteSegment::CubicBezier(_)
        )
    });
    if !has_curve {
        let mut profile = None::<CurveRegion2>;
        for (index, segment) in route.segments.iter().enumerate() {
            let crate::PcbRouteSegment::Line(line) = segment else {
                unreachable!("curve-free routes contain only line segments");
            };
            let swept = line_stroke_profile(
                line.start(),
                line.end(),
                &route.width,
                &format!("{source} segment {index}"),
                decisions,
            )?;
            profile = Some(match profile {
                Some(existing) => decisions
                    .exact_curve(|| existing.boolean_region(&swept, hypercurve::BooleanOp::Union))
                    .map_err(|error| {
                        profile_error(&format!("{source} merge segment {index}"))(error)
                    })?,
                None => swept,
            });
        }
        return profile
            .ok_or_else(|| GeometryMaterializationError::InvalidRoute(source.to_owned()))
            .map(|profile| (profile, Vec::new()));
    }
    let has_arc = route
        .segments
        .iter()
        .any(|segment| matches!(segment, crate::PcbRouteSegment::CircularArc(_)));
    let has_bezier = route
        .segments
        .iter()
        .any(|segment| matches!(segment, crate::PcbRouteSegment::CubicBezier(_)));
    // Every segment contributes at least its endpoint. A slice of route
    // segments is necessarily short enough for one additional row count.
    let mut points = projection::table(
        route.segments.len() + 1,
        format_args!("{source} centerline"),
    )?;
    points.push(route.segments[0].start().clone());
    for (index, segment) in route.segments.iter().enumerate() {
        match segment {
            crate::PcbRouteSegment::Line(segment) => {
                projection::grow(
                    &mut points,
                    1,
                    format_args!("{source}[{index}] line endpoint"),
                )?;
                points.push(segment.end().clone());
            }
            crate::PcbRouteSegment::CircularArc(arc) => {
                let field = format!("{source}[{index}]");
                let [cx, cy] = projection::point(arc.center(), format_args!("{field}.center"))?;
                let radius = projection::scalar(arc.radius(), format_args!("{field}.radius"))?;
                let [sx, sy] = projection::point(arc.start(), format_args!("{field}.start"))?;
                let [ex, ey] = projection::point(arc.end(), format_args!("{field}.end"))?;
                let angle = |x: f64, y: f64, endpoint: &str| {
                    let (dx, dy) = (x - cx, y - cy);
                    if !dx.is_finite() || !dy.is_finite() || (dx == 0.0 && dy == 0.0) {
                        return Err(GeometryMaterializationError::RouteOutline(format!(
                            "{field}.{endpoint} radial vector cannot be resolved in binary64"
                        )));
                    }
                    Ok(dy.atan2(dx))
                };
                let start_angle = angle(sx, sy, "start")?;
                let end_angle = angle(ex, ey, "end")?;
                let mut sweep = if arc.direction() == hyperpath::ArcDirection::Ccw {
                    (end_angle - start_angle).rem_euclid(std::f64::consts::TAU)
                } else {
                    (start_angle - end_angle).rem_euclid(std::f64::consts::TAU)
                };
                let same_x = decisions
                    .compare_reals(&arc.start().x, &arc.end().x)
                    .ok_or(GeometryMaterializationError::Arithmetic)?
                    == Ordering::Equal;
                let same_y = decisions
                    .compare_reals(&arc.start().y, &arc.end().y)
                    .ok_or(GeometryMaterializationError::Arithmetic)?
                    == Ordering::Equal;
                if same_x && same_y {
                    sweep = std::f64::consts::TAU;
                }
                let chord_error = options.route_arc_chord_error.min(radius);
                let maximum_step = 2.0 * (1.0 - chord_error / radius).clamp(-1.0, 1.0).acos();
                if !maximum_step.is_finite()
                    || maximum_step <= 0.0
                    || !sweep.is_finite()
                    || sweep <= 0.0
                {
                    return Err(GeometryMaterializationError::RouteOutline(format!(
                        "{field} arc sweep or chord step cannot be resolved in binary64"
                    )));
                }
                let steps = (sweep / maximum_step).ceil().max(1.0) as usize;
                projection::grow(&mut points, steps, format_args!("{field} arc endpoints"))?;
                for step in 1..steps {
                    let fraction = step as f64 / steps as f64;
                    let angle = if arc.direction() == hyperpath::ArcDirection::Ccw {
                        start_angle + sweep * fraction
                    } else {
                        start_angle - sweep * fraction
                    };
                    points.push(Point2::new(
                        Real::try_from(cx + radius * angle.cos())
                            .map_err(|_| GeometryMaterializationError::Arithmetic)?,
                        Real::try_from(cy + radius * angle.sin())
                            .map_err(|_| GeometryMaterializationError::Arithmetic)?,
                    ));
                }
                points.push(arc.end().clone());
            }
            crate::PcbRouteSegment::CubicBezier(bezier) => {
                let field = format!("{source}[{index}]");
                let leaves = projection::project_cubic_bezier(
                    bezier,
                    options.route_bezier_chord_error,
                    &field,
                )?;
                projection::grow(
                    &mut points,
                    leaves.len(),
                    format_args!("{field} centerline"),
                )?;
                points.extend(leaves);
            }
        }
    }
    let profile = finite_stroked_polyline_profile(&points, &route.width, source, decisions)?;
    let mut projections = Vec::new();
    if has_arc {
        projections.push(MaterializationProjection::CircularRoutePolyline {
            source: source.to_owned(),
            chord_error: options.route_arc_chord_error.to_string(),
        });
    }
    if has_bezier {
        projections.push(MaterializationProjection::CubicBezierRoutePolyline {
            source: source.to_owned(),
            chord_error: options.route_bezier_chord_error.to_string(),
        });
    }
    Ok((profile, projections))
}

/// Stroke one projected centerline in binary64. Each side owns its two
/// tangent contacts. Sample only the eleven interior vertices of each
/// twelve-edge cap, measuring angle from the outward tangent so that
/// reversing a segment uses the same local frame at each physical end.
///
/// Cap miter lengths at four half-widths. Reject lost widths, collapsed
/// centerline edges and nonfinite lengths. Only a zero-length native
/// outline edge selects the rectangle and joint retry. That construction
/// has a different boundary and may require a Boolean per segment and joint.
/// Propagate undecided predicates and resource failures immediately.
fn finite_stroked_polyline_profile(
    points: &[Point2],
    width: &Real,
    source: &str,
    decisions: &MaterializationDecisions,
) -> Result<CurveRegion2, GeometryMaterializationError> {
    let mut projected =
        projection::table(points.len(), format_args!("{source} projected centerline"))?;
    for (index, point) in points.iter().enumerate() {
        projected.push(projection::point(
            point,
            format_args!("{source}.centerline[{index}]"),
        )?);
    }
    let points = projected;
    if points.len() < 2 {
        return Err(GeometryMaterializationError::InvalidRoute(
            source.to_owned(),
        ));
    }
    let half_width = projection::scalar(width, format_args!("{source}.width"))? / 2.0;
    if half_width <= 0.0 {
        return Err(GeometryMaterializationError::RouteOutline(format!(
            "{source} half-width vanished in binary64"
        )));
    }
    let direction = |a: [f64; 2], b: [f64; 2]| -> Result<[f64; 2], GeometryMaterializationError> {
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let length = dx.hypot(dy);
        if !length.is_finite() || length == 0.0 {
            return Err(GeometryMaterializationError::RouteOutline(format!(
                "{source} centerline segment has zero or nonfinite binary64 length"
            )));
        }
        Ok([dx / length, dy / length])
    };
    let mut directions = projection::table(points.len() - 1, format_args!("{source} directions"))?;
    for pair in points.windows(2) {
        directions.push(direction(pair[0], pair[1])?);
    }
    let offset = |index: usize, side: f64| -> [f64; 2] {
        let previous = directions[index.saturating_sub(1)];
        let next = directions[index.min(directions.len() - 1)];
        let previous_normal = [-previous[1] * side, previous[0] * side];
        let next_normal = [-next[1] * side, next[0] * side];
        if index == 0 || index == directions.len() {
            return [
                points[index][0] + previous_normal[0] * half_width,
                points[index][1] + previous_normal[1] * half_width,
            ];
        }
        let sum = [
            previous_normal[0] + next_normal[0],
            previous_normal[1] + next_normal[1],
        ];
        let sum_length = sum[0].hypot(sum[1]);
        let miter = if sum_length > 0.0 {
            [sum[0] / sum_length, sum[1] / sum_length]
        } else {
            next_normal
        };
        let denominator = (miter[0] * next_normal[0] + miter[1] * next_normal[1])
            .abs()
            .max(0.25);
        [
            points[index][0] + miter[0] * half_width / denominator,
            points[index][1] + miter[1] * half_width / denominator,
        ]
    };
    /// Each semicircle omits both contacts supplied by the sides.
    const CAP_STEPS: i32 = 12;
    let cap = |center: [f64; 2], [tx, ty]: [f64; 2]| {
        (1..CAP_STEPS).map(move |step| {
            let angle =
                f64::from(CAP_STEPS / 2 - step) * (std::f64::consts::PI / f64::from(CAP_STEPS));
            let (sin, cos) = angle.sin_cos();
            [
                center[0] + half_width * (tx * cos - ty * sin),
                center[1] + half_width * (ty * cos + tx * sin),
            ]
        })
    };
    let [tx, ty] = directions[0];
    // The existing [f64; 2] slice bounds the count arithmetic. Check
    // the larger inline Real rows before promoting any output coordinate.
    let count = 2 * (points.len() + CAP_STEPS as usize - 1);
    let mut outline = projection::table(count, format_args!("{source} outline"))?;
    for pair in (0..points.len())
        .map(|index| offset(index, 1.0))
        .chain(cap(
            points[points.len() - 1],
            directions[directions.len() - 1],
        ))
        .chain((0..points.len()).rev().map(|index| offset(index, -1.0)))
        .chain(cap(points[0], [-tx, -ty]))
    {
        let point = finite_profile_point(pair)?;
        outline.push([point.x, point.y]);
    }
    debug_assert_eq!(outline.len(), count);
    match admit_coordinates(&outline, decisions) {
        Err(CurveOperationError::Native(hypercurve::CurveError::ZeroLengthLine)) => {
            finite_swept_polyline_profile(&points, half_width, source, decisions)
        }
        result => result.map_err(profile_error(source)),
    }
}

/// Union one projected rectangle per segment and a regular 16-gon
/// per vertex. Rotate the same quadrant by swapping coordinates and
/// changing signs so the four axial contacts have no trigonometric
/// residual. Attribute admission and union failures to the segment or
/// joint being added. Discard the partial union on failure.
fn finite_swept_polyline_profile(
    points: &[[f64; 2]],
    half_width: f64,
    source: &str,
    decisions: &MaterializationDecisions,
) -> Result<CurveRegion2, GeometryMaterializationError> {
    let mut swept = None::<CurveRegion2>;
    let mut add_profile = |vertices: &[[Real; 2]],
                           part: &str,
                           index: usize|
     -> Result<(), GeometryMaterializationError> {
        let failure = |error| GeometryMaterializationError::Profile {
            feature: format!("{source} swept-polyline {part} {index}"),
            source: error,
        };
        let profile = admit_coordinates(vertices, decisions).map_err(failure)?;
        swept = Some(match swept.take() {
            Some(existing) => decisions
                .exact_curve(|| existing.boolean_region(&profile, hypercurve::BooleanOp::Union))
                .map_err(|error| failure(error.into()))?,
            None => profile,
        });
        Ok(())
    };

    // A single joint-sized table also holds every four-corner rectangle.
    let mut vertices = projection::table(16, format_args!("{source} swept vertices"))?;
    for (index, pair) in points.windows(2).enumerate() {
        let dx = pair[1][0] - pair[0][0];
        let dy = pair[1][1] - pair[0][1];
        let length = dx.hypot(dy);
        if !length.is_finite() || length == 0.0 {
            return Err(GeometryMaterializationError::InvalidRoute(
                source.to_owned(),
            ));
        }
        let normal = [-dy / length * half_width, dx / length * half_width];
        vertices.clear();
        for pair in [
            [pair[0][0] + normal[0], pair[0][1] + normal[1]],
            [pair[1][0] + normal[0], pair[1][1] + normal[1]],
            [pair[1][0] - normal[0], pair[1][1] - normal[1]],
            [pair[0][0] - normal[0], pair[0][1] - normal[1]],
        ] {
            let point = finite_profile_point(pair)?;
            vertices.push([point.x, point.y]);
        }
        add_profile(&vertices, "segment", index)?;
    }

    let quadrant: [[f64; 2]; 4] = std::array::from_fn(|step| {
        let (y, x) = (step as f64 * std::f64::consts::FRAC_PI_8).sin_cos();
        [x * half_width, y * half_width]
    });
    for (index, point) in points.iter().enumerate() {
        vertices.clear();
        let mut offsets = quadrant;
        for _ in 0..4 {
            for offset in &mut offsets {
                let [x, y] = *offset;
                let vertex = finite_profile_point([point[0] + x, point[1] + y])?;
                vertices.push([vertex.x, vertex.y]);
                *offset = [-y, x];
            }
        }
        add_profile(&vertices, "joint", index)?;
    }

    swept.ok_or_else(|| GeometryMaterializationError::InvalidRoute(source.to_owned()))
}

/// Adopt two finite binary64 values as coordinates of the projected model.
fn finite_profile_point(point: [f64; 2]) -> Result<Point2, GeometryMaterializationError> {
    Ok(Point2::new(
        Real::try_from(point[0]).map_err(|_| GeometryMaterializationError::Arithmetic)?,
        Real::try_from(point[1]).map_err(|_| GeometryMaterializationError::Arithmetic)?,
    ))
}

/// Attach the owning feature only on failure. Keep the kernel error
/// intact so callers can distinguish rejection from a retryable blocker.
fn profile_error<E: Into<CurveOperationError>>(
    feature: &str,
) -> impl FnOnce(E) -> GeometryMaterializationError + '_ {
    |error| GeometryMaterializationError::Profile {
        feature: feature.into(),
        source: error.into(),
    }
}

/// Attribute a polygon admission failure to a pad, artwork, zone or stroke.
fn polygon_profile(
    vertices: &[Point2],
    source: &str,
    decisions: &MaterializationDecisions,
) -> Result<CurveRegion2, GeometryMaterializationError> {
    admit_polygon(vertices, decisions).map_err(profile_error(source))
}

/// Build the straight-edge nonzero-winding ring and regularize it as
/// material. The contour constructor accepts one repeated closing vertex
/// and requires at least three remaining vertices. Consecutive duplicates
/// can fail before region admission. Keep that native error distinct from
/// an exact construction failure and observe the region's certainty.
/// A refused coordinate buffer reports a storage error. This reservation
/// does not bound allocations during contour construction or regularization.
fn admit_polygon(
    vertices: &[Point2],
    decisions: &MaterializationDecisions,
) -> Result<CurveRegion2, CurveOperationError> {
    let mut coordinates = Vec::new();
    coordinates
        .try_reserve_exact(vertices.len())
        .map_err(hypercurve::CurveError::from)?;
    coordinates.extend(
        vertices
            .iter()
            .map(|point| [point.x.clone(), point.y.clone()]),
    );
    admit_coordinates(&coordinates, decisions)
}

/// Admit one complete ordered polygon without another point table.
/// The caller decides whether a zero-length edge permits a stroke retry.
/// Preserve storage and predicate failures separately from that case.
fn admit_coordinates(
    coordinates: &[[Real; 2]],
    decisions: &MaterializationDecisions,
) -> Result<CurveRegion2, CurveOperationError> {
    let contour = Contour2::from_real_ring(coordinates)?;
    let mut contours = Vec::new();
    contours
        .try_reserve_exact(1)
        .map_err(hypercurve::CurveError::from)?;
    contours.push(contour);
    decisions
        .exact_curve(|| CurveRegion2::try_from_native_material_contours(contours))
        .map_err(CurveOperationError::Exact)
}

/// Copy both coordinates into the curve kernel without a floating conversion.
fn curve_point(point: &Point2) -> CurvePoint2 {
    CurvePoint2::new(point.x.clone(), point.y.clone())
}

/// Group copper by physical conductor in key order. Keep the source count
/// and a blocker when a signed aggregate cannot be constructed.
fn union_layer_images(
    features: &[MaterializedCopperFeature],
    decisions: &MaterializationDecisions,
) -> Vec<LayerImage> {
    let mut images = BTreeMap::<TraceLayer, Vec<CurveRegion2>>::new();
    for feature in features {
        images
            .entry(feature.layer)
            .or_default()
            .push(feature.profile.clone());
    }
    images
        .into_iter()
        .map(|(layer, profiles)| {
            let source_feature_count = profiles.len();
            let (copper, blocker) = match exact_compound_composition(&profiles, &[], decisions) {
                Ok(profile) => (Some(profile), None),
                Err(error) => (None, Some(LayerImageError::Composition(Box::new(error)))),
            };
            LayerImage {
                layer,
                copper,
                source_feature_count,
                blocker,
            }
        })
        .collect()
}

/// Group by side and process, retaining blocked images for downstream diagnostics.
fn union_process_images(
    features: &[MaterializedProcessFeature],
    decisions: &MaterializationDecisions,
) -> Vec<ProcessLayerImage> {
    let mut images = BTreeMap::<ProcessLayerRole, Vec<CurveRegion2>>::new();
    for feature in features {
        images
            .entry(feature.role)
            .or_default()
            .push(feature.profile.clone());
    }
    images
        .into_iter()
        .map(|(role, profiles)| {
            let source_feature_count = profiles.len();
            let (image, blocker) = match exact_compound_composition(&profiles, &[], decisions) {
                Ok(profile) => (Some(profile), None),
                Err(error) => (None, Some(LayerImageError::Composition(Box::new(error)))),
            };
            ProcessLayerImage {
                role,
                image,
                source_feature_count,
                blocker,
            }
        })
        .collect()
}

/// Transfer each profile’s boundary paths and loop roles, reversing material
/// and hole roles for negative inputs. Require matching counts, then ask
/// Hypercurve to assemble the signed loops under the selected policy.
/// Select positive total depth. A single negative does not cancel two
/// overlapping positives. Empty inputs give an empty region. A failed
/// table reservation returns a native storage error before publication.
fn exact_compound_composition(
    positive: &[CurveRegion2],
    negative: &[CurveRegion2],
    decisions: &MaterializationDecisions,
) -> Result<CurveRegion2, CurveOperationError> {
    let mut paths = Vec::new();
    let mut roles = Vec::new();
    let mut rules = Vec::new();
    for (region, invert_roles) in positive
        .iter()
        .map(|profile| (profile, false))
        .chain(negative.iter().map(|profile| (profile, true)))
    {
        let mut profile_paths = decisions.exact_curve(|| region.boundary_paths())?;
        let profile_roles = decisions.exact_curve(|| region.loop_roles())?;
        let count = profile_paths.len();
        if count != profile_roles.len() {
            return Err(hypercurve::CurveError::Topology(
                "exact aggregate path/role counts differ".into(),
            )
            .into());
        }
        paths
            .try_reserve(count)
            .map_err(hypercurve::CurveError::from)?;
        roles
            .try_reserve(count)
            .map_err(hypercurve::CurveError::from)?;
        rules
            .try_reserve(count)
            .map_err(hypercurve::CurveError::from)?;
        let profile_roles = profile_roles.into_iter().map(|role| {
            if invert_roles {
                match role {
                    CurveRegionLoopRole::Material => CurveRegionLoopRole::Hole,
                    CurveRegionLoopRole::Hole => CurveRegionLoopRole::Material,
                }
            } else {
                role
            }
        });
        // Normalized loops are simple, so every per-loop fill rule selects
        // the same interior; the composed winding comes from the roles.
        paths.append(&mut profile_paths);
        roles.extend(profile_roles);
        rules.extend(std::iter::repeat_n(FillRule::NonZero, count));
    }
    decisions
        .exact_curve(|| {
            CurveRegion2::try_from_boundary_paths_with_loop_semantics(&paths, &roles, &rules)
        })
        .map_err(CurveOperationError::Exact)
}

/// Divide exactly by two and surface a scalar failure as board arithmetic failure.
fn half(value: &Real) -> Result<Real, GeometryMaterializationError> {
    (value.clone() / Real::from(2_u8)).map_err(|_| GeometryMaterializationError::Arithmetic)
}

/// Check placement, exact region composition, projection and the certainty consumed while
/// lowering PCB features.
#[cfg(test)]
pub(crate) mod tests {
    use super::{
        MaterializationContext, MaterializationDecisions, MaterializationOptions,
        exact_circle_profile, exact_compound_composition, half, line_stroke_profile, pad_profile,
        projection::project_cubic_bezier, thermal_spoke_mask, transform_drill,
        transform_pad_profile,
    };
    use crate::{
        BoardSide, CircuitInstanceId, DrillShape, LandPatternId, LandPatternPad, PadId, PadShape,
        PcbPlacement, Plating,
    };
    use csgrs::curve;
    use csgrs::{GeometryCertainty, GeometryContext};
    use hypercurve::{
        BooleanOp, Curve2, CurveFamily2, CurvePath2, CurveRegion2, LineSeg2, OffsetCap,
        OffsetCornerStyle2, Point2 as CurvePoint2,
    };
    use hyperlattice::Point2;
    use hyperpath::{CubicBezier, TraceLayer};
    use hyperreal::Real;

    /// A zero that strict policy cannot decide. Hyperreal proves the
    /// Pythagorean identity `sin(e)^2 + cos(e)^2 - 1 = 0`, which these tests
    /// once used for the purpose, so they use the sine addition identity,
    /// which lies outside its admitted normal form, as Hypermesh's tests do.
    pub(crate) fn terminally_unresolved_zero() -> Real {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        assert_eq!(
            (&sine * &sine + &cosine * &cosine - Real::one()).exact_rational_normal_form(),
            Some(hyperreal::Rational::zero())
        );
        let zero = (Real::e() + Real::one()).sin()
            - Real::e().sin() * Real::one().cos()
            - Real::e().cos() * Real::one().sin();
        assert!(matches!(
            hyperlimit::compare_reals(&zero, &Real::zero(), hyperlimit::PredicatePolicy::STRICT),
            hyperlimit::PredicateOutcome::Unknown { .. }
        ));
        zero
    }

    /// A zero width must leave a negative height visible through the error chain. Retry an
    /// undecided width under strict policy after translating, reflecting and rotating the
    /// qualified empty result, then check an independent certified area.
    #[test]
    fn rectangle_materialization_preserves_errors_and_consumed_certainty() {
        use csgrs::errors::ValidationError;
        use std::error::Error;
        let strict = MaterializationDecisions::new(&MaterializationContext::STRICT);
        let error = strict.rectangle(Real::zero(), -Real::one()).unwrap_err();
        assert!(matches!(
            error,
            super::GeometryMaterializationError::Construction(ValidationError::NegativeParameter {
                name: "height"
            })
        ));
        assert!(error.source().is_some());
        let zero = terminally_unresolved_zero();
        assert!(matches!(
            strict.rectangle(zero.clone(), Real::one()),
            Err(super::GeometryMaterializationError::Construction(
                ValidationError::PredicateUndecided { .. }
            ))
        ));
        let approximate = MaterializationDecisions::new(&MaterializationContext::APPROXIMATE_512);
        let qualified_empty = approximate.rectangle(zero.clone(), Real::one()).unwrap();
        let translated = approximate
            .translated(&qualified_empty, Real::from(2), Real::from(3))
            .unwrap();
        let reflected = approximate
            .scaled(&translated, -Real::one(), Real::one())
            .unwrap();
        let rotated = approximate.rotated(&reflected, Real::from(90)).unwrap();
        assert!(rotated.is_empty());
        assert_eq!(
            approximate.certainty(),
            GeometryCertainty::Approximate512Consumed
        );
        assert!(strict.rectangle(zero, Real::one()).is_err());
        let exact = strict.rectangle(Real::from(2), Real::from(3)).unwrap();
        assert_eq!(exact.filled_area().unwrap(), Some(Real::from(6)));
        assert_eq!(strict.certainty(), GeometryCertainty::Certified);
    }

    /// Under both policies, clipping four spokes to empty clearance yields a certified empty
    /// mask. Its union with a unit square must preserve the square’s bounds.
    #[test]
    fn thermal_spoke_bounds_preserve_empty_clearance() {
        for context in [
            MaterializationContext::STRICT,
            MaterializationContext::APPROXIMATE_512,
        ] {
            let decisions = MaterializationDecisions::new(&context);
            let mask = thermal_spoke_mask(
                &Point2::origin(),
                &Real::one(),
                4,
                &CurveRegion2::empty(),
                &decisions,
            )
            .unwrap();
            assert!(mask.is_empty());
            assert_eq!(decisions.certainty(), GeometryCertainty::Certified);
            let square = curve::square(Real::one(), GeometryContext::STRICT)
                .and_then(csgrs::GeometryOutcome::require_certified)
                .expect("valid planar fixture");
            let restored = decisions
                .exact_curve(|| mask.boolean_region(&square, BooleanOp::Union))
                .unwrap();
            assert_eq!(restored.bounds().unwrap(), square.bounds().unwrap());
        }
    }

    /// Make a plated, undrilled 6 by 12 pad with radius-two corners on layer zero. The local
    /// profile still needs translation to its declared x coordinate.
    fn rounded_pad(id: &str, center_x: i32) -> LandPatternPad {
        LandPatternPad {
            id: PadId::new(id).unwrap(),
            center: Point2::new(Real::from(center_x), Real::zero()),
            rotation_degrees: Real::zero(),
            copper_layers: vec![TraceLayer(0)],
            shape: PadShape::RoundedRectangle {
                width: Real::from(6),
                height: Real::from(12),
                corner_radius: Real::from(2),
            },
            drill: None,
            plating: Plating::Plated,
            solder_mask_margin: None,
            paste_margin: None,
        }
    }

    /// A straight cubic spanning both finite binary64 extremes needs just its endpoint even
    /// though direct subtraction of the endpoint coordinates overflows.
    #[test]
    fn cubic_projection_handles_finite_coordinates_whose_raw_chord_overflows() {
        let maximum = Real::try_from(f64::MAX).unwrap();
        let third = Real::try_from(f64::MAX / 3.0).unwrap();
        let curve = CubicBezier::new(
            Point2::new(-maximum.clone(), Real::zero()),
            Point2::new(-third.clone(), Real::zero()),
            Point2::new(third, Real::zero()),
            Point2::new(maximum, Real::zero()),
        );

        let projected = project_cubic_bezier(&curve, 1.0, "finite-overflow-chord")
            .expect("a collinear finite cubic needs no recursive refinement");
        assert_eq!(projected, vec![curve.end().clone()]);
    }

    /// A square corner is an exact rectangle, including through a second Boolean.
    #[test]
    fn zero_radius_land_preserves_rectangle() {
        let mut pad = rounded_pad("square-corners", 0);
        pad.shape = PadShape::RoundedRectangle {
            width: Real::from(6),
            height: Real::from(12),
            corner_radius: Real::zero(),
        };
        for context in [
            MaterializationContext::STRICT,
            MaterializationContext::APPROXIMATE_512,
        ] {
            let decisions = MaterializationDecisions::new(&context);
            let profile =
                pad_profile(&pad, &MaterializationOptions::default(), &decisions).unwrap();
            let reference = curve::translated(
                &curve::rectangle(Real::from(6), Real::from(12), GeometryContext::STRICT)
                    .and_then(csgrs::GeometryOutcome::require_certified)
                    .unwrap(),
                Real::from(-3),
                Real::from(-6),
                csgrs::GeometryContext::STRICT,
            )
            .and_then(csgrs::GeometryOutcome::require_certified)
            .unwrap();
            let difference = decisions
                .exact_curve(|| profile.boolean_region(&reference, hypercurve::BooleanOp::Xor))
                .unwrap();
            assert!(difference.is_empty());
            assert!(!profile.is_empty());
            assert_eq!(decisions.certainty(), GeometryCertainty::Certified);
        }
    }

    /// Find a circular arc or rational quadratic in the rounded boundary and consume the pad
    /// in a strict union with a copy displaced by one unit.
    #[test]
    fn rounded_pads_retain_exact_arcs_and_union_without_boolean_blockers() {
        let decisions = MaterializationDecisions::new(&MaterializationContext::STRICT);
        let first = pad_profile(
            &rounded_pad("1", 0),
            &MaterializationOptions::default(),
            &decisions,
        )
        .unwrap();
        let second_local = pad_profile(
            &rounded_pad("2", 1),
            &MaterializationOptions::default(),
            &decisions,
        )
        .unwrap();
        let second = curve::translated(
            &second_local,
            Real::one(),
            Real::zero(),
            csgrs::GeometryContext::STRICT,
        )
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap();
        let paths = decisions.exact_curve(|| first.boundary_paths()).unwrap();
        assert!(paths.iter().flat_map(|path| path.curves()).any(|curve| {
            matches!(
                curve.family(),
                CurveFamily2::CircularArc | CurveFamily2::RationalQuadraticBezier
            )
        }));
        let union: CurveRegion2 = decisions
            .exact_curve(|| first.boolean_region(&second, hypercurve::BooleanOp::Union))
            .expect("overlapping exact rounded pads must union");
        assert!(!union.is_empty());
    }

    /// Stroke a translated segment of length 1/10 at width 1/2. Require a certified capsule
    /// and empty symmetric difference against the general round-cap construction.
    #[test]
    fn short_translated_line_stroke_remains_strictly_certified() {
        let decisions = MaterializationDecisions::new(&MaterializationContext::STRICT);
        let start_x = (Real::from(2509) / Real::from(20)).unwrap();
        let end_x = (Real::from(2511) / Real::from(20)).unwrap();
        let y = (Real::from(1957) / Real::from(20)).unwrap();
        let width = (Real::one() / Real::from(2)).unwrap();
        let profile = line_stroke_profile(
            &Point2::new(start_x.clone(), y.clone()),
            &Point2::new(end_x.clone(), y.clone()),
            &width,
            "short-rational-route",
            &decisions,
        )
        .expect("an exact capsule fast path should not require a terminal ordering decision");
        assert!(!profile.is_empty());
        assert_eq!(decisions.certainty(), GeometryCertainty::Certified);

        let path = CurvePath2::try_new(vec![
            Curve2::try_from(
                LineSeg2::try_new(
                    CurvePoint2::new(start_x, y.clone()),
                    CurvePoint2::new(end_x, y),
                )
                .unwrap(),
            )
            .unwrap(),
        ])
        .unwrap();
        let generic = hypercurve::provisional(|| {
            CurveRegion2::stroke_path(
                &path,
                half(&width).unwrap(),
                &OffsetCornerStyle2::Round,
                OffsetCap::Round,
            )
        })
        .into_unverified()
        .unwrap();
        let difference =
            hypercurve::provisional(|| profile.boolean_region(&generic, BooleanOp::Xor))
                .into_unverified()
                .unwrap();
        assert!(difference.is_empty());
    }

    /// An unresolved zero separates equal obround dimensions symbolically. Strict ordering
    /// must decline and the successful 512-bit decision must qualify the resulting pad.
    #[test]
    fn approximate_materialization_marks_consumed_terminal_pad_ordering() {
        let mut pad = rounded_pad("terminal", 0);
        let unresolved_zero = terminally_unresolved_zero();
        pad.shape = PadShape::Obround {
            width: Real::from(6),
            height: Real::from(6) + unresolved_zero,
        };

        let strict = MaterializationDecisions::new(&MaterializationContext::STRICT);
        assert!(pad_profile(&pad, &MaterializationOptions::default(), &strict).is_err());
        assert_eq!(strict.certainty(), GeometryCertainty::Certified);

        let approximate = MaterializationDecisions::new(&MaterializationContext::APPROXIMATE_512);
        let profile = pad_profile(&pad, &MaterializationOptions::default(), &approximate)
            .expect("the authorized 512-bit terminal should decide equal obround dimensions");
        assert!(!profile.is_empty());
        assert_eq!(
            approximate.certainty(),
            GeometryCertainty::Approximate512Consumed
        );
    }

    /// Probe material and cut points on overlapping rounded pads. A repeated negative loop
    /// must still remove material where an extra positive strip crosses the cut.
    #[test]
    fn exact_compound_regions_replay_positive_and_negative_curve_loops() {
        let decisions = MaterializationDecisions::new(&MaterializationContext::STRICT);
        let first = pad_profile(
            &rounded_pad("1", 0),
            &MaterializationOptions::default(),
            &decisions,
        )
        .unwrap();
        let second = pad_profile(
            &rounded_pad("2", 4),
            &MaterializationOptions::default(),
            &decisions,
        )
        .unwrap();
        let second = curve::translated(
            &second,
            Real::from(4),
            Real::zero(),
            csgrs::GeometryContext::STRICT,
        )
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap();

        let difference = exact_compound_composition(
            std::slice::from_ref(&first),
            std::slice::from_ref(&second),
            &decisions,
        )
        .expect("exact signed difference must retain both curve-loop operands");
        assert_eq!(
            curve::classify_xy(
                &difference,
                Real::from(-2),
                Real::zero(),
                csgrs::GeometryContext::STRICT
            )
            .unwrap()
            .value,
            curve::RegionPointLocation::Inside
        );
        assert_eq!(
            curve::classify_xy(
                &difference,
                Real::from(2),
                Real::zero(),
                csgrs::GeometryContext::STRICT
            )
            .unwrap()
            .value,
            curve::RegionPointLocation::Outside
        );

        let union = exact_compound_composition(&[first.clone(), second.clone()], &[], &decisions)
            .expect("exact signed union must retain both curve-loop operands");
        assert_eq!(
            curve::classify_xy(
                &union,
                Real::from(5),
                Real::zero(),
                csgrs::GeometryContext::STRICT
            )
            .unwrap()
            .value,
            curve::RegionPointLocation::Inside
        );

        let hard_cut = exact_compound_composition(
            &[
                first,
                curve::rectangle(Real::from(6), Real::one(), GeometryContext::STRICT)
                    .and_then(csgrs::GeometryOutcome::require_certified)
                    .expect("valid planar fixture"),
            ],
            &[second.clone(), second],
            &decisions,
        )
        .expect("a dominant exact cut must survive overlapping positive operands");
        let half = (Real::one() / Real::from(2_u8)).unwrap();
        assert_eq!(
            curve::classify_xy(
                &hard_cut,
                Real::from(2),
                half,
                csgrs::GeometryContext::STRICT
            )
            .unwrap()
            .value,
            curve::RegionPointLocation::Outside
        );
    }

    /// Recover two separate hole-free profiles from a translated circle and a disjoint
    /// rectangle.
    #[test]
    fn disjoint_additive_compound_does_not_invent_coincident_holes() {
        let decisions = MaterializationDecisions::new(&MaterializationContext::STRICT);
        let circle = curve::translated(
            &exact_circle_profile(&Real::from(3), "disjoint-circle", &decisions).unwrap(),
            Real::from(15),
            Real::from(3),
            csgrs::GeometryContext::STRICT,
        )
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap();
        let rectangle = curve::translated(
            &curve::rectangle(Real::from(26), Real::from(6), GeometryContext::STRICT)
                .and_then(csgrs::GeometryOutcome::require_certified)
                .expect("valid planar fixture"),
            Real::from(15),
            Real::from(15),
            csgrs::GeometryContext::STRICT,
        )
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap();
        let union = exact_compound_composition(&[circle, rectangle], &[], &decisions).unwrap();
        let profiles = curve::finite_profiles(&union, decisions.geometry_context())
            .and_then(csgrs::GeometryOutcome::require_certified)
            .unwrap();
        assert_eq!(profiles.len(), 2);
        assert!(profiles.iter().all(|profile| profile.holes().is_empty()));
    }

    /// A via land of radius 3/2 overlapping a unit-width trace must form one hole-free
    /// profile with material at the selected point on the land.
    #[test]
    fn overlapping_additive_union_does_not_reclassify_material_as_a_hole() {
        let decisions = MaterializationDecisions::new(&MaterializationContext::STRICT);
        let trace = curve::translated(
            &curve::rectangle(Real::from(20), Real::one(), GeometryContext::STRICT)
                .and_then(csgrs::GeometryOutcome::require_certified)
                .expect("valid planar fixture"),
            Real::from(15),
            Real::from(3),
            csgrs::GeometryContext::STRICT,
        )
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap();
        let radius = (Real::from(3) / Real::from(2)).unwrap();
        let via_land = curve::translated(
            &exact_circle_profile(&radius, "via-land", &decisions).unwrap(),
            Real::from(15),
            Real::from(3),
            csgrs::GeometryContext::STRICT,
        )
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap();

        let union = exact_compound_composition(&[trace, via_land], &[], &decisions).unwrap();
        let profiles = curve::finite_profiles(&union, decisions.geometry_context())
            .and_then(csgrs::GeometryOutcome::require_certified)
            .unwrap();
        assert_eq!(profiles.len(), 1);
        assert!(profiles[0].holes().is_empty());
        assert_eq!(
            curve::classify_xy(
                &union,
                Real::from(15),
                Real::from(4),
                csgrs::GeometryContext::STRICT
            )
            .unwrap()
            .value,
            curve::RegionPointLocation::Inside
        );
    }

    /// Under both policies, compare a ring, island, bridge, duplicate ring and empty operand
    /// with sequential union by symmetric difference and membership. Include the certified
    /// empty aggregate.
    #[test]
    fn additive_composition_preserves_holes_islands_and_duplicate_profiles() {
        for context in [
            MaterializationContext::STRICT,
            MaterializationContext::APPROXIMATE_512,
        ] {
            let decisions = MaterializationDecisions::new(&context);
            let square = |half: i32| {
                curve::translated(
                    &curve::rectangle(
                        Real::from(2 * half),
                        Real::from(2 * half),
                        GeometryContext::STRICT,
                    )
                    .and_then(csgrs::GeometryOutcome::require_certified)
                    .expect("valid planar fixture"),
                    Real::from(-half),
                    Real::from(-half),
                    csgrs::GeometryContext::STRICT,
                )
                .and_then(csgrs::GeometryOutcome::require_certified)
                .unwrap()
            };
            let exterior = square(6);
            let cut = square(4);
            let ring = decisions
                .exact_curve(|| exterior.boolean_region(&cut, BooleanOp::Difference))
                .unwrap();
            let island = square(1);
            let bridge = curve::translated(
                &curve::rectangle(Real::from(2), Real::from(4), GeometryContext::STRICT)
                    .and_then(csgrs::GeometryOutcome::require_certified)
                    .expect("valid planar fixture"),
                Real::from(3),
                Real::from(-2),
                csgrs::GeometryContext::STRICT,
            )
            .and_then(csgrs::GeometryOutcome::require_certified)
            .unwrap();
            let operands = [ring.clone(), island, bridge, ring, CurveRegion2::empty()];
            let aggregate = exact_compound_composition(&operands, &[], &decisions).unwrap();
            let sequential = operands
                .iter()
                .try_fold(CurveRegion2::empty(), |region, operand| {
                    decisions.exact_curve(|| region.boolean_region(operand, BooleanOp::Union))
                })
                .unwrap();
            assert!(
                decisions
                    .exact_curve(|| aggregate.boolean_region(&sequential, BooleanOp::Xor))
                    .unwrap()
                    .is_empty()
            );
            for (x, y, inside) in [
                (0, 0, true),
                (2, 0, false),
                (4, 0, true),
                (5, 5, true),
                (7, 0, false),
            ] {
                assert_eq!(
                    curve::classify_xy(
                        &aggregate,
                        Real::from(x),
                        Real::from(y),
                        csgrs::GeometryContext::STRICT
                    )
                    .unwrap()
                    .value,
                    if inside {
                        curve::RegionPointLocation::Inside
                    } else {
                        curve::RegionPointLocation::Outside
                    }
                );
            }
            assert!(
                exact_compound_composition(&[], &[], &decisions)
                    .unwrap()
                    .is_empty()
            );
            assert_eq!(decisions.certainty(), GeometryCertainty::Certified);
        }
    }

    /// With identity board placement, a pad-local quarter turn precedes translation to (10,
    /// 10). Check the projected rectangle bounds and both exact slot endpoints.
    #[test]
    fn pad_local_rotation_precedes_translation_and_board_placement() {
        let decisions = MaterializationDecisions::new(&MaterializationContext::STRICT);
        let pad = LandPatternPad {
            id: PadId::new("1").unwrap(),
            center: Point2::new(Real::from(10), Real::from(10)),
            rotation_degrees: Real::from(90),
            copper_layers: vec![TraceLayer(0)],
            shape: PadShape::Rectangle {
                width: Real::from(4),
                height: Real::from(2),
            },
            drill: Some(DrillShape::Slot {
                start: Point2::new(Real::zero(), Real::from(-2)),
                end: Point2::new(Real::zero(), Real::from(2)),
                width: Real::one(),
            }),
            plating: Plating::Plated,
            solder_mask_margin: None,
            paste_margin: None,
        };
        let placement = PcbPlacement {
            instance: CircuitInstanceId::new("U1").unwrap(),
            land_pattern: LandPatternId::new("rotated").unwrap(),
            position: Point2::origin(),
            rotation_degrees: Real::zero(),
            side: BoardSide::Front,
        };

        let profile = transform_pad_profile(
            pad_profile(&pad, &MaterializationOptions::default(), &decisions).unwrap(),
            &pad,
            &placement,
            &decisions,
        )
        .unwrap();
        let profiles = curve::finite_profiles(&profile, decisions.geometry_context())
            .and_then(csgrs::GeometryOutcome::require_certified)
            .unwrap();
        let points = profiles[0].material().points();
        let bounds = points.iter().fold(
            [
                f64::INFINITY,
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::NEG_INFINITY,
            ],
            |[min_x, min_y, max_x, max_y], [x, y]| {
                [min_x.min(*x), min_y.min(*y), max_x.max(*x), max_y.max(*y)]
            },
        );
        assert_eq!(bounds, [9.0, 8.0, 11.0, 12.0]);

        let drill = transform_drill(
            &pad,
            pad.drill.as_ref().expect("fixture has a slot"),
            &placement,
        );
        let DrillShape::Slot { start, end, .. } = drill.shape else {
            panic!("rotated slot must remain a slot");
        };
        assert_eq!(start, Point2::new(Real::from(12), Real::from(10)));
        assert_eq!(end, Point2::new(Real::from(8), Real::from(10)));
    }

    /// Compare the full clipped stripe against a separately constructed rectangle.
    #[test]
    fn hatch_spans_the_zone_on_both_sides_of_its_center() {
        let points = [(0, 0), (8, 0), (8, 4), (0, 4)]
            .map(|(x, y)| Point2::new(Real::from(x), Real::from(y)));
        for context in [
            MaterializationContext::STRICT,
            MaterializationContext::APPROXIMATE_512,
        ] {
            let decisions = MaterializationDecisions::new(&context);
            let board = curve::rectangle(Real::from(8), Real::from(4), GeometryContext::STRICT)
                .and_then(csgrs::GeometryOutcome::require_certified)
                .unwrap();
            let expected = curve::translated(
                &curve::rectangle(Real::from(8), Real::from(2), GeometryContext::STRICT)
                    .and_then(csgrs::GeometryOutcome::require_certified)
                    .unwrap(),
                Real::zero(),
                Real::one(),
                csgrs::GeometryContext::STRICT,
            )
            .and_then(csgrs::GeometryOutcome::require_certified)
            .unwrap();
            let fill = super::hatch_zone(
                "stripe",
                &board,
                &points,
                &Real::from(2),
                &Real::from(2),
                &Real::zero(),
                &decisions,
            )
            .unwrap();
            assert!(
                fill.boolean_region(&expected, BooleanOp::Xor)
                    .unwrap()
                    .is_empty()
            );
            assert_eq!(decisions.certainty(), GeometryCertainty::Certified);
        }
    }

    /// A translated six-unit clearance box admits two full bars, each two units wide.
    #[test]
    fn thermal_spokes_are_centered_and_opposed() {
        let rectangle = |x: i32, y: i32, w: i32, h: i32| {
            curve::translated(
                &curve::rectangle(Real::from(w), Real::from(h), GeometryContext::STRICT)
                    .and_then(csgrs::GeometryOutcome::require_certified)
                    .unwrap(),
                Real::from(x),
                Real::from(y),
                csgrs::GeometryContext::STRICT,
            )
            .and_then(csgrs::GeometryOutcome::require_certified)
            .unwrap()
        };
        let clearance = rectangle(2, 4, 6, 6);
        let horizontal = rectangle(2, 6, 6, 2);
        let vertical = rectangle(4, 4, 2, 6);
        let cross = horizontal
            .boolean_region(&vertical, BooleanOp::Union)
            .unwrap();
        for context in [
            MaterializationContext::STRICT,
            MaterializationContext::APPROXIMATE_512,
        ] {
            let decisions = MaterializationDecisions::new(&context);
            for (count, expected) in [(4, &cross), (2, &horizontal)] {
                let mask = thermal_spoke_mask(
                    &Point2::new(Real::from(5), Real::from(7)),
                    &Real::from(2),
                    count,
                    &clearance,
                    &decisions,
                )
                .unwrap();
                assert!(
                    mask.boolean_region(expected, BooleanOp::Xor)
                        .unwrap()
                        .is_empty(),
                    "{count}"
                );
                assert_eq!(decisions.certainty(), GeometryCertainty::Certified);
            }
        }
    }

    /// A cubic may double back along its supporting line beyond both chord endpoints.
    #[test]
    fn cubic_projection_preserves_collinear_excursions() {
        let point = |x: i32| Point2::new(Real::from(x), Real::zero());
        let cubic = CubicBezier::new(point(0), point(12), point(-12), point(1));
        let projected = project_cubic_bezier(&cubic, 0.01, "overshoot").unwrap();
        assert_eq!(projected.last(), Some(cubic.end()));
        // At one quarter and three quarters the curve reaches beyond +3 and -2.
        assert!(projected.iter().any(|p| p.x.to_f64_lossy().unwrap() > 3.0));
        assert!(projected.iter().any(|p| p.x.to_f64_lossy().unwrap() < -2.0));
    }

    /// A vanishing binary64 angular step cannot justify a single chord for a quarter turn.
    #[test]
    fn arc_projection_refuses_an_unresolved_step() {
        let arc = hyperpath::ExplicitCircularArc::new(
            Point2::origin(),
            Real::from(5),
            Point2::new(Real::from(5), Real::zero()),
            Point2::new(Real::zero(), Real::from(5)),
            hyperpath::ArcDirection::Ccw,
            hyperlimit::PredicatePolicy::STRICT,
        )
        .unwrap();
        let route = crate::PcbRoute {
            id: crate::RouteId::new("quarter").unwrap(),
            net: crate::NetId::new("N").unwrap(),
            layer: TraceLayer(0),
            width: Real::one(),
            segments: vec![arc.into()],
        };
        let decisions = MaterializationDecisions::new(&MaterializationContext::STRICT);
        let options = MaterializationOptions {
            route_arc_chord_error: f64::MIN_POSITIVE,
            ..Default::default()
        };
        assert!(matches!(
            super::route_profile(&route, &options, &decisions),
            Err(super::GeometryMaterializationError::RouteOutline(_))
        ));
        assert!(
            super::route_profile(
                &route,
                &MaterializationOptions {
                    route_arc_chord_error: 0.2,
                    ..Default::default()
                },
                &decisions
            )
            .is_ok()
        );
    }

    /// Both endpoints are exact on the unit circle. Subtracting the
    /// rounded center from the rounded start loses the westward radius.
    #[test]
    fn arc_projection_rejects_a_vanished_radius_vector() {
        let x = Real::from(1_i64 << 60);
        let arc = hyperpath::ExplicitCircularArc::new(
            Point2::new(x.clone(), Real::zero()),
            Real::one(),
            Point2::new(&x - &Real::one(), Real::zero()),
            Point2::new(x, Real::one()),
            hyperpath::ArcDirection::Cw,
            hyperlimit::PredicatePolicy::STRICT,
        )
        .unwrap();
        let route = crate::PcbRoute {
            id: crate::RouteId::new("west").unwrap(),
            net: crate::NetId::new("N").unwrap(),
            layer: TraceLayer(0),
            width: Real::one(),
            segments: vec![arc.into()],
        };
        let decisions = MaterializationDecisions::new(&MaterializationContext::STRICT);
        assert!(matches!(
            super::route_profile(&route, &MaterializationOptions::default(), &decisions),
            Err(super::GeometryMaterializationError::RouteOutline(message)) if message.contains("west[0].start")
        ));
    }

    /// Three spokes have no west ray. The opposite of the east ray must remain clear.
    #[test]
    fn odd_spoke_counts_have_no_opposite_ray() {
        let decisions = MaterializationDecisions::new(&MaterializationContext::STRICT);
        let clearance = curve::translated(
            &curve::square(Real::from(10), GeometryContext::STRICT)
                .and_then(csgrs::GeometryOutcome::require_certified)
                .unwrap(),
            Real::from(-5),
            Real::from(-5),
            csgrs::GeometryContext::STRICT,
        )
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap();
        let mask =
            thermal_spoke_mask(&Point2::origin(), &Real::one(), 3, &clearance, &decisions).unwrap();
        for (x, y, inside) in [
            (4, 0, true),
            (-4, 0, false),
            (-2, 3, true),
            (-2, -3, true),
            (2, 3, false),
            (2, -3, false),
        ] {
            assert_eq!(
                curve::classify_xy(
                    &mask,
                    Real::from(x),
                    Real::from(y),
                    csgrs::GeometryContext::STRICT
                )
                .unwrap()
                .value,
                if inside {
                    curve::RegionPointLocation::Inside
                } else {
                    curve::RegionPointLocation::Outside
                }
            );
        }
        assert_eq!(decisions.certainty(), GeometryCertainty::Certified);
    }

    /// At t = 1/2 this cubic reaches 3/4 of its control height.
    /// Squaring the scale in binary64 loses the entire cross product.
    #[test]
    fn projected_cubic_keeps_tiny_bends() {
        let edge = 2.0_f64.powi(-600);
        let small = Real::try_from(edge).unwrap();
        for offset in [0.0, edge / 4.0] {
            let curve = CubicBezier::new(
                Point2::origin(),
                Point2::new(Real::try_from(offset).unwrap(), small.clone()),
                Point2::new(Real::try_from(edge - offset).unwrap(), small.clone()),
                Point2::new(small.clone(), Real::zero()),
            );
            let result = project_cubic_bezier(&curve, edge / 8.0, "tiny").unwrap();
            assert!(result.contains(&Point2::new(
                Real::try_from(edge / 2.0).unwrap(),
                Real::try_from(0.75 * edge).unwrap()
            )));
            assert_eq!(result.last(), Some(curve.end()));
        }
    }

    /// Scaling both axes by a huge constant x must not hide a y excursion
    /// on a closed cubic. The midpoint is three times the requested error.
    #[test]
    fn projected_cubic_checks_a_collapsed_chord_across_scales() {
        let height = 2.0_f64.powi(-200);
        let p = |y| {
            Point2::new(
                Real::try_from(2.0_f64.powi(1000)).unwrap(),
                Real::try_from(y).unwrap(),
            )
        };
        let curve = CubicBezier::new(p(0.0), p(height), p(height), p(0.0));
        let result = project_cubic_bezier(&curve, height / 4.0, "translated").unwrap();
        assert_eq!(result, vec![p(height * 0.75), p(0.0)]);
    }

    /// A warmed approximate zero does not establish the finite coordinate.
    #[test]
    fn projected_cubic_refuses_uncertainty() {
        let x = terminally_unresolved_zero();
        let _ = x.to_f64_lossy();
        let curve = CubicBezier::new(
            Point2::origin(),
            Point2::new(x, Real::one()),
            Point2::new(Real::one(), Real::one()),
            Point2::new(Real::one(), Real::zero()),
        );
        let error = project_cubic_bezier(&curve, 0.125, "uncertain").unwrap_err();
        assert_eq!(
            error,
            super::GeometryMaterializationError::Projection {
                field: "uncertain.control0.x".into(),
                source: hyperreal::Problem::UnknownZero
            }
        );
        assert_eq!(
            std::error::Error::source(&error)
                .unwrap()
                .downcast_ref::<hyperreal::Problem>(),
            Some(&hyperreal::Problem::UnknownZero)
        );
    }

    /// Width is positive in the source and rounds to a nonzero binary64.
    /// Halving the rounded width must not create a zero-width outline.
    #[test]
    fn projected_cubic_checks_half_width_before_outlining() {
        let points = [Point2::origin(), Point2::new(Real::one(), Real::zero())];
        let width = "5e-324".parse().unwrap();
        let decisions = MaterializationDecisions::new(&MaterializationContext::STRICT);
        let result = super::finite_stroked_polyline_profile(&points, &width, "thin", &decisions);
        assert!(matches!(
            result,
            Err(super::GeometryMaterializationError::RouteOutline(message))
                if message.contains("thin") && message.contains("half-width")
        ));
    }

    /// Collect the sole loop of a two-unit-wide projected trace. Require
    /// certified topology on the adopted polygon under both policies.
    fn stroke_vertices(points: &[Point2], context: MaterializationContext) -> Vec<CurvePoint2> {
        let decisions = MaterializationDecisions::new(&context);
        let region =
            super::finite_stroked_polyline_profile(points, &Real::from(2), "trace", &decisions)
                .unwrap();
        let paths = region.boundary_paths().unwrap();
        assert_eq!(paths.len(), 1);
        assert_eq!(decisions.certainty(), GeometryCertainty::Certified);
        paths[0]
            .curves()
            .iter()
            .map(|curve| curve.start().coordinates().unwrap().clone())
            .collect()
    }

    /// Two sides and two twelve-edge caps are independent of translation,
    /// traversal and orientation. Reversal must preserve every vertex.
    #[test]
    fn stroke_caps_have_one_vertex_per_seam() {
        let p = |x: i32, y: i32| Point2::new(x.into(), y.into());
        for context in [
            MaterializationContext::STRICT,
            MaterializationContext::APPROXIMATE_512,
        ] {
            for (a, b) in [
                (p(0, 0), p(4, 0)),
                (p(10, 10), p(14, 10)),
                (p(0, 0), p(0, 4)),
                (p(0, 0), p(3, 4)),
            ] {
                let points = [a, b];
                let forward = stroke_vertices(&points, context);
                let mut reversed = points.clone();
                reversed.reverse();
                let backward = stroke_vertices(&reversed, context);
                assert_eq!(forward.len(), 26, "{points:?}");
                assert_eq!(backward.len(), 26, "{points:?}");
                assert!(forward.iter().all(|v| backward.contains(v)));
            }
        }
    }

    /// Both axial tips and all four tangent contacts have exact integer
    /// coordinates. No nearly coincident trig sample can replace them.
    #[test]
    fn stroke_caps_hit_the_axis() {
        let p = |x: i32, y: i32| Point2::new(x.into(), y.into());
        let vertices = stroke_vertices(&[p(0, 0), p(4, 0)], MaterializationContext::STRICT);
        for point in [p(-1, 0), p(5, 0), p(0, 1), p(0, -1), p(4, 1), p(4, -1)] {
            assert!(vertices.contains(&super::curve_point(&point)), "{point:?}");
        }
    }

    /// A projected rectangle and two sixteen-sided joints leave two
    /// exposed half-polygons and two sides. The tangent contacts coincide.
    #[test]
    fn stroke_caps_fallback_has_no_slivers() {
        let decisions = MaterializationDecisions::new(&MaterializationContext::STRICT);
        let region = super::finite_swept_polyline_profile(
            &[[0.0, 0.0], [4.0, 0.0]],
            1.0,
            "trace",
            &decisions,
        )
        .unwrap();
        let paths = region.boundary_paths().unwrap();
        assert_eq!(paths.len(), 1);
        assert_eq!(paths[0].curves().len(), 18);
    }

    /// Walk the actual error chain to the original kernel diagnosis.
    fn profile_cause<T: std::error::Error + 'static>(
        failure: &super::GeometryMaterializationError,
    ) -> &T {
        let mut link = std::error::Error::source(failure);
        while let Some(error) = link {
            if let Some(cause) = error.downcast_ref::<T>() {
                return cause;
            }
            link = error.source();
        }
        panic!("missing {} in {failure:?}", std::any::type_name::<T>());
    }

    /// A repeated interior point is a zero-length edge, not a repeated
    /// closing vertex. The latter remains admissible on the next attempt.
    #[test]
    fn profile_diagnostic_preserves_native_line_failure() {
        let p = |x: i32, y: i32| Point2::new(x.into(), y.into());
        let decisions = MaterializationDecisions::new(&MaterializationContext::STRICT);
        let ring = [p(0, 0), p(3, 0), p(3, 0), p(0, 4)];
        let failure = super::polygon_profile(&ring, "land", &decisions).unwrap_err();
        assert!(failure.to_string().contains("land"));
        assert_eq!(
            profile_cause::<hypercurve::CurveError>(&failure),
            &hypercurve::CurveError::ZeroLengthLine
        );
        let closed = [p(0, 0), p(3, 0), p(0, 4), p(0, 0)];
        let triangle = super::polygon_profile(&closed, "land", &decisions).unwrap();
        assert_eq!(triangle.boundary_paths().unwrap()[0].curves().len(), 3);
    }

    /// A rejected quarter arc keeps the reason a disk could not be built.
    #[test]
    fn profile_diagnostic_preserves_native_arc_failure() {
        let decisions = MaterializationDecisions::new(&MaterializationContext::STRICT);
        let failure = exact_circle_profile(&Real::zero(), "drill", &decisions).unwrap_err();
        assert!(failure.to_string().contains("drill"));
        assert_eq!(
            profile_cause::<hypercurve::CurveError>(&failure),
            &hypercurve::CurveError::ZeroRadiusArc
        );
    }

    /// An exact contour can still lack the sign or ordering evidence
    /// required by region admission. Preserve the participating families.
    #[test]
    fn profile_diagnostic_preserves_construction_blockers() {
        use hypercurve::{CurveOperation2, ExactCurveError, UncertaintyReason};
        let p = |x: i32, y: i32| Point2::new(x.into(), y.into());
        let origin = Point2::new(terminally_unresolved_zero(), Real::zero());
        let decisions = MaterializationDecisions::new(&MaterializationContext::STRICT);
        for (ring, reason, other) in [
            (
                [p(0, 0), origin.clone(), p(4, 3), p(0, 3)],
                UncertaintyReason::RealSign,
                None,
            ),
            (
                [p(0, 0), p(4, 0), origin, p(0, 3)],
                UncertaintyReason::Ordering,
                Some(CurveFamily2::Line),
            ),
        ] {
            let error = super::polygon_profile(&ring, "zone:GND", &decisions).unwrap_err();
            assert!(error.to_string().contains("zone:GND"));
            let ExactCurveError::Blocked(blocker) = profile_cause::<ExactCurveError>(&error) else {
                panic!("unexpected rejection: {error:?}")
            };
            assert_eq!(blocker.operation(), CurveOperation2::Construction);
            assert_eq!(blocker.family(), Some(CurveFamily2::Line));
            assert_eq!(blocker.counterpart_family(), other);
            assert_eq!(blocker.reason(), reason);
        }
    }

    /// Preserve the kernel blocker while the enclosing work scope reports
    /// cancellation. The same rectangle needs no promotion or refinement
    /// after the token is replaced.
    #[test]
    fn profile_diagnostic_distinguishes_cancellation_and_retry() {
        use hypercurve::{
            CancellationToken, ExactCurveError, UncertaintyReason, WorkBudget, WorkKind,
        };
        let p = |x: i32, y: i32| Point2::new(x.into(), y.into());
        let ring = [p(0, 0), p(4, 0), p(4, 3), p(0, 3)];
        for context in [
            MaterializationContext::STRICT,
            MaterializationContext::APPROXIMATE_512,
        ] {
            let token = CancellationToken::new();
            token.cancel();
            let decisions = MaterializationDecisions::new(&context);
            let polygon = || super::polygon_profile(&ring, "zone:GND", &decisions);
            let mut failure = None;
            let attempt = hypercurve::evaluate_with_cancellable_budget(
                context.predicate_policy(),
                WorkBudget::UNLIMITED,
                &token,
                || {
                    failure = Some(polygon().unwrap_err());
                },
            );
            assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
            let error = failure.unwrap();
            let ExactCurveError::Blocked(blocker) = profile_cause::<ExactCurveError>(&error) else {
                panic!("expected a cancelled admission, got {error:?}");
            };
            assert_eq!(
                blocker.operation(),
                hypercurve::CurveOperation2::Construction
            );
            assert_eq!(blocker.reason(), UncertaintyReason::BudgetExhausted);
            let retry = hypercurve::evaluate_with_cancellable_budget(
                context.predicate_policy(),
                WorkBudget::ZERO,
                &CancellationToken::new(),
                polygon,
            );
            let region = retry.result.unwrap().certified().unwrap().unwrap();
            assert_eq!(region.boundary_paths().unwrap()[0].curves().len(), 4);
            assert_eq!(decisions.certainty(), GeometryCertainty::Certified);
        }
    }

    /// The inside miter at (4,0) and the final left contact both
    /// equal (3,1). A native zero-length edge still permits the swept
    /// retry. Both axial tips and the outer elbow remain on its boundary.
    #[test]
    fn profile_diagnostic_allows_a_collapsed_miter_retry() {
        let p = |x: i32, y: i32| Point2::new(x.into(), y.into());
        let points = [p(0, 0), p(4, 0), p(4, 1)];
        for context in [
            MaterializationContext::STRICT,
            MaterializationContext::APPROXIMATE_512,
        ] {
            let vertices = stroke_vertices(&points, context);
            for point in [p(-1, 0), p(4, 2), p(5, 0), p(5, 1)] {
                assert!(vertices.contains(&super::curve_point(&point)), "{point:?}");
            }
        }
    }

    /// Cancellation at region admission must leave the original feature on
    /// the failure. Retrying as rectangles would instead name segment zero.
    #[test]
    fn profile_diagnostic_stops_before_a_fallback_on_cancellation() {
        use hypercurve::{CancellationToken, ExactCurveError, WorkBudget, WorkKind};
        let context = MaterializationContext::STRICT;
        let decisions = MaterializationDecisions::new(&context);
        let points = [Point2::origin(), Point2::new(Real::from(4), Real::zero())];
        let token = CancellationToken::new();
        token.cancel();
        let mut failure = None;
        let outcome = hypercurve::evaluate_with_cancellable_budget(
            context.predicate_policy(),
            WorkBudget::UNLIMITED,
            &token,
            || {
                failure = Some(
                    super::finite_stroked_polyline_profile(
                        &points,
                        &Real::from(2),
                        "bend",
                        &decisions,
                    )
                    .unwrap_err(),
                );
            },
        );
        assert_eq!(outcome.result.unwrap_err().kind(), WorkKind::Cancellation);
        let Some(super::GeometryMaterializationError::Profile {
            feature,
            source: csgrs::errors::CurveOperationError::Exact(ExactCurveError::Blocked(blocker)),
        }) = failure
        else {
            panic!("expected the original stroke blocker, got {failure:?}");
        };
        assert_eq!(feature, "bend");
        assert_eq!(
            blocker.operation(),
            hypercurve::CurveOperation2::Construction
        );
        assert_eq!(
            blocker.reason(),
            hypercurve::UncertaintyReason::BudgetExhausted
        );
    }

    /// A collapsed slot fails at the primitive before any offset or cap.
    #[test]
    fn line_stroke_rejects_repeated_endpoints() {
        let point = Point2::new(Real::one(), Real::zero());
        let decisions = MaterializationDecisions::new(&MaterializationContext::STRICT);
        let error =
            line_stroke_profile(&point, &point, &Real::one(), "slot", &decisions).unwrap_err();
        assert!(error.to_string().contains("slot"));
        assert_eq!(
            profile_cause::<hypercurve::CurveError>(&error),
            &hypercurve::CurveError::ZeroLengthLine
        );
    }

    /// Zero and negative widths are invalid offset options for either policy.
    #[test]
    fn line_stroke_keeps_invalid_offset() {
        use hypercurve::{CurveError, CurveOperation2, ExactCurveError};
        let start = Point2::new(Real::zero(), Real::zero());
        let end = Point2::new(Real::from(4), Real::zero());
        for context in [
            MaterializationContext::STRICT,
            MaterializationContext::APPROXIMATE_512,
        ] {
            let decisions = MaterializationDecisions::new(&context);
            for width in [Real::zero(), -Real::one()] {
                let error =
                    line_stroke_profile(&start, &end, &width, "track", &decisions).unwrap_err();
                assert_eq!(
                    profile_cause::<ExactCurveError>(&error),
                    &ExactCurveError::Invalid {
                        operation: CurveOperation2::Offset,
                        family: Some(CurveFamily2::Line),
                        cause: CurveError::InvalidOffsetOptions
                    }
                );
                assert_eq!(
                    profile_cause::<CurveError>(&error),
                    &CurveError::InvalidOffsetOptions
                );
            }
        }
    }

    /// Strict policy cannot prove this width positive. Preserve the offset
    /// decision instead of trying to build circular ends of unknown radius.
    #[test]
    fn line_stroke_needs_positive_width_before_retry() {
        use hypercurve::{CurveOperation2, ExactCurveError, UncertaintyReason};
        let start = Point2::new(Real::zero(), Real::zero());
        let end = Point2::new(Real::from(4), Real::zero());
        let decisions = MaterializationDecisions::new(&MaterializationContext::STRICT);
        let width = terminally_unresolved_zero();
        let error = line_stroke_profile(&start, &end, &width, "track", &decisions).unwrap_err();
        let ExactCurveError::Blocked(blocker) = profile_cause::<ExactCurveError>(&error) else {
            panic!("{error:?}")
        };
        assert_eq!(blocker.operation(), CurveOperation2::Offset);
        assert_eq!(blocker.family(), Some(CurveFamily2::Line));
        assert_eq!(blocker.reason(), UncertaintyReason::RealSign);
        assert_eq!(decisions.certainty(), GeometryCertainty::Certified);
    }

    /// Early cancellation stops path admission. A fresh token admits the
    /// same stroke even on zero work budget. Both semicircles must survive.
    #[test]
    fn line_stroke_cancellation_and_retry() {
        use hypercurve::{
            CancellationToken, CurveOperation2, ExactCurveError, UncertaintyReason, WorkBudget,
            WorkKind,
        };
        let start = Point2::new(Real::zero(), Real::zero());
        let end = Point2::new(Real::from(4), Real::zero());
        for context in [
            MaterializationContext::STRICT,
            MaterializationContext::APPROXIMATE_512,
        ] {
            let decisions = MaterializationDecisions::new(&context);
            let token = CancellationToken::new();
            token.cancel();
            let width = Real::from(2);
            let stroke = || line_stroke_profile(&start, &end, &width, "track", &decisions);
            let mut failure = None;
            let attempt = hypercurve::evaluate_with_cancellable_budget(
                context.predicate_policy(),
                WorkBudget::UNLIMITED,
                &token,
                || {
                    failure = Some(stroke().unwrap_err());
                },
            );
            assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
            let error = failure.unwrap();
            let ExactCurveError::Blocked(blocker) = profile_cause::<ExactCurveError>(&error) else {
                panic!("{error:?}")
            };
            assert_eq!(blocker.operation(), CurveOperation2::Construction);
            assert_eq!(blocker.reason(), UncertaintyReason::BudgetExhausted);
            let retry = hypercurve::evaluate_with_cancellable_budget(
                context.predicate_policy(),
                WorkBudget::ZERO,
                &CancellationToken::new(),
                stroke,
            );
            let profile = retry.result.unwrap().certified().unwrap().unwrap();
            let paths = profile.boundary_paths().unwrap();
            assert_eq!(paths.len(), 1);
            let curves = paths[0].curves();
            assert_eq!(curves.len(), 6);
            for (curve, (x, y)) in
                curves
                    .iter()
                    .zip([(0, -1), (4, -1), (5, 0), (4, 1), (0, 1), (-1, 0)])
            {
                assert_eq!(
                    curve.start().coordinates().unwrap(),
                    &CurvePoint2::new(Real::from(x), Real::from(y))
                );
            }
            assert_eq!(decisions.certainty(), GeometryCertainty::Certified);
        }
    }

    /// Cancel after admitting a centerline. Replay its actual offset blocker
    /// outside the scope, where an accidental retry would succeed.
    #[test]
    fn line_stroke_never_retries_a_refused_offset() {
        use hypercurve::{
            CancellationToken, CurveOperation2, ExactCurveError, UncertaintyReason, WorkBudget,
            WorkKind,
        };
        let start = Point2::new(Real::zero(), Real::zero());
        let end = Point2::new(Real::from(4), Real::zero());
        let line = LineSeg2::try_new(super::curve_point(&start), super::curve_point(&end)).unwrap();
        let path = CurvePath2::try_new(vec![line.try_into().unwrap()]).unwrap();
        for context in [
            MaterializationContext::STRICT,
            MaterializationContext::APPROXIMATE_512,
        ] {
            let token = CancellationToken::new();
            token.cancel();
            let mut failure = None;
            let attempt = hypercurve::evaluate_with_cancellable_budget(
                context.predicate_policy(),
                WorkBudget::UNLIMITED,
                &token,
                || {
                    failure = Some(
                        CurveRegion2::stroke_path(
                            &path,
                            Real::one(),
                            &OffsetCornerStyle2::Round,
                            OffsetCap::Round,
                        )
                        .unwrap_err(),
                    );
                },
            );
            assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
            let ExactCurveError::Blocked(blocker) = failure.unwrap() else {
                panic!("expected an offset blocker")
            };
            assert_eq!(blocker.operation(), CurveOperation2::Offset);
            assert_eq!(blocker.reason(), UncertaintyReason::BudgetExhausted);
            let decisions = MaterializationDecisions::new(&context);
            let error = super::retry_line_stroke(
                &start,
                &end,
                &Real::from(2),
                Real::one(),
                "track",
                &decisions,
                blocker,
            )
            .unwrap_err();
            assert_eq!(
                profile_cause::<ExactCurveError>(&error),
                &ExactCurveError::Blocked(blocker)
            );
        }
    }

    /// Inject a genuine sign blocker into the retry decision for a
    /// positive-width segment. A cancelled capsule must retain both
    /// attempts. After cancellation, check both axial limits and the
    /// interior against the known unit radius.
    #[test]
    fn line_stroke_keeps_both_attempts() {
        use hypercurve::{CancellationToken, ExactCurveError, WorkBudget, WorkKind};
        let start = Point2::new(Real::zero(), Real::zero());
        let end = Point2::new(Real::from(4), Real::zero());
        let context = MaterializationContext::STRICT;
        let decisions = MaterializationDecisions::new(&context);
        let error = line_stroke_profile(
            &start,
            &end,
            &terminally_unresolved_zero(),
            "track",
            &decisions,
        )
        .unwrap_err();
        let ExactCurveError::Blocked(first) = *profile_cause::<ExactCurveError>(&error) else {
            panic!("{error:?}")
        };
        let retry = || {
            super::retry_line_stroke(
                &start,
                &end,
                &Real::from(2),
                Real::one(),
                "track",
                &decisions,
                first,
            )
        };
        let token = CancellationToken::new();
        token.cancel();
        let mut failure = None;
        let attempt = hypercurve::evaluate_with_cancellable_budget(
            context.predicate_policy(),
            WorkBudget::UNLIMITED,
            &token,
            || {
                failure = Some(retry().unwrap_err());
            },
        );
        assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
        let error = failure.unwrap();
        assert!(
            matches!(
                &error,
                super::GeometryMaterializationError::StrokeRetry { feature, blocker, .. }
                    if feature == "track" && blocker == &first
            ),
            "{error:?}"
        );
        let ExactCurveError::Blocked(second) = profile_cause::<ExactCurveError>(&error) else {
            panic!("{error:?}");
        };
        assert_eq!(
            second.reason(),
            hypercurve::UncertaintyReason::BudgetExhausted
        );
        assert_eq!(
            second.operation(),
            hypercurve::CurveOperation2::Construction
        );
        let capsule = retry().unwrap();
        use hypercurve::RegionPointLocation::{Boundary, Inside, Outside};
        for (x, expected) in [
            (-2, Outside),
            (-1, Boundary),
            (2, Inside),
            (5, Boundary),
            (6, Outside),
        ] {
            let point = CurvePoint2::new(Real::from(x), Real::zero()).into();
            assert_eq!(
                decisions
                    .exact_curve(|| capsule.classify_point(&point))
                    .unwrap(),
                expected
            );
        }
        assert_eq!(decisions.certainty(), GeometryCertainty::Certified);
    }

    /// Keep the whole-tool blocker when a cancelled difference cannot run.
    /// A fresh scope admits this axis-aligned cutter even on zero budget.
    #[test]
    fn drill_cut_cancellation() {
        use hypercurve::{CancellationToken, WorkBudget, WorkKind};
        for context in [
            MaterializationContext::STRICT,
            MaterializationContext::APPROXIMATE_512,
        ] {
            let decisions = MaterializationDecisions::new(&context);
            let board = decisions.rectangle(6.into(), 6.into()).unwrap();
            let drill = super::DrillHit {
                source: "via".into(),
                center: Point2::new(3.into(), 3.into()),
                shape: DrillShape::Round { diameter: 2.into() },
                plating: Plating::Plated,
            };
            let cutter = super::drill_profile(&drill, &decisions).unwrap();
            let cut = || super::subtract_drill_exact(&board, &drill, &cutter, &decisions);
            let token = CancellationToken::new();
            token.cancel();
            let mut failure = None;
            let denied = hypercurve::evaluate_with_cancellable_budget(
                context.predicate_policy(),
                WorkBudget::UNLIMITED,
                &token,
                || {
                    failure = Some(cut().unwrap_err());
                },
            );
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::Cancellation);
            let error = failure.unwrap();
            assert!(!error.allows_copper_replay());
            let super::DrillCutError::Whole(hypercurve::ExactCurveError::Blocked(blocker)) = &error
            else {
                panic!("{error:?}")
            };
            assert_eq!(blocker.operation(), hypercurve::CurveOperation2::Boolean);
            assert_eq!(
                blocker.reason(),
                hypercurve::UncertaintyReason::BudgetExhausted
            );
            // A denial during either phase of the secondary attempt must
            // also stop feature replay. Exercise both error carriers.
            let denied = hypercurve::ExactCurveError::Blocked(*blocker);
            assert!(
                !super::DrillCutError::SectorConstruction {
                    whole: *blocker,
                    source: denied.clone().into(),
                }
                .allows_copper_replay()
            );
            assert!(
                !super::DrillCutError::SectorDifference {
                    whole: *blocker,
                    index: 2,
                    source: denied,
                }
                .allows_copper_replay()
            );
            let thermal = super::drill_cut_error("zone:top", &drill, error);
            assert!(matches!(
                &thermal,
                super::GeometryMaterializationError::DrillCut { feature, drill, .. }
                    if feature == "zone:top" && drill == "via"
            ));
            assert!(matches!(
                profile_cause::<hypercurve::ExactCurveError>(&thermal),
                hypercurve::ExactCurveError::Blocked(b) if b.reason() == hypercurve::UncertaintyReason::BudgetExhausted
            ));
            let retry = hypercurve::evaluate_with_cancellable_budget(
                context.predicate_policy(),
                WorkBudget::ZERO,
                &CancellationToken::new(),
                cut,
            );
            let result = retry.result.unwrap().certified().unwrap().unwrap();
            assert_eq!(
                curve::classify_xy(&result, 3, 3, csgrs::GeometryContext::STRICT)
                    .unwrap()
                    .value,
                curve::RegionPointLocation::Outside
            );
            assert_eq!(
                curve::classify_xy(&result, 1, 3, csgrs::GeometryContext::STRICT)
                    .unwrap()
                    .value,
                curve::RegionPointLocation::Inside
            );
            assert_eq!(result.boundary_paths().unwrap().len(), 2);
            assert_eq!(decisions.certainty(), GeometryCertainty::Certified);
        }
    }

    /// A radial segment with coincident endpoints must preserve its
    /// native cause before any attempt to construct a quarter arc.
    #[test]
    fn drill_cut_sector_degeneracy() {
        let decisions = MaterializationDecisions::new(&MaterializationContext::STRICT);
        let center = Point2::new(3.into(), 3.into());
        let error =
            super::exact_round_drill_sectors(&center, &Real::zero(), &decisions).unwrap_err();
        assert_eq!(
            error,
            csgrs::errors::CurveOperationError::Native(hypercurve::CurveError::ZeroLengthLine)
        );
        assert!(matches!(
            std::error::Error::source(&error)
                .unwrap()
                .downcast_ref::<hypercurve::CurveError>(),
            Some(hypercurve::CurveError::ZeroLengthLine)
        ));
    }

    /// The diagonal partition runs north, west, south, east. Reuse the
    /// four sectors in order and require exactly the same filled difference
    /// as a complete circular cut under each predicate policy.
    #[test]
    fn drill_cut_sector_composition() {
        let center = Point2::new(3.into(), 3.into());
        for context in [
            MaterializationContext::STRICT,
            MaterializationContext::APPROXIMATE_512,
        ] {
            let decisions = MaterializationDecisions::new(&context);
            let sectors =
                super::exact_round_drill_sectors(&center, &Real::from(4), &decisions).unwrap();
            let board = decisions.rectangle(6.into(), 6.into()).unwrap();
            let mut assembled = board.clone();
            for (index, sector) in sectors.iter().enumerate() {
                for (ray, (x, y)) in [(3, 4), (2, 3), (3, 2), (4, 3)].into_iter().enumerate() {
                    assert_eq!(
                        curve::classify_xy(sector, x, y, csgrs::GeometryContext::STRICT)
                            .unwrap()
                            .value,
                        if index == ray {
                            curve::RegionPointLocation::Inside
                        } else {
                            curve::RegionPointLocation::Outside
                        }
                    );
                }
                assembled = decisions
                    .exact_curve(|| assembled.boolean_region(sector, BooleanOp::Difference))
                    .unwrap();
            }
            let disk = exact_circle_profile(&Real::from(2), "drill", &decisions).unwrap();
            let disk = decisions.translated(&disk, 3.into(), 3.into()).unwrap();
            let whole = decisions
                .exact_curve(|| board.boolean_region(&disk, BooleanOp::Difference))
                .unwrap();
            let xor = decisions
                .exact_curve(|| assembled.boolean_region(&whole, BooleanOp::Xor))
                .unwrap();
            assert!(xor.is_empty());
            assert_eq!(assembled.boundary_paths().unwrap().len(), 2);
            assert_eq!(decisions.certainty(), GeometryCertainty::Certified);
        }
    }

    /// Cancellation refuses the precheck and every required operation.
    /// The outer scope retains the cancellation kind even when the curve
    /// layer represents the denial as budget exhaustion.
    #[test]
    fn zone_operations_refuse_cancellation() {
        use hypercurve::{CancellationToken, ExactCurveError, WorkBudget, WorkKind};
        for context in [
            MaterializationContext::STRICT,
            MaterializationContext::APPROXIMATE_512,
        ] {
            let decisions = MaterializationDecisions::new(&context);
            let board = decisions.rectangle(6.into(), 6.into()).unwrap();
            let cutter = decisions.rectangle(2.into(), 3.into()).unwrap();
            let positive = std::slice::from_ref(&board);
            let negative = std::slice::from_ref(&cutter);
            let cancel = CancellationToken::new();
            cancel.cancel();
            let denied = hypercurve::evaluate_with_cancellable_budget(
                context.predicate_policy(),
                WorkBudget::UNLIMITED,
                &cancel,
                || {
                    let raw = decisions
                        .exact_curve(|| board.boolean_region(&cutter, BooleanOp::Intersection));
                    let failed = raw.as_ref().unwrap_err().clone();
                    assert_eq!(
                        super::profiles_may_intersect(&board, &cutter, &decisions),
                        Err(failed.clone())
                    );
                    let named =
                        super::profile_operation("zone:foil", "intersection", raw).unwrap_err();
                    assert_eq!(profile_cause::<ExactCurveError>(&named), &failed);
                    let offset = super::round_offset(
                        "zone:foil",
                        "clearance",
                        &board,
                        &Real::one(),
                        &decisions,
                    )
                    .unwrap_err();
                    let fill = super::profile_operation(
                        "zone:foil",
                        "fill",
                        exact_compound_composition(positive, negative, &decisions),
                    )
                    .unwrap_err();
                    for (error, label) in [(&offset, "clearance"), (&fill, "fill")] {
                        assert!(error.to_string().contains(&format!("zone:foil {label}")));
                        assert!(
                            matches!(profile_cause::<ExactCurveError>(error),ExactCurveError::Blocked(b) if b.reason()==hypercurve::UncertaintyReason::BudgetExhausted)
                        );
                    }
                },
            );
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::Cancellation);
            assert_eq!(
                super::profiles_may_intersect(&board, &cutter, &decisions),
                Ok(true)
            );
        }
    }

    /// Area is irrelevant when clearing all disconnected components.
    /// This rational quintic and its closing chord have no implemented area.
    #[test]
    fn zone_operations_require_area_only_for_a_threshold() {
        use crate::{
            CopperZone, CopperZoneConnection, CopperZoneFill, CopperZoneIslandPolicy, NetId, ZoneId,
        };
        let p = |x: i32, y: i32| CurvePoint2::new(x.into(), y.into());
        let arc = hypercurve::RationalBezier2::try_new(
            vec![p(0, 0), p(1, 2), p(2, 3), p(3, 3), p(4, 2), p(5, 0)],
            vec![1.into(), 1.into(), 1.into(), 1.into(), 1.into(), 3.into()],
        )
        .unwrap();
        let chord = LineSeg2::try_new(p(5, 0), p(0, 0)).unwrap();
        let path = CurvePath2::try_new(vec![
            Curve2::try_from(arc).unwrap(),
            Curve2::try_from(chord).unwrap(),
        ])
        .unwrap();
        let region =
            CurveRegion2::try_from_boundary_paths(&[path], hypercurve::FillRule::EvenOdd).unwrap();
        assert!(region.filled_area().unwrap().is_none());
        let q = |x: i32, y: i32| Point2::new(x.into(), y.into());
        let mut zone = CopperZone {
            id: ZoneId::new("foil").unwrap(),
            net: NetId::new("GND").unwrap(),
            layer: TraceLayer(0),
            boundary: vec![q(0, 0), q(5, 0), q(5, 3), q(0, 3)],
            clearance: Real::zero(),
            fill: CopperZoneFill::Solid,
            connection: CopperZoneConnection::Solid,
            islands: CopperZoneIslandPolicy::remove_unconnected(),
            stitching: None,
            priority: 0,
        };
        for context in [
            MaterializationContext::STRICT,
            MaterializationContext::APPROXIMATE_512,
        ] {
            let decisions = MaterializationDecisions::new(&context);
            zone.islands.minimum_area = None;
            let (remaining, counts) = super::apply_zone_island_policy(
                "zone:foil",
                &zone,
                region.clone(),
                &[],
                &decisions,
            )
            .unwrap();
            assert!(remaining.is_empty());
            assert_eq!(counts.initial, 1);
            assert_eq!(counts.retained, 0);
            assert_eq!(counts.pruned_unconnected, 1);
            assert_eq!(counts.pruned_below_area, 0);
            assert_eq!(decisions.certainty(), GeometryCertainty::Certified);
            zone.islands.minimum_area = Some(Real::one());
            assert!(matches!(
                super::apply_zone_island_policy("zone:foil", &zone, region.clone(), &[], &decisions),
                Err(super::GeometryMaterializationError::UnsupportedIslandArea{zone,component:0}) if zone == "zone:foil"
            ));
        }
    }

    /// A tangent box has no regularized overlap. An unresolved tangency
    /// still needs the cutter, and the terminal policy must report its use.
    #[test]
    fn zone_operations_precheck_preserves_unresolved_cutters() {
        let strict = MaterializationDecisions::new(&MaterializationContext::STRICT);
        let board = strict.rectangle(6.into(), 6.into()).unwrap();
        let other = strict.rectangle(2.into(), 3.into()).unwrap();
        let tangent = strict.translated(&other, 6.into(), 2.into()).unwrap();
        let disk = exact_circle_profile(&Real::one(), "via", &strict).unwrap();
        let disk = strict
            .translated(&disk, 3.into(), Real::one() + terminally_unresolved_zero())
            .unwrap();
        assert!(
            matches!(strict.exact_curve(||board.boolean_region(&disk,BooleanOp::Intersection)),
            Err(hypercurve::ExactCurveError::Blocked(b)) if b.reason()==hypercurve::UncertaintyReason::RealSign)
        );
        assert_eq!(
            super::profiles_may_intersect(&board, &tangent, &strict),
            Ok(false)
        );
        assert_eq!(
            super::profiles_may_intersect(&board, &CurveRegion2::empty(), &strict),
            Ok(false)
        );
        assert_eq!(
            super::profiles_may_intersect(&board, &disk, &strict),
            Ok(true)
        );
        assert_eq!(strict.certainty(), GeometryCertainty::Certified);
        let approximate = MaterializationDecisions::new(&MaterializationContext::APPROXIMATE_512);
        assert_eq!(
            super::profiles_may_intersect(&board, &disk, &approximate),
            Ok(true)
        );
        assert_eq!(
            approximate.certainty(),
            GeometryCertainty::Approximate512Consumed
        );
    }

    /// A refused boundary copy must leave a typed blocker on each
    /// requested layer. Retrying the same sources builds both images.
    #[test]
    fn zone_operations_retain_aggregate_blockers() {
        use super::{
            LayerImageError, MaterializedCopperFeature, MaterializedCopperIdentity,
            MaterializedProcessFeature, ProcessFeatureKind, ProcessLayerRole,
        };
        let decisions = MaterializationDecisions::new(&MaterializationContext::STRICT);
        let profile = decisions.rectangle(6.into(), 6.into()).unwrap();
        let copper = [MaterializedCopperFeature {
            source: "zone:foil".into(),
            net: None,
            layer: TraceLayer(0),
            kind: super::CopperFeatureKind::Zone,
            identity: MaterializedCopperIdentity::Zone(crate::ZoneId::new("foil").unwrap()),
            anchor: Point2::origin(),
            profile: profile.clone(),
        }];
        let process = [MaterializedProcessFeature {
            source: "mask:foil".into(),
            role: ProcessLayerRole::FrontSolderMask,
            kind: ProcessFeatureKind::Artwork,
            profile,
        }];
        let images = || {
            (
                super::union_layer_images(&copper, &decisions),
                super::union_process_images(&process, &decisions),
            )
        };
        let token = hypercurve::CancellationToken::new();
        token.cancel();
        let denied = hypercurve::evaluate_with_cancellable_budget(
            decisions.predicates,
            hypercurve::WorkBudget::UNLIMITED,
            &token,
            || {
                let (layers, masks) = images();
                assert_eq!(layers[0].source_feature_count, 1);
                assert_eq!(masks[0].source_feature_count, 1);
                assert!(layers[0].copper.is_none() && masks[0].image.is_none());
                assert_eq!(layers[0].blocker, masks[0].blocker);
                let Some(LayerImageError::Composition(error)) = &layers[0].blocker else {
                    panic!("{:?}", layers[0].blocker);
                };
                let csgrs::errors::CurveOperationError::Exact(
                    hypercurve::ExactCurveError::Blocked(blocker),
                ) = error.as_ref()
                else {
                    panic!("{error:?}");
                };
                assert_eq!(
                    blocker.reason(),
                    hypercurve::UncertaintyReason::BudgetExhausted
                );
                assert_eq!(blocker.operation(), hypercurve::CurveOperation2::Evaluation);
            },
        );
        assert_eq!(
            denied.result.unwrap_err().kind(),
            hypercurve::WorkKind::Cancellation
        );
        let (layers, masks) = images();
        assert!(layers[0].blocker.is_none() && masks[0].blocker.is_none());
        for image in [
            layers[0].copper.as_ref().unwrap(),
            masks[0].image.as_ref().unwrap(),
        ] {
            assert!(
                image
                    .boolean_region(&copper[0].profile, BooleanOp::Xor)
                    .unwrap()
                    .is_empty()
            );
        }
    }
}
